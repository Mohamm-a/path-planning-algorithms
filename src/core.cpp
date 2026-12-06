// Core facade. Owns the per-cycle state of every stage and runs the pipeline
// in the order fixed by AGENTS.md section 2:
//   odometry -> map manager -> global planner (on demand) -> TEB -> output
// [FROM: AGENTS.md section 2]
//
// Caller-owned storage: grids and planner buffers are passed in views, and the
// caller keeps them alive for the lifetime of the Core [FROM: AGENTS.md
// section 5]. The Core holds no wall-clock reads; the snapshot timestamp is the
// only time source [FROM: AGENTS.md section 5].
//
// Failure handling: any stage that is not Valid is reported in Output::status
// with NaN next_pose. No stage result is replaced by a fallback [FROM:
// AGENTS.md section 3, rule 8].

#include "core/core.hpp"

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>

#include "core/stages/global_planner_manager.hpp"
#include "core/stages/map_manager.hpp"
#include "core/stages/odometry.hpp"
#include "core/stages/output_converter.hpp"
#include "core/stages/teb_local_planner.hpp"

namespace core {
namespace {

constexpr real kPi = real(3.14159265358979323846);  // [FROM: mathematical constant]

// Wraps an angle to (-pi, pi] [FROM: AGENTS.md section 5, angles].
real wrap_angle(real angle) {
    real t = std::fmod(angle + kPi, real(2) * kPi);
    if (t <= real(0)) {
        t += real(2) * kPi;
    }
    return t - kPi;
}

// Output for a cycle that failed before a next pose existed. Numeric fields
// are NaN for the pose; dt and timestamp come from the snapshot. reason names
// the specific failing condition [FROM: user approval, current task].
Output fault_output(const InputSnapshot& snapshot, Status status,
                    Reason reason) {
    const real nan = std::numeric_limits<real>::quiet_NaN();
    Output out{};
    out.next_pose = Pose2D{nan, nan, nan};
    out.v_cmd = nan;
    out.delta_cmd = nan;
    out.dt = snapshot.dt;
    out.timestamp = snapshot.timestamp;
    out.frame_id = Frame::Map;
    out.status = status;
    out.reason = reason;
    return out;
}

// One checked sample time and the reason it reports when stale.
struct SampleCheck {
    double time;
    Reason stale_reason;
};

// Checks every sensor sample age against PH-0005 before any stage runs.
// Age = snapshot.timestamp - sample time. A negative or non-finite age means
// the sample is from the future or the data is corrupt: Fault. An age above
// the threshold means stale data: StaleSensor. Any Fault wins over StaleSensor.
// The reason names the first fault, or the first stale sensor in fixed order
// [FROM: user approval, current task].
Status sensor_freshness(const InputSnapshot& s, Reason& reason) {
    const std::array<SampleCheck, 4> samples{{
        {s.pose_timestamp, Reason::StalePose},
        {s.encoder_timestamp, Reason::StaleEncoder},
        {s.gyro_timestamp, Reason::StaleGyro},
        {s.steering_timestamp, Reason::StaleSteering},
    }};
    bool stale = false;
    for (const SampleCheck& sample : samples) {
        const double age = s.timestamp - sample.time;
        if (!std::isfinite(age) || age < 0.0) {
            reason = Reason::SampleTimeInvalid;
            return Status::Fault;
        }
        if (age > static_cast<double>(SENSOR_STALE_TIMEOUT_S) && !stale) {
            stale = true;
            reason = sample.stale_reason;
        }
    }
    // The LiDAR timestamp is checked only when a new sweep is delivered. A
    // repeated sweep is the same measurement, already mapped, not stale data.
    // A newly delivered sweep may be stamped at its start; the longer LiDAR
    // threshold covers a start-stamped approximately 5 s sweep
    // [FROM: hardware feedback, current task].
    if (s.is_new_sweep) {
        const double age = s.timestamp - s.lidar_timestamp;
        if (!std::isfinite(age) || age < 0.0) {
            reason = Reason::SampleTimeInvalid;
            return Status::Fault;
        }
        if (age > static_cast<double>(LIDAR_STALE_TIMEOUT_S) && !stale) {
            stale = true;
            reason = Reason::StaleLidar;
        }
    }
    if (stale) {
        return Status::StaleSensor;
    }
    reason = Reason::None;
    return Status::Valid;
}

// Number of waypoints written for the no-goal guide [FROM: user approval, Q4].
constexpr std::size_t kNoGoalGuideWaypoints = 10;

// No-goal mode: the snapshot goal is NaN, so there is no global target. The
// guide is a straight line ahead of the robot, long enough to cover the
// farthest distance one TEB horizon can travel at the maximum speed. TEB then
// optimizes obstacle avoidance and speed without a global attractor
// [FROM: user approval, Q4].
Status no_goal_guide(const InputSnapshot& snapshot, const teb::TebConfig& cfg,
                     const global_planner::WaypointBuffer& out,
                     global_planner::GlobalGuide& guide) {
    if (out.data == nullptr || out.capacity < kNoGoalGuideWaypoints) {
        return Status::Fault;
    }
    const Pose2D& p = snapshot.pose;
    const real reach = static_cast<real>(MAX_SPEED_MPS) *
                       static_cast<real>(cfg.step_dt) *
                       static_cast<real>(cfg.horizon_steps);
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.theta) ||
        !std::isfinite(reach) || !(reach > real(0))) {
        return Status::Fault;
    }
    const real step = reach / static_cast<real>(kNoGoalGuideWaypoints - 1);
    for (std::size_t i = 0; i < kNoGoalGuideWaypoints; ++i) {
        const real d = step * static_cast<real>(i);
        out.data[i] = Point2D{p.x + d * std::cos(p.theta), p.y + d * std::sin(p.theta)};
    }
    guide = global_planner::GlobalGuide{
        Status::Valid, Reason::None,
        global_planner::PointView{out.data, kNoGoalGuideWaypoints}};
    return Status::Valid;
}

// The TEB workspace's field buffers are the map manager's distance-field
// storage: one allocation, two stages, and neither owns it. Core::Impl is the
// only place that knows about the sharing [FROM: Phase A approval, Task 1].
map::DistanceField distance_field_view(const teb::TebWorkspace& tw) {
    return map::DistanceField{Point2D{real(0), real(0)},
                              0,
                              0,
                              tw.clearance_field,
                              tw.field_scratch,
                              tw.field_scratch_capacity,
                              tw.field_index,
                              tw.field_index_capacity};
}

// One planner per GlobalPlannerKind, indexed by the enum value.
constexpr std::size_t kPlannerKindCount = 3;
static_assert(static_cast<std::size_t>(GlobalPlannerKind::RRT) + 1 ==
                  kPlannerKindCount,
              "planner table must cover every GlobalPlannerKind");

}  // namespace

// All per-cycle state of the core. Stages are constructed here because the
// map manager needs its caller-owned grids at construction.
struct Core::Impl {
    Impl(const teb::TebConfig& teb_cfg,
         const global_planner::GlobalPlannerConfig& planner_cfg,
         map::GridMap fixed_borders, map::MutableGridMap slam_overlay,
         map::MutableGridMap inflation, map::MutableGridMap composed,
         global_planner::PlannerWorkspace ws, teb::TebWorkspace tw,
         global_planner::WaypointBuffer wp)
        : teb_config(teb_cfg),
          planner_config(planner_cfg),
          map_manager(fixed_borders, slam_overlay, inflation, composed,
                      distance_field_view(tw)),
          workspace(ws),
          waypoints(wp),
          teb_workspace(tw) {
        for (std::size_t i = 0; i < planners.size(); ++i) {
            planners[i] = global_planner::make_global_planner(
                static_cast<GlobalPlannerKind>(i));
        }
    }

    teb::TebConfig teb_config;
    global_planner::GlobalPlannerConfig planner_config;
    map::GridMapManager map_manager;
    global_planner::PlannerWorkspace workspace;
    global_planner::WaypointBuffer waypoints;
    teb::TebWorkspace teb_workspace;
    std::array<std::unique_ptr<global_planner::IGlobalPlanner>, kPlannerKindCount>
        planners;

    global_planner::PlanCache cache{false, Point2D{0.0, 0.0}, 0, 0.0};
    global_planner::GlobalGuide guide{Status::Fault, Reason::None,
                                      global_planner::PointView{nullptr, 0}};
    GlobalPlannerKind last_kind = GlobalPlannerKind::AStar;
    bool initialized = false;
    // True while a bounded planner search is suspended. The previous guide is
    // kept and the planner is retried next cycle [FROM: user approval, current
    // task].
    bool plan_suspended = false;

    teb::TebLocalPlanner teb_stage;
    odometry::EncoderGyroOdometry odometry_stage;
    output::OutputConverter converter_stage;
};

Core::Core(const teb::TebConfig& teb_config,
           const global_planner::GlobalPlannerConfig& planner_config,
           map::GridMap fixed_borders, map::MutableGridMap slam_overlay,
           map::MutableGridMap inflation, map::MutableGridMap composed,
           global_planner::PlannerWorkspace workspace,
           teb::TebWorkspace teb_workspace,
           global_planner::WaypointBuffer waypoints)
    : impl_(std::make_unique<Impl>(teb_config, planner_config, fixed_borders,
                                   slam_overlay, inflation, composed, workspace,
                                   teb_workspace, waypoints)) {}

Core::~Core() = default;

Status Core::initialize() {
    const Status guard = core::initialize();
    impl_->initialized = (guard == Status::Valid);
    return guard;
}

Output Core::step(const InputSnapshot& snapshot) {
    Impl& m = *impl_;

    // Refuse to run before a Valid initialize() (no silent fallback).
    if (!m.initialized) {
        return fault_output(snapshot, Status::Fault, Reason::NotInitialized);
    }

    // Sensor freshness is checked before any stage runs (PH-0005).
    Reason reason = Reason::None;
    const Status freshness = sensor_freshness(snapshot, reason);
    if (freshness != Status::Valid) {
        return fault_output(snapshot, freshness, reason);
    }

    // D2: the TEB horizon step must equal the snapshot dt exactly.
    if (m.teb_config.step_dt != snapshot.dt) {
        return fault_output(snapshot, Status::Fault, Reason::DtMismatch);
    }

    // 1. Odometry.
    const odometry::OdometryEstimate od = m.odometry_stage.predict(snapshot);
    if (od.status != Status::Valid) {
        return fault_output(snapshot, od.status, Reason::OdometryInvalid);
    }

    // 2. Map manager: update the SLAM overlay and compose the costmap. A
    // repeated sweep is not re-marked; the existing map is reused
    // [FROM: user approval, Q3].
    if (snapshot.is_new_sweep) {
        const Status map_status = m.map_manager.update(snapshot.pose, snapshot.lidar);
        if (map_status != Status::Valid) {
            return fault_output(snapshot, map_status, Reason::MapInvalid);
        }
    } else if (m.map_manager.map_generation() == 0) {
        // No sweep has ever been mapped, so there is no map to reuse. Refuse
        // rather than plan on caller-initialized cells.
        return fault_output(snapshot, Status::Fault, Reason::MapInvalid);
    }

    // 3. Global planner, run on demand (goal, map, or period changed).
    const std::size_t idx = static_cast<std::size_t>(snapshot.global_planner);
    if (idx >= m.planners.size()) {
        return fault_output(snapshot, Status::Fault, Reason::ConfigInvalid);
    }
    // A planner-kind change invalidates the cached plan. needs_replan() does
    // not see the kind, so the cache is marked invalid here.
    if (m.cache.valid && snapshot.global_planner != m.last_kind) {
        m.cache.valid = false;
        m.plan_suspended = false;
    }
    m.last_kind = snapshot.global_planner;

    // No-goal mode: a NaN goal bypasses the global planner entirely
    // [FROM: user approval, Q4].
    const bool no_goal = std::isnan(snapshot.goal.x) || std::isnan(snapshot.goal.y);
    if (no_goal) {
        // A no-goal cycle replaces the planner guide with the straight-ahead
        // fallback. Invalidate the plan cache so a later finite goal with the
        // same coordinates cannot reuse that fallback as a real plan.
        m.cache.valid = false;
        m.plan_suspended = false;
        const Status guide_status =
            no_goal_guide(snapshot, m.teb_config, m.waypoints, m.guide);
        if (guide_status != Status::Valid) {
            return fault_output(snapshot, guide_status, Reason::ConfigInvalid);
        }
    } else {
        // Arrival skips the planner entirely; TEB reports GoalReached. This
        // keeps a reached goal from waiting on a bounded search
        // [FROM: user approval, current task].
        const real dx = snapshot.goal.x - snapshot.pose.x;
        const real dy = snapshot.goal.y - snapshot.pose.y;
        const bool at_goal =
            std::isfinite(dx) && std::isfinite(dy) &&
            std::sqrt(dx * dx + dy * dy) <= static_cast<real>(GOAL_TOLERANCE_M);

        if (!at_goal) {
            const std::uint64_t generation = m.map_manager.map_generation();
            if (m.plan_suspended ||
                global_planner::needs_replan(m.cache, snapshot.goal,
                                             generation, snapshot.timestamp)) {
                const Point2D start{snapshot.pose.x, snapshot.pose.y};
                const global_planner::GlobalGuide next =
                    m.planners[idx]->plan(start, snapshot.goal,
                                          m.map_manager.composed(), generation,
                                          m.planner_config, m.workspace,
                                          m.waypoints);
                // Degraded mode: a suspended search keeps the previous guide,
                // but only while the request it was planned for is unchanged.
                // A new goal or a new map propagates the timeout instead of
                // driving toward a stale target [FROM: user approval, current
                // task].
                const bool same_request =
                    m.cache.valid && m.cache.goal.x == snapshot.goal.x &&
                    m.cache.goal.y == snapshot.goal.y &&
                    m.cache.map_generation == generation;
                if (next.status == Status::Valid) {
                    m.guide = next;
                    m.plan_suspended = false;
                    global_planner::record_plan(m.cache, snapshot.goal,
                                                generation,
                                                snapshot.timestamp);
                } else if (next.status == Status::PlannerTimeout &&
                           m.guide.status == Status::Valid && same_request) {
                    m.plan_suspended = true;
                } else {
                    m.guide = next;
                    m.plan_suspended = false;
                    global_planner::record_plan(m.cache, snapshot.goal,
                                                generation,
                                                snapshot.timestamp);
                }
            }
        }
    }

    // 4. TEB local planner. It propagates any non-Valid guide status.
    const teb::LocalPlan plan = m.teb_stage.solve(
        snapshot, od, m.guide, m.map_manager.composed(),
        m.map_manager.distance_field(), m.teb_config, m.teb_workspace);

    // 5. Output converter, then angle normalization at the boundary.
    Output out = m.converter_stage.convert(plan, snapshot);
    if (out.status == Status::Valid) {
        out.next_pose.theta = wrap_angle(out.next_pose.theta);
        if (m.plan_suspended) {
            // Advisory: the cycle is valid but is running on the previous guide
            // while a bounded search resumes [FROM: user approval, current
            // task].
            out.reason = Reason::PlannerBudgetExhausted;
        }
    }
    return out;
}

}  // namespace core
