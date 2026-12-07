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
#include <cstring>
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

// The recovery supervisor uses the same 3-circle covering as TEB. The formula
// is repeated here because Core must check the arc without entering TEB
// [FROM: user approval, current task].
constexpr std::size_t kRecoveryCircles = 3;

struct Footprint {
    real radius;
    real offset[kRecoveryCircles];
};

Footprint make_footprint() {
    const real r = static_cast<real>(ROBOT_WIDTH_M) / real(2);
    const real rear_centre = -static_cast<real>(ROBOT_REAR_EXTENT_M) + r;
    const real front_centre = static_cast<real>(ROBOT_FRONT_EXTENT_M) - r;
    return Footprint{r,
                     {rear_centre, (rear_centre + front_centre) / real(2),
                      front_centre}};
}

Point2D circle_centre(const Pose2D& pose, real offset) {
    return Point2D{pose.x + offset * std::cos(pose.theta),
                   pose.y + offset * std::sin(pose.theta)};
}

// Cell index for a map point. False when the point is non-finite or outside
// the grid.
bool point_to_cell_index(const map::GridMap& g, Point2D p, std::size_t& index) {
    if (!(map::kCellResolution_m > real(0)) || g.width == 0 ||
        g.height == 0 || g.cells == nullptr || !std::isfinite(p.x) ||
        !std::isfinite(p.y)) {
        return false;
    }
    const real fx = (p.x - g.origin.x) / map::kCellResolution_m;
    const real fy = (p.y - g.origin.y) / map::kCellResolution_m;
    if (!(fx >= real(0)) || !(fy >= real(0))) {
        return false;  // Also false for NaN.
    }
    const std::size_t ix = static_cast<std::size_t>(fx);
    const std::size_t iy = static_cast<std::size_t>(fy);
    if (ix >= g.width || iy >= g.height) {
        return false;
    }
    index = iy * g.width + ix;
    return true;
}

bool point_in_grid(const map::GridMap& g, Point2D p) {
    std::size_t index = 0;
    return point_to_cell_index(g, p, index);
}

Point2D cell_centre(const map::GridMap& g, std::size_t ix, std::size_t iy) {
    return Point2D{g.origin.x + (static_cast<real>(ix) + real(0.5)) *
                                   map::kCellResolution_m,
                   g.origin.y + (static_cast<real>(iy) + real(0.5)) *
                                   map::kCellResolution_m};
}

// A goal is usable when its cell is not Occupied and the point has at least
// the guide clearance. Unknown cells are traversable, matching every planner
// [FROM: user approval, current task].
bool goal_point_usable(const map::GridMap& g, Point2D p, real guide_clearance) {
    std::size_t index = 0;
    if (!point_to_cell_index(g, p, index)) {
        return false;
    }
    if (g.cells[index] == map::CellState::Occupied) {
        return false;
    }
    return map::clearance(g, p, guide_clearance) >=
           guide_clearance - real(1e-5);
}

// Resolve an unusable goal to the nearest usable cell centre within
// snap_radius. The exact goal is preferred when it is already usable. Returns
// false when there is no candidate; the planner then receives the original
// goal and reports the precise GoalOccupied/GoalTooClose outcome
// [FROM: user approval, current task].
bool resolve_goal(const map::GridMap& g, Point2D requested, real snap_radius,
                  real guide_clearance, Point2D& resolved) {
    if (goal_point_usable(g, requested, guide_clearance)) {
        resolved = requested;
        return true;
    }
    if (!(snap_radius > real(0)) || !std::isfinite(snap_radius)) {
        return false;
    }
    std::size_t goal_index = 0;
    if (!point_to_cell_index(g, requested, goal_index)) {
        // The caller has already checked that the goal is inside the grid.
        return false;
    }
    const std::size_t gx = goal_index % g.width;
    const std::size_t gy = goal_index / g.width;
    const long long window = static_cast<long long>(
        std::ceil(snap_radius / map::kCellResolution_m)) + 1;
    real best = std::numeric_limits<real>::infinity();
    bool found = false;
    Point2D best_point{real(0), real(0)};
    for (long long dy = -window; dy <= window; ++dy) {
        for (long long dx = -window; dx <= window; ++dx) {
            const long long nx = static_cast<long long>(gx) + dx;
            const long long ny = static_cast<long long>(gy) + dy;
            if (nx < 0 || ny < 0 || nx >= static_cast<long long>(g.width) ||
                ny >= static_cast<long long>(g.height)) {
                continue;
            }
            const Point2D p = cell_centre(g, static_cast<std::size_t>(nx),
                                          static_cast<std::size_t>(ny));
            const real ddx = p.x - requested.x;
            const real ddy = p.y - requested.y;
            const real d2 = ddx * ddx + ddy * ddy;
            if (d2 > snap_radius * snap_radius) {
                continue;
            }
            if (!goal_point_usable(g, p, guide_clearance)) {
                continue;
            }
            if (!found || d2 < best) {
                best = d2;
                best_point = p;
                found = true;
            }
        }
    }
    if (found) {
        resolved = best_point;
    }
    return found;
}

bool recovery_config_valid(const RecoveryConfig& r) {
    const real body_radius = static_cast<real>(ROBOT_WIDTH_M) / real(2);
    return std::isfinite(r.reverse_speed_mps) && r.reverse_speed_mps > real(0) &&
           r.reverse_speed_mps <= static_cast<real>(MAX_REVERSE_SPEED_MPS) &&
           std::isfinite(r.reverse_distance_m) && r.reverse_distance_m > real(0) &&
           std::isfinite(r.trigger_time_s) && r.trigger_time_s > 0.0 &&
           std::isfinite(r.progress_epsilon_m) && r.progress_epsilon_m > real(0) &&
           r.max_attempts >= 1 &&
           std::isfinite(r.min_reverse_clearance_m) &&
           r.min_reverse_clearance_m >= body_radius &&
           r.settle_cycles >= 1;
}

template <typename T>
void hash_mix(std::uint32_t& h, const T& value) {
    unsigned char bytes[sizeof(T)];
    std::memcpy(bytes, &value, sizeof(T));
    for (unsigned char b : bytes) {
        h ^= static_cast<std::uint32_t>(b);
        h *= 16777619U;
    }
}

std::uint32_t config_fingerprint(const teb::TebConfig& t,
                                 const global_planner::GlobalPlannerConfig& p,
                                 const RecoveryConfig& r) {
    std::uint32_t h = 2166136261U;
    hash_mix(h, t.horizon_steps);
    hash_mix(h, t.step_dt);
    hash_mix(h, t.target_speed);
    hash_mix(h, t.iterations);
    hash_mix(h, t.step_size);
    hash_mix(h, t.fd_epsilon);
    hash_mix(h, t.w_guide);
    hash_mix(h, t.w_progress);
    hash_mix(h, t.w_lookahead);
    hash_mix(h, t.w_obstacle);
    hash_mix(h, t.w_speed);
    hash_mix(h, t.w_accel);
    hash_mix(h, t.w_steer_change);
    hash_mix(h, t.lookahead_distance_m);
    hash_mix(h, t.min_horizon_steps);
    hash_mix(h, t.planning_margin_m);
    hash_mix(h, p.max_expansions);
    hash_mix(h, p.max_nodes);
    hash_mix(h, p.rrt_step_size);
    hash_mix(h, p.rrt_goal_tolerance);
    hash_mix(h, p.rrt_goal_bias);
    hash_mix(h, p.rrt_seed);
    hash_mix(h, p.guide_clearance_m);
    hash_mix(h, p.min_turn_radius_m);
    hash_mix(h, p.goal_snap_radius_m);
    hash_mix(h, p.goal_snap_hold_s);
    hash_mix(h, r.reverse_speed_mps);
    hash_mix(h, r.reverse_distance_m);
    hash_mix(h, r.trigger_time_s);
    hash_mix(h, r.progress_epsilon_m);
    hash_mix(h, r.max_attempts);
    hash_mix(h, r.min_reverse_clearance_m);
    hash_mix(h, r.settle_cycles);
    return h;
}

// One bounded recovery arc candidate. `distance` is how far the arc is clear;
// the controller executes at most reverse_distance_m of it. The same type is
// used for the reverse and the forward phase of a three-point turn.
struct RecoveryArc {
    real steer;
    real distance;
    real min_clearance;
    Pose2D end;
};

bool reverse_pose_clear(const map::GridMap& map, const Footprint& body,
                        Pose2D pose, real required_clearance) {
    for (std::size_t c = 0; c < kRecoveryCircles; ++c) {
        const Point2D centre = circle_centre(pose, body.offset[c]);
        std::size_t index = 0;
        if (!point_to_cell_index(map, centre, index)) {
            return false;
        }
        // Reverse is blind to the rear: require a known Free cell under every
        // circle, not merely Unknown or a clearance value [FROM: user
        // approval, current task].
        if (map.cells[index] != map::CellState::Free) {
            return false;
        }
        if (map::clearance(map, centre, required_clearance) <
            required_clearance) {
            return false;
        }
    }
    return true;
}

bool simulate_recovery_arc(const map::GridMap& map, const Footprint& body,
                           Pose2D start, real steer, real speed, double dt,
                           real max_distance, real required_clearance,
                           bool forward, RecoveryArc& arc) {
    if (!std::isfinite(speed) || speed <= real(0) ||
        !std::isfinite(max_distance) || max_distance <= real(0) ||
        !std::isfinite(dt) || dt <= 0.0) {
        return false;
    }
    const real step_distance = speed * static_cast<real>(dt);
    if (!(step_distance > real(0))) {
        return false;
    }
    const std::size_t max_steps = static_cast<std::size_t>(
        std::ceil(max_distance / step_distance)) + 1;
    Pose2D pose = start;
    real travelled = real(0);
    real worst = std::numeric_limits<real>::infinity();
    for (std::size_t i = 0; i < max_steps && travelled < max_distance; ++i) {
        const real v = forward ? speed : -speed;
        const Pose2D next{
            pose.x + v * std::cos(pose.theta) * static_cast<real>(dt),
            pose.y + v * std::sin(pose.theta) * static_cast<real>(dt),
            wrap_angle(pose.theta + v * std::tan(steer) /
                                         static_cast<real>(WHEELBASE_M) *
                                         static_cast<real>(dt))};
        if (!reverse_pose_clear(map, body, next, required_clearance)) {
            break;
        }
        pose = next;
        travelled += step_distance;
        for (std::size_t c = 0; c < kRecoveryCircles; ++c) {
            const Point2D centre = circle_centre(pose, body.offset[c]);
            worst = std::min(worst,
                             map::clearance(map, centre, required_clearance));
        }
    }
    if (travelled < step_distance) {
        return false;
    }
    arc = RecoveryArc{steer, std::min(travelled, max_distance), worst, pose};
    return true;
}

Pose2D recovery_step_pose(Pose2D pose, real steer, real speed, double dt,
                          bool forward) {
    const real v = forward ? speed : -speed;
    return Pose2D{
        pose.x + v * std::cos(pose.theta) * static_cast<real>(dt),
        pose.y + v * std::sin(pose.theta) * static_cast<real>(dt),
        wrap_angle(pose.theta + v * std::tan(steer) /
                                     static_cast<real>(WHEELBASE_M) *
                                     static_cast<real>(dt))};
}

Output motion_output(const InputSnapshot& snapshot, Pose2D next_pose,
                     real v_cmd, real delta_cmd, Status status,
                     Reason reason) {
    Output out{};
    out.next_pose = next_pose;
    out.v_cmd = v_cmd;
    out.delta_cmd = delta_cmd;
    out.dt = snapshot.dt;
    out.timestamp = snapshot.timestamp;
    out.frame_id = Frame::Map;
    out.status = status;
    out.reason = reason;
    return out;
}

enum class RecoveryState {
    Idle,
    Confirm,
    Reverse,
    Settle,
    Forward,
    Exhausted,
};

// BackOut is the existing single reverse arc. TurnAround is the bounded
// reverse+forward pair used when the guide has no forward-feasible approach.
enum class RecoveryMode {
    BackOut,
    TurnAround,
};

}  // namespace

// All per-cycle state of the core. Stages are constructed here because the
// map manager needs its caller-owned grids at construction.
struct Core::Impl {
    Impl(const teb::TebConfig& teb_cfg,
         const global_planner::GlobalPlannerConfig& planner_cfg,
         const RecoveryConfig& recovery_cfg,
         map::GridMap fixed_borders, map::MutableGridMap slam_overlay,
         map::MutableGridMap inflation, map::MutableGridMap composed,
         global_planner::PlannerWorkspace ws, teb::TebWorkspace tw,
         global_planner::WaypointBuffer wp)
        : teb_config(teb_cfg),
          planner_config(planner_cfg),
          recovery_config(recovery_cfg),
          map_manager(fixed_borders, slam_overlay, inflation, composed,
                      distance_field_view(tw)),
          workspace(ws),
          waypoints(wp),
          teb_workspace(tw),
          config_hash(config_fingerprint(teb_cfg, planner_cfg, recovery_cfg)) {
        for (std::size_t i = 0; i < planners.size(); ++i) {
            planners[i] = global_planner::make_global_planner(
                static_cast<GlobalPlannerKind>(i));
        }
    }

    teb::TebConfig teb_config;
    global_planner::GlobalPlannerConfig planner_config;
    RecoveryConfig recovery_config;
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

    // Configuration fingerprint: the configs are copied at construction, so a
    // change means memory corruption, not a caller update [FROM: user
    // approval, current task].
    std::uint32_t config_hash;

    // Goal resolution state. The requested goal is what GoalReached uses; the
    // resolved goal is what the global planner receives [FROM: user approval,
    // current task].
    Point2D requested_goal{0.0F, 0.0F};
    Point2D resolved_goal{0.0F, 0.0F};
    Point2D last_planning_goal{0.0F, 0.0F};
    bool have_requested_goal = false;
    bool have_resolved_goal = false;
    bool resolved_is_snap = false;
    bool have_last_planning_goal = false;
    double exact_goal_valid_since = 0.0;

    // Bounded recovery [FROM: user approval, current task; forward phase FROM:
    // floor feedback, Item 17].
    RecoveryState recovery_state = RecoveryState::Idle;
    RecoveryMode recovery_mode = RecoveryMode::BackOut;
    double blocked_since = 0.0;
    std::size_t recovery_attempts = 0;
    real reverse_remaining_m = 0.0F;
    real reverse_steer = 0.0F;
    real forward_remaining_m = 0.0F;
    real forward_steer = 0.0F;
    bool forward_pending = false;
    std::size_t settle_remaining = 0;
    std::uint64_t exhausted_generation = 0;
    // True while the goal is inside one turning diameter; entering the zone
    // forces one replan so the end-connector sees the current heading.
    bool approach_zone = false;

    teb::TebLocalPlanner teb_stage;
    odometry::EncoderGyroOdometry odometry_stage;
    output::OutputConverter converter_stage;
};

Core::Core(const teb::TebConfig& teb_config,
           const global_planner::GlobalPlannerConfig& planner_config,
           const RecoveryConfig& recovery_config,
           map::GridMap fixed_borders, map::MutableGridMap slam_overlay,
           map::MutableGridMap inflation, map::MutableGridMap composed,
           global_planner::PlannerWorkspace workspace,
           teb::TebWorkspace teb_workspace,
           global_planner::WaypointBuffer waypoints)
    : impl_(std::make_unique<Impl>(teb_config, planner_config, recovery_config,
                                   fixed_borders, slam_overlay, inflation,
                                   composed, workspace, teb_workspace,
                                   waypoints)) {}

Core::~Core() = default;

Status Core::initialize() {
    const Status guard = core::initialize();
    const bool recovery_ok = recovery_config_valid(impl_->recovery_config);
    const Status result = guard == Status::Valid && recovery_ok ? Status::Valid
                                                                 : Status::Fault;
    impl_->initialized = (result == Status::Valid);
    return result;
}

Output Core::step(const InputSnapshot& snapshot) {
    Impl& m = *impl_;

    // Refuse to run before a Valid initialize() (no silent fallback).
    if (!m.initialized) {
        return fault_output(snapshot, Status::Fault, Reason::NotInitialized);
    }

    // The configs are copied at construction. A changed fingerprint means the
    // stored state was corrupted, not that the caller changed its own struct
    // [FROM: user approval, current task].
    if (config_fingerprint(m.teb_config, m.planner_config, m.recovery_config) !=
        m.config_hash) {
        return fault_output(snapshot, Status::Fault, Reason::ConfigMutated);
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

    // Input classification runs before any stage. A bad planner enum or a
    // point outside the map is an input problem, not a configuration error
    // [FROM: user approval, current task].
    const map::GridMap costmap = m.map_manager.composed();
    if (costmap.width == 0 || costmap.height == 0 ||
        costmap.cells == nullptr) {
        return fault_output(snapshot, Status::Fault, Reason::GridInvalid);
    }
    const std::size_t idx = static_cast<std::size_t>(snapshot.global_planner);
    if (idx >= kPlannerKindCount) {
        return fault_output(snapshot, Status::Fault, Reason::PlannerKindInvalid);
    }
    if (!std::isfinite(snapshot.pose.x) || !std::isfinite(snapshot.pose.y) ||
        !std::isfinite(snapshot.pose.theta)) {
        return fault_output(snapshot, Status::Fault, Reason::PoseInvalid);
    }
    if (!point_in_grid(costmap, Point2D{snapshot.pose.x, snapshot.pose.y})) {
        return fault_output(snapshot, Status::Fault, Reason::PoseOutsideMap);
    }
    const bool goal_x_nan = std::isnan(snapshot.goal.x);
    const bool goal_y_nan = std::isnan(snapshot.goal.y);
    // Any NaN coordinate is no-goal mode, preserving the existing Q4 contract.
    // A non-finite, non-NaN coordinate is an invalid goal [FROM: user approval,
    // Q4; reason split FROM: current task].
    const bool no_goal = goal_x_nan || goal_y_nan;
    if (!no_goal) {
        if (!std::isfinite(snapshot.goal.x) || !std::isfinite(snapshot.goal.y)) {
            return fault_output(snapshot, Status::Fault, Reason::GoalInvalid);
        }
        if (!point_in_grid(costmap, snapshot.goal)) {
            return fault_output(snapshot, Status::Fault, Reason::GoalOutsideMap);
        }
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

    const std::uint64_t generation = m.map_manager.map_generation();
    const auto reset_recovery = [&m]() {
        m.recovery_state = RecoveryState::Idle;
        m.recovery_mode = RecoveryMode::BackOut;
        m.blocked_since = 0.0;
        m.recovery_attempts = 0;
        m.reverse_remaining_m = real(0);
        m.reverse_steer = real(0);
        m.forward_remaining_m = real(0);
        m.forward_steer = real(0);
        m.forward_pending = false;
        m.settle_remaining = 0;
    };
    const auto reset_goal_resolution = [&m]() {
        m.have_requested_goal = false;
        m.have_resolved_goal = false;
        m.resolved_is_snap = false;
        m.exact_goal_valid_since = 0.0;
        m.approach_zone = false;
    };

    const real goal_dx = snapshot.goal.x - snapshot.pose.x;
    const real goal_dy = snapshot.goal.y - snapshot.pose.y;
    const bool at_goal =
        !no_goal && std::isfinite(goal_dx) && std::isfinite(goal_dy) &&
        std::sqrt(goal_dx * goal_dx + goal_dy * goal_dy) <=
            static_cast<real>(GOAL_TOLERANCE_M);
    if (at_goal) {
        reset_recovery();
    }

    Point2D planning_goal = snapshot.goal;
    if (!no_goal) {
        const bool requested_changed =
            !m.have_requested_goal || m.requested_goal.x != snapshot.goal.x ||
            m.requested_goal.y != snapshot.goal.y;
        if (requested_changed) {
            m.requested_goal = snapshot.goal;
            m.have_requested_goal = true;
            m.have_resolved_goal = false;
            m.resolved_is_snap = false;
            m.exact_goal_valid_since = 0.0;
            m.cache.valid = false;
            m.plan_suspended = false;
            reset_recovery();
        }

        if (!at_goal) {
            const real guide_clearance = m.planner_config.guide_clearance_m;
            const bool exact_ok =
                goal_point_usable(costmap, snapshot.goal, guide_clearance);
            if (m.have_resolved_goal &&
                goal_point_usable(costmap, m.resolved_goal, guide_clearance)) {
                planning_goal = m.resolved_goal;
                if (m.resolved_is_snap && exact_ok) {
                    if (!(snapshot.timestamp >= m.exact_goal_valid_since) ||
                        m.exact_goal_valid_since == 0.0) {
                        m.exact_goal_valid_since = snapshot.timestamp;
                    }
                    const double hold = m.planner_config.goal_snap_hold_s;
                    if (hold <= 0.0 ||
                        snapshot.timestamp - m.exact_goal_valid_since >= hold) {
                        m.resolved_goal = snapshot.goal;
                        m.resolved_is_snap = false;
                        planning_goal = snapshot.goal;
                    }
                } else if (!exact_ok) {
                    m.exact_goal_valid_since = 0.0;
                }
            } else {
                Point2D resolved{};
                if (resolve_goal(costmap, snapshot.goal,
                                 m.planner_config.goal_snap_radius_m,
                                 guide_clearance, resolved)) {
                    m.resolved_goal = resolved;
                    m.have_resolved_goal = true;
                    m.resolved_is_snap =
                        resolved.x != snapshot.goal.x ||
                        resolved.y != snapshot.goal.y;
                    m.exact_goal_valid_since = 0.0;
                    planning_goal = resolved;
                } else {
                    m.have_resolved_goal = false;
                    planning_goal = snapshot.goal;
                }
            }

            const bool planning_changed =
                m.have_last_planning_goal &&
                (m.last_planning_goal.x != planning_goal.x ||
                 m.last_planning_goal.y != planning_goal.y);
            if (planning_changed) {
                m.cache.valid = false;
                m.plan_suspended = false;
                // A snap-to-exact refinement is the same requested goal. Do
                // not abort an in-flight reverse/forward pair for it; the
                // cache invalidation is enough to replan after the pair
                // [FROM: goal_abeam trace, current task].
            }
            m.last_planning_goal = planning_goal;
            m.have_last_planning_goal = true;
        }
    } else {
        reset_goal_resolution();
        m.cache.valid = false;
        m.plan_suspended = false;
        reset_recovery();
    }

    // Entering the turning-diameter zone forces one replan, so the guide's
    // end-connector is evaluated with the heading the car actually has. The
    // flag prevents a replan on every cycle spent inside the zone.
    bool in_approach_zone = false;
    if (!no_goal && !at_goal &&
        std::isfinite(m.planner_config.min_turn_radius_m) &&
        m.planner_config.min_turn_radius_m > real(0)) {
        const real dx = planning_goal.x - snapshot.pose.x;
        const real dy = planning_goal.y - snapshot.pose.y;
        const real trigger = real(2) * m.planner_config.min_turn_radius_m;
        in_approach_zone = dx * dx + dy * dy <= trigger * trigger;
    }
    if (in_approach_zone && !m.approach_zone) {
        m.cache.valid = false;
        m.plan_suspended = false;
    }
    m.approach_zone = in_approach_zone;

    // Recovery runs before the global planner: it needs only the map and the
    // current pose, and it must not wait for a guide that is already blocked.
    if (!no_goal && !at_goal) {
        if (m.recovery_state == RecoveryState::Exhausted) {
            if (generation != m.exhausted_generation) {
                m.recovery_state = RecoveryState::Idle;
                m.recovery_attempts = 0;
            } else {
                return fault_output(snapshot, Status::NoPath,
                                    Reason::RecoveryExhausted);
            }
        }
        if (m.recovery_state == RecoveryState::Reverse) {
            const real speed = m.recovery_config.reverse_speed_mps;
            if (m.reverse_remaining_m <= real(0)) {
                m.recovery_state = RecoveryState::Settle;
                m.settle_remaining = m.recovery_config.settle_cycles;
            } else {
                const Pose2D next = recovery_step_pose(
                    snapshot.pose, m.reverse_steer, speed, snapshot.dt, false);
                const Footprint body = make_footprint();
                if (!reverse_pose_clear(costmap, body, next,
                                        m.recovery_config.min_reverse_clearance_m)) {
                    m.recovery_state = RecoveryState::Settle;
                    m.settle_remaining = m.recovery_config.settle_cycles;
                    m.forward_pending = false;
                } else {
                    m.reverse_remaining_m -= speed * static_cast<real>(snapshot.dt);
                    if (m.reverse_remaining_m <= real(0)) {
                        m.recovery_state = RecoveryState::Settle;
                        m.settle_remaining = m.recovery_config.settle_cycles;
                    }
                    Output out = motion_output(snapshot, next, -speed,
                                               m.reverse_steer, Status::Valid,
                                               Reason::RecoveryReverse);
                    out.next_pose.theta = wrap_angle(out.next_pose.theta);
                    return out;
                }
            }
        }
        if (m.recovery_state == RecoveryState::Forward) {
            const real speed = static_cast<real>(MIN_SPEED_MPS);
            if (m.forward_remaining_m <= real(0)) {
                m.recovery_state = RecoveryState::Settle;
                m.settle_remaining = m.recovery_config.settle_cycles;
                m.forward_pending = false;
            } else {
                const Pose2D next = recovery_step_pose(
                    snapshot.pose, m.forward_steer, speed, snapshot.dt, true);
                const Footprint body = make_footprint();
                if (!reverse_pose_clear(costmap, body, next,
                                        m.recovery_config.min_reverse_clearance_m)) {
                    m.recovery_state = RecoveryState::Settle;
                    m.settle_remaining = m.recovery_config.settle_cycles;
                    m.forward_pending = false;
                } else {
                    m.forward_remaining_m -= speed * static_cast<real>(snapshot.dt);
                    if (m.forward_remaining_m <= real(0)) {
                        m.recovery_state = RecoveryState::Settle;
                        m.settle_remaining = m.recovery_config.settle_cycles;
                        m.forward_pending = false;
                    }
                    Output out = motion_output(snapshot, next, speed,
                                               m.forward_steer, Status::Valid,
                                               Reason::RecoveryForward);
                    out.next_pose.theta = wrap_angle(out.next_pose.theta);
                    return out;
                }
            }
        }
        if (m.recovery_state == RecoveryState::Settle) {
            if (m.settle_remaining > 0) {
                --m.settle_remaining;
                // After the forward arc the settle belongs to the forward
                // phase; before it, the turn pair is still in its reverse
                // phase. A blocked forward keeps the reverse label because the
                // forward distance was not consumed.
                const bool after_forward =
                    m.recovery_mode == RecoveryMode::TurnAround &&
                    !m.forward_pending && m.forward_remaining_m <= real(0);
                Output out = motion_output(
                    snapshot, snapshot.pose, real(0), real(0), Status::Valid,
                    after_forward ? Reason::RecoveryForward
                                  : Reason::RecoveryReverse);
                out.next_pose.theta = wrap_angle(out.next_pose.theta);
                return out;
            }
            if (m.forward_pending && m.recovery_mode == RecoveryMode::TurnAround) {
                m.forward_pending = false;
                m.recovery_state = RecoveryState::Forward;
                Output out = motion_output(snapshot, snapshot.pose, real(0),
                                           real(0), Status::Valid,
                                           Reason::RecoveryForward);
                out.next_pose.theta = wrap_angle(out.next_pose.theta);
                return out;
            }
            m.recovery_state = RecoveryState::Idle;
        }
    }

    // 3. Global planner, run on demand (goal, map, or period changed).
    // A planner-kind change invalidates the cached plan. needs_replan() does
    // not see the kind, so the cache is marked invalid here.
    if (m.cache.valid && snapshot.global_planner != m.last_kind) {
        m.cache.valid = false;
        m.plan_suspended = false;
    }
    m.last_kind = snapshot.global_planner;

    // No-goal mode: a NaN goal bypasses the global planner entirely
    // [FROM: user approval, Q4].
    if (no_goal) {
        // A no-goal cycle replaces the planner guide with the straight-ahead
        // fallback. Invalidate the plan cache so a later finite goal with the
        // same coordinates cannot reuse that fallback as a real plan.
        m.cache.valid = false;
        m.plan_suspended = false;
        const Status guide_status =
            no_goal_guide(snapshot, m.teb_config, m.waypoints, m.guide);
        if (guide_status != Status::Valid) {
            return fault_output(snapshot, guide_status,
                                Reason::NoGoalGuideInvalid);
        }
    } else {
        if (!at_goal) {
            if (m.plan_suspended ||
                global_planner::needs_replan(m.cache, planning_goal,
                                             generation, snapshot.timestamp)) {
                const Point2D start{snapshot.pose.x, snapshot.pose.y};
                global_planner::GlobalGuide next =
                    m.planners[idx]->plan(start, planning_goal,
                                          m.map_manager.composed(), generation,
                                          m.planner_config, m.workspace,
                                          m.waypoints);
                // The end-connector depends on the car's heading, so it is
                // evaluated here with the plan-time pose. The planner API and
                // the host contract are unchanged [FROM: Phase A approval,
                // current task].
                if (next.status == Status::Valid) {
                    const global_planner::GoalApproachStatus approach =
                        global_planner::shape_goal_approach(
                            snapshot.pose, planning_goal,
                            m.map_manager.composed(), m.planner_config,
                            m.waypoints, next);
                    if (approach ==
                        global_planner::GoalApproachStatus::BufferTooSmall) {
                        next.status = Status::Fault;
                        next.reason = Reason::BufferInvalid;
                        next.waypoints =
                            global_planner::PointView{nullptr, 0};
                    } else if (approach ==
                                   global_planner::GoalApproachStatus::Infeasible &&
                               in_approach_zone) {
                        next.status = Status::NoPath;
                        next.reason = Reason::GoalApproachInfeasible;
                        next.waypoints =
                            global_planner::PointView{nullptr, 0};
                    }
                }
                // Degraded mode: a suspended search keeps the previous guide,
                // but only while the request it was planned for is unchanged.
                // A new goal or a new map propagates the timeout instead of
                // driving toward a stale target [FROM: user approval, current
                // task].
                const bool same_request =
                    m.cache.valid && m.cache.goal.x == planning_goal.x &&
                    m.cache.goal.y == planning_goal.y &&
                    m.cache.map_generation == generation;
                if (next.status == Status::Valid) {
                    m.guide = next;
                    m.plan_suspended = false;
                    global_planner::record_plan(m.cache, planning_goal,
                                                generation,
                                                snapshot.timestamp);
                } else if (next.status == Status::PlannerTimeout &&
                           m.guide.status == Status::Valid && same_request) {
                    m.plan_suspended = true;
                } else {
                    m.guide = next;
                    m.plan_suspended = false;
                    global_planner::record_plan(m.cache, planning_goal,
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

    if (!no_goal && !at_goal && m.teb_config.target_speed > real(0)) {
        const auto begin_back_out = [&]() -> Reason {
            if (m.recovery_attempts >= m.recovery_config.max_attempts) {
                m.recovery_state = RecoveryState::Exhausted;
                m.exhausted_generation = generation;
                return Reason::RecoveryExhausted;
            }
            const Footprint body = make_footprint();
            const real half = static_cast<real>(MAX_STEER_RAD) / real(2);
            const std::array<real, 5> candidates{{
                static_cast<real>(MAX_STEER_RAD), -static_cast<real>(MAX_STEER_RAD),
                half, -half, real(0)}};
            RecoveryArc best{};
            bool found = false;
            for (const real steer : candidates) {
                RecoveryArc arc{};
                if (!simulate_recovery_arc(
                        costmap, body, snapshot.pose, steer,
                        m.recovery_config.reverse_speed_mps, snapshot.dt,
                        m.recovery_config.reverse_distance_m,
                        m.recovery_config.min_reverse_clearance_m, false,
                        arc)) {
                    continue;
                }
                if (!found || arc.distance > best.distance + real(1e-5) ||
                    (std::fabs(arc.distance - best.distance) <= real(1e-5) &&
                     arc.min_clearance > best.min_clearance)) {
                    best = arc;
                    found = true;
                }
            }
            if (!found) {
                m.recovery_state = RecoveryState::Exhausted;
                m.exhausted_generation = generation;
                return Reason::RecoveryBlocked;
            }
            m.recovery_mode = RecoveryMode::BackOut;
            m.reverse_steer = best.steer;
            m.reverse_remaining_m = best.distance;
            m.forward_steer = real(0);
            m.forward_remaining_m = real(0);
            m.forward_pending = false;
            m.recovery_state = RecoveryState::Reverse;
            ++m.recovery_attempts;
            m.cache.valid = false;
            m.plan_suspended = false;
            return Reason::None;
        };

        // A three-point turn: reverse at one lock, settle, then drive forward at
        // the opposite lock. The pair is scored by the resulting goal distance
        // plus the arc length needed to correct the remaining heading error, so
        // a reverse that merely backs away is rejected. If no pair improves on
        // the current pose, the existing single-arc back-out is kept
        // [FROM: Phase A approval, current task].
        const auto begin_turn = [&]() -> Reason {
            if (m.recovery_attempts >= m.recovery_config.max_attempts) {
                m.recovery_state = RecoveryState::Exhausted;
                m.exhausted_generation = generation;
                return Reason::RecoveryExhausted;
            }
            const real radius = m.planner_config.min_turn_radius_m;
            if (!std::isfinite(radius) || !(radius > real(0))) {
                return begin_back_out();
            }
            const Footprint body = make_footprint();
            const real half = static_cast<real>(MAX_STEER_RAD) / real(2);
            const std::array<real, 5> reverse_steers{{
                static_cast<real>(MAX_STEER_RAD), -static_cast<real>(MAX_STEER_RAD),
                half, -half, real(0)}};
            const real reverse_speed = m.recovery_config.reverse_speed_mps;
            const real forward_speed = static_cast<real>(MIN_SPEED_MPS);
            const real max_distance = m.recovery_config.reverse_distance_m;
            const real clearance = m.recovery_config.min_reverse_clearance_m;

            const real start_dx = snapshot.goal.x - snapshot.pose.x;
            const real start_dy = snapshot.goal.y - snapshot.pose.y;
            const real start_distance = std::hypot(start_dx, start_dy);
            const real start_heading = std::atan2(start_dy, start_dx);
            const real start_score =
                start_distance +
                radius * std::fabs(wrap_angle(start_heading - snapshot.pose.theta));

            bool found = false;
            RecoveryArc best_reverse{};
            RecoveryArc best_forward{};
            real best_score = std::numeric_limits<real>::infinity();
            real best_clearance = -std::numeric_limits<real>::infinity();
            for (const real reverse_steer : reverse_steers) {
                RecoveryArc reverse{};
                if (!simulate_recovery_arc(
                        costmap, body, snapshot.pose, reverse_steer,
                        reverse_speed, snapshot.dt, max_distance, clearance,
                        false, reverse)) {
                    continue;
                }
                const std::array<real, 3> forward_steers{{
                    -reverse_steer, -reverse_steer / real(2), real(0)}};
                for (const real forward_steer : forward_steers) {
                    RecoveryArc forward{};
                    if (!simulate_recovery_arc(
                            costmap, body, reverse.end, forward_steer,
                            forward_speed, snapshot.dt, max_distance, clearance,
                            true, forward)) {
                        continue;
                    }
                    const real dx = snapshot.goal.x - forward.end.x;
                    const real dy = snapshot.goal.y - forward.end.y;
                    const real distance = std::hypot(dx, dy);
                    const real heading = std::atan2(dy, dx);
                    const real score =
                        distance + radius * std::fabs(wrap_angle(
                                                  heading - forward.end.theta));
                    const real pair_clearance =
                        std::min(reverse.min_clearance, forward.min_clearance);
                    if (!found || score < best_score - real(1e-5) ||
                        (std::fabs(score - best_score) <= real(1e-5) &&
                         pair_clearance > best_clearance)) {
                        best_reverse = reverse;
                        best_forward = forward;
                        best_score = score;
                        best_clearance = pair_clearance;
                        found = true;
                    }
                }
            }
            if (found &&
                best_score < start_score - m.recovery_config.progress_epsilon_m) {
                m.recovery_mode = RecoveryMode::TurnAround;
                m.reverse_steer = best_reverse.steer;
                m.reverse_remaining_m = best_reverse.distance;
                m.forward_steer = best_forward.steer;
                m.forward_remaining_m = best_forward.distance;
                m.forward_pending = true;
                m.recovery_state = RecoveryState::Reverse;
                ++m.recovery_attempts;
                m.cache.valid = false;
                m.plan_suspended = false;
                return Reason::None;
            }
            return begin_back_out();
        };

        if (out.status == Status::Valid) {
            const real moved = std::hypot(out.next_pose.x - snapshot.pose.x,
                                          out.next_pose.y - snapshot.pose.y);
            const bool progress =
                moved >= m.recovery_config.progress_epsilon_m ||
                std::fabs(out.v_cmd) >= static_cast<real>(MIN_SPEED_MPS) / real(2);
            if (progress) {
                reset_recovery();
            } else {
                if (m.recovery_state == RecoveryState::Idle) {
                    m.recovery_state = RecoveryState::Confirm;
                    m.blocked_since = snapshot.timestamp;
                    m.recovery_mode = RecoveryMode::BackOut;
                }
                if (m.recovery_state == RecoveryState::Confirm) {
                    if (!(snapshot.timestamp >= m.blocked_since)) {
                        m.blocked_since = snapshot.timestamp;
                    }
                    if (snapshot.timestamp - m.blocked_since >=
                        m.recovery_config.trigger_time_s) {
                        const Reason recovery_reason = begin_back_out();
                        if (recovery_reason == Reason::RecoveryBlocked) {
                            out = fault_output(snapshot, Status::NoPath,
                                               Reason::RecoveryBlocked);
                        } else if (recovery_reason == Reason::RecoveryExhausted) {
                            out = fault_output(snapshot, Status::NoPath,
                                               Reason::RecoveryExhausted);
                        }
                    }
                    if (out.status == Status::Valid && !m.plan_suspended) {
                        out.reason = Reason::NoProgress;
                    }
                }
            }
        } else if (out.status == Status::NoPath &&
                   (plan.reason == Reason::LocalPlanBlocked ||
                    plan.reason == Reason::GoalApproachInfeasible)) {
            if (m.recovery_state == RecoveryState::Idle) {
                m.recovery_state = RecoveryState::Confirm;
                m.blocked_since = snapshot.timestamp;
                // A local block inside the turning-diameter zone is the same
                // geometric problem as an infeasible end connector: the car is
                // too close to the goal to finish with a forward arc. Try the
                // turn pair; begin_turn falls back to the single back-out when
                // no pair improves [FROM: goal_abeam trace, current task].
                m.recovery_mode =
                    plan.reason == Reason::GoalApproachInfeasible ||
                            in_approach_zone
                        ? RecoveryMode::TurnAround
                        : RecoveryMode::BackOut;
            }
            if (m.recovery_state == RecoveryState::Confirm) {
                if (!(snapshot.timestamp >= m.blocked_since)) {
                    m.blocked_since = snapshot.timestamp;
                }
                if (snapshot.timestamp - m.blocked_since >=
                    m.recovery_config.trigger_time_s) {
                    const Reason recovery_reason =
                        m.recovery_mode == RecoveryMode::TurnAround
                            ? begin_turn()
                            : begin_back_out();
                    if (recovery_reason == Reason::RecoveryBlocked) {
                        out = fault_output(snapshot, Status::NoPath,
                                           Reason::RecoveryBlocked);
                    } else if (recovery_reason == Reason::RecoveryExhausted) {
                        out = fault_output(snapshot, Status::NoPath,
                                           Reason::RecoveryExhausted);
                    } else if (out.status != Status::Valid) {
                        // The recovery command starts on the next cycle. Emit a
                        // Valid zero-velocity transition now so the host never
                        // sees the transient NoPath that armed it.
                        out = motion_output(
                            snapshot, snapshot.pose, real(0), real(0),
                            Status::Valid, Reason::RecoveryReverse);
                        out.next_pose.theta =
                            wrap_angle(out.next_pose.theta);
                    }
                }
                if (out.status != Status::Valid) {
                    // Hold during the confirmation window instead of exporting
                    // a transient NoPath. Recovery is armed and will produce a
                    // motion command as soon as the window closes.
                    out = motion_output(snapshot, snapshot.pose, real(0),
                                        real(0), Status::Valid,
                                        Reason::NoProgress);
                    out.next_pose.theta = wrap_angle(out.next_pose.theta);
                }
            }
        } else if (out.status != Status::Valid) {
            reset_recovery();
        }
    }
    return out;
}

}  // namespace core
