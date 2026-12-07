// TEB local planner stage interface. Declarations only; implementation is in
// src/teb_local_planner.cpp. Runs every cycle with Ackermann constraints.
// Consumes pose, odometry, global guide, costmap and limits [FROM: AGENTS.md
// section 2].
//
// Ackermann limits are compile-time placeholders in placeholders.hpp
// (PH-0001, PH-0002, PH-0004, PH-0019, PH-0020, PH-0008). The minimum turn
// radius (old PH-0003) is derived as wheelbase / tan(max steer), so it is not
// stored separately [FROM: user answer, TEB Phase A approval].
//
// The body is a 3-circle covering of the rectangular footprint
// (PH-0024 to PH-0026): three equal circles of radius ROBOT_WIDTH_M / 2 along
// the base_link x axis. Every circle is checked for collision, so the local
// planner enforces the full body while the global guide uses the trackable
// guide clearance (body radius + planning margin + half-cell diagonal)
// [FROM: user approval, current task].
//
// No allocation occurs inside solve(): every per-call buffer is caller-owned
// and supplied through TebWorkspace [FROM: user approval, Q2].

#pragma once

#include <cstddef>

#include "core/core.hpp"
#include "core/placeholders.hpp"
#include "core/stages/global_planner_manager.hpp"
#include "core/stages/map_manager.hpp"
#include "core/stages/odometry.hpp"

namespace core::teb {

// Upper bound on the TEB horizon. The decision vector is 2 * horizon_steps
// reals and the trajectory is horizon_steps + 1 poses; the bound keeps both
// checked multiplications comfortably inside size_t on every target.
inline constexpr std::size_t kMaxHorizonSteps = 1000;

// Non-owning view over an ordered pose sequence. The caller owns the storage.
struct PoseView {
    const Pose2D* data;  // may be null only when count is 0
    std::size_t count;   // number of valid entries at data
};

// Caller-owned scratch memory for one solve() call. x, grad, probe and cand
// each hold 2 * horizon_steps reals; trajectory holds horizon_steps + 1 poses.
// A smaller capacity, a null pointer, or two arrays that share storage returns
// Status::Fault. No allocation occurs inside solve() [FROM: user approval, Q2].
//
// clearance_field, field_scratch and field_index are the storage for the map
// manager's clearance distance field: the facade hands these pointers to
// GridMapManager, which rebuilds the field when the composed grid changes, and
// TEB reads it through solve()'s DistanceField argument. field_scratch must
// hold 2 * max(width, height) + 2 reals and field_index max(width, height)
// entries [FROM: Phase A approval, Task 1].
struct TebWorkspace {
    std::size_t decision_capacity;  // reals available in each decision array
    real* x;                        // current decision vector
    real* grad;                     // finite-difference gradient
    real* probe;                    // perturbed copy for one gradient component
    real* cand;                     // projected candidate step
    std::size_t trajectory_capacity;  // poses available in trajectory
    Pose2D* trajectory;               // rollout of the accepted decision vector

    // Storage lent to the map manager for the clearance distance field. TEB
    // never writes it: it reads the field passed to solve() [FROM: Phase A
    // approval, Task 1].
    std::size_t field_capacity;  // cells available in clearance_field
    real* clearance_field;       // cell clearance at every cell centre, m
    std::size_t field_scratch_capacity;  // reals available in field_scratch
    real* field_scratch;                 // 1-D transform copy and boundaries
    std::size_t field_index_capacity;    // entries available in field_index
    std::size_t* field_index;            // 1-D transform locations
};

// Runtime tuning. No defaults: the caller must supply every field. Invalid
// values make solve() return Status::Fault. step_dt stays double because it is
// a duration [FROM: user approval, Q1].
struct TebConfig {
    std::size_t horizon_steps;  // integration steps; 1 .. kMaxHorizonSteps
    double step_dt;             // s; duration of one horizon step; > 0
    real target_speed;          // m/s; forward reference speed; 0 or
                                // [PH-0028, PH-0004]
    std::size_t iterations;     // fixed number of descent iterations
    real step_size;             // m or rad per unit gradient; > 0; halved on rejection
    real fd_epsilon;            // finite-difference perturbation; > 0
    real w_guide;               // >= 0; squared distance to the global guide
    real w_progress;            // >= 0; squared arc-length progress error
    real w_lookahead;           // >= 0; squared terminal heading error at the
                                // lookahead point
    real w_obstacle;            // >= 0; squared clearance violation (footprint circle radius)
    real w_speed;               // >= 0; squared speed error to target_speed
    real w_accel;               // >= 0; squared speed change between steps
    real w_steer_change;        // >= 0; squared steering change between steps
    // Pure-pursuit and terminal-heading preview distance. It is independent of
    // the control horizon: the horizon sets control detail, the lookahead sets
    // anticipation [FROM: user approval, current task]. > 0.
    real lookahead_distance_m;
    // Lower bound on the effective horizon after the guide-length reduction.
    // 1 .. horizon_steps.
    std::size_t min_horizon_steps;
    // Extra clearance the optimizer aims for, on top of every footprint circle
    // radius. The obstacle cost and the field gate target
    // `circle_radius + planning_margin_m`, so a plan that converges a fraction
    // of a millimetre inside its target is still outside the physical circle.
    // The final hard safety check is unchanged and uses the circle radius
    // exactly, so this never widens the collision boundary [FROM: user
    // decision, current task]. >= 0; 0 plans at the physical limit.
    real planning_margin_m;     // m
};

// Local plan for one control cycle. Commands and trajectory are valid only
// when status is Status::Valid. Otherwise v_cmd and delta_cmd are NaN and
// trajectory is empty, so a faulted or no-path plan cannot be used silently.
// Status::GoalReached is the one successful exception: v_cmd and delta_cmd are
// exactly zero, the trajectory is empty, and the output converter reports the
// current pose [FROM: user approval, current task].
struct LocalPlan {
    real v_cmd;                      // m/s; speed for the first step
    real delta_cmd;                  // rad; steering for the first step; + = left
    PoseView trajectory;             // horizon_steps + 1 poses, start first; map frame
    Status status = Status::Fault;   // no-silent-fallback default
    Reason reason = Reason::None;    // why status has this value
};

// TEB local planner interface.
class ITebLocalPlanner {
public:
    virtual ~ITebLocalPlanner() = default;

    // Optimizes speed and steering over the horizon, starting at snapshot.pose
    // with odometry.forward_speed and snapshot.steering_angle as initial state.
    // A finite measured speed outside [−MAX_REVERSE_SPEED_MPS, MAX_SPEED_MPS]
    // is saturated to that box and reported as Reason::MeasuredSpeedClamped on
    // a Valid plan; a non-finite speed or an out-of-range steering angle remains
    // a Fault. Returns Status::NoPath when the guide or costmap leaves no
    // collision-free trajectory, and propagates any non-Valid input status.
    // Returns Status::GoalReached, with zero commands, when the pose is within
    // GOAL_TOLERANCE_M of a finite snapshot goal [FROM: user approval, current
    // task; measured-speed clamp FROM: floor feedback, Item 16].
    //
    // `field` is the clearance distance field for exactly this costmap, built
    // by GridMapManager when the composed grid last changed. A field whose
    // geometry does not match the costmap is a Fault: planning against a stale
    // field would silently use clearance values for a different map
    // [FROM: Phase A approval, Task 1].
    virtual LocalPlan solve(const InputSnapshot& snapshot,
                            const odometry::OdometryEstimate& odometry,
                            const global_planner::GlobalGuide& guide,
                            map::GridMap costmap,
                            const map::DistanceField& field,
                            const TebConfig& config,
                            TebWorkspace& workspace) const = 0;
};

// Fixed-iteration projected finite-difference descent over the speed and
// steering sequence. Speed and steering are bounded by the placeholder limits
// every iteration, so each candidate is feasible.
class TebLocalPlanner final : public ITebLocalPlanner {
public:
    LocalPlan solve(const InputSnapshot& snapshot,
                    const odometry::OdometryEstimate& odometry,
                    const global_planner::GlobalGuide& guide,
                    map::GridMap costmap,
                    const map::DistanceField& field,
                    const TebConfig& config,
                    TebWorkspace& workspace) const override;
};

}  // namespace core::teb
