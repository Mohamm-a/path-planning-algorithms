// Public boundary of the drop-in core. This is the only header a host
// system includes. See AGENTS.md sections 2, 3, 5 and 6.
//
// Units: meters, radians, seconds, rad/s [FROM: AGENTS.md section 5].
// Documented exception: encoder_rpm is RPM [FROM: AGENTS.md section 2;
// exception approved by user during Phase A].
// Angles are normalized to (-pi, pi] at the boundary (normalization is
// implemented in the facade, not in this header).
// Frames: map, odom, base_link, lidar, imu [FROM: AGENTS.md section 5].

#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>

#include "core/placeholders.hpp"

namespace core {

// Scalar type for every spatial and kinematic quantity in the core.
// Time stays double: a float timestamp loses precision at large epochs
// [FROM: user approval, Q1].
//
// CORE_REAL_DOUBLE is a deprecated verification-only switch. It is not a
// supported production or ESP-32 configuration. It changes every struct layout,
// so all translation units in a target must use the same setting; mixing the
// two is an ODR violation. Production builds leave it unset.
#if defined(CORE_REAL_DOUBLE)
using real = double;
#else
using real = float;
#endif

// Pose in a named frame. x, y in m; theta in rad, (-pi, pi].
struct Pose2D {
    real x;      // m
    real y;      // m
    real theta;  // rad
};

// Position in a named frame. x, y in m.
struct Point2D {
    real x;  // m
    real y;  // m
};

// One LiDAR return. r is the beam length in m; alpha is the beam angle in rad.
struct LidarPoint {
    real r;      // m
    real alpha;  // rad
};

// Non-owning view over LiDAR returns (pointer plus count).
// The caller owns the storage. No allocation occurs inside the core.
struct LidarView {
    const LidarPoint* data;  // may be null only when count is 0
    std::size_t count;       // number of valid entries at data
};

// Validated global planner in effect [FROM: AGENTS.md section 2].
enum class GlobalPlannerKind {
    AStar,
    DStarLite,
    RRT,
};

// Frames [FROM: AGENTS.md section 5].
enum class Frame {
    Map,
    Odom,
    BaseLink,
    Lidar,
    Imu,
};

// Status [FROM: AGENTS.md section 2]. No silent fallbacks.
// GoalReached is a successful terminal state: the core commands zero speed and
// steering and the host may stop the goal. It is appended after Fault so the
// numeric values of the earlier states do not move [FROM: user approval,
// current task].
enum class Status {
    Valid,
    NoPath,
    StaleSensor,
    PlannerTimeout,
    Fault,
    GoalReached,
};

// Why the output carries its status [FROM: user approval, current task].
// Reason is diagnostic only: it never changes the control decision. None is
// the normal value for Valid. A Valid cycle may carry MeasuredSpeedClamped
// (the measured speed was saturated to the command box), RecoveryReverse or
// RecoveryForward (the Core recovery supervisor is executing an arc), or
// PlannerBudgetExhausted (the cycle runs on the previous guide while a bounded
// search resumes).
enum class Reason : std::uint8_t {
    None = 0,
    NotInitialized,        // step() before a Valid initialize()
    ConfigInvalid,         // placeholder, configuration or buffer is unusable
    DtMismatch,            // snapshot.dt differs from TebConfig::step_dt
    SampleTimeInvalid,     // a sample age is negative or non-finite
    StalePose,
    StaleLidar,
    StaleEncoder,
    StaleGyro,
    StaleSteering,
    OdometryInvalid,       // odometry input or estimation failed
    MapInvalid,            // map manager update failed
    GuideInvalid,          // global guide is missing or malformed
    BufferInvalid,         // caller-owned output or workspace is too small
    PoseInvalid,           // pose, odometry speed or steering is not finite
    StateInvalid,          // initial speed or steering lies outside its limit
    NumericalFault,        // optimization or extraction produced a non-finite value
    StartOccupied,         // start cell is Occupied: NoPath
    GoalOccupied,          // goal cell is Occupied: NoPath
    StartTooClose,         // start has less than the guide radius of clearance
    GoalTooClose,          // goal has less than the guide radius of clearance
    NoPath,                // search proved no route exists
    PlannerBudgetExhausted,  // expansion/node budget spent; state is resumable
    LocalPlanBlocked,      // no collision-free TEB trajectory
    PlannerKindInvalid,    // global planner enum outside the supported set
    PoseOutsideMap,        // pose is outside the composed grid
    GoalOutsideMap,        // goal is outside the composed grid
    GoalInvalid,           // a non-NaN goal has a non-finite coordinate
    GridInvalid,           // map geometry or cell storage is unusable
    PlannerConfigInvalid,  // global planner configuration is unusable
    PlannerWorkspaceInvalid,  // global planner workspace is unusable
    NoGoalGuideInvalid,    // no-goal guide could not be built
    TebConfigInvalid,      // TEB configuration or placeholders are unusable
    TebHorizonInvalid,     // TEB horizon overflows its bounded dimension
    TebGridInvalid,        // TEB costmap geometry is unusable
    RrtStateInvalid,       // RRT sampling/extraction point is outside the map
    ConfigMutated,         // the copied configuration changed after construction
    RecoveryConfigInvalid, // recovery configuration is unusable
    RecoveryReverse,       // Valid cycle executing the reverse recovery arc
    RecoveryBlocked,       // no safe recovery arc exists
    RecoveryExhausted,     // recovery attempts are exhausted
    NoProgress,            // Valid zero-speed plan without pose progress
    MeasuredSpeedClamped,  // Valid: measured speed saturated to the command box
    GoalApproachInfeasible,  // NoPath: no forward end connector exists
    RecoveryForward,       // Valid cycle executing the forward recovery arc
};

// One immutable control-cycle snapshot [FROM: AGENTS.md section 2].
struct InputSnapshot {
    Pose2D pose;                    // m, m, rad; map frame (already localized)
    Point2D goal;                   // m, m; map frame
    LidarView lidar;                // beam returns (r, alpha)
    // True when `lidar` is a new sweep since the previous cycle. When false,
    // the stale check ignores lidar_timestamp and step() reuses the existing
    // map without re-marking beams [FROM: user approval, Q3].
    bool is_new_sweep;
    real encoder_rpm;             // RPM (documented exception to section 5)
    real steering_angle;          // rad; positive = left turn
    real gyro_yaw_rate;           // rad/s; positive = CCW
    GlobalPlannerKind global_planner;
    double timestamp;               // s; caller-defined epoch
    double dt;                      // s; supplied by caller
    // Per-sensor sample times in s, same epoch as timestamp. Each is checked
    // against timestamp for staleness (PH-0005). A negative or non-finite age
    // (timestamp - sample time) yields Status::Fault; an age above the
    // threshold yields Status::StaleSensor.
    double pose_timestamp;          // s
    double lidar_timestamp;         // s
    double encoder_timestamp;       // s
    double gyro_timestamp;          // s
    double steering_timestamp;      // s
};

// Result of one step() call [FROM: AGENTS.md section 2].
// Numeric fields have no defaults: they are set by the producer, never zero.
struct Output {
    Pose2D next_pose;   // m, m, rad; map frame
    real v_cmd;         // m/s; speed for the first horizon step
    real delta_cmd;     // rad; steering for the first horizon step; + = left
    double dt;          // s
    double timestamp;   // s; caller-defined epoch
    Frame frame_id;     // Frame::Map
    Status status = Status::Fault;  // no-silent-fallback default
    Reason reason = Reason::None;   // why status has this value
    // v_cmd and delta_cmd are NaN whenever status is not Valid and not
    // GoalReached, matching next_pose [FROM: user approval, Q5].
    // GoalReached commands exactly zero speed and zero steering, and next_pose
    // is the current pose [FROM: user approval, current task].
};

// Runtime tuning for the Core recovery supervisor. No defaults: the caller
// must supply every field. Reverse motion is never requested from TEB; it is
// only produced by this bounded recovery arc [FROM: user approval, current
// task].
struct RecoveryConfig {
    real reverse_speed_mps;        // m/s; > 0 and <= MAX_REVERSE_SPEED_MPS
    real reverse_distance_m;       // m; maximum arc length per attempt
    double trigger_time_s;         // s; no-progress time before recovery
    real progress_epsilon_m;       // m; pose change that counts as progress
    std::size_t max_attempts;      // >= 1
    real min_reverse_clearance_m;  // m; >= the footprint circle radius
    std::size_t settle_cycles;     // >= 1; zero-command cycles after reversing
};

// Configuration guard [PH-0001 to PH-0029, see placeholders.hpp]. The compiled
// values are approved; this still rejects an override outside the physical
// domain. Returns Status::Valid only when every configured value is usable:
//   - speed, steering, wheelbase, resolution, wheel radius, range, replan
//     period, footprint extents, goal tolerance, accelerations and steering
//     rate: must be > 0.0.
//   - the 3-circle footprint must cover the body:
//     ROBOT_FRONT_EXTENT_M + ROBOT_REAR_EXTENT_M >= ROBOT_WIDTH_M.
//   - PH-0007 inflation: must be >= 0.0 (zero means no inflation).
//   - PH-0021 margin: must be >= 0.0 (zero means footprint only).
//   - PH-0028 and PH-0029 speeds: MIN_SPEED_MPS <= UNKNOWN_SPEED_MPS <=
//     MAX_SPEED_MPS; the deadband and the unknown cap must not contradict the
//     speed box.
//   - mount poses: must be finite.
// Fault is returned, never a silent fallback [ASSUMED: physical reasoning].
inline Status initialize() {
    const bool placeholders_replaced =
        std::isfinite(WHEELBASE_M) && WHEELBASE_M > 0.0 &&
        std::isfinite(MAX_STEER_RAD) && MAX_STEER_RAD > 0.0F &&
        std::isfinite(MAX_SPEED_MPS) && MAX_SPEED_MPS > 0.0F &&
        std::isfinite(SENSOR_STALE_TIMEOUT_S) && SENSOR_STALE_TIMEOUT_S > 0.0F &&
        std::isfinite(LIDAR_STALE_TIMEOUT_S) && LIDAR_STALE_TIMEOUT_S > 0.0F &&
        std::isfinite(INFLATION_RADIUS_M) && INFLATION_RADIUS_M >= 0.0 &&
        std::isfinite(MAP_RESOLUTION_M) && MAP_RESOLUTION_M > 0.0 &&
        std::isfinite(WHEEL_RADIUS_M) && WHEEL_RADIUS_M > 0.0F &&
        std::isfinite(LIDAR_MOUNT_X_M) &&
        std::isfinite(LIDAR_MOUNT_Y_M) &&
        std::isfinite(LIDAR_MOUNT_THETA_RAD) &&
        std::isfinite(LIDAR_MAX_RANGE_M) && LIDAR_MAX_RANGE_M > 0.0 &&
        std::isfinite(GLOBAL_PLANNER_REPLAN_PERIOD_S) &&
        GLOBAL_PLANNER_REPLAN_PERIOD_S > 0.0 &&
        std::isfinite(ROBOT_WIDTH_M) && ROBOT_WIDTH_M > 0.0F &&
        std::isfinite(ROBOT_FRONT_EXTENT_M) && ROBOT_FRONT_EXTENT_M > 0.0F &&
        std::isfinite(ROBOT_REAR_EXTENT_M) && ROBOT_REAR_EXTENT_M > 0.0F &&
        ROBOT_FRONT_EXTENT_M + ROBOT_REAR_EXTENT_M >= ROBOT_WIDTH_M &&
        std::isfinite(GOAL_TOLERANCE_M) && GOAL_TOLERANCE_M > 0.0F &&
        std::isfinite(MIN_SPEED_MPS) && MIN_SPEED_MPS > 0.0F &&
        std::isfinite(UNKNOWN_SPEED_MPS) && UNKNOWN_SPEED_MPS > 0.0F &&
        MIN_SPEED_MPS <= UNKNOWN_SPEED_MPS &&
        UNKNOWN_SPEED_MPS <= MAX_SPEED_MPS &&
        std::isfinite(MAX_REVERSE_SPEED_MPS) &&
        MAX_REVERSE_SPEED_MPS > 0.0F &&
        MAX_REVERSE_SPEED_MPS <= MAX_SPEED_MPS &&
        std::isfinite(MAX_ACCEL_MPS2) && MAX_ACCEL_MPS2 > 0.0 &&
        std::isfinite(MAX_STEER_RATE_RADPS) && MAX_STEER_RATE_RADPS > 0.0 &&
        std::isfinite(PATH_SMOOTH_MARGIN_M) && PATH_SMOOTH_MARGIN_M >= 0.0 &&
        std::isfinite(PATH_SMOOTH_MAX_SEGMENT_M) &&
        PATH_SMOOTH_MAX_SEGMENT_M > 0.0;
    return placeholders_replaced ? Status::Valid : Status::Fault;
}

// Stage types used by the facade. Forward declarations only: the full
// definitions are in the stage headers, which include this header. This keeps
// core.hpp free of circular includes.
namespace map {
struct GridMap;
struct MutableGridMap;
}  // namespace map
namespace global_planner {
struct GlobalPlannerConfig;
struct PlannerWorkspace;
struct WaypointBuffer;
}  // namespace global_planner
namespace teb {
struct TebConfig;
struct TebWorkspace;
}  // namespace teb

// Facade. The single entry point of the core. One instance per host system.
// The instance owns all per-cycle state (map manager, plan cache, planners).
// Storage for every grid and planner buffer is caller-owned: the views passed
// to the constructor must stay valid for the lifetime of the Core. No global
// or hidden state exists outside this object [FROM: AGENTS.md section 5].
class Core final {
public:
    // Stores the configuration and buffers. Does not validate placeholders;
    // call initialize() before step().
    Core(const teb::TebConfig& teb_config,
         const global_planner::GlobalPlannerConfig& planner_config,
         const RecoveryConfig& recovery_config,
         map::GridMap fixed_borders,
         map::MutableGridMap slam_overlay,
         map::MutableGridMap inflation,
         map::MutableGridMap composed,
         global_planner::PlannerWorkspace workspace,
         teb::TebWorkspace teb_workspace,
         global_planner::WaypointBuffer waypoints);
    ~Core();

    Core(const Core&) = delete;
    Core& operator=(const Core&) = delete;

    // Runs the placeholder guard (see the free initialize() above). Returns
    // Status::Valid only when the guard passes; step() refuses to run before
    // a Valid initialize().
    Status initialize();

    // Runs one control cycle in the order odometry, map manager, global
    // planner (on demand), TEB local planner, output converter. Any stage that
    // is not Valid is reported in Output::status with NaN next_pose.
    // Status::Fault is returned when the core is not initialized, or when
    // teb_config.step_dt does not equal snapshot.dt.
    Output step(const InputSnapshot& snapshot);

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

}  // namespace core
