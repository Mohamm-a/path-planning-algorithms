// Global planner manager stage interface. Declarations only; implementation
// is in src/global_planner_manager.cpp. Selectable via strategy/factory.
// Produces a topological guide only, and runs on demand (goal change, map
// change, timeout), not every cycle [FROM: AGENTS.md section 2].

#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>

#include "core/core.hpp"
#include "core/placeholders.hpp"
#include "core/stages/map_manager.hpp"

namespace core::global_planner {

// Non-owning view over ordered map-frame waypoints (pointer plus count).
// The caller owns the storage (see WaypointBuffer). No allocation occurs
// inside the core.
struct PointView {
    const Point2D* data;  // may be null only when count is 0
    std::size_t count;    // number of valid entries at data
};

// Topological guide produced by a global planner.
// waypoints is ordered from start to goal, in the map frame (m).
// It is empty unless status is Status::Valid. reason is diagnostic and never
// changes the guide itself [FROM: user approval, current task].
struct GlobalGuide {
    Status status;
    Reason reason;
    PointView waypoints;
};

// Runtime configuration. No defaults: the caller must supply every field used
// by the selected planner. A* and D*-Lite use max_expansions; RRT uses
// max_nodes, rrt_step_size, rrt_goal_tolerance, rrt_goal_bias and rrt_seed.
// Unrelated fields are not read. A zero or invalid required field returns
// Status::Fault; no planner substitutes a default.
struct GlobalPlannerConfig {
    std::size_t max_expansions;  // A*/D*-Lite nodes expanded per plan.
                                 // Exceeding it returns Status::PlannerTimeout.
                                 // Stands in for wall-clock time, which the core
                                 // may not read [FROM: Phase A plan, approved].
    std::size_t max_nodes;       // RRT sampling-attempt and node bound.
    real rrt_step_size;          // RRT maximum edge length, m.
    real rrt_goal_tolerance;     // RRT goal distance that ends the search, m.
    real rrt_goal_bias;          // Probability of sampling the goal, [0, 1].
    std::uint32_t rrt_seed;      // Non-zero deterministic PRNG seed.

    // Total guide clearance used by every global planner for search, the
    // start/goal checks and smoothing. It includes the TEB footprint radius,
    // planning margin and one half-cell diagonal, so the guide never asks TEB
    // to pass closer than its own planned clearance [FROM: user approval,
    // current task]. > 0.
    real guide_clearance_m;

    // Minimum turning radius the guide must respect. Derived by the host from
    // WHEELBASE_M / tan(MAX_STEER_RAD), not stored separately [FROM: user
    // approval, current task]. > 0.
    real min_turn_radius_m;

    // Goal resolution. The Core snaps an unusable goal to a clear Free cell
    // within this radius and keeps the original goal for GoalReached
    // [FROM: user approval, current task]. >= 0 and >= 0 s respectively.
    real goal_snap_radius_m;
    double goal_snap_hold_s;
};

// Caller-owned output storage for waypoints (non-owning pointer plus capacity).
// plan() writes into data[0 .. count). If count exceeds capacity, plan()
// returns Status::Fault and writes nothing. It never truncates.
struct WaypointBuffer {
    Point2D* data;            // may be null only when capacity is 0
    std::size_t capacity;     // number of Point2D entries at data
};

// Caller-owned scratch memory for one D*-Lite search (non-owning pointers).
// Every cell array covers at least `capacity` cells, and capacity must be >=
// width * height of the grid being planned. The state is persistent across
// plan() calls so map changes can be repaired. A null or too-small array
// returns Status::Fault.
struct DStarWorkspace {
    std::size_t capacity;             // cells covered by every cell array
    real* g_cost;                     // cost from the goal, cell units
    real* rhs;                        // one-step lookahead cost
    real* key1;                       // queue key: min(g, rhs) + h + km
    real* key2;                       // queue key: min(g, rhs)
    std::size_t* heap;                // D*-Lite priority queue
    std::size_t* heap_slot;           // heap position, or kNoCell
    map::CellState* previous_map;     // map snapshot for update detection
    bool* dirty;                      // deduplication scratch for updates
    std::size_t width;                // geometry of the stored search
    std::size_t height;
    Point2D origin;                   // m; map-frame cell (0, 0)
    bool initialized;                 // state below is valid
    std::size_t start_cell;           // current search start
    std::size_t goal_cell;            // current search goal
    std::size_t heap_size;            // entries in heap
    real km;                          // accumulated start-motion heuristic
};

// Caller-owned scratch memory for one RRT search. The tree is rebuilt by each
// plan() call; capacity must be >= config.max_nodes. path is used to reverse
// the parent chain before smoothing.
struct RrtWorkspace {
    std::size_t capacity;             // nodes/parents/path entries available
    Point2D* nodes;                   // tree positions, map frame, m
    std::size_t* parents;             // parent node index, or kNoCell for root
    std::size_t* path;                // root-to-goal node indices
    std::uint32_t rng_state;          // scratch PRNG state (reset per plan)
};

// Suspended A* search state. An A* search that exhausts its per-call expansion
// budget keeps its open list, g-costs, parents and closed flags here, so the
// next call with the same start cell, goal cell and map generation continues
// instead of restarting. Any key change discards the state. The cost of the
// previous guide is unaffected: the core keeps using it while the search
// resumes [FROM: user approval, current task].
struct AStarState {
    bool running = false;           // a suspended search is resumable
    std::size_t start_cell = 0;
    std::size_t goal_cell = 0;
    std::uint64_t map_generation = 0;
    std::size_t heap_size = 0;      // open-list entries at suspension
};

// Caller-owned scratch memory for one search (non-owning pointers). The
// A* fields cover at least `capacity` cells, and capacity must be >= width *
// height of the grid being planned. D* and RRT use their nested workspaces.
// A smaller capacity or a null pointer returns Status::Fault. The two
// clearance caches memoize exact cell-centre queries for the guide radius and
// the smoothing radius; each covers `capacity` reals. Both must be distinct
// caller-owned arrays. They are reset whenever a search (re)starts.
struct PlannerWorkspace {
    std::size_t capacity;      // cells covered by each A* array below
    real* g_cost;              // cost from start, in cell units
    std::size_t* parent;       // predecessor cell index; also D* dirty list
    bool* closed;              // expanded flag
    std::size_t* heap;         // open list: binary heap of cell indices
    std::size_t* heap_slot;    // heap position of each cell, or not-in-heap
    real* clearance_robot;     // exact cell-centre clearance at guide radius
    real* clearance_smooth;    // exact cell-centre clearance at smooth radius
    AStarState astar;          // suspended A* state
    DStarWorkspace dstar;      // persistent D*-Lite state
    RrtWorkspace rrt;          // per-call RRT tree
};

// Caller-owned record of the last plan. The caller keeps one per planner
// instance and passes it in. The core keeps no hidden state [FROM: AGENTS.md
// section 5].
struct PlanCache {
    bool valid;                    // false until record_plan() is called
    Point2D goal;                  // m, m; map frame
    std::uint64_t map_generation;  // GridMapManager::map_generation() at plan time
    double planned_at;             // s; caller-defined epoch
};

// Result of the forward end-connector pass. The connector is a tangent arc at
// min_turn_radius_m followed by a straight to the goal. It is tried when the
// goal is within one turning diameter and the heading error from the current
// pose exceeds pi/2; a merely tight final corner remains trackable by TEB and
// does not trigger a rewrite. Both turn sides and the car pose plus guide
// anchors are tried; the arc sweep is at most pi/2.
enum class GoalApproachStatus {
    NotNeeded,      // goal far, or heading error <= pi/2; guide left untouched
    Rewritten,      // the guide tail was replaced by a clear connector
    Infeasible,     // no forward connector exists; the Core must turn around
    BufferTooSmall, // a connector exists but does not fit the caller buffer
};

// Rewrites the tail of a Valid guide into a forward-feasible approach when the
// current one is not. Every connector sample must clear
// guide_clearance_m + PATH_SMOOTH_MARGIN_M; the exact goal is checked at
// guide_clearance_m. Points are written into `out`, and guide.waypoints is
// updated to the new prefix plus connector. Nothing is truncated: a connector
// that does not fit returns BufferTooSmall. The function does not allocate and
// does not change planner state. It assumes guide.waypoints.data == out.data
// and guide.status == Status::Valid; otherwise it returns NotNeeded.
GoalApproachStatus shape_goal_approach(Pose2D pose, Point2D goal,
                                       map::GridMap grid,
                                       const GlobalPlannerConfig& config,
                                       WaypointBuffer& out,
                                       GlobalGuide& guide);

// Global planner strategy interface (A*, D*-Lite, RRT).
class IGlobalPlanner {
public:
    virtual ~IGlobalPlanner() = default;

    // Plans from start to goal over the given composed grid. Map-frame
    // positions are converted to cells with kCellResolution_m and the grid
    // origin. Unknown cells are traversable (optimistic planning); Occupied
    // cells are not. An Occupied start or goal returns Status::NoPath with
    // Reason::StartOccupied or Reason::GoalOccupied, because it is a planning
    // outcome, not a malformed input. A point outside the grid returns
    // Status::Fault.
    //
    // map_generation is GridMapManager::map_generation(). A* uses it to decide
    // whether a suspended search may resume; the value must identify the grid
    // content, so a changed map never resumes stale state.
    virtual GlobalGuide plan(Point2D start, Point2D goal, map::GridMap map,
                             std::uint64_t map_generation,
                             const GlobalPlannerConfig& config,
                             PlannerWorkspace& workspace,
                             WaypointBuffer& out) const = 0;
};

// Factory. Returns the selected planner. An invalid enum value returns a
// planner whose plan() always returns Status::Fault; there is no silent
// fallback to another algorithm.
std::unique_ptr<IGlobalPlanner> make_global_planner(GlobalPlannerKind kind);

// True when the global planner must run again: no valid cache, goal changed,
// map generation changed, the period has elapsed, or now is before planned_at
// (clock went backwards or is NaN; replanning is the safe choice). The period
// is GLOBAL_PLANNER_REPLAN_PERIOD_S (PH-0017). initialize() refuses to
// operate while it is unreplaced, so this function is not reached in that state.
bool needs_replan(const PlanCache& cache, Point2D goal,
                  std::uint64_t map_generation, double now);

// Stores the goal, map generation and time of a plan run. Call after every
// plan() attempt, so that NoPath does not trigger a replan every cycle.
void record_plan(PlanCache& cache, Point2D goal,
                 std::uint64_t map_generation, double now);

}  // namespace core::global_planner
