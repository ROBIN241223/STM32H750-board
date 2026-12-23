/**
 * @file    fc_planner.h
 * @brief   Onboard obstacle map + Hybrid A* path planner for mission re-planning.
 *
 * A local 2-D occupancy grid (NED north/east, centred on home) is filled from
 * a 360 deg range scan taken in the horizontal plane at the vehicle altitude
 * (the same data PX4 receives as OBSTACLE_DISTANCE). Occupied cells are
 * inflated by the vehicle radius + safety margin. Hybrid A* searches that
 * inflated grid over (north, east, heading) with arcs of bounded curvature
 * (turn radius FC_PLANNER_TURN_R_M), guided by a 2-D Dijkstra distance to the
 * goal, and closes with an analytic arc + straight shot. That path is then
 * pulled tight as an elastic band (tension shortens it, obstacle repulsion
 * keeps clearance) and reduced to waypoints that stay within 0.3 m of it.
 * A distance field (FC_Planner_Distance) gives the repulsion ("magnet") used
 * by the band and by fc_avoid in flight. Unknown space is
 * treated as free, so the plan is re-checked as new scans arrive.
 *
 * Storage is static (~380 KB at 160x160); on the STM32H750 it belongs in AXI
 * SRAM. Not re-entrant.
 */
#ifndef FC_PLANNER_H
#define FC_PLANNER_H

#include <stdbool.h>
#include <stdint.h>

#define FC_PLANNER_N        160      /* cells per side */
#define FC_PLANNER_RES_M    0.5f     /* cell size (m): map covers +-40 m around its centre */
#define FC_PLANNER_RECENTER_M 10.0f  /* the map follows the vehicle beyond this from its centre */
#define FC_PLANNER_MAX_PTS  20       /* waypoints returned by one plan */
#define FC_PLANNER_TURN_R_M 2.5f     /* minimum turn radius of the planned path */
#define FC_PLANNER_HA_NODES 6144     /* Hybrid A* search budget (nodes) */

#ifdef __cplusplus
extern "C" {
#endif

/* Clear the map; (center_n, center_e) becomes the map centre. inflate_m is the
 * clearance kept from every obstacle (vehicle radius + margin). */
void FC_Planner_Init(float center_n, float center_e, float inflate_m);

/* Clear the map only (centre and margin kept): a new flight level, where the
 * obstacles seen at the old one may not be there. */
void FC_Planner_Clear(void);

/* Rolling map: when (n, e) is FC_PLANNER_RECENTER_M or more from the map
 * centre, shift the map so it is centred there again (what was seen is kept,
 * cells leaving the grid are dropped). Returns true when it shifted. */
bool FC_Planner_Recenter(float n, float e);

/* While on, cells that become occupied are held: rays passing through them
 * later (from another altitude, where the obstacle is not) do not clear them.
 * Held until the next Clear/Init. Used while flying through the altitude band
 * of a new flight level, so what was seen just above/below it stays mapped. */
void FC_Planner_SetHold(bool on);
/* held cells a ray has passed through since the last Clear: an obstacle seen
 * in the band that is not there at the current altitude (its top or bottom is
 * in between) */
uint32_t FC_Planner_HeldPasses(void);

/* Insert one scan. ranges[i] is the distance (m) along body bearing
 * angle0 + i*step (rad, clockwise from the nose, FRD); a value <= 0 or
 * >= max_range means "nothing within range" (the ray is still marked free). */
void FC_Planner_AddScan(const float *ranges, uint32_t count, float angle0_rad,
                        float step_rad, float max_range_m,
                        float pos_n, float pos_e, float yaw_rad);

/* Mark cells (centres north, east) as occupied: the map remembered from an earlier
 * flight. Scans correct it like any other cell; points off the map are ignored. */
void FC_Planner_Seed(const float *ne, uint32_t count);

/* true if (n,e) lies within the inflated obstacle area */
bool FC_Planner_Blocked(float n, float e);

/* true if the straight segment is clear of inflated obstacles, checked for at
 * most max_len_m from its start (sensor horizon); max_len_m <= 0 = full. */
bool FC_Planner_SegmentFree(float n0, float e0, float n1, float e1, float max_len_m);

/* Same check, but a start inside the inflation band (vehicle already close to
 * an obstacle) may leave it: only blocked cells after the first free one count. */
bool FC_Planner_PathClear(float n0, float e0, float n1, float e1, float max_len_m);

/* Hybrid A* from (n0,e0) flying heading yaw0 (rad, NED; NAN = hovering, any
 * heading is fine: a multicopter needs no turn to start) to (n1,e1). Writes the
 * waypoints after the start, the last one being exactly the goal, into
 * out_ne[2*k] (north) / out_ne[2*k+1] (east). Returns the number of points, or
 * -1 if no path exists inside the map (or the search budget runs out). */
int FC_Planner_Plan(float n0, float e0, float yaw0, float n1, float e1, float *out_ne, int max_pts);

/* Distance (m) from (n,e) to the nearest occupied cell (capped 25.5 m) and,
 * if grad_n/grad_e are given, the unit direction pointing away from it. */
float FC_Planner_Distance(float n, float e, float *grad_n, float *grad_e);

/* number of occupied (non-inflated) cells, for telemetry/tests */
uint32_t FC_Planner_OccupiedCount(void);
/* Safety margin around obstacles (m). Changing it re-inflates the map. */
float FC_Planner_GetInflation(void);
void FC_Planner_SetInflation(float inflate_m);

/* Centres (north, east) of up to max_cells occupied cells, for display. */
uint32_t FC_Planner_GetOccupied(float *out_ne, uint32_t max_cells);

/* Cost-to-go to a goal for the MPC fallback: grid Dijkstra on the raw map where
 * only cells closer than min_clear_m to an occupied cell are blocked (not the
 * inflated margin). False if the goal is off the map. GoalCost returns metres,
 * INFINITY where the goal cannot be reached. Shares memory with the route
 * search: rebuild after any FC_Planner_Plan. */
bool FC_Planner_GoalField(float goal_n, float goal_e, float min_clear_m);

/* Closest point to the goal the vehicle can reach from (n0, e0) on the current
 * map (cells outside the planner margin), for when the goal itself cannot be
 * reached: flying there shows the lidar more of the area. False when no
 * reachable cell is at least min_gain_m closer to the goal than the start. */
bool FC_Planner_ClosestReachable(float n0, float e0, float goal_n, float goal_e,
                                 float min_gain_m, float *out_n, float *out_e);
float FC_Planner_GoalCost(float n, float e);

#ifdef __cplusplus
}
#endif

#endif
