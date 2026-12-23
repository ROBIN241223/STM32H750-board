/**
 * @file    fc_avoid.h
 * @brief   Mission re-planning around obstacles + GCS decision when stuck.
 *
 * Runs next to the navigator (fc_mission), in two layers:
 *   global - while a leg toward a mission point is flown it checks, against
 *            the onboard map (fc_planner), whether the straight path ahead is
 *            still clear within the sensor horizon;
 *   local  - FC_Avoid_Repulse pushes the position setpoint away from nearby
 *            obstacles (potential field, like two equal magnetic poles).
 *   - blocked and Hybrid A* + elastic band find a way -> detour waypoints are inserted in the
 *     mission (flag FC_MISSION_ITEM_DETOUR), mission->revision changes and the
 *     GCS is told to download the new route;
 *   - blocked and no way exists at this altitude (Hybrid A*, MPC, RRT*,
 *     explore) -> another flight level is tried, over the obstacle or under
 *     it (FC_AVOID_LEVEL_*): the vehicle climbs/descends in place, the lidar
 *     map is rebuilt at that level and the route is planned there; it is
 *     flown at that level to a point above the mission point, then straight
 *     down/up onto it;
 *   - blocked and no way exists at any level -> the mission is paused (Hold) and a GCS
 *     decision is required: FC_Avoid_Decision(...) with
 *       1 continue (re-try), 2 land here, 3 back to the start of this leg,
 *       4 return home and land.
 */
#ifndef FC_AVOID_H
#define FC_AVOID_H

#include <stdbool.h>
#include <stdint.h>
#include "fc_estimator.h"
#include "fc_mission.h"
#include "fc_position.h"

#define FC_AVOID_OK          0U
#define FC_AVOID_REPLANNED   1U   /* mission items changed (revision bumped) */
#define FC_AVOID_BLOCKED     2U   /* no path: paused, waiting for a decision */
#define FC_AVOID_WAITING     3U   /* paused at a point, waiting for a decision */

#define FC_AVOID_CHOICE_CONTINUE  1U
#define FC_AVOID_CHOICE_LAND      2U
#define FC_AVOID_CHOICE_BACK      3U
#define FC_AVOID_CHOICE_HOME      4U

typedef struct {
    float horizon_m;        /* look-ahead checked along the path (sensor range) */
    float check_period_s;   /* how often the path is re-checked */
    float timer_s;
    uint32_t status;        /* FC_AVOID_* of the last update */
    uint32_t replans;       /* number of successful re-plans */
    uint32_t waiting;       /* 1 while a GCS decision is pending */
    float push_ned[2];      /* filtered repulsion offset applied to the setpoint (m) */
    float clearance_m;      /* distance to the nearest mapped obstacle */
    uint32_t narrow;        /* 1 while flying a route planned with the reduced margin */
    float nominal_inflate_m;/* planner margin to restore after the narrow passage */
    uint32_t mpc;           /* 1 while following the MPC fallback route */
    uint32_t mpc_plans;     /* number of MPC solutions used */
    float mpc_clear_m;      /* smallest clearance of the last MPC trajectory */
    float push_v_ned[2];    /* rate of the repulsion offset (m/s), second-order filter */
    uint32_t explores;      /* routes flown to the closest reachable point (goal unreachable) */
    uint32_t rrt;           /* 1 while flying an RRT* route */
    uint32_t rrt_plans;     /* RRT* routes used */
    uint32_t rrt_routes;    /* distinct routes the last RRT* search found */
    float rrt_clear_m;      /* clearance that route was planned with */
    uint32_t level_probes;  /* flight levels tried (dead end at the level flown) */
    uint32_t level_rejects; /* levels left at once: an obstacle ends within the band */
    uint32_t level_k;       /* next entry of the level sequence for this goal */
    float level_base_alt;   /* altitude of the first dead end for this goal (m) */
    float level_alt;        /* flight level being tried / flown, NAN = mission altitude */
    float level_goal_ne[2]; /* the goal the sequence belongs to */
    float map_alt;          /* altitude the lidar map was built at (m), NAN = not yet */
    uint32_t map_pending;   /* 1: clear the map on entering the band of map_alt,
                               2: in the band, cells seen are held until on the level */
    uint32_t cp_limited;    /* control steps the collision prevention slowed the vehicle */
    float cp_v_allow;       /* last allowed speed along the motion (m/s), -1 = not limited */
    float floor_alt;        /* lowest allowed altitude over what is below (NAN: ground / none) */
    float floor_hold_s;     /* how long the mission has wanted to go below it */
    float stuck_s;          /* how long the collision prevention has held the vehicle still */
    uint32_t stuck_replans; /* re-plans forced by that since the vehicle last moved */
} fc_avoid_t;

/* Repulsion: obstacles closer than FC_AVOID_REPEL_R_M push the position
 * setpoint away by FC_AVOID_REPEL_K * (1/d - 1/R) / d^2 (Khatib potential
 * field gradient), limited to FC_AVOID_REPEL_MAX_M. The push is scaled by the
 * slope of the distance field, so it fades to zero on the centre line of a
 * passage instead of flipping side to side, and it goes through a critically
 * damped second-order filter (FC_AVOID_REPEL_W_RAD_S) whose rate is added to
 * the velocity setpoint: the offset and its velocity have no steps. */
#define FC_AVOID_REPEL_R_M     2.5f
#define FC_AVOID_REPEL_K       1.0f
#define FC_AVOID_REPEL_MAX_M   1.2f
#define FC_AVOID_REPEL_W_RAD_S 2.5f
#define FC_AVOID_NARROW_INFLATE_M 0.5f   /* margin tried when the nominal one finds no route: one 0.5 m cell, so a 2.5 m door stays open
                                            * even when the lidar marks its edge cells inside it (1.0 m needed 3.5 m) */
#define FC_AVOID_NARROW_GAIN      1.4f   /* ...or when its route is this much longer (+3 m) */
#define FC_AVOID_CATCHUP_V        1.0f   /* m/s above its reference's speed, to catch up with it */
#define FC_AVOID_KEEP_CLEAR_M     1.1f   /* a planned route is kept while it clears obstacles by this (planned with 1.5 m) */
#define FC_AVOID_FLYBY_TURN       2.6f   /* rad (150 deg): sharper turns stop on the waypoint */
#define FC_AVOID_FLYBY_MIN_M      0.2f   /* less room than this inside the corner: stop on it */
#define FC_AVOID_FLYBY_LOOK_M     12.0f  /* the way on is checked and planned from here on (lidar: 15 m) */
#define FC_AVOID_REPLAN_HOLDOFF_S 0.4f   /* minimum time between two re-plans */
#define FC_AVOID_MPC_PERIOD_S     1.0f   /* the MPC route is re-solved this often */
#define FC_AVOID_MPC_FINAL_M      2.0f   /* closer than this: straight in, no more re-solves */
#define FC_AVOID_EXPLORE_GAIN_M   1.0f   /* an explore point must be this much closer to the goal */
#define FC_AVOID_EXPLORE_HOLD_S   0.5f   /* stop this long on an explore point */
#define FC_AVOID_TIGHT_IN_M       1.25f  /* clearance (to cell centres) at or below this (a gap of 2.5 m or less): FC_MISSION_SLOW_SPEED ... */
#define FC_AVOID_TIGHT_OUT_M      1.6f   /* ... rising linearly to FC_AVOID_TIGHT_VMAX here, no cap above */
#define FC_AVOID_TIGHT_VMAX       6.0f   /* above any cruise speed: no step where the cap ends */
#define FC_AVOID_STUCK_V          0.3f   /* held below this (allowed and actual speed) ... */
#define FC_AVOID_STUCK_S          2.5f   /* ... this long while the route looks clear: re-plan */
#define FC_AVOID_STUCK_MAX        3U     /* forced re-plans that do not get it moving: ask the GCS */
#define FC_AVOID_TIGHT_LOOK_S     1.5f   /* look-ahead along the route (s at the current speed) */
/* Flight levels for dead ends. The lidar scans one horizontal plane, so the
 * map holds what was seen at the altitudes flown through: it is cleared when
 * the vehicle leaves a band of FC_AVOID_MAP_BAND_M around the altitude it was
 * built at. A probe clears it on entering the band of the new level, so the
 * map there holds everything within FC_AVOID_MAP_BAND_M below (climbing) or
 * above (descending): a gap under a beam is only flown when the beam is that
 * far above the level. Levels are tried relative to the first dead end, in
 * the order of FC_AVOID_LEVEL_STEPS, within [ALT_MIN, ALT_MAX]. Nothing
 * above or below the vehicle is sensed: the climb/descent in place assumes
 * open sky over it and ground under it. */
#define FC_AVOID_MAP_BAND_M       1.5f
#define FC_AVOID_LEVEL_HOLD_S     1.5f   /* look around this long on a new level */
#define FC_AVOID_SHORT_LEG_M      1.0f   /* legs shorter than this (horizontally) are not checked */
/* reaching a level, rays passing through this many held cells (2 m of an
 * obstacle seen in the band ends between it and the level: its top just
 * below a climb, a beam just above a descent) reject the level: too little
 * height to it. One or two cells are edge cells seen at grazing angles. */
#define FC_AVOID_ENDED_PASSES     4U
/* Collision prevention, the last layer (every flight mode, whatever the
 * planners did): the horizontal velocity the position controller is about to
 * command is limited along its direction so the vehicle can always stop
 * FC_AVOID_STOP_M from the mapped obstacles: v*T + v^2/(2a) <= free length.
 * Below FC_AVOID_SENSE_ALT_M the horizontal lidar sees nothing useful (no
 * scans there): the vehicle only creeps. */
#define FC_AVOID_STOP_M           0.85f  /* frame 0.35 + half cell 0.25 + 0.25 m */
#define FC_AVOID_BRAKE_ACC        1.2f   /* m/s^2, below the controller's 1.5 + tilt margin */
#define FC_AVOID_BRAKE_DELAY_S    0.4f   /* reaction: estimator, controller, attitude */
#define FC_AVOID_LOOK_M           15.0f  /* lidar range */
#define FC_AVOID_SENSE_ALT_M      0.8f
#define FC_AVOID_BLIND_SPEED      0.5f
/* Downward rangefinder: something more than FC_AVOID_GROUND_M above the
 * ground below the vehicle (a roof, a container) keeps it FC_AVOID_ROOF_CLEAR_M
 * above it; the ground itself does not (landing). A waypoint the vehicle cannot
 * descend to for FC_AVOID_FLOOR_BLOCK_S (inside a building, under a roof) is
 * blocked: hold and ask the GCS. */
#define FC_AVOID_GROUND_M         0.4f
#define FC_AVOID_ROOF_CLEAR_M     1.0f
#define FC_AVOID_FLOOR_BLOCK_S    3.0f
#define FC_AVOID_ALT_MIN_M        2.0f
#define FC_AVOID_ALT_MAX_M        30.0f
#define FC_AVOID_LEVEL_STEPS      { 3.0f, -3.0f, 6.0f, -6.0f, 9.0f, 12.0f, 15.0f, 18.0f, 21.0f }

#ifdef __cplusplus
extern "C" {
#endif

void FC_Avoid_Init(fc_avoid_t *avoid, float horizon_m);
uint32_t FC_Avoid_Update(fc_avoid_t *avoid, fc_mission_t *mission,
                         const fc_estimator_state_t *state, float dt);
/* Apply the repulsion to a position setpoint (in flight, after the navigator). */
void FC_Avoid_Repulse(fc_avoid_t *avoid, const fc_estimator_state_t *state,
                      fc_position_setpoint_t *sp, float dt);

/* Collision prevention on the final setpoint, after the navigator and the
 * repulsion: kp_xy is the position controller's horizontal position gain. */
void FC_Avoid_Constrain(fc_avoid_t *avoid, const fc_estimator_state_t *state,
                        fc_position_setpoint_t *sp, float kp_xy);

/* Vertical part, with the downward range (m, along the body z axis, NAN = no
 * reading): never descend closer than FC_AVOID_ROOF_CLEAR_M to anything below
 * that is not the ground. */
void FC_Avoid_ConstrainDown(fc_avoid_t *avoid, const fc_estimator_state_t *state,
                            fc_position_setpoint_t *sp, float range_down, float dt);

/* returns false if the choice is unknown or nothing is pending */
bool FC_Avoid_Decision(fc_avoid_t *avoid, fc_mission_t *mission,
                       const fc_estimator_state_t *state, uint32_t choice);

#ifdef __cplusplus
}
#endif

#endif
