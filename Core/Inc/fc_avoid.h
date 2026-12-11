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
 *   - blocked and no way exists -> the mission is paused (Hold) and a GCS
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
#define FC_AVOID_NARROW_INFLATE_M 1.0f   /* margin tried when the nominal one finds no route */
#define FC_AVOID_NARROW_GAIN      1.4f   /* ...or when its route is this much longer (+3 m) */
#define FC_AVOID_REPLAN_HOLDOFF_S 0.4f   /* minimum time between two re-plans */
#define FC_AVOID_MPC_PERIOD_S     1.0f   /* the MPC route is re-solved this often */
#define FC_AVOID_MPC_FINAL_M      2.0f   /* closer than this: straight in, no more re-solves */
#define FC_AVOID_EXPLORE_GAIN_M   1.0f   /* an explore point must be this much closer to the goal */
#define FC_AVOID_EXPLORE_HOLD_S   0.5f   /* stop this long on an explore point */
#define FC_AVOID_TIGHT_IN_M       1.5f   /* clearance (to cell centres) below this: speed capped ... */
#define FC_AVOID_TIGHT_OUT_M      1.75f  /* ... until it is above this again */
#define FC_AVOID_TIGHT_LOOK_S     1.5f   /* look-ahead along the velocity (s) */

#ifdef __cplusplus
extern "C" {
#endif

void FC_Avoid_Init(fc_avoid_t *avoid, float horizon_m);
uint32_t FC_Avoid_Update(fc_avoid_t *avoid, fc_mission_t *mission,
                         const fc_estimator_state_t *state, float dt);
/* Apply the repulsion to a position setpoint (in flight, after the navigator). */
void FC_Avoid_Repulse(fc_avoid_t *avoid, const fc_estimator_state_t *state,
                      fc_position_setpoint_t *sp, float dt);

/* returns false if the choice is unknown or nothing is pending */
bool FC_Avoid_Decision(fc_avoid_t *avoid, fc_mission_t *mission,
                       const fc_estimator_state_t *state, uint32_t choice);

#ifdef __cplusplus
}
#endif

#endif
