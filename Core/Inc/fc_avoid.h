/**
 * @file    fc_avoid.h
 * @brief   Mission re-planning around obstacles + GCS decision when stuck.
 *
 * Runs next to the navigator (fc_mission). While a leg toward a mission point
 * is flown it checks, against the onboard map (fc_planner), whether the
 * straight path ahead is still clear within the sensor horizon.
 *   - blocked and A* finds a way -> detour waypoints are inserted in the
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
} fc_avoid_t;

#ifdef __cplusplus
extern "C" {
#endif

void FC_Avoid_Init(fc_avoid_t *avoid, float horizon_m);
uint32_t FC_Avoid_Update(fc_avoid_t *avoid, fc_mission_t *mission,
                         const fc_estimator_state_t *state, float dt);
/* returns false if the choice is unknown or nothing is pending */
bool FC_Avoid_Decision(fc_avoid_t *avoid, fc_mission_t *mission,
                       const fc_estimator_state_t *state, uint32_t choice);

#ifdef __cplusplus
}
#endif

#endif
