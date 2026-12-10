/**
 * @file    fc_avoid.c
 * @brief   Mission re-planning around obstacles (see fc_avoid.h).
 */
#include "fc_avoid.h"
#include "fc_planner.h"

#include <math.h>
#include <stddef.h>

void FC_Avoid_Init(fc_avoid_t *avoid, float horizon_m)
{
    if (avoid == NULL) {
        return;
    }
    avoid->horizon_m = (horizon_m > 1.0f) ? horizon_m : 1.0f;
    avoid->check_period_s = 0.2f;
    avoid->timer_s = 0.0f;
    avoid->status = FC_AVOID_OK;
    avoid->replans = 0U;
    avoid->waiting = 0U;
}

/* horizontal goal of a point leg; false for legs that are not straight lines */
static bool leg_goal(const fc_mission_t *m, uint32_t k, float *n, float *e, float *alt)
{
    const fc_mission_item_t *it = &m->items[k];
    switch (it->cmd) {
    case FC_MISSION_NAV_WAYPOINT:
        *n = it->x; *e = it->y; *alt = it->z;
        return true;
    case FC_MISSION_NAV_RETURN_TO_LAUNCH:
        *n = 0.0f; *e = 0.0f; *alt = m->ref_alt;
        return true;
    case FC_MISSION_NAV_LAND:
        *n = it->x; *e = it->y; *alt = m->ref_alt;
        return true;
    default:
        return false;
    }
}

static bool is_detour(const fc_mission_item_t *it)
{
    /* the PAUSE_AFTER point of a "go back" order is a target, not a detour */
    return ((it->flags & FC_MISSION_ITEM_DETOUR) != 0U) &&
           ((it->flags & FC_MISSION_ITEM_PAUSE_AFTER) == 0U);
}

static void remove_detours_at(fc_mission_t *m, uint32_t index)
{
    while ((index < m->count) && is_detour(&m->items[index])) {
        FC_Mission_Remove(m, index);
    }
}

/* insert the planned points (all but the last, which is the goal item itself)
 * as detour waypoints before `index` */
static uint32_t insert_detours(fc_mission_t *m, uint32_t index, const float *pts, int n_pts,
                               float alt, int skip_last)
{
    uint32_t inserted = 0U;
    const int n = n_pts - skip_last;
    for (int k = 0; k < n; k++) {
        fc_mission_item_t it = { FC_MISSION_NAV_WAYPOINT, 0.0f, 0.0f, 0.0f, NAN,
                                 pts[2 * k], pts[2 * k + 1], alt, FC_MISSION_ITEM_DETOUR };
        if (FC_Mission_Insert(m, index + inserted, &it)) {
            inserted++;
        }
    }
    return inserted;
}

uint32_t FC_Avoid_Update(fc_avoid_t *avoid, fc_mission_t *m,
                         const fc_estimator_state_t *state, float dt)
{
    if ((avoid == NULL) || (m == NULL) || (state == NULL) || (m->active == 0U)) {
        return FC_AVOID_OK;
    }
    if (m->paused != 0U) {
        if (avoid->waiting == 0U) {
            /* reached a PAUSE_AFTER point: ask the GCS again */
            avoid->waiting = 1U;
            avoid->status = FC_AVOID_WAITING;
        }
        return avoid->status;
    }
    avoid->timer_s += dt;
    if (avoid->timer_s < avoid->check_period_s) {
        return FC_AVOID_OK;
    }
    avoid->timer_s = 0.0f;
    avoid->status = FC_AVOID_OK;

    const float pn = state->pos_ned[0];
    const float pe = state->pos_ned[1];
    float cn;
    float ce;
    float calt;
    if (!leg_goal(m, m->index, &cn, &ce, &calt)) {
        return FC_AVOID_OK;
    }
    if (FC_Planner_PathClear(pn, pe, cn, ce, avoid->horizon_m)) {
        return FC_AVOID_OK;
    }

    /* the leg ahead is blocked: re-plan to the next real mission point */
    uint32_t g = m->index;
    while ((g < m->count) && is_detour(&m->items[g])) {
        g++;
    }
    float gn;
    float ge;
    float galt;
    if ((g >= m->count) || !leg_goal(m, g, &gn, &ge, &galt)) {
        FC_Mission_Pause(m, true);
        avoid->waiting = 1U;
        avoid->status = FC_AVOID_BLOCKED;
        return avoid->status;
    }
    float pts[2 * FC_PLANNER_MAX_PTS];
    const int n = FC_Planner_Plan(pn, pe, state->yaw_rad, gn, ge, pts, FC_PLANNER_MAX_PTS);
    if (n < 1) {
        FC_Mission_Pause(m, true);
        avoid->waiting = 1U;
        avoid->status = FC_AVOID_BLOCKED;
        return avoid->status;
    }
    remove_detours_at(m, m->index);
    (void)insert_detours(m, m->index, pts, n, galt, 1);
    m->revision++;
    FC_Mission_RestartLeg(m);
    avoid->replans++;
    avoid->status = FC_AVOID_REPLANNED;
    return avoid->status;
}

bool FC_Avoid_Decision(fc_avoid_t *avoid, fc_mission_t *m,
                       const fc_estimator_state_t *state, uint32_t choice)
{
    if ((avoid == NULL) || (m == NULL) || (state == NULL)) {
        return false;
    }
    const float pn = state->pos_ned[0];
    const float pe = state->pos_ned[1];
    float pts[2 * FC_PLANNER_MAX_PTS];
    int n;

    switch (choice) {
    case FC_AVOID_CHOICE_CONTINUE:
        if ((m->index < m->count) && ((m->items[m->index].flags & FC_MISSION_ITEM_PAUSE_AFTER) != 0U) &&
            (m->paused != 0U)) {
            /* already at the "back" point: carry on with the mission */
        }
        break;

    case FC_AVOID_CHOICE_LAND: {
        FC_Mission_Truncate(m, m->index);
        fc_mission_item_t land = { FC_MISSION_NAV_LAND, 0.0f, 0.0f, 0.0f, NAN,
                                   pn, pe, 0.0f, 0U };
        if (!FC_Mission_Insert(m, m->count, &land)) {
            return false;
        }
        break;
    }

    case FC_AVOID_CHOICE_BACK: {
        const float bn = m->leg_start_x;
        const float be = m->leg_start_y;
        remove_detours_at(m, m->index);
        n = FC_Planner_Plan(pn, pe, state->yaw_rad, bn, be, pts, FC_PLANNER_MAX_PTS);
        const uint32_t ins = (n > 0) ? insert_detours(m, m->index, pts, n, m->ref_alt, 1) : 0U;
        fc_mission_item_t back = { FC_MISSION_NAV_WAYPOINT, 0.0f, 0.0f, 0.0f, NAN,
                                   bn, be, m->ref_alt,
                                   FC_MISSION_ITEM_DETOUR | FC_MISSION_ITEM_PAUSE_AFTER };
        if (!FC_Mission_Insert(m, m->index + ins, &back)) {
            return false;
        }
        break;
    }

    case FC_AVOID_CHOICE_HOME: {
        FC_Mission_Truncate(m, m->index);
        n = FC_Planner_Plan(pn, pe, state->yaw_rad, 0.0f, 0.0f, pts, FC_PLANNER_MAX_PTS);
        if (n > 0) {
            (void)insert_detours(m, m->count, pts, n, m->ref_alt, 1);
        }
        fc_mission_item_t rtl = { FC_MISSION_NAV_RETURN_TO_LAUNCH, 0.0f, 0.0f, 0.0f, NAN,
                                  0.0f, 0.0f, 0.0f, 0U };
        fc_mission_item_t land = { FC_MISSION_NAV_LAND, 0.0f, 0.0f, 0.0f, NAN,
                                   0.0f, 0.0f, 0.0f, 0U };
        if (!FC_Mission_Insert(m, m->count, &rtl) || !FC_Mission_Insert(m, m->count, &land)) {
            return false;
        }
        break;
    }

    default:
        return false;
    }
    m->revision++;
    avoid->waiting = 0U;
    avoid->status = FC_AVOID_OK;
    avoid->timer_s = avoid->check_period_s;   /* re-check the new leg at once */
    FC_Mission_Pause(m, false);
    FC_Mission_RestartLeg(m);
    return true;
}
