/**
 * @file    fc_avoid.c
 * @brief   Mission re-planning around obstacles (see fc_avoid.h).
 */
#include "fc_avoid.h"
#include "fc_mpc.h"
#include "fc_rrt.h"
#include "fc_planner.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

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
    avoid->push_ned[0] = 0.0f;
    avoid->push_ned[1] = 0.0f;
    avoid->push_v_ned[0] = 0.0f;
    avoid->push_v_ned[1] = 0.0f;
    avoid->explores = 0U;
    avoid->rrt = 0U;
    avoid->rrt_plans = 0U;
    avoid->rrt_routes = 0U;
    avoid->rrt_clear_m = 0.0f;
    avoid->clearance_m = 25.5f;
    avoid->narrow = 0U;
    avoid->nominal_inflate_m = 0.0f;
    avoid->mpc = 0U;
    avoid->mpc_plans = 0U;
    avoid->mpc_clear_m = 0.0f;
    FC_Mpc_Reset();
}

/* direction of travel for the planner: a hovering multicopter can start in
 * any direction (NAN), its yaw says nothing about where it can go */
static float motion_heading(const fc_estimator_state_t *state)
{
    const float vn = state->vel_ned[0];
    const float ve = state->vel_ned[1];
    return ((vn * vn + ve * ve) > 0.25f) ? atan2f(ve, vn) : NAN;
}

static float route_len(float pn, float pe, const float *pts, int n)
{
    float l = 0.0f;
    for (int k = 0; k < n; k++) {
        const float dn = pts[2 * k] - pn;
        const float de = pts[2 * k + 1] - pe;
        l += sqrtf(dn * dn + de * de);
        pn = pts[2 * k];
        pe = pts[2 * k + 1];
    }
    return l;
}

/* Plan with the nominal safety margin, and once more with the reduced
 * FC_AVOID_NARROW_INFLATE_M: the narrow route is taken when the nominal one
 * does not exist or is much longer (a passage just too tight for the nominal
 * margin would otherwise send the vehicle round a whole block). The reduced
 * margin stays until the vehicle is back on a real mission leg in open space;
 * the repulsion keeps centring it in the passage. */
static int plan_route(fc_avoid_t *avoid, float pn, float pe, float yaw,
                      float gn, float ge, float *pts)
{
    int n = FC_Planner_Plan(pn, pe, yaw, gn, ge, pts, FC_PLANNER_MAX_PTS);
    if (avoid->narrow != 0U) {
        return n;
    }
    const float nominal = FC_Planner_GetInflation();
    if (nominal <= FC_AVOID_NARROW_INFLATE_M) {
        return n;
    }
    float alt[2 * FC_PLANNER_MAX_PTS];
    FC_Planner_SetInflation(FC_AVOID_NARROW_INFLATE_M);
    const int na = FC_Planner_Plan(pn, pe, yaw, gn, ge, alt, FC_PLANNER_MAX_PTS);
    const bool take = (na >= 1) &&
        ((n < 1) || (route_len(pn, pe, pts, n) > (FC_AVOID_NARROW_GAIN * route_len(pn, pe, alt, na) + 3.0f)));
    if (take) {
        avoid->narrow = 1U;
        avoid->nominal_inflate_m = nominal;
        memcpy(pts, alt, sizeof(float) * 2U * (uint32_t)na);
        return na;
    }
    FC_Planner_SetInflation(nominal);
    return n;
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

/* the straight segment keeps `clear` (continuous distance field, not the
 * inflated cells); a start already closer may only move away */
static bool segment_clear(float n0, float e0, float n1, float e1, float clear)
{
    const float len = hypotf(n1 - n0, e1 - e0);
    const int steps = (int)(len / 0.25f) + 1;
    const float d0 = FC_Planner_Distance(n0, e0, NULL, NULL);
    const float lim = fminf(clear, d0 - 0.05f);
    for (int k = 1; k <= steps; k++) {
        const float t = (float)k / (float)steps;
        if (FC_Planner_Distance(n0 + t * (n1 - n0), e0 + t * (e1 - e0), NULL, NULL) < lim) {
            return false;
        }
    }
    return true;
}

/* Hybrid A* found nothing: try the MPC on the vehicle dynamics. Inserts its
 * route (slow detours) and returns true, or false when it has no safe route
 * that makes progress either. */
static bool mpc_route(fc_avoid_t *avoid, fc_mission_t *m, const fc_estimator_state_t *state,
                      float gn, float ge, float galt)
{
    if (avoid->mpc == 0U) {
        FC_Mpc_Reset();
    }
    float pts[2 * FC_MPC_MAX_PTS];
    const float p[2] = { state->pos_ned[0], state->pos_ned[1] };
    const float v[2] = { state->vel_ned[0], state->vel_ned[1] };
    float clear = 0.0f;
    const int n = FC_Mpc_Plan(p, v, gn, ge, pts, FC_MPC_MAX_PTS, &clear);
    if (n < 1) {
        avoid->mpc = 0U;
        return false;
    }
    remove_detours_at(m, m->index);
    const uint32_t first = m->index;
    const uint32_t k = insert_detours(m, m->index, pts, n, galt, 0);
    for (uint32_t i = 0U; i < k; i++) {
        m->items[first + i].flags |= FC_MISSION_ITEM_SLOW;
    }
    m->revision++;
    FC_Mission_RestartLeg(m);
    avoid->mpc = 1U;
    avoid->mpc_plans++;
    avoid->mpc_clear_m = clear;
    avoid->replans++;
    avoid->timer_s = -(FC_AVOID_MPC_PERIOD_S - avoid->check_period_s);
    avoid->status = FC_AVOID_REPLANNED;
    return true;
}

uint32_t FC_Avoid_Update(fc_avoid_t *avoid, fc_mission_t *m,
                         const fc_estimator_state_t *state, float dt)
{
    if ((avoid == NULL) || (m == NULL) || (state == NULL) || (m->active == 0U)) {
        return FC_AVOID_OK;
    }
    /* tight passage: slow down, whichever planner made the route */
    /* also where the vehicle will be in FC_AVOID_TIGHT_LOOK_S: braking starts
     * before the passage, not at its mouth */
    const float clear_here = fminf(
        FC_Planner_Distance(state->pos_ned[0], state->pos_ned[1], NULL, NULL),
        FC_Planner_Distance(state->pos_ned[0] + FC_AVOID_TIGHT_LOOK_S * state->vel_ned[0],
                            state->pos_ned[1] + FC_AVOID_TIGHT_LOOK_S * state->vel_ned[1], NULL, NULL));
    if (clear_here < FC_AVOID_TIGHT_IN_M) {
        m->speed_cap = FC_MISSION_SLOW_SPEED;
    } else if (clear_here > FC_AVOID_TIGHT_OUT_M) {
        m->speed_cap = 0.0f;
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
    if ((avoid->narrow != 0U) && (m->index < m->count) && !is_detour(&m->items[m->index]) &&
        (avoid->clearance_m > (avoid->nominal_inflate_m + 0.5f))) {
        FC_Planner_SetInflation(avoid->nominal_inflate_m);   /* out in the open again */
        avoid->narrow = 0U;
    }

    const float pn = state->pos_ned[0];
    const float pe = state->pos_ned[1];
    float cn;
    float ce;
    float calt;
    if (!leg_goal(m, m->index, &cn, &ce, &calt)) {
        return FC_AVOID_OK;
    }
    /* next real mission point */
    uint32_t g = m->index;
    while ((g < m->count) && is_detour(&m->items[g])) {
        g++;
    }
    float gn;
    float ge;
    float galt;
    const bool have_goal = (g < m->count) && leg_goal(m, g, &gn, &ge, &galt);
    if (avoid->mpc != 0U) {
        /* receding horizon: leave the MPC when the way to the goal is open
         * again, else re-plan (grid search first, then the MPC) */
        if (have_goal && FC_Planner_PathClear(pn, pe, gn, ge, avoid->horizon_m)) {
            remove_detours_at(m, m->index);
            m->revision++;
            FC_Mission_RestartLeg(m);
            avoid->mpc = 0U;
            avoid->status = FC_AVOID_REPLANNED;
            return avoid->status;
        }
        /* final approach: re-solving next to the goal would restart the leg
         * every second and the vehicle would never settle on it */
        if (have_goal && (hypotf(gn - pn, ge - pe) < FC_AVOID_MPC_FINAL_M) &&
            segment_clear(pn, pe, gn, ge, FC_MPC_HARD_CLEAR_M)) {
            if (m->index != g) {
                remove_detours_at(m, m->index);
                m->revision++;
                FC_Mission_RestartLeg(m);
                avoid->status = FC_AVOID_REPLANNED;
                return avoid->status;
            }
            return FC_AVOID_OK;
        }
    } else if (avoid->rrt != 0U) {
        /* an RRT* route is checked the way it was planned: continuous
         * clearance, not the inflated cells (they close its passages) */
        if (have_goal && FC_Planner_PathClear(pn, pe, gn, ge, avoid->horizon_m)) {
            avoid->rrt = 0U;
        }
        if (segment_clear(pn, pe, cn, ce, avoid->rrt_clear_m - 0.1f)) {
            return FC_AVOID_OK;
        }
    } else if (FC_Planner_PathClear(pn, pe, cn, ce, avoid->horizon_m)) {
        return FC_AVOID_OK;
    }

    /* the leg ahead is blocked: re-plan to the next real mission point */
    if (!have_goal) {
        FC_Mission_Pause(m, true);
        avoid->waiting = 1U;
        avoid->status = FC_AVOID_BLOCKED;
        return avoid->status;
    }
    float pts[2 * FC_PLANNER_MAX_PTS];
    const int n = plan_route(avoid, pn, pe, motion_heading(state), gn, ge, pts);
    if (n < 1) {
        /* RRT*: whole routes on the continuous distance field, several ways
         * round tried; the shortest is flown. Nominal margin first. */
        static const float margins[2] = { 1.5f, FC_AVOID_NARROW_INFLATE_M };
        for (int k = 0; k < 2; k++) {
            fc_rrt_route_t routes[FC_RRT_MAX_ROUTES];
            const int nr = FC_Rrt_Plan(pn, pe, gn, ge, margins[k], routes, FC_RRT_MAX_ROUTES);
            if (nr >= 1) {
                remove_detours_at(m, m->index);
                (void)insert_detours(m, m->index, routes[0].pts, routes[0].n_pts, galt, 1);
                m->revision++;
                FC_Mission_RestartLeg(m);
                avoid->rrt = 1U;
                avoid->rrt_plans++;
                avoid->rrt_routes = (uint32_t)nr;
                avoid->rrt_clear_m = margins[k];
                avoid->mpc = 0U;
                avoid->replans++;
                avoid->timer_s = -FC_AVOID_REPLAN_HOLDOFF_S;
                avoid->status = FC_AVOID_REPLANNED;
                return avoid->status;
            }
        }
    }
    if ((n < 1) && mpc_route(avoid, m, state, gn, ge, galt)) {
        avoid->rrt = 0U;
        return avoid->status;
    }
    if (n < 1) {
        /* no route to the goal on what is mapped so far: fly to the reachable
         * point closest to it; the lidar sees more on the way and every leg
         * re-plans, so another way round is found if there is one */
        float xn;
        float xe;
        if (FC_Planner_ClosestReachable(pn, pe, gn, ge, FC_AVOID_EXPLORE_GAIN_M, &xn, &xe)) {
            float xp[2 * FC_PLANNER_MAX_PTS];
            const int nx = plan_route(avoid, pn, pe, motion_heading(state), xn, xe, xp);
            if (nx >= 1) {
                remove_detours_at(m, m->index);
                const uint32_t k = insert_detours(m, m->index, xp, nx, galt, 0);
                if (k > 0U) {
                    /* stop on it (no corner rounding into the blocked leg) and
                     * look around before planning on */
                    m->items[m->index + k - 1U].p1 = FC_AVOID_EXPLORE_HOLD_S;
                }
                m->revision++;
                FC_Mission_RestartLeg(m);
                avoid->mpc = 0U;
                avoid->replans++;
                avoid->explores++;
                avoid->timer_s = -FC_AVOID_REPLAN_HOLDOFF_S;
                avoid->status = FC_AVOID_REPLANNED;
                return avoid->status;
            }
        }
    }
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
    avoid->mpc = 0U;
    avoid->rrt = 0U;
    avoid->replans++;
    /* hold the new route for a while: re-planning on every new lidar return
     * makes the route flicker; close-range safety is the repulsion's job */
    avoid->timer_s = -FC_AVOID_REPLAN_HOLDOFF_S;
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
        n = plan_route(avoid, pn, pe, motion_heading(state), bn, be, pts);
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
        n = plan_route(avoid, pn, pe, motion_heading(state), 0.0f, 0.0f, pts);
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

void FC_Avoid_Repulse(fc_avoid_t *avoid, const fc_estimator_state_t *state,
                      fc_position_setpoint_t *sp, float dt)
{
    if ((avoid == NULL) || (state == NULL) || (sp == NULL) || !(dt > 0.0f)) {
        return;
    }
    float gn;
    float ge;
    const float d = FC_Planner_Distance(state->pos_ned[0], state->pos_ned[1], &gn, &ge);
    avoid->clearance_m = d;
    float tn = 0.0f;
    float te = 0.0f;
    if (d < FC_AVOID_REPEL_R_M) {
        const float dd = (d > 0.3f) ? d : 0.3f;
        float mag = FC_AVOID_REPEL_K * (1.0f / dd - 1.0f / FC_AVOID_REPEL_R_M) / (dd * dd);
        if (mag > FC_AVOID_REPEL_MAX_M) { mag = FC_AVOID_REPEL_MAX_M; }
        /* slope of the distance field: ~1 beside one obstacle, ~0 on the
         * ridge between two (the side of the nearest one flips there) */
        const float h = 0.25f;
        const float sn = FC_Planner_Distance(state->pos_ned[0] + h, state->pos_ned[1], NULL, NULL) -
                         FC_Planner_Distance(state->pos_ned[0] - h, state->pos_ned[1], NULL, NULL);
        const float se = FC_Planner_Distance(state->pos_ned[0], state->pos_ned[1] + h, NULL, NULL) -
                         FC_Planner_Distance(state->pos_ned[0], state->pos_ned[1] - h, NULL, NULL);
        const float slope = fminf(1.0f, sqrtf(sn * sn + se * se) / (2.0f * h));
        tn = mag * slope * gn;
        te = mag * slope * ge;
    }
    const float w = FC_AVOID_REPEL_W_RAD_S;
    for (int i = 0; i < 2; i++) {
        const float tgt = (i == 0) ? tn : te;
        const float acc = w * w * (tgt - avoid->push_ned[i]) - 2.0f * w * avoid->push_v_ned[i];
        avoid->push_v_ned[i] += acc * dt;
        avoid->push_ned[i] += avoid->push_v_ned[i] * dt;
        sp->position_ned[i] += avoid->push_ned[i];
        if (isfinite(sp->velocity_ned[i])) {
            sp->velocity_ned[i] += avoid->push_v_ned[i];
        }
    }
}
