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
    avoid->level_probes = 0U;
    avoid->level_rejects = 0U;
    avoid->level_k = 0U;
    avoid->level_base_alt = NAN;
    avoid->level_alt = NAN;
    avoid->level_goal_ne[0] = NAN;
    avoid->level_goal_ne[1] = NAN;
    avoid->map_alt = NAN;
    avoid->map_pending = 0U;
    avoid->cp_limited = 0U;
    avoid->cp_v_allow = -1.0f;
    avoid->floor_alt = NAN;
    avoid->floor_hold_s = 0.0f;
    avoid->stuck_s = 0.0f;
    avoid->stuck_replans = 0U;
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
    /* the PAUSE_AFTER point of a "go back" order is a target, not a detour;
     * so is the point above a mission point at a new flight level */
    return ((it->flags & FC_MISSION_ITEM_DETOUR) != 0U) &&
           ((it->flags & (FC_MISSION_ITEM_PAUSE_AFTER | FC_MISSION_ITEM_LEVEL)) == 0U);
}

static void remove_detours_at(fc_mission_t *m, uint32_t index)
{
    while ((index < m->count) && is_detour(&m->items[index])) {
        FC_Mission_Remove(m, index);
    }
}

/* the mission array keeps the items already flown; when `need` more would
 * not fit, drop onboard-inserted points already passed (the GCS gets the
 * shorter mission with the next upload) */
static void make_room(fc_mission_t *m, uint32_t need)
{
    uint32_t k = 0U;
    while (((m->count + need) > FC_MISSION_MAX_ITEMS) && (k < m->index)) {
        if ((m->items[k].flags & FC_MISSION_ITEM_DETOUR) != 0U) {
            FC_Mission_Remove(m, k);
            m->index--;
        } else {
            k++;
        }
    }
}

/* lowest clearance on the route within FC_MISSION_BLEND_MAX_M of point k:
 * how far fc_mission may round that corner off the route (item p3) */
static float corner_clear(const float *pts, int n_pts, int k)
{
    float c = FC_Planner_Distance(pts[2 * k], pts[2 * k + 1], NULL, NULL);
    for (int j = k - 1; j <= k + 1; j += 2) {
        if ((j < 0) || (j >= n_pts)) {
            continue;
        }
        const float dn = pts[2 * j] - pts[2 * k];
        const float de = pts[2 * j + 1] - pts[2 * k + 1];
        const float len = hypotf(dn, de);
        const float reach = fminf(len, FC_MISSION_BLEND_MAX_M);
        for (float d = 0.25f; d <= reach; d += 0.25f) {
            c = fminf(c, FC_Planner_Distance(pts[2 * k] + dn / len * d,
                                             pts[2 * k + 1] + de / len * d, NULL, NULL));
        }
    }
    return c;
}

/* insert the planned points (all but the last, which is the goal item itself)
 * as detour waypoints before `index` */
static uint32_t insert_detours(fc_mission_t *m, uint32_t index, const float *pts, int n_pts,
                               float alt, int skip_last)
{
    uint32_t inserted = 0U;
    const int n = n_pts - skip_last;
    if (n > 0) {
        const uint32_t before = m->index;
        make_room(m, (uint32_t)n);
        index -= before - m->index;             /* items before it may have gone */
    }
    for (int k = 0; k < n; k++) {
        fc_mission_item_t it = { FC_MISSION_NAV_WAYPOINT, 0.0f, 0.0f, corner_clear(pts, n_pts, k), NAN,
                                 pts[2 * k], pts[2 * k + 1], alt, FC_MISSION_ITEM_DETOUR, 0.0f };
        if (FC_Mission_Insert(m, index + inserted, &it)) {
            inserted++;
        }
    }
    return inserted;
}

/* the planned points are the detours already in the mission at `index` */
static bool same_route(const fc_mission_t *m, uint32_t index, const float *pts, int n_pts)
{
    uint32_t k = index;
    for (int j = 0; j < (n_pts - 1); j++, k++) {
        if ((k >= m->count) || !is_detour(&m->items[k]) ||
            (hypotf(m->items[k].x - pts[2 * j], m->items[k].y - pts[2 * j + 1]) > 0.3f)) {
            return false;
        }
    }
    return (k < m->count) && !is_detour(&m->items[k]);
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

/* flying a planned route, and all that is left of it up to the mission point is
 * still far enough from everything: small deviations are no reason for a new one */
static bool route_holds(const fc_mission_t *m, float pn, float pe)
{
    if ((!is_detour(&m->items[m->index]) && ((m->index == 0U) || !is_detour(&m->items[m->index - 1U]))) ||
        (FC_Planner_Distance(pn, pe, NULL, NULL) < FC_AVOID_KEEP_CLEAR_M)) {
        return false;           /* segment_clear forgives a start this close: it could cross that wall */
    }
    for (uint32_t k = m->index; k < m->count; k++) {
        float n;
        float e;
        float alt;
        if (!leg_goal(m, k, &n, &e, &alt) || !segment_clear(pn, pe, n, e, FC_AVOID_KEEP_CLEAR_M)) {
            return false;
        }
        if (!is_detour(&m->items[k])) {
            return true;
        }
        pn = n;
        pe = e;
    }
    return false;
}

/* final approach after a fallback planner (MPC or RRT*): next to the goal and
 * the straight leg in keeps the hard clearance, so fly straight in. Re-planning
 * there restarts the leg on every check and the vehicle never settles on the
 * goal (seen in Gazebo: 500+ RRT* re-plans hovering on a goal in a 3 m gap).
 * Returns true when handled; avoid->status is set. */
static bool final_approach(fc_avoid_t *avoid, fc_mission_t *m, uint32_t g,
                           float pn, float pe, float gn, float ge)
{
    if ((hypotf(gn - pn, ge - pe) >= FC_AVOID_MPC_FINAL_M) ||
        !segment_clear(pn, pe, gn, ge, FC_MPC_HARD_CLEAR_M)) {
        return false;
    }
    avoid->status = FC_AVOID_OK;
    if (m->index != g) {
        remove_detours_at(m, m->index);
        m->revision++;
        FC_Mission_RestartLeg(m);
        avoid->status = FC_AVOID_REPLANNED;
    }
    return true;
}

/* Dead end at this altitude: climb or descend in place to the next flight
 * level of FC_AVOID_LEVEL_STEPS and plan again there. The mission gets the
 * point to stop on at the new level (with a look-around hold) and, unless it
 * is there already, a LEVEL point above the goal: later re-plans route to it
 * at the new level, and from it the goal leg is straight down/up. The map is
 * cleared on entering the new level's band. false: no level left. */
static bool try_level(fc_avoid_t *avoid, fc_mission_t *m, const fc_estimator_state_t *state,
                      float gn, float ge)
{
    static const float steps[] = FC_AVOID_LEVEL_STEPS;
    const uint32_t n_steps = (uint32_t)(sizeof(steps) / sizeof(steps[0]));
    const float alt_now = -state->pos_ned[2];
    if (!(hypotf(gn - avoid->level_goal_ne[0], ge - avoid->level_goal_ne[1]) < 1.0f)) {
        avoid->level_k = 0U;                    /* another goal: sequence from the start */
        avoid->level_goal_ne[0] = gn;
        avoid->level_goal_ne[1] = ge;
    }
    if (avoid->level_k == 0U) {
        avoid->level_base_alt = alt_now;
        /* the goal itself inside an obstacle at the mission altitude: no level
         * leads there - going over it and straight down landed on the roof of
         * the building the waypoint was in (Gazebo, a 1 m waypoint inside
         * bldg_route_block). The lidar cannot see a roof under the vehicle. */
        if (FC_Planner_Distance(gn, ge, NULL, NULL) < FC_AVOID_STOP_M) {
            avoid->level_k = (uint32_t)(sizeof(steps) / sizeof(steps[0]));
            return false;
        }
    }
    float lvl = NAN;
    while (avoid->level_k < n_steps) {
        const float a = avoid->level_base_alt + steps[avoid->level_k];
        avoid->level_k++;
        if ((a >= FC_AVOID_ALT_MIN_M) && (a <= FC_AVOID_ALT_MAX_M) && (fabsf(a - alt_now) > 1.0f)) {
            lvl = a;
            break;
        }
    }
    if (isnan(lvl)) {
        return false;
    }
    remove_detours_at(m, m->index);
    make_room(m, 2U);
    const uint32_t at = m->index;               /* the goal item (or its LEVEL point) */
    const fc_mission_item_t probe = { FC_MISSION_NAV_WAYPOINT, FC_AVOID_LEVEL_HOLD_S, 0.0f, 0.0f, NAN,
                                      state->pos_ned[0], state->pos_ned[1], lvl,
                                      FC_MISSION_ITEM_DETOUR, 0.0f };
    if (!FC_Mission_Insert(m, at, &probe)) {
        return false;
    }
    fc_mission_item_t *next = &m->items[at + 1U];
    if ((next->flags & FC_MISSION_ITEM_LEVEL) != 0U) {
        next->z = lvl;
    } else {
        const fc_mission_item_t above = { FC_MISSION_NAV_WAYPOINT, 0.5f, 0.0f, 0.0f, NAN, gn, ge, lvl,
                                          FC_MISSION_ITEM_DETOUR | FC_MISSION_ITEM_LEVEL, 0.0f };
        if (!FC_Mission_Insert(m, at + 1U, &above)) {
            FC_Mission_Remove(m, at);
            return false;
        }
    }
    m->revision++;
    FC_Mission_RestartLeg(m);
    if (avoid->narrow != 0U) {
        FC_Planner_SetInflation(avoid->nominal_inflate_m);
        avoid->narrow = 0U;
    }
    avoid->mpc = 0U;
    avoid->rrt = 0U;
    avoid->level_alt = lvl;
    avoid->level_probes++;
    avoid->replans++;
    avoid->map_alt = lvl;
    avoid->map_pending = 1U;
    avoid->timer_s = -FC_AVOID_REPLAN_HOLDOFF_S;
    avoid->status = FC_AVOID_REPLANNED;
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
    const uint32_t k = insert_detours(m, m->index, pts, n, galt, 0);
    const uint32_t first = m->index;            /* after make_room */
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

static float route_clear_ahead(const fc_mission_t *m, float pn, float pe, float look);

/* the turn at b on the way a -> b -> c is at most FC_AVOID_FLYBY_TURN */
static bool gentle_turn(float an, float ae, float bn, float be, float cn, float ce)
{
    const float dot = (bn - an) * (cn - bn) + (be - ae) * (ce - be);
    return dot > cosf(FC_AVOID_FLYBY_TURN) * hypotf(bn - an, be - ae) * hypotf(cn - bn, ce - be);
}

/* Mission waypoint g ahead: may it be flown past instead of stopped on? Only when
 * the way on is known to be clear; a blocked one is planned (and pulled tight) now
 * instead of standing on the waypoint. Returns true when the mission changed. */
static bool prepare_flyby(fc_avoid_t *avoid, fc_mission_t *m, uint32_t g, float pn, float pe, float alt_now)
{
    fc_mission_item_t *it = &m->items[g];
    float n;
    float e;
    float alt;
    if ((it->cmd != FC_MISSION_NAV_WAYPOINT) || (m->blending != 0U)) {
        return false;
    }
    it->cut = 0.0f;
    if ((it->p1 > 0.0f) || (it->flags != 0U) || (avoid->narrow != 0U) || (avoid->map_pending != 0U) ||
        (fabsf(alt_now - it->z) > 0.25f) || (hypotf(it->x - pn, it->y - pe) > FC_AVOID_FLYBY_LOOK_M)) {
        return false;
    }
    /* the next mission point, and the detours made on the way to it before */
    uint32_t g2 = g + 1U;
    while ((g2 < m->count) && is_detour(&m->items[g2])) {
        g2++;
    }
    if ((g2 >= m->count) || (m->items[g2].cmd == FC_MISSION_NAV_LAND) || !leg_goal(m, g2, &n, &e, &alt) ||
        ((m->items[g2].cmd == FC_MISSION_NAV_WAYPOINT) && (fabsf(alt - it->z) > 0.1f))) {
        return false;
    }
    /* turning straight back: a stop, and the full search from there */
    const float bn = (g > m->index) ? m->items[g - 1U].x : pn;
    const float be = (g > m->index) ? m->items[g - 1U].y : pe;
    if (!gentle_turn(bn, be, it->x, it->y, n, e)) {
        return false;
    }
    bool clear = true;
    float an = it->x;
    float ae = it->y;
    for (uint32_t k = g + 1U; clear && (k <= g2); k++) {
        float kn;
        float ke;
        float kalt;
        (void)leg_goal(m, k, &kn, &ke, &kalt);
        clear = FC_Planner_PathClear(an, ae, kn, ke, avoid->horizon_m);
        an = kn;
        ae = ke;
    }
    bool changed = false;
    if (!clear) {
        float pts[2 * FC_PLANNER_MAX_PTS];
        const float z = it->z;
        /* no heading: the vehicle may turn on the waypoint. Nominal margin only,
         * anything tighter is left to the full search from the waypoint itself */
        const int np = FC_Planner_Plan(it->x, it->y, NAN, n, e, pts, FC_PLANNER_MAX_PTS);
        if ((np < 1) || (route_len(it->x, it->y, pts, np) > FC_AVOID_NARROW_GAIN * hypotf(n - it->x, e - it->y))) {
            /* none, or a long way round where a narrow passage may do: decide on the
             * waypoint, with all the lidar sees from there (as before) */
            avoid->timer_s = -FC_AVOID_REPLAN_HOLDOFF_S;
            changed = (g2 > (g + 1U));
            remove_detours_at(m, g + 1U);
            m->revision += changed ? 1U : 0U;
            return changed;
        }
        if (!same_route(m, g + 1U, pts, np)) {
            remove_detours_at(m, g + 1U);
            const uint32_t before = m->index;
            (void)insert_detours(m, g + 1U, pts, np, z, 1);
            g -= before - m->index;
            m->revision++;
            avoid->replans++;
            changed = true;
        }
    }
    /* the curve runs inside the corner: it needs its own room there */
    float gn;
    float ge;
    float galt;
    (void)leg_goal(m, g + 1U, &gn, &ge, &galt);
    const float corner[6] = { bn, be, m->items[g].x, m->items[g].y, gn, ge };
    const float room = corner_clear(corner, 3, 1) - FC_MISSION_CORNER_CLEAR_M;
    m->items[g].cut = ((room >= FC_AVOID_FLYBY_MIN_M) && gentle_turn(bn, be, corner[2], corner[3], gn, ge)) ?
                      fminf(room, FC_MISSION_FLYBY_M) : 0.0f;
    return changed;
}

uint32_t FC_Avoid_Update(fc_avoid_t *avoid, fc_mission_t *m,
                         const fc_estimator_state_t *state, float dt)
{
    if ((avoid == NULL) || (m == NULL) || (state == NULL) || (m->active == 0U)) {
        return FC_AVOID_OK;
    }
    /* the map follows the vehicle (it covers +-40 m around its centre) */
    (void)FC_Planner_Recenter(state->pos_ned[0], state->pos_ned[1]);
    /* the lidar map belongs to a band of altitudes (see FC_AVOID_MAP_BAND_M) */
    const float alt_now = -state->pos_ned[2];
    /* the mission wants to go down to where it cannot (a waypoint inside a
     * building or under a roof): hold here and ask the GCS */
    if ((avoid->floor_hold_s >= FC_AVOID_FLOOR_BLOCK_S) && (avoid->waiting == 0U)) {
        avoid->floor_hold_s = 0.0f;
        FC_Mission_Pause(m, true);
        avoid->waiting = 1U;
        avoid->status = FC_AVOID_BLOCKED;
        return avoid->status;
    }
    if (isnan(avoid->map_alt)) {
        avoid->map_alt = alt_now;
    } else if (avoid->map_pending == 1U) {
        if (fabsf(alt_now - avoid->map_alt) <= FC_AVOID_MAP_BAND_M) {
            FC_Planner_Clear();                 /* entering the band of a new level: */
            FC_Planner_SetHold(true);           /* what is seen on the way in stays */
            avoid->map_pending = 2U;
        }
    } else if (avoid->map_pending == 2U) {
        if (fabsf(alt_now - avoid->map_alt) < 0.3f) {
            FC_Planner_SetHold(false);          /* on the level */
            avoid->map_pending = 0U;
            if (FC_Planner_HeldPasses() >= FC_AVOID_ENDED_PASSES) {
                /* something seen on the way ends within the band: not enough
                 * height to it here - on to the next level */
                avoid->level_rejects++;
                if (!try_level(avoid, m, state, avoid->level_goal_ne[0], avoid->level_goal_ne[1])) {
                    FC_Mission_Pause(m, true);
                    avoid->waiting = 1U;
                    avoid->status = FC_AVOID_BLOCKED;
                }
                return avoid->status;
            }
        }
    } else if (fabsf(alt_now - avoid->map_alt) > FC_AVOID_MAP_BAND_M) {
        FC_Planner_Clear();
        avoid->map_alt = alt_now;
    }
    /* tight passage: slow down, whichever planner made the route */
    /* also where the vehicle will be in FC_AVOID_TIGHT_LOOK_S: braking starts
     * before the passage, not at its mouth */
    /* ahead along the route, not along the velocity: straight on from a
     * corner is often the wall the route turns away from */
    const float clear_here = route_clear_ahead(m, state->pos_ned[0], state->pos_ned[1],
                                               FC_AVOID_TIGHT_LOOK_S *
                                               hypotf(state->vel_ned[0], state->vel_ned[1]));
    /* graded, not on/off: a route on the 1.5 m margin used to crawl at the
     * slow speed all along a wall, and each switch braked or surged */
    if (clear_here >= FC_AVOID_TIGHT_OUT_M) {
        m->speed_cap = 0.0f;
    } else {
        const float f = fmaxf(0.0f, (clear_here - FC_AVOID_TIGHT_IN_M) /
                                    (FC_AVOID_TIGHT_OUT_M - FC_AVOID_TIGHT_IN_M));
        m->speed_cap = FC_MISSION_SLOW_SPEED + f * (FC_AVOID_TIGHT_VMAX - FC_MISSION_SLOW_SPEED);
    }
    if (m->paused != 0U) {
        if (avoid->waiting == 0U) {
            /* reached a PAUSE_AFTER point: ask the GCS again */
            avoid->waiting = 1U;
            avoid->status = FC_AVOID_WAITING;
        }
        return avoid->status;
    }
    /* the collision prevention holds the vehicle still while the route looks
     * clear on the inflated map (seen in Gazebo: hovering for minutes at a 3 m
     * doorway): treat the leg as blocked */
    const float v_now = hypotf(state->vel_ned[0], state->vel_ned[1]);
    if ((avoid->cp_v_allow >= 0.0f) && (avoid->cp_v_allow < FC_AVOID_STUCK_V) && (v_now < FC_AVOID_STUCK_V)) {
        avoid->stuck_s += dt;
    } else {
        avoid->stuck_s = 0.0f;
        if (v_now > 1.0f) {
            avoid->stuck_replans = 0U;
        }
    }
    bool forced = false;
    if (avoid->stuck_s >= FC_AVOID_STUCK_S) {
        avoid->stuck_s = 0.0f;
        if (++avoid->stuck_replans > FC_AVOID_STUCK_MAX) {
            avoid->stuck_replans = 0U;
            FC_Mission_Pause(m, true);
            avoid->waiting = 1U;
            avoid->status = FC_AVOID_BLOCKED;
            return avoid->status;
        }
        forced = true;
        avoid->timer_s = avoid->check_period_s;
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
    float gn = 0.0f;
    float ge = 0.0f;
    float galt = 0.0f;
    const bool have_goal = (g < m->count) && leg_goal(m, g, &gn, &ge, &galt);
    avoid->level_alt = (have_goal && ((m->items[g].flags & FC_MISSION_ITEM_LEVEL) != 0U)) ?
                       m->items[g].z : NAN;
    if (forced) {
        avoid->mpc = 0U;                        /* fresh route from here, whatever made the last one */
        avoid->rrt = 0U;
    } else if (avoid->mpc != 0U) {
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
        if (have_goal && final_approach(avoid, m, g, pn, pe, gn, ge)) {
            return avoid->status;
        }
    } else if (avoid->rrt != 0U) {
        if (have_goal && final_approach(avoid, m, g, pn, pe, gn, ge)) {
            return avoid->status;
        }
        /* an RRT* route is checked the way it was planned: continuous
         * clearance, not the inflated cells (they close its passages) */
        if (have_goal && FC_Planner_PathClear(pn, pe, gn, ge, avoid->horizon_m)) {
            avoid->rrt = 0U;
        }
        if (segment_clear(pn, pe, cn, ce, avoid->rrt_clear_m - 0.1f)) {
            return FC_AVOID_OK;
        }
    } else if ((hypotf(cn - pn, ce - pe) < FC_AVOID_SHORT_LEG_M) ||
               FC_Planner_PathClear(pn, pe, cn, ce, avoid->horizon_m) ||
               (!forced && route_holds(m, pn, pe))) {
        /* a leg (almost) straight up or down - a new flight level, the
         * descent onto a goal - has nothing ahead to check; next to a wall
         * its start is inside the margin and the path check would call it
         * blocked */
        if (have_goal && prepare_flyby(avoid, m, g, pn, pe, alt_now)) {
            avoid->timer_s = -FC_AVOID_REPLAN_HOLDOFF_S;
            avoid->status = FC_AVOID_REPLANNED;
        }
        return avoid->status;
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
    /* fallback order: Hybrid A* (above) > MPC on the dynamics > RRT* >
     * explore > ask the GCS */
    if ((n < 1) && mpc_route(avoid, m, state, gn, ge, galt)) {
        avoid->rrt = 0U;
        return avoid->status;
    }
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
    /* a dead end at this altitude: over it or under it */
    if ((n < 1) && try_level(avoid, m, state, gn, ge)) {
        return avoid->status;
    }
    if (n < 1) {
        FC_Mission_Pause(m, true);
        avoid->waiting = 1U;
        avoid->status = FC_AVOID_BLOCKED;
        return avoid->status;
    }
    if (!forced && (avoid->mpc == 0U) && (avoid->rrt == 0U) && same_route(m, m->index, pts, n)) {
        /* already flying it (a goal inside the margin always looks blocked):
         * restarting the leg would only brake the vehicle */
        avoid->timer_s = -FC_AVOID_REPLAN_HOLDOFF_S;
        return FC_AVOID_OK;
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
                                   pn, pe, 0.0f, 0U, 0.0f };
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
                                   FC_MISSION_ITEM_DETOUR | FC_MISSION_ITEM_PAUSE_AFTER, 0.0f };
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
                                  0.0f, 0.0f, 0.0f, 0U, 0.0f };
        fc_mission_item_t land = { FC_MISSION_NAV_LAND, 0.0f, 0.0f, 0.0f, NAN,
                                   0.0f, 0.0f, 0.0f, 0U, 0.0f };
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
    avoid->level_k = 0U;                        /* a retry may try the levels again */
    avoid->floor_hold_s = 0.0f;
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

/* free length from (n, e) along the unit direction (un, ue) before the
 * vehicle would come within FC_AVOID_STOP_M of a mapped obstacle; starting
 * closer than that, before it would come any closer (it may leave) */
static float free_length(float n, float e, float un, float ue)
{
    const float d0 = FC_Planner_Distance(n, e, NULL, NULL);
    const float lim = (d0 < FC_AVOID_STOP_M) ? (d0 - 0.05f) : FC_AVOID_STOP_M;
    float t = 0.0f;
    while (t < FC_AVOID_LOOK_M) {
        const float d = FC_Planner_Distance(n + t * un, e + t * ue, NULL, NULL);
        if (d < lim) {
            return fmaxf(t - 0.25f, 0.0f);      /* distance field is 0.1 m / cell exact */
        }
        t += fminf(fmaxf(d - lim, 0.1f), 0.5f); /* sphere tracing, small steps */
    }
    return FC_AVOID_LOOK_M;
}

/* smallest clearance on the route from (pn, pe) through the next points, over
 * `look` metres (and at the vehicle itself) */
static float route_clear_ahead(const fc_mission_t *m, float pn, float pe, float look)
{
    float c = FC_Planner_Distance(pn, pe, NULL, NULL);
    float left = look;
    for (uint32_t k = m->index; (k < m->count) && (left > 0.0f); k++) {
        float gn;
        float ge;
        float galt;
        if (!leg_goal(m, k, &gn, &ge, &galt)) {
            break;
        }
        const float len = hypotf(gn - pn, ge - pe);
        const float reach = fminf(len, left);
        for (float d = 0.25f; d <= reach; d += 0.25f) {
            c = fminf(c, FC_Planner_Distance(pn + (gn - pn) / len * d, pe + (ge - pe) / len * d, NULL, NULL));
        }
        left -= len;
        pn = gn;
        pe = ge;
    }
    return c;
}

/* fastest speed that still stops within L: v T + v^2 / (2 a) = L */
static float brake_speed(float L)
{
    const float a = FC_AVOID_BRAKE_ACC;
    const float T = FC_AVOID_BRAKE_DELAY_S;
    return a * (sqrtf(T * T + 2.0f * L / a) - T);
}

void FC_Avoid_Constrain(fc_avoid_t *avoid, const fc_estimator_state_t *state,
                        fc_position_setpoint_t *sp, float kp_xy)
{
    if ((avoid == NULL) || (state == NULL) || (sp == NULL) || !(kp_xy > 0.0f)) {
        return;
    }
    const float pn = state->pos_ned[0];
    const float pe = state->pos_ned[1];
    (void)FC_Planner_Recenter(pn, pe);          /* also in Hold / Go here, without a mission */
    const float ffn = isfinite(sp->velocity_ned[0]) ? sp->velocity_ned[0] : 0.0f;
    const float ffe = isfinite(sp->velocity_ned[1]) ? sp->velocity_ned[1] : 0.0f;
    /* what the position controller will ask for */
    float vn = kp_xy * (sp->position_ned[0] - pn) + ffn;
    float ve = kp_xy * (sp->position_ned[1] - pe) + ffe;
    float v = sqrtf(vn * vn + ve * ve);
    avoid->cp_v_allow = -1.0f;
    if (v < 0.05f) {
        return;
    }
    const float un = vn / v;
    const float ue = ve / v;
    const bool blind = -state->pos_ned[2] < FC_AVOID_SENSE_ALT_M;
    float L = blind ? 0.0f : free_length(pn, pe, un, ue);
    const float vff = hypotf(ffn, ffe);
    const float catch_up = vff + FC_AVOID_CATCHUP_V;
    if ((L >= FC_AVOID_LOOK_M) && (vff > 0.05f) && (v > catch_up)) {
        /* far behind a moving reference, nothing in the way: a nearer position
         * asks for less speed (obstacles limit it below) */
        v = catch_up;
        vn = un * v;
        ve = ue * v;
        sp->position_ned[0] = pn + (vn - ffn) / kp_xy;
        sp->position_ned[1] = pe + (ve - ffe) / kp_xy;
    }
    const float allow = blind ? FC_AVOID_BLIND_SPEED : brake_speed(L);   /* no lidar scans low down */
    if (v <= allow) {
        return;
    }
    float on = un * allow;
    float oe = ue * allow;
    float gn;
    float ge;
    const float d0 = blind ? 0.0f : FC_Planner_Distance(pn, pe, &gn, &ge);
    const float vg = blind ? 0.0f : (vn * gn + ve * ge);  /* < 0: towards the nearest obstacle */
    if (vg < 0.0f) {
        /* sliding along a wall (PX4 collision prevention): brake only the part
         * of the velocity towards it; the part along it is kept as far as that
         * direction is free. Head-on nothing is left along it: a stop as before.
         * The result is checked along its own direction like any command. */
        const float tn = vn - vg * gn;
        const float te = ve - vg * ge;
        const float tl = sqrtf(tn * tn + te * te);
        const float ts = (tl > 0.05f) ? fminf(tl, brake_speed(free_length(pn, pe, tn / tl, te / tl))) : 0.0f;
        const float ns = fminf(-vg, brake_speed(fmaxf(d0 - FC_AVOID_STOP_M, 0.0f)));
        float sn = ((tl > 0.05f) ? tn / tl * ts : 0.0f) - gn * ns;
        float se = ((tl > 0.05f) ? te / tl * ts : 0.0f) - ge * ns;
        float sl = sqrtf(sn * sn + se * se);
        if (sl > 0.05f) {
            const float lim = brake_speed(free_length(pn, pe, sn / sl, se / sl));
            if (sl > lim) {
                sn *= lim / sl;
                se *= lim / sl;
                sl = lim;
            }
            if (sl > allow) {
                on = sn;
                oe = se;
            }
        }
    }
    /* hold the position here and command the allowed velocity (no position
     * error left to add speed) */
    avoid->cp_limited++;
    avoid->cp_v_allow = sqrtf(on * on + oe * oe);
    sp->position_ned[0] = pn;
    sp->position_ned[1] = pe;
    sp->velocity_ned[0] = on;
    sp->velocity_ned[1] = oe;
    sp->acceleration_ned[0] = 0.0f;
    sp->acceleration_ned[1] = 0.0f;
}

void FC_Avoid_ConstrainDown(fc_avoid_t *avoid, const fc_estimator_state_t *state,
                            fc_position_setpoint_t *sp, float range_down, float dt)
{
    if ((avoid == NULL) || (state == NULL) || (sp == NULL)) {
        return;
    }
    const float alt = -state->pos_ned[2];
    float below = -1.0f;                        /* height of what is under the vehicle */
    if (isfinite(range_down) && (range_down > 0.0f)) {
        below = alt - range_down * cosf(state->roll_rad) * cosf(state->pitch_rad);
    }
    if (below < FC_AVOID_GROUND_M) {
        avoid->floor_alt = NAN;                 /* the ground, or nothing seen */
        avoid->floor_hold_s = 0.0f;
        return;
    }
    const float floor_alt = below + FC_AVOID_ROOF_CLEAR_M;
    avoid->floor_alt = floor_alt;
    if (!(-sp->position_ned[2] >= floor_alt)) {      /* also a NaN altitude: descending by velocity */
        sp->position_ned[2] = -floor_alt;
        if (sp->velocity_ned[2] > 0.0f) {
            sp->velocity_ned[2] = 0.0f;         /* NED: no descending feed-forward */
        }
        if (sp->acceleration_ned[2] > 0.0f) {
            sp->acceleration_ned[2] = 0.0f;
        }
        if (avoid->waiting == 0U) {
            avoid->floor_hold_s += dt;          /* not while the GCS decides */
        }
    } else {
        avoid->floor_hold_s = 0.0f;
    }
}
