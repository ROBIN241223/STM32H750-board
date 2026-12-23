/**
 * @file    fc_mission.c
 * @brief   MAVLink-style NAV_* mission navigator (see fc_mission.h).
 */
#include "fc_mission.h"

#include <math.h>
#include <string.h>

#define FC_MISSION_PI 3.14159265358979323846f
#define FC_MISSION_TWO_PI 6.28318530717958647692f
#define FC_MISSION_LEASH_M 4.0f   /* max lead of the reference over the vehicle */

#define FC_MISSION_LOITER_INIT 0U
#define FC_MISSION_LOITER_APPROACH 1U
#define FC_MISSION_LOITER_CIRCLE 2U
#define FC_MISSION_LOITER_SPIRAL 3U

static float deg2rad(float d)
{
    return d * FC_MISSION_PI / 180.0f;
}

static float approach_alt(float alt, float target, float climb_rate, float descend_rate, float dt)
{
    if (target > alt + 1e-6f) {
        alt += climb_rate * dt;
        if (alt > target) { alt = target; }
    } else if (target < alt - 1e-6f) {
        alt -= descend_rate * dt;
        if (alt < target) { alt = target; }
    }
    return alt;
}

void FC_Mission_ConfigDefault(fc_mission_config_t *config)
{
    config->loiter_omega = 0.5f;
    config->loiter_ramp_s = 3.0f;
    config->accept_xy = 0.8f;
    config->alt_accept = 0.25f;
    config->climb_rate = 0.4f;
    config->descend_rate = 0.3f;
    config->land_alt = 0.05f;
    config->cruise_speed = 4.0f;   /* stops in 8.3 m, lidar sees 15 m (5 m/s: 12.4 m) */
    config->acc_xy = 1.5f;
    config->load_ratio = 1.0f;
}

void FC_Mission_Init(fc_mission_t *mission)
{
    memset(mission, 0, sizeof(*mission));
}

bool FC_Mission_Append(fc_mission_t *mission, uint32_t cmd, float p1, float p2,
                       float p3, float p4, float x, float y, float z)
{
    if ((mission == NULL) || (mission->count >= FC_MISSION_MAX_ITEMS)) {
        return false;
    }
    fc_mission_item_t *item = &mission->items[mission->count];
    item->cmd = cmd;
    item->p1 = p1;
    item->p2 = p2;
    item->p3 = p3;
    item->p4 = p4;
    item->x = x;
    item->y = y;
    item->z = z;
    item->flags = 0U;
    item->cut = 0.0f;
    mission->count++;
    return true;
}

void FC_Mission_RoundWaypoints(fc_mission_t *mission)
{
    for (uint32_t i = 0U; (i + 1U) < mission->count; i++) {
        fc_mission_item_t *it = &mission->items[i];
        const fc_mission_item_t *nx = &mission->items[i + 1U];
        const bool level = (nx->cmd == FC_MISSION_NAV_RETURN_TO_LAUNCH) ||
            ((nx->cmd == FC_MISSION_NAV_WAYPOINT) && (fabsf(nx->z - it->z) < 0.1f));
        it->cut = ((it->cmd == FC_MISSION_NAV_WAYPOINT) && !(it->p1 > 0.0f) && level) ? FC_MISSION_FLYBY_M : 0.0f;
    }
}

bool FC_Mission_Insert(fc_mission_t *mission, uint32_t index, const fc_mission_item_t *item)
{
    if ((mission == NULL) || (item == NULL) || (mission->count >= FC_MISSION_MAX_ITEMS) ||
        (index > mission->count)) {
        return false;
    }
    for (uint32_t i = mission->count; i > index; i--) {
        mission->items[i] = mission->items[i - 1U];
    }
    mission->items[index] = *item;
    mission->count++;
    mission->revision++;
    return true;
}

void FC_Mission_Remove(fc_mission_t *mission, uint32_t index)
{
    if ((mission == NULL) || (index >= mission->count)) {
        return;
    }
    for (uint32_t i = index; (i + 1U) < mission->count; i++) {
        mission->items[i] = mission->items[i + 1U];
    }
    mission->count--;
    mission->revision++;
}

void FC_Mission_Truncate(fc_mission_t *mission, uint32_t count)
{
    if ((mission != NULL) && (count < mission->count)) {
        mission->count = count;
        mission->revision++;
    }
}

void FC_Mission_Pause(fc_mission_t *mission, bool paused)
{
    if (mission != NULL) {
        mission->paused = paused ? 1U : 0U;
        mission->ref_v = 0.0f;
    }
}

void FC_Mission_Reset(fc_mission_t *mission)
{
    FC_Mission_Init(mission);
}

static void reset_leg(fc_mission_t *mission)
{
    mission->leg_t = 0.0f;
    mission->hold_t = 0.0f;
    mission->phi0 = 0.0f;
    mission->laps_full = 0.0f;
    mission->ref_v = 0.0f;
    mission->loiter_stage = FC_MISSION_LOITER_INIT;
    mission->loiter_dir = 1.0f;
    mission->loiter_phase = 0.0f;
    mission->loiter_t = 0.0f;
    mission->blending = 0U;
    mission->blend_t = 0.0f;
}

bool FC_Mission_Start(fc_mission_t *mission, const fc_estimator_state_t *state)
{
    if ((mission == NULL) || (mission->count == 0U)) {
        return false;
    }
    mission->index = 0U;
    mission->active = 1U;
    mission->mission_t = 0.0f;
    reset_leg(mission);
    mission->sm_init = 0U;          /* smoother restarts from the vehicle state */
    if (state != NULL) {
        mission->ref_alt = -state->pos_ned[2];
        if (mission->ref_alt < 0.0f) { mission->ref_alt = 0.0f; }
        mission->ref_x = state->pos_ned[0];
        mission->ref_y = state->pos_ned[1];
    } else {
        mission->ref_alt = 0.0f;
        mission->ref_x = 0.0f;
        mission->ref_y = 0.0f;
    }
    mission->tgt_x = mission->ref_x;
    mission->tgt_y = mission->ref_y;
    mission->leg_start_x = mission->ref_x;
    mission->leg_start_y = mission->ref_y;
    mission->paused = 0U;
    mission->ref_alt_prev = mission->ref_alt;
    return true;
}

bool FC_Mission_Active(const fc_mission_t *mission)
{
    return (mission != NULL) && (mission->active != 0U);
}

uint32_t FC_Mission_Index(const fc_mission_t *mission)
{
    return (mission != NULL) ? mission->index : 0U;
}

uint32_t FC_Mission_Count(const fc_mission_t *mission)
{
    return (mission != NULL) ? mission->count : 0U;
}

void FC_Mission_RestartLeg(fc_mission_t *mission)
{
    if (mission != NULL) {
        /* a re-planned route continues the flight: keep the reference speed,
         * move_ref brakes or accelerates from it along the new leg */
        const float v_keep = mission->ref_v;
        reset_leg(mission);
        mission->ref_v = v_keep;
        if (mission->index < mission->count) {
            mission->active = 1U;
        }
    }
}

static void advance(fc_mission_t *mission)
{
    const uint32_t flags = mission->items[mission->index].flags;
    if ((flags & FC_MISSION_ITEM_DETOUR) == 0U) {
        /* a real mission point was completed: the next leg starts here */
        mission->leg_start_x = mission->ref_x;
        mission->leg_start_y = mission->ref_y;
    }
    mission->index++;
    reset_leg(mission);
    if ((flags & FC_MISSION_ITEM_PAUSE_AFTER) != 0U) {
        mission->paused = 1U;
    }
    if (mission->index >= mission->count) {
        mission->active = 0U;
    }
}

/* Detour corners (points inserted by the avoidance planner) are rounded,
 * not stopped at: FC_MISSION_BLEND_M before the corner the reference leaves
 * the straight leg and follows a quadratic Bezier curve
 *   B(t) = (1-t)^2 P0 + 2(1-t)t C + t^2 P2,  P0 / P2 = C -/+ b along the legs,
 * at v = min(cruise, sqrt(a R), what the next corners and stops can be braked
 * for), R the tightest radius of the curve, and carries it into the next leg.
 * Mission waypoints are rounded too once the avoidance has found the way on clear
 * (item cut); sharp turns (> 150 deg) and every other item stop on the point. */
#define FC_MISSION_BLEND_M        1.5f
#define FC_MISSION_BLEND_MAX_TURN 2.6f   /* rad, ~150 deg */
#define FC_MISSION_STOP_LAG_S     0.45f  /* s, the vehicle's velocity response: it is still moving this long after the reference stops */
#define FC_MISSION_BLEND_MIN_V    0.3f   /* m/s, slowest corner speed */
#define FC_MISSION_CORNER_ACC     2.5f   /* m/s^2 sideways in a corner (smooth_xy allows acc_xy + 1) */

#define FC_MISSION_CORNER_AHEAD   3U     /* corners looked ahead; the last one counts as a stop */

typedef struct {
    float p0[2];
    float p2[2];
    float v;
} corner_t;

static float load_ratio(const fc_mission_config_t *config)
{
    return (config->load_ratio > 1.0f) ? fminf(config->load_ratio, 2.0f) : 1.0f;
}

/* v = sqrt(a / kappa) at the tightest point of the Bezier with legs a (P0 to the
 * corner) and b (corner to P2). B' x B'' = 4 (a x b) is constant, so that point is
 * where |B'| = 2 |(1-t) a + t b| is smallest: kappa = |a x b| / (2 q^3) */
static float curve_speed(const fc_mission_config_t *config, float ax, float ay, float bx, float by)
{
    const float dx = bx - ax;
    const float dy = by - ay;
    const float dd = dx * dx + dy * dy;
    const float t = (dd > 1e-6f) ? fmaxf(0.0f, fminf(1.0f, -(ax * dx + ay * dy) / dd)) : 0.0f;
    const float q = hypotf(ax + t * dx, ay + t * dy);
    const float cross = fabsf(ax * by - ay * bx);
    const float acc = fmaxf(config->acc_xy, FC_MISSION_CORNER_ACC / load_ratio(config));
    return sqrtf(2.0f * acc * q * q * q / fmaxf(cross, 1e-3f));
}

/* speed limit of a leg: cruise, the slow speed on MPC passage legs, and the
 * avoidance's cap near obstacles */
static float item_speed(const fc_mission_config_t *config, const fc_mission_t *mission,
                        const fc_mission_item_t *it)
{
    float v = (config->cruise_speed > 0.1f) ? config->cruise_speed : 0.1f;
    if ((it->flags & FC_MISSION_ITEM_SLOW) != 0U) {
        v = fminf(v, FC_MISSION_SLOW_SPEED);
    }
    if (mission->speed_cap > 0.1f) {
        v = fminf(v, mission->speed_cap);
    }
    return v;
}

static float speed_ahead(const fc_mission_config_t *config, const fc_mission_t *mission,
                         uint32_t index, float sx, float sy, uint32_t ahead);

/* the rounding of item `index` when its leg is flown from (sx, sy) */
static bool corner_geom(const fc_mission_config_t *config, const fc_mission_t *mission,
                        uint32_t index, float sx, float sy, uint32_t ahead, corner_t *cg)
{
    const fc_mission_item_t *it = &mission->items[index];
    if ((it->cmd != FC_MISSION_NAV_WAYPOINT) ||
        (((it->flags & FC_MISSION_ITEM_DETOUR) == 0U) && !(it->cut > 0.0f)) ||
        ((it->flags & FC_MISSION_ITEM_PAUSE_AFTER) != 0U) || (it->p1 > 0.0f) ||
        ((index + 1U) >= mission->count)) {
        return false;
    }
    const fc_mission_item_t *nx = &mission->items[index + 1U];
    float nxx;
    float nxy;
    if (nx->cmd == FC_MISSION_NAV_RETURN_TO_LAUNCH) {
        nxx = 0.0f;
        nxy = 0.0f;
    } else if ((nx->cmd == FC_MISSION_NAV_WAYPOINT) || (nx->cmd == FC_MISSION_NAV_LAND)) {
        nxx = nx->x;
        nxy = nx->y;
    } else {
        return false;
    }
    const float ax = it->x - sx;
    const float ay = it->y - sy;
    const float bx = nxx - it->x;
    const float by = nxy - it->y;
    const float la = sqrtf(ax * ax + ay * ay);
    const float lb = sqrtf(bx * bx + by * by);
    if ((la < 1e-3f) || (lb < 1e-3f)) {
        return false;
    }
    float c = (ax * bx + ay * by) / (la * lb);
    c = fmaxf(-1.0f, fminf(1.0f, c));
    const float turn = acosf(c);
    if (turn > FC_MISSION_BLEND_MAX_TURN) {
        return false;
    }
    float b = FC_MISSION_BLEND_M;
    if (it->cut > 0.0f) {
        b = fminf(FC_MISSION_BLEND_MAX_M, 2.0f * it->cut / fmaxf(sinf(0.5f * turn), 1e-3f));
    } else if (it->p3 > 0.0f) {
        /* the curve strays at most b*sin(turn/2)/2 off the legs: spend the
         * route's clearance above the hard limit on a wider, faster turn */
        const float s = sinf(0.5f * turn);
        const float spare = it->p3 - FC_MISSION_CORNER_CLEAR_M;
        if ((s > 1e-3f) && (spare > 0.0f)) {
            b = fmaxf(b, fminf(FC_MISSION_BLEND_MAX_M, 2.0f * spare / s));
        }
    }
    b = fminf(b, 0.45f * lb);
    if (la < b) { b = la; }                     /* already inside: start the curve here */
    cg->p0[0] = it->x - ax / la * b;
    cg->p0[1] = it->y - ay / la * b;
    cg->p2[0] = it->x + bx / lb * b;
    cg->p2[1] = it->y + by / lb * b;
    cg->v = fminf(item_speed(config, mission, it), item_speed(config, mission, nx));
    cg->v = fminf(cg->v, curve_speed(config, it->x - cg->p0[0], it->y - cg->p0[1],
                                     cg->p2[0] - it->x, cg->p2[1] - it->y));
    cg->v = fminf(cg->v, speed_ahead(config, mission, index + 1U, cg->p2[0], cg->p2[1], ahead));
    if (cg->v < FC_MISSION_BLEND_MIN_V) { cg->v = FC_MISSION_BLEND_MIN_V; }
    return true;
}

/* fastest speed at (sx, sy), the start of leg `index`, that can still be braked to
 * what its end allows: v^2 = v_end^2 + 2 a d */
static float speed_ahead(const fc_mission_config_t *config, const fc_mission_t *mission,
                         uint32_t index, float sx, float sy, uint32_t ahead)
{
    const fc_mission_item_t *it = &mission->items[index];
    const bool home = (it->cmd == FC_MISSION_NAV_RETURN_TO_LAUNCH);
    corner_t cg;
    if ((ahead > 0U) && corner_geom(config, mission, index, sx, sy, ahead - 1U, &cg)) {
        return sqrtf(cg.v * cg.v + 2.0f * config->acc_xy * hypotf(cg.p0[0] - sx, cg.p0[1] - sy));
    }
    return sqrtf(2.0f * config->acc_xy * hypotf((home ? 0.0f : it->x) - sx, (home ? 0.0f : it->y) - sy));
}

/* One step of the reference along the corner curve. Returns true when the
 * exit point (on the next leg) is reached. */
static bool blend_step(const fc_mission_config_t *config, fc_mission_t *mission,
                       float px, float py, float dt, float *vff_x, float *vff_y)
{
    const fc_mission_item_t *it = &mission->items[mission->index];
    const float cx = it->x;
    const float cy = it->y;
    const float lead = sqrtf((mission->ref_x - px) * (mission->ref_x - px) +
                             (mission->ref_y - py) * (mission->ref_y - py));
    if (lead > FC_MISSION_LEASH_M) {          /* wait for the vehicle */
        mission->ref_v = fmaxf(0.0f, mission->ref_v - 2.0f * config->acc_xy * dt);
    } else {
        /* caught up after a wait: back up to the curve's speed (sqrt(a r), as
         * corner_geom set it) - it used to stop at BLEND_MIN_V and crawl */
        const float ax = cx - mission->blend_p0[0];
        const float ay = cy - mission->blend_p0[1];
        const float bx = mission->blend_p2[0] - cx;
        const float by = mission->blend_p2[1] - cy;
        float v_c = fminf(item_speed(config, mission, it),
                          ((mission->index + 1U) < mission->count)
                              ? item_speed(config, mission, &mission->items[mission->index + 1U])
                              : FC_MISSION_BLEND_MIN_V);
        v_c = fminf(v_c, curve_speed(config, ax, ay, bx, by));
        if ((mission->index + 1U) < mission->count) {
            v_c = fminf(v_c, speed_ahead(config, mission, mission->index + 1U, mission->blend_p2[0],
                                         mission->blend_p2[1], FC_MISSION_CORNER_AHEAD));
        }
        v_c = fmaxf(v_c, FC_MISSION_BLEND_MIN_V);
        if (mission->ref_v < v_c) {
            mission->ref_v = fminf(mission->ref_v + config->acc_xy * dt, v_c);
        } else {
            mission->ref_v = fmaxf(mission->ref_v - 2.0f * config->acc_xy * dt, v_c);
        }
    }
    float t = mission->blend_t;
    float dx = 2.0f * (1.0f - t) * (cx - mission->blend_p0[0]) + 2.0f * t * (mission->blend_p2[0] - cx);
    float dy = 2.0f * (1.0f - t) * (cy - mission->blend_p0[1]) + 2.0f * t * (mission->blend_p2[1] - cy);
    float dl = sqrtf(dx * dx + dy * dy);
    if (dl > 1e-4f) {
        t += mission->ref_v * dt / dl;
    } else {
        t = 1.0f;
    }
    if (t > 1.0f) { t = 1.0f; }
    mission->blend_t = t;
    const float u = 1.0f - t;
    mission->ref_x = u * u * mission->blend_p0[0] + 2.0f * u * t * cx + t * t * mission->blend_p2[0];
    mission->ref_y = u * u * mission->blend_p0[1] + 2.0f * u * t * cy + t * t * mission->blend_p2[1];
    dx = 2.0f * u * (cx - mission->blend_p0[0]) + 2.0f * t * (mission->blend_p2[0] - cx);
    dy = 2.0f * u * (cy - mission->blend_p0[1]) + 2.0f * t * (mission->blend_p2[1] - cy);
    dl = sqrtf(dx * dx + dy * dy);
    *vff_x = (dl > 1e-4f) ? dx / dl * mission->ref_v : 0.0f;
    *vff_y = (dl > 1e-4f) ? dy / dl * mission->ref_v : 0.0f;
    return t >= 1.0f;
}

/* Move the horizontal reference point (PX4 trajectory "carrot") along the
 * straight line toward (gx, gy): accelerate at acc_xy up to cruise_speed and
 * brake on sqrt(v_end^2 + 2*a*d) so it arrives on the goal at v_end (0 = stop
 * exactly there).  The reference never runs more than FC_MISSION_LEASH_M ahead
 * of the vehicle.  Returns the remaining distance of the reference to the goal
 * and the velocity feed-forward of the reference. */
static float move_ref(const fc_mission_config_t *config, fc_mission_t *mission,
                      float gx, float gy, float px, float py, float dt, float v_end,
                      float *vff_x, float *vff_y)
{
    const float dx = gx - mission->ref_x;
    const float dy = gy - mission->ref_y;
    const float d = sqrtf(dx * dx + dy * dy);
    const float acc = (config->acc_xy > 0.05f) ? config->acc_xy : 0.05f;

    *vff_x = 0.0f;
    *vff_y = 0.0f;
    if (d < 1e-3f) {
        mission->ref_x = gx;
        mission->ref_y = gy;
        mission->ref_v = fminf(mission->ref_v, v_end);
        return 0.0f;
    }

    float v_cap = item_speed(config, mission, &mission->items[mission->index]);
    const float v_brake = sqrtf(v_end * v_end + 2.0f * acc * d);
    if (v_brake < v_cap) { v_cap = v_brake; }
    const float lead = sqrtf((mission->ref_x - px) * (mission->ref_x - px) +
                             (mission->ref_y - py) * (mission->ref_y - py));
    if (lead > FC_MISSION_LEASH_M) { v_cap = 0.0f; }
    if (v_end <= 0.0f) {
        /* stop point: the vehicle trails the reference and the position loop
         * adds ~kp * lead to catch up; keep that sum within what the VEHICLE can
         * still stop from on its own remaining distance (it came in at 3 m/s
         * behind a 2.25 m/s reference and overshot 1 m towards a tower) */
        const float d_veh = sqrtf((gx - px) * (gx - px) + (gy - py) * (gy - py));
        /* floor: a vehicle held off its goal (a wall) must not freeze the reference */
        const float d_brake = fmaxf(d_veh - mission->ref_v * FC_MISSION_STOP_LAG_S, 0.0f);
        v_cap = fminf(v_cap, fmaxf(sqrtf(2.0f * acc * d_brake) - lead, FC_MISSION_BLEND_MIN_V));
    }

    if (mission->ref_v < v_cap) {
        mission->ref_v = fminf(mission->ref_v + acc * dt, v_cap);
    } else {
        mission->ref_v = fmaxf(mission->ref_v - 2.0f * acc * dt, v_cap);
    }
    const float step = fminf(mission->ref_v * dt, d);
    const float ux = dx / d;
    const float uy = dy / d;
    mission->ref_x += ux * step;
    mission->ref_y += uy * step;
    if ((d - step) < 1e-3f) {
        mission->ref_x = gx;
        mission->ref_y = gy;
        mission->ref_v = fminf(mission->ref_v, v_end);
        *vff_x = ux * mission->ref_v;          /* still moving when v_end > 0 */
        *vff_y = uy * mission->ref_v;
        return 0.0f;
    }
    *vff_x = ux * mission->ref_v;
    *vff_y = uy * mission->ref_v;
    return d - step;
}

/* the smoothed setpoint has arrived on the (stopped) reference: fully, or near
 * enough to turn round on a waypoint that only has to be passed */
static bool smoother_settled(const fc_mission_t *mission)
{
    const fc_mission_item_t *it = &mission->items[mission->index];
    const uint32_t next = ((mission->index + 1U) < mission->count) ? it[1].cmd : FC_MISSION_NAV_LAND;
    const bool pass = (it->cmd == FC_MISSION_NAV_WAYPOINT) && !(it->p1 > 0.0f) &&
                      ((it->flags & FC_MISSION_ITEM_PAUSE_AFTER) == 0U) &&
                      ((next == FC_MISSION_NAV_WAYPOINT) || (next == FC_MISSION_NAV_RETURN_TO_LAUNCH));
    if (mission->sm_init == 0U) {
        return true;
    }
    return (hypotf(mission->sm_p[0] - mission->ref_x, mission->sm_p[1] - mission->ref_y) < (pass ? 0.3f : 0.05f)) &&
           (hypotf(mission->sm_v[0], mission->sm_v[1]) < (pass ? 0.6f : 0.1f));
}

static bool update_raw(const fc_mission_config_t *config, fc_mission_t *mission,
                       const fc_estimator_state_t *state, float dt, fc_position_setpoint_t *sp)
{
    if ((mission == NULL) || (sp == NULL) || (mission->active == 0U)) {
        return false;
    }

    const fc_mission_item_t *it = &mission->items[mission->index];
    const float px = state->pos_ned[0];
    const float py = state->pos_ned[1];
    const float alt_now = -state->pos_ned[2];

    memset(sp, 0, sizeof(*sp));

    mission->mission_t += dt;
    if (mission->paused != 0U) {
        /* PX4 Hold: stay at the reference point and altitude, wait for the GCS */
        mission->ref_v = 0.0f;
        sp->position_ned[0] = mission->ref_x;
        sp->position_ned[1] = mission->ref_y;
        sp->position_ned[2] = -mission->ref_alt;
        mission->ref_alt_prev = mission->ref_alt;
        sp->yaw_ned = 0.0f;
        return true;
    }
    mission->leg_t += dt;

    float tgt_x = 0.0f;
    float tgt_y = 0.0f;
    float tgt_alt = 0.0f;
    bool reachable_leg = false;
    bool loiter_leg = false;
    float radius = 0.0f;
    float cx = 0.0f;
    float cy = 0.0f;

    switch (it->cmd) {
    case FC_MISSION_NAV_TAKEOFF:
    case FC_MISSION_NAV_WAYPOINT:
        tgt_x = it->x;
        tgt_y = it->y;
        tgt_alt = it->z;
        reachable_leg = true;
        break;

    case FC_MISSION_NAV_RETURN_TO_LAUNCH:
        tgt_x = 0.0f;
        tgt_y = 0.0f;
        tgt_alt = mission->ref_alt;   /* keep current altitude */
        reachable_leg = true;
        break;

    case FC_MISSION_NAV_LOITER_TURNS:
    case FC_MISSION_NAV_LOITER_TIME:
        cx = it->x;
        cy = it->y;
        radius = fabsf(it->p3);
        tgt_alt = it->z;
        loiter_leg = true;
        break;

    case FC_MISSION_NAV_LAND:
        tgt_x = it->x;
        tgt_y = it->y;
        tgt_alt = config->land_alt;
        reachable_leg = true;
        break;

    default:
        return false;
    }

    bool loiter_done = false;
    bool corner_leg = false;     /* current item is a rounded detour corner */
    bool corner_done = false;
    float vx = 0.0f;
    float vy = 0.0f;
    float ax = 0.0f;
    float ay = 0.0f;

    if (loiter_leg) {
        /* PX4 convention: positive radius = clockwise seen from above (NED). */
        const float dir = (it->p3 < 0.0f) ? -1.0f : 1.0f;
        if (mission->loiter_stage == FC_MISSION_LOITER_INIT) {
            const float d_c = sqrtf((px - cx) * (px - cx) + (py - cy) * (py - cy));
            mission->loiter_dir = dir;
            mission->phi0 = atan2f(py - cy, px - cx);
            mission->loiter_t = 0.0f;
            mission->loiter_phase = 0.0f;
            /* near the centre: spiral out; otherwise fly onto the circle first */
            mission->loiter_stage = (d_c < 0.5f * radius) ? FC_MISSION_LOITER_SPIRAL
                                                          : FC_MISSION_LOITER_APPROACH;
            if (radius < 0.1f) { mission->loiter_stage = FC_MISSION_LOITER_APPROACH; }
            float w = config->loiter_omega;
            if (radius > 0.1f) {
                const float acc = fmaxf(config->acc_xy, FC_MISSION_CORNER_ACC / load_ratio(config));
                w = fminf(w, sqrtf(acc / radius));              /* v^2 / R */
                if ((config->cruise_speed > 0.1f) && ((radius * w) > config->cruise_speed)) {
                    w = config->cruise_speed / radius;          /* keep the circle at cruise speed */
                }
            }
            mission->loiter_om = w;
            /* the smoothstep peaks at 1.875 v / ramp: keep that at acc_xy. The spiral
             * also moves outwards while it turns, twice the time for that */
            const float up = 1.875f * radius * w / fmaxf(config->acc_xy, 0.05f);
            mission->loiter_ramp = fmaxf(config->loiter_ramp_s,
                (mission->loiter_stage == FC_MISSION_LOITER_SPIRAL) ? (2.0f * up) : up);
        }
        const float om = mission->loiter_om;
        const float ramp = mission->loiter_ramp;

        if (mission->loiter_stage == FC_MISSION_LOITER_APPROACH) {
            const float ex = cx + radius * cosf(mission->phi0);
            const float ey = cy + radius * sinf(mission->phi0);
            /* no faster than the circle: the vehicle stops on it anyway, and the
             * way in heads at the centre - often the obstacle orbited (it cut
             * 1 m in towards a tower from 3 m/s) */
            const float cap_save = mission->speed_cap;
            const float v_circ = fmaxf(radius * om, FC_MISSION_BLEND_MIN_V);
            mission->speed_cap = (cap_save > 0.1f) ? fminf(cap_save, v_circ) : v_circ;
            const float rem = move_ref(config, mission, ex, ey, px, py, dt, 0.0f, &vx, &vy);
            mission->speed_cap = cap_save;
            sp->position_ned[0] = mission->ref_x;
            sp->position_ned[1] = mission->ref_y;
            const float dxy = sqrtf((ex - px) * (ex - px) + (ey - py) * (ey - py));
            if ((rem < 1e-3f) && (dxy <= config->accept_xy)) {
                mission->loiter_stage = FC_MISSION_LOITER_CIRCLE;
                mission->loiter_t = 0.0f;
                mission->loiter_phase = 0.0f;
            }
        } else if (mission->loiter_stage == FC_MISSION_LOITER_CIRCLE) {
            /* constant radius, angular speed ramps 0 -> om with a smoothstep */
            const float tau = mission->loiter_t;
            float w = om;
            float wdot = 0.0f;
            float phase;
            if ((ramp > 1e-3f) && (tau < ramp)) {
                const float u = tau / ramp;
                const float u2 = u * u;
                const float u3 = u2 * u;
                const float u4 = u2 * u2;
                w = om * (10.0f * u3 - 15.0f * u4 + 6.0f * u4 * u);
                wdot = om * (30.0f * u2 - 60.0f * u3 + 30.0f * u4) / ramp;
                phase = om * ramp * (2.5f * u4 - 3.0f * u4 * u + u4 * u2);
            } else {
                phase = om * (0.5f * ((ramp > 1e-3f) ? ramp : 0.0f) +
                              (tau - ((ramp > 1e-3f) ? ramp : 0.0f)));
            }
            phase *= dir;
            const float phi = mission->phi0 + phase;
            const float c = cosf(phi);
            const float sn = sinf(phi);
            sp->position_ned[0] = cx + radius * c;
            sp->position_ned[1] = cy + radius * sn;
            vx = -dir * w * radius * sn;
            vy = dir * w * radius * c;
            ax = -w * w * radius * c - dir * wdot * radius * sn;
            ay = -w * w * radius * sn + dir * wdot * radius * c;
            mission->loiter_phase = phase;
            mission->laps_full = fabsf(phase) / FC_MISSION_TWO_PI;
            mission->loiter_t += dt;
            if (it->cmd == FC_MISSION_NAV_LOITER_TURNS) {
                loiter_done = mission->laps_full >= it->p1;
            } else {
                loiter_done = mission->loiter_t >= it->p1;
            }
        } else {
            /* SPIRAL: start at the centre, radius grows smoothly to R. */
            mission->loiter_t += dt;
            const float t_l = mission->loiter_t;
            const float phi = mission->phi0 + dir * om * t_l;
            const float c = cosf(phi);
            const float sn = sinf(phi);
            float s = 1.0f;
            if ((ramp > 1e-3f) && (t_l <= ramp)) {
                /* smoothstep S-curve: s(0)=s'(0)=s''(0)=0, s(1)=1, s'(1)=s''(1)=0.
                 * No acceleration feed-forward during the ramp; a spiral entry
                 * with a raw axial acc_ff (R*s'' ~ 6 m/s2) at t=0 tips the
                 * vehicle over. Velocity ff builds smoothly from zero. */
                const float u = t_l / ramp;
                const float u2 = u * u;
                const float u3 = u2 * u;
                s = 10.0f * u3 - 15.0f * u2 * u2 + 6.0f * u2 * u3;
                const float sd = (30.0f * u2 - 60.0f * u3 + 30.0f * u2 * u2) / ramp;
                vx = radius * (sd * c - s * dir * om * sn);
                vy = radius * (sd * sn + s * dir * om * c);
            } else {
                vx = -dir * radius * om * sn;
                vy = dir * radius * om * c;
                ax = -radius * om * om * c;
                ay = -radius * om * om * sn;
                mission->laps_full = om * (t_l - ramp) / FC_MISSION_TWO_PI;
            }
            sp->position_ned[0] = cx + radius * s * c;
            sp->position_ned[1] = cy + radius * s * sn;
            mission->loiter_phase = dir * om * t_l;
            if (it->cmd == FC_MISSION_NAV_LOITER_TURNS) {
                loiter_done = mission->laps_full >= it->p1;
            } else {
                loiter_done = (t_l > ramp) && ((t_l - ramp) >= it->p1);
            }
        }
        if (mission->loiter_stage != FC_MISSION_LOITER_APPROACH) {
            /* the next leg starts its reference where the circle left it */
            mission->ref_x = sp->position_ned[0];
            mission->ref_y = sp->position_ned[1];
        }
        mission->tgt_x = sp->position_ned[0];
        mission->tgt_y = sp->position_ned[1];

        mission->ref_alt = approach_alt(mission->ref_alt, tgt_alt,
                                        config->climb_rate, config->descend_rate, dt);
    } else {
        mission->tgt_x = tgt_x;
        mission->tgt_y = tgt_y;
        float rem;
        corner_t cg;
        /* vertical takeoff first, like PX4: the horizontal reference stays
         * until the takeoff altitude is reached. It used to move from the
         * ground: a 1 m mission flew sideways at 0.1-0.7 m, under the lidar's
         * scanning altitude, into a building (Gazebo log 19:34) */
        const bool climb_first = (it->cmd == FC_MISSION_NAV_TAKEOFF) &&
                                 (alt_now < (tgt_alt - config->alt_accept));
        if (climb_first) {
            mission->ref_v = 0.0f;
            rem = sqrtf((tgt_x - mission->ref_x) * (tgt_x - mission->ref_x) +
                        (tgt_y - mission->ref_y) * (tgt_y - mission->ref_y));
        } else if (mission->blending != 0U) {
            corner_done = blend_step(config, mission, px, py, dt, &vx, &vy);
            corner_leg = true;
            rem = 0.0f;
        } else if (corner_geom(config, mission, mission->index, mission->ref_x, mission->ref_y,
                               FC_MISSION_CORNER_AHEAD, &cg)) {
            corner_leg = true;
            rem = move_ref(config, mission, cg.p0[0], cg.p0[1], px, py, dt, cg.v, &vx, &vy);
            if (rem < 1e-3f) {
                mission->blending = 1U;     /* on the entry point: start rounding */
                mission->blend_t = 0.0f;
                mission->blend_p0[0] = mission->ref_x;
                mission->blend_p0[1] = mission->ref_y;
                mission->blend_p2[0] = cg.p2[0];
                mission->blend_p2[1] = cg.p2[1];
                mission->ref_v = fmaxf(mission->ref_v, fminf(cg.v, 0.3f));
            }
        } else {
            rem = move_ref(config, mission, tgt_x, tgt_y, px, py, dt, 0.0f, &vx, &vy);
        }
        sp->position_ned[0] = mission->ref_x;
        sp->position_ned[1] = mission->ref_y;
        const float dxy_goal = sqrtf((tgt_x - px) * (tgt_x - px) + (tgt_y - py) * (tgt_y - py));

        if (it->cmd == FC_MISSION_NAV_LAND) {
            /* PX4: fly to the land point at the current altitude, then descend;
             * never below land_alt */
            if ((rem < 1e-3f) && (dxy_goal <= config->accept_xy)) {
                mission->ref_alt -= config->descend_rate * dt;
                if (mission->ref_alt < config->land_alt) {
                    mission->ref_alt = config->land_alt;
                }
            }
        } else {
            mission->ref_alt = approach_alt(mission->ref_alt, tgt_alt,
                                            config->climb_rate, config->descend_rate, dt);
        }
    }

    sp->velocity_ned[0] = vx;
    sp->velocity_ned[1] = vy;
    sp->acceleration_ned[0] = ax;
    sp->acceleration_ned[1] = ay;

    /* vertical feed-forward keeps the climb/descent profile tight */
    if (dt > 0.0f) {
        const float vz = (mission->ref_alt - mission->ref_alt_prev) / dt;
        const float vz_clamped = fminf(fmaxf(vz, -0.8f), 0.8f);
        sp->velocity_ned[2] = -vz_clamped;
    }
    mission->ref_alt_prev = mission->ref_alt;

    sp->position_ned[2] = -mission->ref_alt;    /* NED: up is negative */
    sp->acceleration_ned[2] = 0.0f;

    /* heading: p4 (deg) if given, else hold 0 (NED north). The sim lacks a
     * reliable absolute heading source, so trailing the drifting estimate
     * would excite the yaw loop; a fixed yaw keeps the circle clean. */
    if (isfinite((double)it->p4) && !loiter_leg) {
        sp->yaw_ned = deg2rad(it->p4);
        sp->yawspeed = 0.0f;
    } else {
        sp->yaw_ned = 0.0f;
        sp->yawspeed = 0.0f;
    }

    /* --- leg completion -------------------------------------------------- */
    if (loiter_leg) {
        if (loiter_done) {
            advance(mission);
        }
    } else if (reachable_leg) {
        const float dxy = sqrtf((mission->tgt_x - px) * (mission->tgt_x - px) +
                                (mission->tgt_y - py) * (mission->tgt_y - py));
        const float ref_d = sqrtf((mission->tgt_x - mission->ref_x) * (mission->tgt_x - mission->ref_x) +
                                  (mission->tgt_y - mission->ref_y) * (mission->tgt_y - mission->ref_y));
        const float dz = fabsf(tgt_alt - alt_now);
        float accept = config->accept_xy;
        if ((it->cmd == FC_MISSION_NAV_WAYPOINT) && (it->p2 > accept)) {
            accept = it->p2;   /* MAV_CMD_NAV_WAYPOINT param2: acceptance radius */
        }
        const bool xy_ok = (dxy <= accept) && (ref_d < 1e-3f) && smoother_settled(mission);
        const bool z_ok = dz <= config->alt_accept;
        float hold_target = 0.0f;

        if (it->cmd == FC_MISSION_NAV_WAYPOINT) {
            hold_target = it->p1;
        } else if (it->cmd == FC_MISSION_NAV_RETURN_TO_LAUNCH) {
            hold_target = 0.6f;   /* settle before the LAND leg */
        }
        /* always settle briefly before moving on */
        if (hold_target < 0.1f) { hold_target = (it->cmd == FC_MISSION_NAV_WAYPOINT) ? 0.02f : 0.1f; }

        if (corner_leg) {
            /* rounded detour corner: next leg once the curve is flown,
             * keeping the reference position (on the next leg) and speed */
            if (corner_done) {
                const float v_keep = mission->ref_v;
                advance(mission);
                mission->ref_v = v_keep;
            }
        } else {
            if (xy_ok && z_ok) {
                mission->hold_t += dt;
            } else {
                mission->hold_t = 0.0f;
            }
            if (mission->hold_t >= hold_target) {
                advance(mission);
            }
        }
    }

    if (mission->active == 0U) {
        /* last leg finished: stay over the final point; after LAND keep going down
         * until the land detector stops the motors (PX4), an altitude hold just
         * above the ground can hover there for ever */
        const bool land = (mission->count > 0U) &&
            (mission->items[mission->count - 1U].cmd == FC_MISSION_NAV_LAND);
        sp->position_ned[0] = mission->ref_x;
        sp->position_ned[1] = mission->ref_y;
        sp->position_ned[2] = land ? NAN : -mission->ref_alt;
        sp->velocity_ned[0] = 0.0f;
        sp->velocity_ned[1] = 0.0f;
        sp->velocity_ned[2] = land ? config->descend_rate : 0.0f;
        sp->acceleration_ned[0] = 0.0f;
        sp->acceleration_ned[1] = 0.0f;
        sp->yaw_ned = state->yaw_rad;
    }

    return true;
}

/* Jerk-limited smoothing of the horizontal setpoint. The navigator's raw
 * reference turns instantly where a route is re-planned (and starts / stops
 * with a step in acceleration); fed straight to the position controller that
 * becomes an acceleration step, i.e. a jerk spike. Here a second-order
 * tracker follows the raw reference -- cascaded, so it stays stable when
 * the limits saturate: position error -> bounded velocity correction ->
 * acceleration (+ the raw acceleration feed-forward) -- with
 * |a| <= acc_xy + FC_MISSION_SMOOTH_ACC_MARGIN and |da/dt| <= FC_MISSION_JERK;
 * its position / velocity / acceleration become the setpoint. */
#define FC_MISSION_SMOOTH_KP         1.2f   /* position loop (1/s) */
#define FC_MISSION_SMOOTH_KV         4.0f   /* velocity loop (1/s), >= 4 * KP: no overshoot */
#define FC_MISSION_SMOOTH_VCORR      1.5f   /* max velocity correction (m/s) */
#define FC_MISSION_SMOOTH_ACC_MARGIN 1.0f   /* m/s^2 above acc_xy */
#define FC_MISSION_SMOOTH_KA         8.0f   /* acceleration filter (1/s): jerk = KA * da */
#define FC_MISSION_JERK              8.0f   /* hard jerk cap (m/s^3) */

static void smooth_xy(const fc_mission_config_t *config, fc_mission_t *mission,
                      const fc_estimator_state_t *state, float dt, fc_position_setpoint_t *sp)
{
    if ((mission->sm_init == 0U) || !(dt > 0.0f)) {
        mission->sm_init = 1U;
        for (int i = 0; i < 2; i++) {
            mission->sm_p[i] = sp->position_ned[i];
            mission->sm_v[i] = isfinite(state->vel_ned[i]) ? state->vel_ned[i] : 0.0f;
            mission->sm_a[i] = 0.0f;
        }
        return;
    }
    const uint32_t cmd = mission->items[mission->index].cmd;
    if ((cmd == FC_MISSION_NAV_LOITER_TURNS) || (cmd == FC_MISSION_NAV_LOITER_TIME)) {
        /* the circle is analytic and smooth already: pass it through. The leg
         * before ended settled on a stop point (see smoother_settled), so the
         * hand-over does not jump. */
        for (int i = 0; i < 2; i++) {
            mission->sm_p[i] = sp->position_ned[i];
            mission->sm_v[i] = sp->velocity_ned[i];
            mission->sm_a[i] = isfinite(sp->acceleration_ned[i]) ? sp->acceleration_ned[i] : 0.0f;
        }
        return;
    }
    /* the raw feed-forward (circle) always fits, with margin left to correct */
    const float affn = hypotf(isfinite(sp->acceleration_ned[0]) ? sp->acceleration_ned[0] : 0.0f,
                              isfinite(sp->acceleration_ned[1]) ? sp->acceleration_ned[1] : 0.0f);
    const float amax = fmaxf(config->acc_xy, affn) + FC_MISSION_SMOOTH_ACC_MARGIN;
    float vc[2] = { FC_MISSION_SMOOTH_KP * (sp->position_ned[0] - mission->sm_p[0]),
                    FC_MISSION_SMOOTH_KP * (sp->position_ned[1] - mission->sm_p[1]) };
    const float vcn = sqrtf(vc[0] * vc[0] + vc[1] * vc[1]);
    if (vcn > FC_MISSION_SMOOTH_VCORR) {
        vc[0] *= FC_MISSION_SMOOTH_VCORR / vcn;
        vc[1] *= FC_MISSION_SMOOTH_VCORR / vcn;
    }
    /* commanded velocity: reference + correction, never above the cruise speed */
    float vcmd[2] = { sp->velocity_ned[0] + vc[0], sp->velocity_ned[1] + vc[1] };
    const float vmax = fmaxf(item_speed(config, mission, &mission->items[mission->index]),
                             hypotf(sp->velocity_ned[0], sp->velocity_ned[1]));
    const float vcmdn = hypotf(vcmd[0], vcmd[1]);
    if (vcmdn > vmax) {
        vcmd[0] *= vmax / vcmdn;
        vcmd[1] *= vmax / vcmdn;
    }
    float ad[2];
    for (int i = 0; i < 2; i++) {
        const float aff = isfinite(sp->acceleration_ned[i]) ? sp->acceleration_ned[i] : 0.0f;
        ad[i] = aff + FC_MISSION_SMOOTH_KV * (vcmd[i] - mission->sm_v[i]);
    }
    const float an = sqrtf(ad[0] * ad[0] + ad[1] * ad[1]);
    if (an > amax) {
        ad[0] *= amax / an;
        ad[1] *= amax / an;
    }
    /* first-order acceleration filter (linear: no limit cycle), then a cap */
    float da[2] = { FC_MISSION_SMOOTH_KA * dt * (ad[0] - mission->sm_a[0]),
                    FC_MISSION_SMOOTH_KA * dt * (ad[1] - mission->sm_a[1]) };
    const float dn = sqrtf(da[0] * da[0] + da[1] * da[1]);
    const float dmax = FC_MISSION_JERK * dt;
    if (dn > dmax) {
        da[0] *= dmax / dn;
        da[1] *= dmax / dn;
    }
    for (int i = 0; i < 2; i++) {
        mission->sm_a[i] += da[i];
        mission->sm_p[i] += mission->sm_v[i] * dt + 0.5f * mission->sm_a[i] * dt * dt;
        mission->sm_v[i] += mission->sm_a[i] * dt;
    }
    /* hard clamp only at the cruise speed (constant): a lower leg or passage
     * limit is reached by braking within the acceleration / jerk limits,
     * clamping to it would step the velocity */
    const float vhard = fmaxf(config->cruise_speed, hypotf(sp->velocity_ned[0], sp->velocity_ned[1]));
    const float vn = hypotf(mission->sm_v[0], mission->sm_v[1]);
    if (vn > vhard) {
        mission->sm_v[0] *= vhard / vn;
        mission->sm_v[1] *= vhard / vn;
    }
    for (int i = 0; i < 2; i++) {
        sp->position_ned[i] = mission->sm_p[i];
        sp->velocity_ned[i] = mission->sm_v[i];
        sp->acceleration_ned[i] = mission->sm_a[i];
    }
}

bool FC_Mission_Update(const fc_mission_config_t *config, fc_mission_t *mission,
                       const fc_estimator_state_t *state, float dt, fc_position_setpoint_t *sp)
{
    /* a heavy vehicle answers its tilt commands slower: plan gentler */
    fc_mission_config_t planned = *config;
    planned.acc_xy /= load_ratio(config);
    config = &planned;
    if (!update_raw(config, mission, state, dt, sp)) {
        return false;
    }
    if (mission->active == 0U) {
        mission->sm_init = 0U;      /* finished: frozen on the ground, restart from rest */
        return true;
    }
    smooth_xy(config, mission, state, dt, sp);
    return true;
}
