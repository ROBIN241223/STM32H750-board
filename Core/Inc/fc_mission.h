/**
 * @file    fc_mission.h
 * @brief   MAVLink-style NAV_* mission navigator (flight side).
 *
 * The navigator consumes a sequence of NAV_* commands (the same list a GCS
 * uploads as a MAVLink mission) and computes the desired trajectory setpoint
 * (position + velocity/acceleration feed-forward) every control cycle, exactly
 * like PX4 navigator -> vehicle_trajectory_setpoint.  The position controller
 * (fc_position) simply tracks the setpoint.
 *
 * Items are appended through FC_Mission_Append() over whatever transport the
 * system exposes (MAVLink MISSION_ITEM in the field, the simulator binding in
 * the SITL harness).  All mission coordinates are NED offsets (east/north) from
 * the takeoff pad; the altitude field z is positive UP (m).
 */
#ifndef FC_MISSION_H
#define FC_MISSION_H

#include <stdbool.h>
#include <stdint.h>
#include "fc_estimator.h"
#include "fc_position.h"


#define FC_MISSION_MAX_ITEMS 32U
#define FC_MISSION_NAV_WAYPOINT      16
#define FC_MISSION_NAV_LOITER_TURNS  18
#define FC_MISSION_NAV_LOITER_TIME   19
#define FC_MISSION_NAV_RETURN_TO_LAUNCH 20
#define FC_MISSION_NAV_LAND          21
#define FC_MISSION_NAV_TAKEOFF       22

/* fc_mission_item_t.flags */
#define FC_MISSION_ITEM_DETOUR       1U  /* inserted onboard by the avoidance planner */
#define FC_MISSION_ITEM_PAUSE_AFTER  2U  /* hold and wait for a GCS decision when reached */
#define FC_MISSION_ITEM_SLOW         4U  /* fly this leg at FC_MISSION_SLOW_SPEED at most */
#define FC_MISSION_ITEM_LEVEL        8U  /* (with DETOUR) above the next mission point at the
                                           avoidance flight level: kept by re-plans, which
                                           route to it, and left straight down/up */
#define FC_MISSION_SLOW_SPEED        1.0f /* m/s, MPC routes through tight passages */
#define FC_MISSION_BLEND_MAX_M       4.0f /* longest rounding of a detour corner (m along each leg) */
#define FC_MISSION_CORNER_CLEAR_M    0.85f /* the rounding keeps this to mapped cell centres (= FC_MPC_HARD_CLEAR_M) */

#define FC_MISSION_FLYBY_M           0.6f /* waypoints are passed this close (acceptance radius 0.8 m - tracking) */

typedef struct {
    /* NAV_WAYPOINT: p1=hold(s) p2=accept(m) p4=yaw(deg);
     *   with DETOUR p3 = route clearance near the point (m, 0 = unknown)
     * NAV_LOITER_TURNS: p1=#laps p2=heading_req p3=radius(m)
     * NAV_LOITER_TIME: p1=seconds p3=radius(m)
     * NAV_TAKEOFF: p4=yaw(deg); NAV_LAND: p3=abort-alt (unused)
     * p4=NAN means "keep current heading". */
    uint32_t cmd;
    float p1;
    float p2;
    float p3;
    float p4;
    float x;   /* NED north offset from home (m) == pos_ned[0] */
    float y;   /* NED east offset from home (m)  == pos_ned[1] */
    float z;   /* altitude, positive UP (m) */
    uint32_t flags; /* FC_MISSION_ITEM_* */
    float cut;      /* set by the avoidance: round this waypoint, passing it at this
                     * distance (m), the way on is known. 0 = stop on it */
} fc_mission_item_t;

typedef struct {
    float loiter_omega;    /* angular rate while circling (rad/s) */
    float loiter_ramp_s;   /* seconds to spiral from 0 to full radius */
    float accept_xy;       /* horizontal acceptance radius (m) */
    float alt_accept;      /* vertical acceptance window (m) */
    float climb_rate;      /* max altitude climb (m/s, up) */
    float descend_rate;    /* max altitude descend (m/s, down) */
    float land_alt;        /* altitude where LAND phase finishes (m, up) */
    float cruise_speed;    /* MPC_XY_CRUISE: horizontal mission speed (m/s) */
    float acc_xy;          /* horizontal accel of the reference point (m/s^2) */
    float load_ratio;      /* mass / empty mass: above 1 brakes and corners gentler (0 = unknown) */
} fc_mission_config_t;

typedef struct {
    fc_mission_item_t items[FC_MISSION_MAX_ITEMS];
    uint32_t count;
    uint32_t index;        /* current item */
    uint32_t active;       /* 1 while navigating */
    float mission_t;       /* seconds since FC_Mission_Start */
    float leg_t;           /* seconds in the current leg */
    float hold_t;          /* seconds inside the acceptance radius */
    float ref_alt;         /* commanded altitude (m, up) */
    float tgt_x;           /* current point-leg target (NED east) */
    float tgt_y;           /* current point-leg target (NED north) */
    float phi0;            /* loiter entry phase angle (rad) */
    float laps_full;       /* completed full laps on the circle */
    float ref_alt_prev;
    float ref_x;           /* moving horizontal reference (carrot), NED north */
    float ref_y;           /* moving horizontal reference (carrot), NED east */
    float ref_v;           /* current speed of the reference along the leg (m/s) */
    uint32_t loiter_stage; /* 0 init, 1 fly onto circle, 2 on circle, 3 spiral from centre */
    float loiter_dir;      /* +1 clockwise (radius > 0), -1 counter-clockwise */
    float loiter_phase;    /* phase angle travelled on the circle (rad, signed) */
    float loiter_t;        /* seconds on the circle */
    float loiter_om;       /* angular rate and ramp time of this circle, fixed on entry: the */
    float loiter_ramp;     /* path is a function of time, changing them would make it jump */
    uint32_t paused;       /* 1: hold at the reference, do not advance */
    uint32_t revision;     /* incremented on every onboard change of items[] */
    float leg_start_x;     /* where the current (non-detour) leg began, NED north */
    float leg_start_y;     /* NED east */
    uint32_t blending;     /* 1 while the reference rounds a detour corner */
    float blend_t;         /* Bezier parameter of the corner, 0..1 */
    float blend_p0[2];     /* corner entry on the incoming leg (N, E) */
    float blend_p2[2];     /* corner exit on the outgoing leg (N, E) */
    uint32_t sm_init;      /* 1 once the horizontal smoother tracks the reference */
    float sm_p[2];         /* smoothed horizontal setpoint: position (N, E) */
    float sm_v[2];         /* velocity */
    float sm_a[2];         /* acceleration */
    float speed_cap;       /* horizontal speed limit set by the avoidance (m/s, 0 = none) */
} fc_mission_t;

#ifdef __cplusplus
extern "C" {
#endif

void FC_Mission_ConfigDefault(fc_mission_config_t *config);
void FC_Mission_Init(fc_mission_t *mission);
bool FC_Mission_Append(fc_mission_t *mission, uint32_t cmd, float p1, float p2,
                       float p3, float p4, float x, float y, float z);
void FC_Mission_Reset(fc_mission_t *mission);
/* Without an obstacle map: round the plain waypoints (no hold time, level flight on
 * to another waypoint or home) instead of stopping on them. With one, fc_avoid decides. */
void FC_Mission_RoundWaypoints(fc_mission_t *mission);
bool FC_Mission_Start(fc_mission_t *mission, const fc_estimator_state_t *state);
bool FC_Mission_Active(const fc_mission_t *mission);
uint32_t FC_Mission_Index(const fc_mission_t *mission);
uint32_t FC_Mission_Count(const fc_mission_t *mission);
/* Onboard edits (avoidance re-planning). Each bumps mission->revision. */
bool FC_Mission_Insert(fc_mission_t *mission, uint32_t index, const fc_mission_item_t *item);
void FC_Mission_Remove(fc_mission_t *mission, uint32_t index);
void FC_Mission_Truncate(fc_mission_t *mission, uint32_t count);
void FC_Mission_Pause(fc_mission_t *mission, bool paused);
/* restart the current leg (after its item was replaced) */
void FC_Mission_RestartLeg(fc_mission_t *mission);
bool FC_Mission_Update(const fc_mission_config_t *config, fc_mission_t *mission,
                       const fc_estimator_state_t *state, float dt, fc_position_setpoint_t *sp);

#ifdef __cplusplus
}
#endif

#endif