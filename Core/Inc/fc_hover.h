/* Hover thrust (mass) estimator - PX4 mc_hover_thrust_estimator style.
 *
 * One-state Kalman filter on the normalized collective thrust that holds the
 * vehicle in hover, T_h (proportional to its mass):
 *     a_up = g * (T_up / T_h - 1)
 * a_up is the vertical acceleration (up positive, from the derivative of the
 * vertical velocity) and T_up the vertical part of the commanded thrust, both
 * low-pass filtered the same way so the motor lag does not bias the estimate.
 * Use: the position controller's hover_thrust. Its loops output m/s^2 and
 * thrust = acc * T_h / g, so the acceleration feed-forward and the velocity
 * gains follow the mass through T_h; mass = m0 * T_h / T_h0. The rate loop is
 * not scheduled: it depends on the inertia J, which a payload changes by an
 * unknown amount (none at the centre of mass). */
#ifndef FC_HOVER_H
#define FC_HOVER_H

#include <stdbool.h>

#define FC_HOVER_MIN        0.1f
#define FC_HOVER_MAX        0.9f
#define FC_HOVER_LPF_HZ     2.0f    /* acceleration / thrust filter */
#define FC_HOVER_Q          1.3e-5f /* process noise (T_h^2 / s): (0.0036)^2, PX4 HTE_HT_NOISE */
#define FC_HOVER_R          1.0f    /* measurement noise of a_up ((m/s^2)^2) */
#define FC_HOVER_GATE       3.0f    /* innovation gate (sigma) */
#define FC_HOVER_VALID_STD  0.02f   /* "weighed": std below this */
#define FC_HOVER_RAMP       0.1f    /* takeoff search: hover thrust rise per s on the ground */

typedef struct {
    float hover;        /* estimated hover thrust T_h */
    float var;          /* its variance */
    float hover0;       /* nominal hover thrust (mass ratio = hover / hover0) */
    float acc_f;        /* filtered vertical acceleration (m/s^2, up) */
    float thr_f;        /* filtered vertical thrust */
    float vz_prev;
    float innov;        /* last innovation (m/s^2) */
    unsigned int init;  /* 0: no previous sample */
    unsigned int valid; /* 1: converged (std below FC_HOVER_VALID_STD) */
} fc_hover_t;

void FC_Hover_Init(fc_hover_t *h, float hover0);
/* thrust_up: vertical component of the normalized collective (0..1);
 * vz_up: vertical velocity (m/s, up positive); in_air: false on the ground
 * (no update: the ground carries part of the weight) */
void FC_Hover_Update(fc_hover_t *h, float thrust_up, float vz_up, float dt, bool in_air);
/* takeoff commanded, below the in-air height and not climbing (vz < 0.1 m/s): a vehicle heavier than hover0
 * cannot lift (the climb-rate limit caps the thrust above hover), so raise the
 * hover thrust until it does; the filter refines it in the air */
void FC_Hover_TakeoffSearch(fc_hover_t *h, float dt);
/* hover thrust for the position controller */
float FC_Hover_Thrust(const fc_hover_t *h);

#endif
