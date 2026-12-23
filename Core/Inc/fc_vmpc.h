/* Horizontal velocity MPC: replaces the velocity P/D of fc_position when enabled.
 *
 * Per axis, relative to the reference (p_ref, v_ref, a_ref):
 *     e' = ed,  ed' = a - a_ref,  a' = (u - a) / tau          (tau: tilt response)
 * and it minimises over FC_VMPC_N steps
 *     (ed + kp e)^2 + r (u - a_ref)^2 + rd (u_k - u_{k-1})^2,   |u| <= acc_max.
 * ed + kp e = 0 is the velocity the position P loop asks for, so speed limits and
 * the obstacle layer, which act on that velocity, keep their meaning.
 * Not fc_mpc.c, which searches obstacle routes. */
#ifndef FC_VMPC_H
#define FC_VMPC_H

#include <stdint.h>

#define FC_VMPC_N   15
#define FC_VMPC_DT  0.08f       /* s, horizon 1.2 s */

typedef struct {
    float kp;
    float tau;
    float h[FC_VMPC_N][FC_VMPC_N];  /* Hessian */
    float s[FC_VMPC_N];             /* response of ed + kp e to a unit u in step 0 */
    float step;                     /* 1 / largest eigenvalue bound */
    float u[2][FC_VMPC_N];          /* warm start */
    float a[2];                     /* model acceleration */
    float a_ref[2];                 /* last reference acceleration ... */
    float j_ref[2];                 /* ... and its slope: tilt ahead of the lag */
    uint32_t init;
} fc_vmpc_t;

#ifdef __cplusplus
extern "C" {
#endif

void FC_Vmpc_Init(fc_vmpc_t *m, float kp, float tau);
/* e = p - p_ref, ed = v - v_ref, a_ref: north/east. acc: acceleration command.
 * bias: added to acc by the caller (integrator); |acc + bias| <= acc_max. */
void FC_Vmpc_Update(fc_vmpc_t *m, const float e[2], const float ed[2], const float a_ref[2],
                    const float bias[2], float acc_max, float dt, float acc[2]);

#ifdef __cplusplus
}
#endif

#endif
