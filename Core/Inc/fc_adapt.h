/* Load-adaptive layer between the rate PID and the mixer.
 *
 * One model per body axis, in the mixer's torque unit u (-1..1):
 *     w_dot = k * g0 * u_act + d - J^-1 (w x J w),     u_act = u through the motor lag
 * g0 is the measured gain of the empty vehicle (rad/s^2 per unit torque) and
 * k = J_empty / J its change with the payload. From this one model:
 *   - gain scheduling: k from the weighed mass (gs_slope), or
 *   - RLS: k identified in flight, used instead of the schedule once excited;
 *   - DOB: the disturbance torque (shifted CoG r x mg, wind) through a low-pass
 *     and a clamp, cancelled on top of the PID;
 *   - INDI: the same observer without low-pass or clamp: the PID output becomes
 *     an angular acceleration demand and the measured one closes the loop.
 *     It replaces the DOB (both would cancel the same torque twice);
 *   - coriolis: w x (J w) feed-forward.
 * The torque is delayed by the motor lag and filtered exactly like the gyro
 * derivative, so both sides of the model have the same phase.
 *
 * g0, j and motor_tau_s belong to the airframe: measure them (GZ_SYSID in the
 * simulator, a torque doublet log on the real vehicle) before enabling DOB, INDI
 * or RLS. A g0 three times too small makes INDI unstable. */
#ifndef FC_ADAPT_H
#define FC_ADAPT_H

#include <stdbool.h>
#include <stdint.h>

#define FC_ADAPT_K_MIN      0.3f    /* k clamp: J up to 3.3x the empty vehicle's */
#define FC_ADAPT_K_MAX      1.5f
#define FC_ADAPT_RLS_FORGET 4.0f    /* s, RLS memory (excited time only) */
#define FC_ADAPT_EXCITE     1.0f    /* rad/s^2, model acceleration below this teaches nothing */
#define FC_ADAPT_INDI_LIM   0.6f    /* largest torque INDI may add to the PID's */

typedef struct {
    /* airframe */
    float g0[3];
    float j[3];             /* principal inertias, only their ratios matter */
    float motor_tau_s;
    float lpf_hz;           /* gyro derivative / torque filter, two poles */
    /* functions */
    float gs_slope;         /* dJ/J per dm/m: J = J0 (1 + gs_slope (m/m0 - 1)), 0 = off */
    float dob_hz;
    float dob_lim;
    uint32_t dob_en;
    uint32_t rls_en;
    uint32_t indi_en;
    uint32_t coriolis_en;
    /* state */
    float u_act[3];
    float w_f[3];
    float wd_f[3];
    float u_f1[3];
    float u_f[3];
    float c_f1[3];
    float c_f[3];
    float wd_slow[3];
    float um_slow[3];
    float k_rls[3];
    float p[3];
    float k[3];             /* the k in use */
    float d[3];             /* disturbance torque being cancelled */
    uint32_t rls_valid[3];
    uint32_t init;
} fc_adapt_t;

#ifdef __cplusplus
extern "C" {
#endif

void FC_Adapt_ConfigDefault(fc_adapt_t *a);
void FC_Adapt_Reset(fc_adapt_t *a);     /* on the ground: forget the last load */
/* torque_pid: rate PID output. u_applied: the torque the mixer really delivered
 * last cycle (after saturation). mass_ratio: m/m0 from FC_Hover. in_air: learn and
 * observe. torque: what to send to the mixer. */
void FC_Adapt_Update(fc_adapt_t *a, const float torque_pid[3], const float gyro[3],
                     const float u_applied[3], float mass_ratio, float dt,
                     bool in_air, float torque[3]);
/* DOB and INDI hold the steady torque. True: freeze the PID integrator; what it had
 * learnt moves to the observer here, frozen it would be a rate error for the PID. */
bool FC_Adapt_TakeIntegrator(fc_adapt_t *a, float rate_int[3]);

/* Battery sag: thrust at a given command goes with V^2. Returns the factor for
 * thrust and torque commands; 1 when off (v_nom <= 0) or the reading is not a
 * plausible battery. v_filt keeps the filtered voltage (start it at 0). */
float FC_Battery_Scale(float *v_filt, float v, float v_nom, float dt);

#ifdef __cplusplus
}
#endif

#endif
