#include "fc_adapt.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define TWO_PI_A      6.2831853f
#define RLS_HP_TAU    0.5f      /* s, slower than this is disturbance, not inertia */
#define RLS_P0        0.05f     /* trust in the starting k, 1/(rad/s^2)^2 */
#define RLS_P_VALID   0.002f    /* enough excitation collected */

static float clampf_a(float v, float lo, float hi)
{
    return fminf(fmaxf(v, lo), hi);
}

void FC_Adapt_ConfigDefault(fc_adapt_t *a)
{
    if (a == NULL) {
        return;
    }
    memset(a, 0, sizeof(*a));
    /* the simulated x500 (2 kg, J 0.0217/0.0217/0.040 kg m^2); FC_Param_Apply overrides */
    a->g0[0] = 200.0f;
    a->g0[1] = 200.0f;
    a->g0[2] = 16.0f;
    a->j[0] = 0.0217f;
    a->j[1] = 0.0217f;
    a->j[2] = 0.040f;
    a->motor_tau_s = 0.02f;
    a->lpf_hz = 20.0f;
    a->dob_hz = 1.0f;
    a->dob_lim = 0.15f;
    FC_Adapt_Reset(a);
}

void FC_Adapt_Reset(fc_adapt_t *a)
{
    if (a == NULL) {
        return;
    }
    a->init = 0U;
    for (uint32_t i = 0U; i < 3U; i++) {
        a->k[i] = 1.0f;
        a->k_rls[i] = 1.0f;
        a->p[i] = RLS_P0;
        a->rls_valid[i] = 0U;
        a->d[i] = 0.0f;
    }
}

bool FC_Adapt_TakeIntegrator(fc_adapt_t *a, float rate_int[3])
{
    const bool take = (a != NULL) && (a->init != 0U) && ((a->dob_en != 0U) || (a->indi_en != 0U));
    if (take && (rate_int != NULL)) {
        for (uint32_t i = 0U; i < 3U; i++) {
            a->d[i] -= rate_int[i] / a->k[i];   /* same torque as before, no bump */
            rate_int[i] = 0.0f;
        }
    }
    return take;
}

/* one axis: identify k from the parts of torque and acceleration that change */
static void rls_axis(fc_adapt_t *a, uint32_t i, float dt)
{
    const float b = 1.0f - expf(-dt / RLS_HP_TAU);
    const float um = a->g0[i] * a->u_f[i];
    const float wd = a->wd_f[i] + a->c_f[i];
    a->um_slow[i] += b * (um - a->um_slow[i]);
    a->wd_slow[i] += b * (wd - a->wd_slow[i]);
    const float x = um - a->um_slow[i];
    const float y = wd - a->wd_slow[i];
    if (fabsf(x) < FC_ADAPT_EXCITE) {
        return;                         /* only noise: nothing to learn */
    }
    const float lambda = expf(-dt / FC_ADAPT_RLS_FORGET);
    const float gain = a->p[i] * x / (lambda + x * a->p[i] * x);
    a->k_rls[i] = clampf_a(a->k_rls[i] + gain * (y - a->k_rls[i] * x), FC_ADAPT_K_MIN, FC_ADAPT_K_MAX);
    a->p[i] = fminf((1.0f - gain * x) * a->p[i] / lambda, RLS_P0);
    if (a->p[i] < RLS_P_VALID) {
        a->rls_valid[i] = 1U;
    }
}

void FC_Adapt_Update(fc_adapt_t *a, const float torque_pid[3], const float gyro[3],
                     const float u_applied[3], float mass_ratio, float dt,
                     bool in_air, float torque[3])
{
    float c[3];
    float k_sched = 1.0f;

    if ((a == NULL) || (torque_pid == NULL) || (gyro == NULL) || (u_applied == NULL) || (torque == NULL)) {
        return;
    }
    if (in_air && (a->gs_slope > 0.0f) && isfinite(mass_ratio)) {
        k_sched = clampf_a(1.0f / fmaxf(1.0f + a->gs_slope * (mass_ratio - 1.0f), 0.01f),
                           FC_ADAPT_K_MIN, FC_ADAPT_K_MAX);
    }
    /* J^-1 (w x J w) */
    c[0] = (a->j[2] - a->j[1]) / a->j[0] * gyro[1] * gyro[2];
    c[1] = (a->j[0] - a->j[2]) / a->j[1] * gyro[2] * gyro[0];
    c[2] = (a->j[1] - a->j[0]) / a->j[2] * gyro[0] * gyro[1];

    if (!in_air || !(dt > 0.0f)) {
        FC_Adapt_Reset(a);
    } else if (a->init == 0U) {
        for (uint32_t i = 0U; i < 3U; i++) {
            a->u_act[i] = a->u_f1[i] = a->u_f[i] = u_applied[i];
            a->w_f[i] = gyro[i];
            a->wd_f[i] = 0.0f;
            a->c_f1[i] = a->c_f[i] = c[i];
            a->um_slow[i] = a->g0[i] * u_applied[i];
            a->wd_slow[i] = c[i];
        }
        a->init = 1U;
    } else {
        const float f = 1.0f - expf(-TWO_PI_A * a->lpf_hz * dt);
        const float m = 1.0f - expf(-dt / fmaxf(a->motor_tau_s, 1.0e-4f));
        for (uint32_t i = 0U; i < 3U; i++) {
            const float w_old = a->w_f[i];
            a->u_act[i] += m * (u_applied[i] - a->u_act[i]);
            a->w_f[i] += f * (gyro[i] - a->w_f[i]);
            a->u_f1[i] += f * (a->u_act[i] - a->u_f1[i]);
            a->c_f1[i] += f * (c[i] - a->c_f1[i]);
            a->wd_f[i] += f * ((a->w_f[i] - w_old) / dt - a->wd_f[i]);
            a->u_f[i] += f * (a->u_f1[i] - a->u_f[i]);
            a->c_f[i] += f * (a->c_f1[i] - a->c_f[i]);
            if (a->rls_en != 0U) {
                rls_axis(a, i, dt);
            }
        }
    }

    for (uint32_t i = 0U; i < 3U; i++) {
        if (a->rls_valid[i] == 0U) {
            a->k_rls[i] = k_sched;
        }
        a->k[i] = a->k_rls[i];
        const float g = a->k[i] * a->g0[i];
        if (a->init != 0U) {
            const float d = (a->wd_f[i] + a->c_f[i]) / g - a->u_f[i];
            if (a->indi_en != 0U) {
                a->d[i] = clampf_a(d, -FC_ADAPT_INDI_LIM, FC_ADAPT_INDI_LIM);
            } else if (a->dob_en != 0U) {
                a->d[i] += (1.0f - expf(-TWO_PI_A * a->dob_hz * dt)) *
                           (clampf_a(d, -a->dob_lim, a->dob_lim) - a->d[i]);
            }
        }
        float out = torque_pid[i] / a->k[i] - a->d[i];
        if (a->coriolis_en != 0U) {
            out += c[i] / g;
        }
        torque[i] = isfinite(out) ? out : torque_pid[i];
    }
}

float FC_Battery_Scale(float *v_filt, float v, float v_nom, float dt)
{
    if ((v_filt == NULL) || !(v_nom > 0.0f) || !(v > 0.6f * v_nom) || !(v < 1.3f * v_nom)) {
        return 1.0f;
    }
    if (!(*v_filt > 0.0f)) {
        *v_filt = v;
    }
    *v_filt += (1.0f - expf(-dt)) * (v - *v_filt);      /* 1 s: sag, not PWM ripple */
    return (v_nom / *v_filt) * (v_nom / *v_filt);
}
