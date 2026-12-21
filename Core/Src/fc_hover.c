#include "fc_hover.h"

#include <math.h>
#include <stddef.h>

#define G 9.80665f

void FC_Hover_Init(fc_hover_t *h, float hover0)
{
    if (h == NULL) {
        return;
    }
    h->hover0 = fminf(fmaxf(hover0, FC_HOVER_MIN), FC_HOVER_MAX);
    h->hover = h->hover0;
    h->var = 0.1f * 0.1f;           /* PX4 HTE_HT_ERR_INIT 0.1 */
    h->acc_f = 0.0f;
    h->thr_f = h->hover0;
    h->vz_prev = 0.0f;
    h->innov = 0.0f;
    h->init = 0U;
    h->valid = 0U;
}

void FC_Hover_Update(fc_hover_t *h, float thrust_up, float vz_up, float dt, bool in_air)
{
    if ((h == NULL) || !(dt > 0.0f) || !isfinite(thrust_up) || !isfinite(vz_up)) {
        return;
    }
    if (h->init == 0U) {
        h->vz_prev = vz_up;
        h->thr_f = thrust_up;
        h->acc_f = 0.0f;
        h->init = 1U;
        return;
    }
    /* same first-order filter on both signals: the thrust that made the
     * acceleration is compared with it */
    const float a = 1.0f - expf(-2.0f * 3.14159265f * FC_HOVER_LPF_HZ * dt);
    const float acc = (vz_up - h->vz_prev) / dt;
    h->vz_prev = vz_up;
    h->acc_f += a * (acc - h->acc_f);
    h->thr_f += a * (thrust_up - h->thr_f);
    if (!in_air || (h->thr_f < 0.05f)) {
        return;
    }

    h->var += FC_HOVER_Q * dt;
    /* a = g (T / T_h - 1): H = d a / d T_h = -g T / T_h^2 */
    const float th = h->hover;
    const float pred = G * (h->thr_f / th - 1.0f);
    const float H = -G * h->thr_f / (th * th);
    const float S = H * H * h->var + FC_HOVER_R;
    const float y = h->acc_f - pred;
    h->innov = y;
    if ((y * y) > (FC_HOVER_GATE * FC_HOVER_GATE * S)) {
        return;                     /* a bump, a gust, the ground effect: not the mass */
    }
    const float K = h->var * H / S;
    h->hover = fminf(fmaxf(th + K * y, FC_HOVER_MIN), FC_HOVER_MAX);
    h->var = fmaxf((1.0f - K * H) * h->var, 1e-8f);
    if (sqrtf(h->var) < FC_HOVER_VALID_STD) {
        h->valid = 1U;
    }
}

void FC_Hover_TakeoffSearch(fc_hover_t *h, float dt)
{
    if ((h != NULL) && (dt > 0.0f)) {
        h->hover = fminf(h->hover + FC_HOVER_RAMP * dt, FC_HOVER_MAX);
    }
}

float FC_Hover_Thrust(const fc_hover_t *h)
{
    return (h != NULL) ? h->hover : 0.5f;
}
