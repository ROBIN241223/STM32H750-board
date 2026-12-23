#include "fc_vmpc.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define W_U     0.01f   /* (u - a_ref)^2 */
#define W_DU    0.05f   /* (u_k - u_{k-1})^2, u_{-1} = the present acceleration */
#define ITER    15      /* per call; warm-started, so it keeps converging between calls */

/* one step of the relative model: x = [e, ed, a - a_ref] */
static float model_step(const fc_vmpc_t *m, float x[3], float w)
{
    const float al = expf(-FC_VMPC_DT / m->tau);
    x[2] = al * x[2] + (1.0f - al) * w;
    x[1] += FC_VMPC_DT * x[2];
    x[0] += FC_VMPC_DT * x[1];
    return x[1] + m->kp * x[0];
}

void FC_Vmpc_Init(fc_vmpc_t *m, float kp, float tau)
{
    if (m == NULL) {
        return;
    }
    memset(m, 0, sizeof(*m));
    m->kp = kp;
    m->tau = fmaxf(tau, 0.01f);
    float x[3] = { 0.0f, 0.0f, 0.0f };
    for (int i = 0; i < FC_VMPC_N; i++) {
        m->s[i] = model_step(m, x, (i == 0) ? 1.0f : 0.0f);
    }
    float bound = 0.0f;
    for (int i = 0; i < FC_VMPC_N; i++) {
        float row = 0.0f;
        for (int j = 0; j < FC_VMPC_N; j++) {
            float h = 0.0f;
            for (int k = (i > j) ? i : j; k < FC_VMPC_N; k++) {
                h += m->s[k - i] * m->s[k - j];
            }
            if (i == j) {
                h += W_U + ((i < FC_VMPC_N - 1) ? 2.0f : 1.0f) * W_DU;
            } else if ((i - j == 1) || (j - i == 1)) {
                h -= W_DU;
            }
            m->h[i][j] = h;
            row += fabsf(h);
        }
        bound = fmaxf(bound, row);
    }
    m->step = 1.0f / bound;
    m->init = 1U;
}

void FC_Vmpc_Update(fc_vmpc_t *m, const float e[2], const float ed[2], const float a_ref[2],
                    float acc_max, float dt, float acc[2])
{
    if ((m == NULL) || (e == NULL) || (ed == NULL) || (a_ref == NULL) || (acc == NULL) || (m->init == 0U)) {
        return;
    }
    for (int ax = 0; ax < 2; ax++) {
        /* w = u - a_ref, warm start in u so that it survives a moving reference */
        float w[FC_VMPC_N], y[FC_VMPC_N], q[FC_VMPC_N], free_y[FC_VMPC_N];
        const float lo = -acc_max - a_ref[ax];
        const float hi = acc_max - a_ref[ax];
        float x[3] = { e[ax], ed[ax], m->a[ax] - a_ref[ax] };
        const float w_prev = x[2];
        for (int k = 0; k < FC_VMPC_N; k++) {
            free_y[k] = model_step(m, x, 0.0f);
        }
        for (int i = 0; i < FC_VMPC_N; i++) {
            q[i] = (i == 0) ? -W_DU * w_prev : 0.0f;
            for (int k = i; k < FC_VMPC_N; k++) {
                q[i] += m->s[k - i] * free_y[k];
            }
            w[i] = y[i] = fminf(fmaxf(m->u[ax][i] - a_ref[ax], lo), hi);
        }
        /* accelerated projected gradient on 1/2 w'Hw + q'w, lo <= w <= hi */
        float t = 1.0f;
        for (int it = 0; it < ITER; it++) {
            const float t2 = 0.5f * (1.0f + sqrtf(1.0f + 4.0f * t * t));
            const float beta = (t - 1.0f) / t2;
            float next[FC_VMPC_N];
            for (int i = 0; i < FC_VMPC_N; i++) {
                float g = q[i];
                for (int j = 0; j < FC_VMPC_N; j++) {
                    g += m->h[i][j] * y[j];
                }
                next[i] = fminf(fmaxf(y[i] - m->step * g, lo), hi);
            }
            for (int i = 0; i < FC_VMPC_N; i++) {
                y[i] = next[i] + beta * (next[i] - w[i]);
                w[i] = next[i];
            }
            t = t2;
        }
        for (int i = 0; i < FC_VMPC_N; i++) {
            m->u[ax][i] = w[i] + a_ref[ax];
        }
        acc[ax] = m->u[ax][0];
        if (!isfinite(acc[ax])) {
            memset(m->u, 0, sizeof(m->u));
            m->a[ax] = 0.0f;
            acc[ax] = 0.0f;
        }
        m->a[ax] += (1.0f - expf(-dt / m->tau)) * (acc[ax] - m->a[ax]);
    }
}
