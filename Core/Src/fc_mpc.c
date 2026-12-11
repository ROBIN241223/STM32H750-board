/**
 * @file    fc_mpc.c
 * @brief   Sampling MPC fallback route search (see fc_mpc.h).
 */
#include "fc_mpc.h"
#include "fc_planner.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define W_CLEAR   2.0f     /* per step, (m below SOFT)^2 */
#define W_ACC     0.1f     /* per step, (m/s^2)^2 */
#define W_DU      1.0f     /* per segment, change of acceleration (m/s^2)^2: smooth routes */
#define W_PROG    0.3f     /* per step, m of cost-to-go */
#define W_GOAL    10.0f    /* terminal, m of cost-to-go */
#define W_VEND    0.3f     /* terminal speed (arrive able to stop) */
#define HARD_PEN  1.0e4f
#define SIGMA0    1.0f     /* initial sampling spread (m/s^2) */
#define SIGMA_MIN 0.05f
#define NDIM      (2 * FC_MPC_SEGS)

static float mean_u[NDIM];
static uint32_t rng_state = 0x1234567U;

void FC_Mpc_Reset(void)
{
    memset(mean_u, 0, sizeof(mean_u));
    rng_state = 0x1234567U;
}

static float urand(void)
{
    rng_state = rng_state * 1664525U + 1013904223U;
    return ((float)(rng_state >> 8) + 0.5f) * (1.0f / 16777216.0f);
}

static float nrand(void)
{
    const float u1 = urand();
    const float u2 = urand();
    return sqrtf(-2.0f * logf(u1)) * cosf(6.2831853f * u2);
}

typedef struct {
    float cost;
    float min_clear;
    float end_togo;
    uint32_t hard;
} rollout_t;

/* simulate the double integrator under the control sequence u; optionally
 * record the position at the end of each segment */
static rollout_t rollout(const float *u, const float p0[2], const float v0[2],
                         float *seg_pts)
{
    rollout_t r = { 0.0f, 1e9f, 0.0f, 0U };
    /* starting closer than the hard clearance (drifted in): allowed as long
     * as the trajectory does not get any closer */
    const float d0 = FC_Planner_Distance(p0[0], p0[1], NULL, NULL);
    const float hard = fminf(FC_MPC_HARD_CLEAR_M, d0 - 0.05f);
    float p[2] = { p0[0], p0[1] };
    float v[2] = { v0[0], v0[1] };
    const int per_seg = FC_MPC_STEPS / FC_MPC_SEGS;
    for (int k = 0; k < FC_MPC_STEPS; k++) {
        const int s = k / per_seg;
        float a[2] = { u[2 * s], u[2 * s + 1] };
        const float an = hypotf(a[0], a[1]);
        if (an > FC_MPC_AMAX) {
            a[0] *= FC_MPC_AMAX / an;
            a[1] *= FC_MPC_AMAX / an;
        }
        v[0] += a[0] * FC_MPC_DT;
        v[1] += a[1] * FC_MPC_DT;
        const float vn = hypotf(v[0], v[1]);
        if (vn > FC_MPC_VMAX) {
            v[0] *= FC_MPC_VMAX / vn;
            v[1] *= FC_MPC_VMAX / vn;
        }
        p[0] += v[0] * FC_MPC_DT;
        p[1] += v[1] * FC_MPC_DT;

        const float d = FC_Planner_Distance(p[0], p[1], NULL, NULL);
        r.min_clear = fminf(r.min_clear, d);
        if (d < hard) {
            r.hard = 1U;
            r.cost += HARD_PEN * (1.0f + hard - d);
        }
        if (d < FC_MPC_SOFT_CLEAR_M) {
            r.cost += W_CLEAR * (FC_MPC_SOFT_CLEAR_M - d) * (FC_MPC_SOFT_CLEAR_M - d);
        }
        float togo = FC_Planner_GoalCost(p[0], p[1]);
        if (!isfinite(togo)) {
            r.hard = 1U;
            togo = 100.0f;
            r.cost += HARD_PEN;
        }
        r.cost += W_ACC * (a[0] * a[0] + a[1] * a[1]) + W_PROG * togo;
        if (((k % per_seg) == 0) && (s > 0)) {
            const float du0 = u[2 * s] - u[2 * s - 2];
            const float du1 = u[2 * s + 1] - u[2 * s - 1];
            r.cost += W_DU * (du0 * du0 + du1 * du1);
        }
        if ((seg_pts != NULL) && (((k + 1) % per_seg) == 0)) {
            seg_pts[2 * s] = p[0];
            seg_pts[2 * s + 1] = p[1];
        }
        if (k == (FC_MPC_STEPS - 1)) {
            r.end_togo = togo;
            r.cost += W_GOAL * togo + W_VEND * hypotf(v[0], v[1]);
        }
    }
    return r;
}

/* Guide: fly down the cost-to-go at FC_MPC_VMAX, pushed to the middle of a
 * passage by the clearance gradient; its per-segment mean acceleration seeds
 * the optimiser (random sequences rarely thread a passage two cells wide). */
static void guide_controls(const float p0[2], const float v0[2], float *u)
{
    float p[2] = { p0[0], p0[1] };
    float v[2] = { v0[0], v0[1] };
    const int per_seg = FC_MPC_STEPS / FC_MPC_SEGS;
    const float h = 0.25f;
    for (int s = 0; s < FC_MPC_SEGS; s++) {
        float acc[2] = { 0.0f, 0.0f };
        for (int k = 0; k < per_seg; k++) {
            float gn = FC_Planner_GoalCost(p[0] - h, p[1]) - FC_Planner_GoalCost(p[0] + h, p[1]);
            float ge = FC_Planner_GoalCost(p[0], p[1] - h) - FC_Planner_GoalCost(p[0], p[1] + h);
            if (!isfinite(gn)) { gn = 0.0f; }
            if (!isfinite(ge)) { ge = 0.0f; }
            const float gl = hypotf(gn, ge);
            float dn[2] = { 0.0f, 0.0f };
            if (gl > 1e-4f) { dn[0] = gn / gl; dn[1] = ge / gl; }
            float cn;
            float ce;
            const float d = FC_Planner_Distance(p[0], p[1], &cn, &ce);
            const float push = (d < FC_MPC_SOFT_CLEAR_M) ? 1.5f * (FC_MPC_SOFT_CLEAR_M - d) : 0.0f;
            float vd[2] = { FC_MPC_VMAX * dn[0] + push * cn, FC_MPC_VMAX * dn[1] + push * ce };
            const float vdn = hypotf(vd[0], vd[1]);
            if (vdn > FC_MPC_VMAX) { vd[0] *= FC_MPC_VMAX / vdn; vd[1] *= FC_MPC_VMAX / vdn; }
            float a[2] = { 2.0f * (vd[0] - v[0]), 2.0f * (vd[1] - v[1]) };
            const float an = hypotf(a[0], a[1]);
            if (an > FC_MPC_AMAX) { a[0] *= FC_MPC_AMAX / an; a[1] *= FC_MPC_AMAX / an; }
            v[0] += a[0] * FC_MPC_DT;
            v[1] += a[1] * FC_MPC_DT;
            p[0] += v[0] * FC_MPC_DT;
            p[1] += v[1] * FC_MPC_DT;
            acc[0] += a[0];
            acc[1] += a[1];
        }
        u[2 * s] = acc[0] / (float)per_seg;
        u[2 * s + 1] = acc[1] / (float)per_seg;
    }
}

int FC_Mpc_Plan(const float pos_ne[2], const float vel_ne[2], float goal_n, float goal_e,
                float *out_ne, int max_pts, float *min_clear_m)
{
    if ((pos_ne == NULL) || (vel_ne == NULL) || (out_ne == NULL) || (max_pts < 1)) {
        return 0;
    }
    if (!FC_Planner_GoalField(goal_n, goal_e, FC_MPC_HARD_CLEAR_M)) {
        return 0;
    }
    const float togo0 = FC_Planner_GoalCost(pos_ne[0], pos_ne[1]);

    /* warm start: the previous solution shifted by one segment (the MPC is
     * re-solved about once per segment) */
    float mean[NDIM];
    for (int i = 0; i < NDIM - 2; i++) {
        mean[i] = mean_u[i + 2];
    }
    mean[NDIM - 2] = mean_u[NDIM - 2];
    mean[NDIM - 1] = mean_u[NDIM - 1];
    float guide[NDIM];
    guide_controls(pos_ne, vel_ne, guide);
    const rollout_t rw = rollout(mean, pos_ne, vel_ne, NULL);
    const rollout_t rg = rollout(guide, pos_ne, vel_ne, NULL);
    if (rg.cost < rw.cost) {
        memcpy(mean, guide, sizeof(mean));    /* start the search around the guide */
    }
    float sigma[NDIM];
    for (int i = 0; i < NDIM; i++) {
        sigma[i] = SIGMA0 * 0.5f;
    }

    static float samples[FC_MPC_SAMPLES][NDIM];
    static float costs[FC_MPC_SAMPLES];
    float best_u[NDIM];
    rollout_t best = { 1e30f, 0.0f, 0.0f, 1U };
    memcpy(best_u, mean, sizeof(best_u));

    for (int it = 0; it < FC_MPC_ITERS; it++) {
        for (int s = 0; s < FC_MPC_SAMPLES; s++) {
            for (int i = 0; i < NDIM; i++) {
                /* sample 0 is the mean itself, sample 1 brakes to a stop */
                float x;
                if (s == 0) {
                    x = mean[i];
                } else if ((s == 1) && (it == 0)) {
                    x = 0.0f;
                } else if (s == 2) {
                    x = guide[i];
                } else {
                    x = mean[i] + sigma[i] * nrand();
                }
                samples[s][i] = fmaxf(-FC_MPC_AMAX, fminf(FC_MPC_AMAX, x));
            }
            if ((s == 1) && (it == 0)) {
                samples[s][0] = -vel_ne[0] / 1.0f;
                samples[s][1] = -vel_ne[1] / 1.0f;
            }
            const rollout_t r = rollout(samples[s], pos_ne, vel_ne, NULL);
            costs[s] = r.cost;
            if (r.cost < best.cost) {
                best = r;
                memcpy(best_u, samples[s], sizeof(best_u));
            }
        }
        /* elites: the FC_MPC_ELITES lowest costs (partial selection) */
        int elite[FC_MPC_ELITES];
        for (int e = 0; e < FC_MPC_ELITES; e++) {
            int bi = -1;
            for (int s = 0; s < FC_MPC_SAMPLES; s++) {
                if ((bi < 0) || (costs[s] < costs[bi])) {
                    bi = s;
                }
            }
            elite[e] = bi;
            costs[bi] = 1e30f;
        }
        for (int i = 0; i < NDIM; i++) {
            float m = 0.0f;
            for (int e = 0; e < FC_MPC_ELITES; e++) {
                m += samples[elite[e]][i];
            }
            m /= (float)FC_MPC_ELITES;
            float var = 0.0f;
            for (int e = 0; e < FC_MPC_ELITES; e++) {
                const float dv = samples[elite[e]][i] - m;
                var += dv * dv;
            }
            mean[i] = m;
            sigma[i] = fmaxf(SIGMA_MIN, sqrtf(var / (float)FC_MPC_ELITES));
        }
    }
    memcpy(mean_u, best_u, sizeof(mean_u));

    float pts[2 * FC_MPC_SEGS];
    const rollout_t r = rollout(best_u, pos_ne, vel_ne, pts);
    if (min_clear_m != NULL) {
        *min_clear_m = r.min_clear;
    }
    const float dgoal = hypotf(pts[2 * FC_MPC_SEGS - 2] - goal_n, pts[2 * FC_MPC_SEGS - 1] - goal_e);
    const bool progress = (r.end_togo < (togo0 - 0.5f)) || (dgoal < 1.0f) ||
                          ((togo0 < 1.0f) && (r.end_togo < 1.0f));
    if ((r.hard != 0U) || !progress) {
        return 0;
    }
    /* route points: one per second, dropping those that barely move */
    int n = 0;
    float ln = pos_ne[0];
    float le = pos_ne[1];
    for (int s = 0; (s < FC_MPC_SEGS) && (n < max_pts); s++) {
        const float pn = pts[2 * s];
        const float pe = pts[2 * s + 1];
        if (hypotf(pn - goal_n, pe - goal_e) < 1.0f) {
            /* the trajectory reaches the goal: end the route on it, do not
             * fly past it (the goal item follows) */
            out_ne[2 * n] = goal_n;
            out_ne[2 * n + 1] = goal_e;
            n++;
            break;
        }
        if ((hypotf(pn - ln, pe - le) < 0.3f) && (s < (FC_MPC_SEGS - 1))) {
            continue;
        }
        out_ne[2 * n] = pn;
        out_ne[2 * n + 1] = pe;
        ln = pn;
        le = pe;
        n++;
    }
    return n;
}
