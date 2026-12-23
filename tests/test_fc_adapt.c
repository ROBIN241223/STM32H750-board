/* Load-adaptive control on a simulated rate plant: 500 Hz loop, motor lag, true
 * inertia, disturbance torque, gyroscopic coupling, gyro noise. */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "fc_adapt.h"
#include "fc_vmpc.h"
#include "fc_position.h"
#include "fc_rate.h"

#define DT 0.002f
#define NEAR(a, b, tol) (fabsf((a) - (b)) <= (tol))

typedef struct {
    float w[3], act[3];
    float k;            /* J0 / J */
    float d[3];         /* disturbance, torque units of the empty vehicle */
    float noise;
} plant_t;

static uint32_t rng = 7U;
static float rnd(void)
{
    rng = rng * 1664525U + 1013904223U;
    return (float)(rng >> 8) / 8388608.0f - 1.0f;
}

static void coriolis(const fc_adapt_t *a, const float w[3], float c[3])
{
    c[0] = (a->j[2] - a->j[1]) / a->j[0] * w[1] * w[2];
    c[1] = (a->j[0] - a->j[2]) / a->j[1] * w[2] * w[0];
    c[2] = (a->j[1] - a->j[0]) / a->j[2] * w[0] * w[1];
}

static void plant_step(plant_t *p, const fc_adapt_t *a, const float u[3], float meas[3])
{
    float c[3];
    coriolis(a, p->w, c);
    for (int i = 0; i < 3; i++) {
        p->act[i] += (1.0f - expf(-DT / a->motor_tau_s)) * (u[i] - p->act[i]);
        p->w[i] += DT * (p->k * a->g0[i] * (p->act[i] + p->d[i]) - c[i]);
        meas[i] = p->w[i] + p->noise * rnd();
    }
}

typedef struct { float iae, peak, tv; } score_t;

/* Gazebo regression: the PID integrator had learnt the off-centre load before the
 * observer took over; frozen at that value it left a rate error, 5 deg of tilt */
static void test_dob_takes_over_from_the_integrator(void)
{
    fc_adapt_t a;
    fc_rate_config_t r;
    plant_t p;
    float angle = 0.0f, u[3] = { -0.08f, 0, 0 }, meas[3] = { 0 }, peak = 0.0f;
    FC_Adapt_ConfigDefault(&a);
    a.dob_en = 1U;
    FC_RateControl_ConfigDefault(&r);
    for (int i = 0; i < 3; i++) {
        r.gain_rate_k[i] = 0.402f; r.gain_rate_p[i] = 0.24f; r.gain_rate_i[i] = 0.04f; r.gain_rate_d[i] = 0.0f;
    }
    memset(&p, 0, sizeof(p));
    p.k = 1.0f; p.d[0] = 0.08f; p.act[0] = -0.08f;
    r.rate_int[0] = -0.08f;
    for (int n = 0; n < 3000; n++) {
        const float rate_sp[3] = { -4.0f * angle, 0.0f, 0.0f };
        float tq[3], out[3];
        assert(FC_RateControl_Update(&r, rate_sp, meas, DT, FC_Adapt_TakeIntegrator(&a, r.rate_int), tq));
        FC_Adapt_Update(&a, tq, meas, u, 1.0f, DT, true, out);
        for (int i = 0; i < 3; i++) u[i] = fminf(fmaxf(out[i], -1.0f), 1.0f);
        plant_step(&p, &a, u, meas);
        angle += DT * p.w[0];
        peak = fmaxf(peak, fabsf(angle));
    }
    printf("hand-over: angle %.4f rad, peak %.3f, integrator %.4f\n", angle, peak, r.rate_int[0]);
    assert(fabsf(angle) < 0.01f && fabsf(r.rate_int[0]) < 0.005f && peak < 0.02f);
}

/* attitude hold (P) + rate PID + adapt on roll; disturbance steps in at 1 s */
static score_t fly(fc_adapt_t *a, float k, float dist, float sp_amp)
{
    fc_rate_config_t r;
    plant_t p;
    score_t s = { 0.0f, 0.0f, 0.0f };
    float angle = 0.0f, u[3] = { 0 }, meas[3] = { 0 }, last = 0.0f;
    memset(&p, 0, sizeof(p));
    p.k = k; p.noise = 0.01f;
    FC_RateControl_ConfigDefault(&r);
    for (int i = 0; i < 3; i++) {          /* the simulator's tune */
        r.gain_rate_k[i] = 0.402f; r.gain_rate_p[i] = 0.24f; r.gain_rate_i[i] = 0.04f; r.gain_rate_d[i] = 0.0f;
    }
    FC_Adapt_Reset(a);
    for (int n = 0; n < 4000; n++) {
        const float t = n * DT;
        const float sp = sp_amp * ((fmodf(t, 2.0f) < 1.0f) ? 1.0f : -1.0f);
        float rate_sp[3] = { 4.0f * (sp - angle), 0.0f, 0.0f }, tq[3], out[3];
        p.d[0] = (t > 1.0f) ? dist : 0.0f;
        assert(FC_RateControl_Update(&r, rate_sp, meas, DT, FC_Adapt_TakeIntegrator(a, r.rate_int), tq));
        FC_Adapt_Update(a, tq, meas, u, 1.0f, DT, true, out);
        for (int i = 0; i < 3; i++) u[i] = fminf(fmaxf(out[i], -1.0f), 1.0f);
        plant_step(&p, a, u, meas);
        angle += DT * p.w[0];
        if (t > 1.0f && sp_amp == 0.0f) {
            s.iae += fabsf(angle) * DT;
            s.peak = fmaxf(s.peak, fabsf(angle));
        }
        s.tv += fabsf(u[0] - last);
        last = u[0];
    }
    assert(isfinite(angle) && fabsf(angle) < 1.0f);
    return s;
}

static void test_off_is_transparent(void)
{
    fc_adapt_t a;
    FC_Adapt_ConfigDefault(&a);
    assert(!a.dob_en && !a.rls_en && !a.indi_en && !a.coriolis_en && a.gs_slope == 0.0f);
    const float tq[3] = { 0.1f, -0.2f, 0.05f }, w[3] = { 1, 2, 3 }, u[3] = { 0.3f, 0, 0 };
    float out[3];
    for (int i = 0; i < 50; i++) FC_Adapt_Update(&a, tq, w, u, 1.4f, DT, true, out);
    for (int i = 0; i < 3; i++) assert(out[i] == tq[i]);
}

static void test_dob_cancels_cog_offset(void)
{
    fc_adapt_t a;
    FC_Adapt_ConfigDefault(&a);
    const score_t pid = fly(&a, 1.0f, 0.08f, 0.0f);
    a.dob_en = 1U;
    const score_t dob = fly(&a, 1.0f, 0.08f, 0.0f);
    assert(NEAR(a.d[0], 0.08f, 0.01f));
    assert(dob.iae < 0.35f * pid.iae);
    assert(dob.peak < pid.peak);
    /* never more than its clamp */
    (void)fly(&a, 1.0f, 0.3f, 0.0f);
    assert(fabsf(a.d[0]) <= a.dob_lim + 1e-6f);
    printf("dob: IAE %.4f -> %.4f rad s, peak %.3f -> %.3f rad\n", pid.iae, dob.iae, pid.peak, dob.peak);
}

static void test_indi_rejects_faster_than_dob(void)
{
    fc_adapt_t a;
    FC_Adapt_ConfigDefault(&a);
    a.dob_en = 1U;
    const score_t dob = fly(&a, 1.0f, 0.08f, 0.0f);
    a.indi_en = 1U;
    const score_t indi = fly(&a, 1.0f, 0.08f, 0.0f);
    assert(indi.peak < dob.peak);
    assert(indi.iae < dob.iae);
    (void)fly(&a, 0.5f, 0.08f, 0.2f);      /* twice the inertia, k unknown: still stable */
    (void)fly(&a, 1.4f, 0.08f, 0.2f);
    printf("indi: IAE %.4f, peak %.3f rad (dob %.4f, %.3f)\n", indi.iae, indi.peak, dob.iae, dob.peak);
}

static void test_rls_finds_inertia(void)
{
    const float ks[3] = { 0.5f, 0.75f, 1.2f };
    for (int n = 0; n < 3; n++) {
        fc_adapt_t a;
        FC_Adapt_ConfigDefault(&a);
        a.rls_en = 1U;
        (void)fly(&a, ks[n], 0.05f, 0.2f);     /* maneuvering, with a constant disturbance */
        assert(a.rls_valid[0]);
        assert(NEAR(a.k[0], ks[n], 0.1f * ks[n]));
        printf("rls: k %.2f -> %.3f\n", ks[n], a.k[0]);
        /* quiet axis: nothing learned, however long the noise lasts */
        assert(!a.rls_valid[2] && a.k[2] == 1.0f);
    }
    /* impossible inertia stays inside the clamp */
    fc_adapt_t a;
    FC_Adapt_ConfigDefault(&a);
    a.rls_en = 1U;
    (void)fly(&a, 0.15f, 0.0f, 0.2f);
    assert(a.k[0] >= FC_ADAPT_K_MIN);
}

static void test_rls_hover_does_not_drift(void)
{
    fc_adapt_t a;
    FC_Adapt_ConfigDefault(&a);
    a.rls_en = 1U;
    for (int n = 0; n < 8; n++) {
        fc_adapt_t b = a;
        (void)fly(&b, 1.0f, 0.0f, 0.0f);
        assert(NEAR(b.k[0], 1.0f, 0.1f));
    }
}

static void test_gain_schedule(void)
{
    fc_adapt_t a;
    FC_Adapt_ConfigDefault(&a);
    a.gs_slope = 1.5f;
    const float tq[3] = { 0.1f, 0.1f, 0.1f }, w[3] = { 0 }, u[3] = { 0 };
    float out[3];
    FC_Adapt_Update(&a, tq, w, u, 1.4f, DT, true, out);
    assert(NEAR(out[0], 0.1f * 1.6f, 1e-4f));           /* J = 1.6 J0 -> 1.6x torque */
    FC_Adapt_Update(&a, tq, w, u, 1.0f, DT, true, out);
    assert(NEAR(out[0], 0.1f, 1e-5f));
    FC_Adapt_Update(&a, tq, w, u, 50.0f, DT, true, out);
    assert(NEAR(out[0], 0.1f / FC_ADAPT_K_MIN, 1e-3f));
}

static void test_coriolis_feedforward(void)
{
    /* only the feed-forward drives the plant: the rates must stay constant */
    for (int en = 0; en < 2; en++) {
        fc_adapt_t a;
        plant_t p;
        FC_Adapt_ConfigDefault(&a);
        a.j[0] = 0.02f; a.j[1] = 0.03f; a.j[2] = 0.05f;
        a.motor_tau_s = 0.001f;
        a.coriolis_en = (uint32_t)en;
        memset(&p, 0, sizeof(p));
        p.k = 1.0f; p.w[0] = 1.0f; p.w[1] = 1.0f; p.w[2] = 2.0f;
        const float zero[3] = { 0 };
        float meas[3] = { 1.0f, 1.0f, 2.0f }, u[3] = { 0 };
        for (int n = 0; n < 250; n++) {
            FC_Adapt_Update(&a, zero, meas, u, 1.0f, DT, true, u);
            plant_step(&p, &a, u, meas);
        }
        const float drift = fabsf(p.w[0] - 1.0f) + fabsf(p.w[1] - 1.0f) + fabsf(p.w[2] - 2.0f);
        assert(en ? (drift < 0.05f) : (drift > 0.5f));
    }
}

static void test_coriolis_and_dob_do_not_add_up(void)
{
    /* the observer knows about the feed-forward: d stays at the real disturbance (0) */
    fc_adapt_t a;
    plant_t p;
    FC_Adapt_ConfigDefault(&a);
    a.coriolis_en = 1U; a.dob_en = 1U;
    memset(&p, 0, sizeof(p));
    p.k = 1.0f;
    float meas[3] = { 0 }, u[3] = { 0 };
    for (int n = 0; n < 2000; n++) {
        const float sp[3] = { 2.0f, 0.0f, 3.0f };
        float tq[3], out[3];
        for (int i = 0; i < 3; i++) tq[i] = 0.1f * (sp[i] - meas[i]);
        FC_Adapt_Update(&a, tq, meas, u, 1.0f, DT, true, out);
        memcpy(u, out, sizeof(u));
        plant_step(&p, &a, u, meas);
    }
    for (int i = 0; i < 3; i++) assert(fabsf(a.d[i]) < 0.005f);
}

static void test_ground_learns_nothing(void)
{
    fc_adapt_t a;
    FC_Adapt_ConfigDefault(&a);
    a.dob_en = a.rls_en = 1U;
    a.gs_slope = 1.0f;
    const float w[3] = { 0 }, u[3] = { 0.2f, 0.2f, 0.2f };     /* torque, but the ground holds it */
    float out[3];
    for (int n = 0; n < 2000; n++) FC_Adapt_Update(&a, u, w, u, 1.2f, DT, false, out);
    for (int i = 0; i < 3; i++) assert(a.d[i] == 0.0f && a.k[i] == 1.0f && out[i] == u[i]);
}

static void test_battery_scale(void)
{
    float vf = 0.0f, s = 0.0f;
    for (int n = 0; n < 5000; n++) s = FC_Battery_Scale(&vf, 14.4f, 16.0f, DT);
    assert(NEAR(s, (16.0f / 14.4f) * (16.0f / 14.4f), 1e-3f));
    vf = 0.0f;
    assert(FC_Battery_Scale(&vf, 14.4f, 0.0f, DT) == 1.0f);          /* off */
    assert(FC_Battery_Scale(&vf, 0.3f, 16.0f, DT) == 1.0f);          /* not connected */
    assert(FC_Battery_Scale(&vf, NAN, 16.0f, DT) == 1.0f);
    assert(FC_Battery_Scale(&vf, 40.0f, 16.0f, DT) == 1.0f);
}

static void test_drag_feedforward(void)
{
    fc_position_config_t cfg;
    fc_estimator_state_t st;
    fc_position_setpoint_t sp;
    fc_position_out_t out;
    FC_Position_ConfigDefault(&cfg);
    assert(cfg.drag_lin == 0.0f && cfg.drag_quad == 0.0f);
    cfg.drag_lin = 0.1f; cfg.drag_quad = 0.02f;
    memset(&st, 0, sizeof(st));
    memset(&sp, 0, sizeof(sp));
    st.q_w = 1.0f;
    sp.velocity_ned[0] = st.vel_ned[0] = 6.0f;
    sp.velocity_ned[1] = st.vel_ned[1] = -8.0f;        /* on the reference at 10 m/s */
    sp.position_ned[0] = sp.position_ned[1] = NAN;
    assert(FC_Position_Update(&cfg, &st, &sp, DT, &out));
    assert(NEAR(out.acc_sp_ned[0], 0.1f * 6.0f + 0.02f * 10.0f * 6.0f, 1e-3f));
    assert(NEAR(out.acc_sp_ned[1], -(0.1f * 8.0f + 0.02f * 10.0f * 8.0f), 1e-3f));
}

/* Gazebo regression: a second of saturated braking wound the integrator up; the vehicle
 * then crossed the held point at 4 m/s with almost no braking and hit a pole. */
static float hold_overshoot(float tilt_tau, float bias)
{
    fc_position_config_t c;
    fc_estimator_state_t st;
    fc_position_setpoint_t sp;
    fc_position_out_t out;
    FC_Position_ConfigDefault(&c);
    c.tilt_tau_s = tilt_tau;
    memset(&st, 0, sizeof(st));
    memset(&sp, 0, sizeof(sp));
    st.q_w = 1.0f;
    st.pos_valid = 1U;
    st.vel_ned[0] = 4.0f;
    st.vel_ned[1] = 3.0f;
    c.vel_int[0] = c.vel_int[1] = -bias;    /* learnt: an off-centre load, wind */
    float a[2] = { 0 }, over = 0.0f, hold = 0.0f;
    for (int n = 0; n < 6000; n++) {
        if (n < 1000) {                 /* the obstacle layer: velocity only, back the way it came */
            memcpy(sp.position_ned, st.pos_ned, sizeof(sp.position_ned));
            sp.velocity_ned[0] = -4.4f;
            sp.velocity_ned[1] = 0.0f;
        } else if (n == 1000) {         /* then hold a point it can just stop at */
            sp.velocity_ned[0] = 0.0f;
            sp.position_ned[0] = hold = st.pos_ned[0] - ((bias < 0.0f) ? 8.0f : 2.0f);
            sp.position_ned[1] = st.pos_ned[1];
        }
        assert(FC_Position_Update(&c, &st, &sp, DT, &out));
        assert(hypotf(out.acc_sp_ned[0], out.acc_sp_ned[1]) <= c.lim_acc_h + 1e-3f);
        for (int i = 0; i < 2; i++) {
            a[i] += DT / 0.2f * (out.acc_sp_ned[i] - a[i]);
            st.vel_ned[i] += DT * (a[i] + bias - 0.1f * st.vel_ned[i]);
            st.pos_ned[i] += DT * st.vel_ned[i];
        }
        if (n > 1000) over = fmaxf(over, hold - st.pos_ned[0]);
    }
    assert(fabsf(st.pos_ned[0] - hold) < 0.3f);
    return over;
}

/* 90 deg turn at 3 m/s with the mission's acceleration and jerk limits, the vehicle
 * tilting with a lag: how far it is carried off the path */
static float turn_drift(float tilt_tau, float plant_tau)
{
    fc_position_config_t c;
    fc_estimator_state_t st;
    fc_position_setpoint_t sp;
    fc_position_out_t out;
    float a[2] = { 0 }, lat = 0.0f, course = 0.0f, worst = 0.0f;
    FC_Position_ConfigDefault(&c);
    c.tilt_tau_s = tilt_tau;
    memset(&st, 0, sizeof(st));
    memset(&sp, 0, sizeof(sp));
    st.q_w = 1.0f;
    st.pos_valid = 1U;
    st.vel_ned[0] = 3.0f;
    for (int n = 0; n < 3000; n++) {
        const float left = 1.5707963f - course;      /* still to turn; the ramp out takes lat^2 / (2 jerk v) */
        const float want = (n > 500 && left > lat * lat / (2.0f * 8.0f * 3.0f)) ? 2.5f : 0.0f;
        lat += fmaxf(-8.0f * DT, fminf(8.0f * DT, want - lat));
        course += lat / 3.0f * DT;
        sp.velocity_ned[0] = 3.0f * cosf(course);
        sp.velocity_ned[1] = 3.0f * sinf(course);
        sp.acceleration_ned[0] = -lat * sinf(course);
        sp.acceleration_ned[1] = lat * cosf(course);
        for (int i = 0; i < 2; i++) sp.position_ned[i] += DT * sp.velocity_ned[i];
        assert(FC_Position_Update(&c, &st, &sp, DT, &out));
        for (int i = 0; i < 2; i++) {
            a[i] += DT / plant_tau * (out.acc_sp_ned[i] - a[i]);
            st.vel_ned[i] += DT * a[i];
            st.pos_ned[i] += DT * st.vel_ned[i];
        }
        worst = fmaxf(worst, hypotf(st.pos_ned[0] - sp.position_ned[0], st.pos_ned[1] - sp.position_ned[1]));
    }
    return worst;
}
static void test_turn_is_not_carried_wide(void)
{
    const float pid = turn_drift(0.0f, 0.25f), mpc = turn_drift(0.25f, 0.25f);
    const float slow = turn_drift(0.25f, 0.35f), fast = turn_drift(0.25f, 0.15f);
    printf("turn: carried off the path pid %.3f m, mpc %.3f m (tilt 40%% slower %.3f, faster %.3f)\n", pid, mpc, slow, fast);
    assert(mpc < 0.05f && slow < 0.6f * pid && fast < 0.6f * pid);
}
static void test_no_windup_at_the_acceleration_limit(void)
{
    for (float bias = -1.5f; bias < 2.0f; bias += 1.5f) {
        const float pid = hold_overshoot(0.0f, bias), mpc = hold_overshoot(0.25f, bias);
        printf("windup, bias %+.1f m/s2: overshoot pid %.2f m, mpc %.2f m\n", bias, pid, mpc);
        assert(mpc < 1.2f);
        assert((bias < 0.0f) || (pid < 1.2f));   /* the P law does not plan its braking distance */
    }
}

static void test_vmpc(void)
{
    fc_vmpc_t m;
    /* on the reference: exactly the reference acceleration */
    FC_Vmpc_Init(&m, 0.95f, 0.2f);
    const float z[2] = { 0, 0 };
    float ar[2] = { 0.7f, -0.4f }, acc[2];
    m.a[0] = ar[0]; m.a[1] = ar[1];
    for (int i = 0; i < 200; i++) FC_Vmpc_Update(&m, z, z, ar, z, 3.0f, DT, acc);
    assert(NEAR(acc[0], 0.7f, 0.02f) && NEAR(acc[1], -0.4f, 0.02f));

    /* 6 m step with a lagging tilt: limit respected, settles, little overshoot */
    FC_Vmpc_Init(&m, 0.95f, 0.2f);
    float p = -6.0f, v = 0.0f, a = 0.0f, over = 0.0f, peak = 0.0f;
    ar[0] = ar[1] = 0.0f;
    for (int n = 0; n < 5000; n++) {
        const float e[2] = { p, 0 }, ed[2] = { v, 0 };
        FC_Vmpc_Update(&m, e, ed, ar, z, 3.0f, DT, acc);
        assert(fabsf(acc[0]) <= 3.0f + 1e-4f && fabsf(acc[1]) < 1e-4f);
        peak = fmaxf(peak, fabsf(acc[0]));
        a += DT / 0.2f * (acc[0] - a);
        v += DT * a;
        p += DT * v;
        over = fmaxf(over, p);
    }
    printf("vmpc: overshoot %.3f m, peak acc %.2f, rest %.4f m\n", over, peak, p);
    assert(peak > 2.9f);                /* the constraint was active */
    assert(over < 0.15f && fabsf(p) < 0.03f && fabsf(v) < 0.02f);
}

int main(void)
{
    test_off_is_transparent();
    test_dob_cancels_cog_offset();
    test_dob_takes_over_from_the_integrator();
    test_indi_rejects_faster_than_dob();
    test_rls_finds_inertia();
    test_rls_hover_does_not_drift();
    test_gain_schedule();
    test_coriolis_feedforward();
    test_coriolis_and_dob_do_not_add_up();
    test_ground_learns_nothing();
    test_battery_scale();
    test_drag_feedforward();
    test_vmpc();
    test_no_windup_at_the_acceleration_limit();
    test_turn_is_not_carried_wide();
    printf("ALL ADAPT TESTS PASSED\n");
    return 0;
}
