/* Lidar SLAM, see fc_slam.h. */
#include "fc_slam.h"
#include "fc_mem.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

#define LO_HIT    12
#define LO_FREE   (-4)
#define LO_MAX    100
#define LO_MIN    (-100)
#define ALPHA     0.8f      /* alpha-beta filter on the matched position */
#define BETA      0.3f
#define ITERS     5
/* the map takes a scan only after this much motion since the last one it
 * took, and only with this many end points: hovering or crossing an open
 * area with a slightly wrong pose must not overwrite the map built before */
#define INSERT_MOVE_M   0.3f
#define INSERT_TURN_RAD 0.1f
#define INSERT_POINTS   80U
static float ins_n, ins_e, ins_yaw;
/* prior on the prediction (per m^2 / rad^2): along a direction the scan does
 * not constrain (a corridor of walls parallel to the motion), the match stays
 * on the prediction instead of sliding; a wall face gives ~1e3 per direction */
#define PRIOR_POS 60.0f
#define PRIOR_YAW 2.0e3f

typedef struct {
    int8_t *lo;
    uint32_t cells;
    float res;
} level_t;

FC_RAM_D2 static int8_t fine_lo[FC_SLAM_CELLS * FC_SLAM_CELLS];
FC_RAM_D2 static int8_t coarse_lo[(FC_SLAM_CELLS / 2U) * (FC_SLAM_CELLS / 2U)];
static level_t levels[2] = {
    { coarse_lo, FC_SLAM_CELLS / 2U, 2.0f * FC_SLAM_RES_M },
    { fine_lo, FC_SLAM_CELLS, FC_SLAM_RES_M },
};
static float org_n, org_e;          /* south-west corner of the maps */
static float prob_lut[256];

static float wrap_pi(float a)
{
    while (a > 3.14159265f) a -= 2.0f * 3.14159265f;
    while (a < -3.14159265f) a += 2.0f * 3.14159265f;
    return a;
}

static float prob(int8_t lo)
{
    return prob_lut[(uint8_t)lo];
}

static void lo_add(int8_t *c, int d)
{
    int v = (int)*c + d;
    *c = (int8_t)((v > LO_MAX) ? LO_MAX : ((v < LO_MIN) ? LO_MIN : v));
}

/* cell value with gradient at (n, e), bilinear over the cell centres */
static float interp(const level_t *L, float n, float e, float *dn, float *de)
{
    const float u = (n - org_n) / L->res - 0.5f;
    const float v = (e - org_e) / L->res - 0.5f;
    const int i = (int)floorf(u);
    const int j = (int)floorf(v);
    if ((i < 0) || (j < 0) || (i + 1 >= (int)L->cells) || (j + 1 >= (int)L->cells)) {
        return -1.0f;
    }
    const float du = u - (float)i;
    const float dv = v - (float)j;
    const uint32_t N = L->cells;
    const float m00 = prob(L->lo[(uint32_t)i * N + (uint32_t)j]);
    const float m10 = prob(L->lo[(uint32_t)(i + 1) * N + (uint32_t)j]);
    const float m01 = prob(L->lo[(uint32_t)i * N + (uint32_t)(j + 1)]);
    const float m11 = prob(L->lo[(uint32_t)(i + 1) * N + (uint32_t)(j + 1)]);
    *dn = ((1.0f - dv) * (m10 - m00) + dv * (m11 - m01)) / L->res;
    *de = ((1.0f - du) * (m01 - m00) + du * (m11 - m10)) / L->res;
    return (1.0f - du) * ((1.0f - dv) * m00 + dv * m01) + du * ((1.0f - dv) * m10 + dv * m11);
}

/* horizontal range and body angle of beam k; false: no usable return */
static bool beam(const float *ranges, uint32_t k, float angle0, float step, float max_range,
                 float roll, float pitch, float *r_out, float *b_out)
{
    const float r = ranges[k];
    const float b = angle0 + (float)k * step;
    /* elevation of the beam when the vehicle tilts (small angles) */
    const float elev = -pitch * cosf(b) + roll * sinf(b);
    *b_out = b;
    if (!(r > 0.0f) || (r >= max_range)) {
        *r_out = -1.0f;
        return false;
    }
    *r_out = r * cosf(elev);
    return true;
}

static void insert(const float *ranges, uint32_t count, float angle0, float step, float max_range,
                   float roll, float pitch, float n, float e, float yaw)
{
    for (uint32_t l = 0U; l < 2U; l++) {
        const level_t *L = &levels[l];
        const float st = 0.5f * L->res;
        for (uint32_t k = 0U; k < count; k++) {
            float r, b;
            const bool hit = beam(ranges, k, angle0, step, max_range, roll, pitch, &r, &b);
            const float len = hit ? r : 0.95f * max_range;
            const float cn = cosf(yaw + b);
            const float ce = sinf(yaw + b);
            int32_t last = -1;
            for (float d = 0.0f; d < len - L->res; d += st) {
                const int i = (int)floorf((n + d * cn - org_n) / L->res);
                const int j = (int)floorf((e + d * ce - org_e) / L->res);
                if ((i < 0) || (j < 0) || (i >= (int)L->cells) || (j >= (int)L->cells)) {
                    break;
                }
                const int32_t idx = i * (int32_t)L->cells + j;
                if (idx != last) {
                    lo_add(&L->lo[idx], LO_FREE);
                    last = idx;
                }
            }
            if (hit) {
                const int i = (int)floorf((n + r * cn - org_n) / L->res);
                const int j = (int)floorf((e + r * ce - org_e) / L->res);
                if ((i >= 0) && (j >= 0) && (i < (int)L->cells) && (j < (int)L->cells)) {
                    lo_add(&L->lo[i * (int32_t)L->cells + j], LO_HIT - LO_FREE);
                }
            }
        }
    }
}

/* Gauss-Newton on one level; returns the mean map value at the end points
 * (score) and the number of end points in the map */
static float match_level(const level_t *L, const float *ranges, uint32_t count, float angle0,
                         float step, float max_range, float roll, float pitch,
                         const float prior[3], float pose[3], uint32_t *points)
{
    float score = 0.0f;
    *points = 0U;
    for (int it = 0; it <= ITERS; it++) {
        float H[6] = { 0 };          /* symmetric: 00 01 02 11 12 22 */
        float g[3] = { 0 };
        float sum = 0.0f;
        uint32_t np = 0U;
        const float c = cosf(pose[2]);
        const float s = sinf(pose[2]);
        for (uint32_t k = 0U; k < count; k++) {
            float r, b;
            if (!beam(ranges, k, angle0, step, max_range, roll, pitch, &r, &b)) {
                continue;
            }
            const float x = r * cosf(b);
            const float y = r * sinf(b);
            const float pn = pose[0] + c * x - s * y;
            const float pe = pose[1] + s * x + c * y;
            float mn, me;
            const float m = interp(L, pn, pe, &mn, &me);
            if (m < 0.0f) {
                continue;
            }
            const float j2 = mn * (-s * x - c * y) + me * (c * x - s * y);
            const float f = 1.0f - m;
            H[0] += mn * mn; H[1] += mn * me; H[2] += mn * j2;
            H[3] += me * me; H[4] += me * j2; H[5] += j2 * j2;
            g[0] += mn * f; g[1] += me * f; g[2] += j2 * f;
            sum += m;
            np++;
        }
        *points = np;
        score = (np > 0U) ? (sum / (float)np) : 0.0f;
        if ((it == ITERS) || (np < FC_SLAM_MIN_POINTS)) {
            break;
        }
        g[0] += PRIOR_POS * (prior[0] - pose[0]);
        g[1] += PRIOR_POS * (prior[1] - pose[1]);
        g[2] += PRIOR_YAW * wrap_pi(prior[2] - pose[2]);
        /* 3x3 solve (Cramer) */
        const float a = H[0] + PRIOR_POS, bb = H[1], cc = H[2], d = H[3] + PRIOR_POS, e = H[4], f = H[5] + PRIOR_YAW;
        const float det = a * (d * f - e * e) - bb * (bb * f - e * cc) + cc * (bb * e - d * cc);
        if (fabsf(det) < 1e-9f) {
            break;
        }
        const float dx = (g[0] * (d * f - e * e) - bb * (g[1] * f - e * g[2]) + cc * (g[1] * e - d * g[2])) / det;
        const float dy = (a * (g[1] * f - e * g[2]) - g[0] * (bb * f - e * cc) + cc * (bb * g[2] - g[1] * cc)) / det;
        const float dt = (a * (d * g[2] - g[1] * e) - bb * (bb * g[2] - g[1] * cc) + g[0] * (bb * e - d * cc)) / det;
        const float lim = L->res;   /* no more than a cell per step */
        pose[0] += fmaxf(fminf(dx, lim), -lim);
        pose[1] += fmaxf(fminf(dy, lim), -lim);
        pose[2] = wrap_pi(pose[2] + fmaxf(fminf(dt, 0.1f), -0.1f));
    }
    return score;
}

void FC_Slam_Init(fc_slam_t *s, float n, float e, float yaw)
{
    if (s == NULL) {
        return;
    }
    memset(s, 0, sizeof(*s));
    s->n = n; s->e = e; s->yaw = yaw;
    s->pn = n; s->pe = e;
    s->yaw_est_prev = yaw;
    s->inited = 1U;
    memset(fine_lo, 0, sizeof(fine_lo));
    memset(coarse_lo, 0, sizeof(coarse_lo));
    org_n = n - 0.5f * (float)FC_SLAM_CELLS * FC_SLAM_RES_M;
    org_e = e - 0.5f * (float)FC_SLAM_CELLS * FC_SLAM_RES_M;
    for (int k = 0; k < 256; k++) {
        const float lo = (float)(int8_t)(uint8_t)k;
        prob_lut[k] = 1.0f / (1.0f + expf(-0.1f * lo));
    }
}

void FC_Slam_AccelNed(float roll, float pitch, float yaw, const float f_body[3], float acc_ne[2])
{
    const float cr = cosf(roll), sr = sinf(roll);
    const float cp = cosf(pitch), sp = sinf(pitch);
    const float cy = cosf(yaw), sy = sinf(yaw);
    /* first two rows of the ZYX body-to-NED rotation */
    acc_ne[0] = cy * cp * f_body[0] + (cy * sp * sr - sy * cr) * f_body[1] + (cy * sp * cr + sy * sr) * f_body[2];
    acc_ne[1] = sy * cp * f_body[0] + (sy * sp * sr + cy * cr) * f_body[1] + (sy * sp * cr - cy * sr) * f_body[2];
}

void FC_Slam_Propagate(fc_slam_t *s, const float acc_ne[2], float dt)
{
    if ((s == NULL) || (s->inited == 0U)) {
        return;
    }
    if (s->scans == 0U) {
        return;     /* on the pad, no map yet: integrating accelerometer noise only drifts */
    }
    if ((acc_ne != NULL) && isfinite(acc_ne[0]) && isfinite(acc_ne[1])) {
        s->pn += (s->vn + 0.5f * acc_ne[0] * dt) * dt;
        s->pe += (s->ve + 0.5f * acc_ne[1] * dt) * dt;
        s->vn += acc_ne[0] * dt;
        s->ve += acc_ne[1] * dt;
    } else {
        s->pn += s->vn * dt;
        s->pe += s->ve * dt;
    }
    if (s->since_match_s > 0.3f) {
        /* no match: do not run away on the last velocity, slow to a stop */
        const float k = expf(-dt / 0.5f);
        s->vn *= k;
        s->ve *= k;
    }
    s->since_match_s += dt;
    s->since_scan_s += dt;
}

bool FC_Slam_AddScan(fc_slam_t *s, const float *ranges, uint32_t count, float angle0_rad,
                     float step_rad, float max_range_m, float yaw_est, float roll, float pitch)
{
    if ((s == NULL) || (s->inited == 0U) || (ranges == NULL) || (count == 0U)) {
        return false;
    }
    const float T = fmaxf(s->since_scan_s, 0.02f);
    s->since_scan_s = 0.0f;
    s->scans++;
    /* heading: the estimator's (magnetometer, bounded error) is the prior,
     * not the previous match plus the turn: matched headings drift (3 deg in
     * a Gazebo minute) and a degree is 0.17 m at 10 m range; the walls may
     * still correct it a little (the magnetometer was off 2.7 deg at times) */
    float pose[3] = { s->pn, s->pe, yaw_est };
    s->yaw_est_prev = yaw_est;
    const float yaw_pred = pose[2];
    if (s->scans == 1U) {
        /* first scan: the map starts here */
        s->yaw = pose[2];
        s->pn = s->n; s->pe = s->e;
        s->vn = 0.0f; s->ve = 0.0f;
        insert(ranges, count, angle0_rad, step_rad, max_range_m, roll, pitch, s->n, s->e, s->yaw);
        ins_n = s->n; ins_e = s->e; ins_yaw = s->yaw;
        s->since_match_s = 0.0f;
        s->score = 1.0f;
        return true;
    }
    uint32_t np = 0U;
    float score = 0.0f;
    const float prior[3] = { pose[0], pose[1], pose[2] };
    for (uint32_t l = 0U; l < 2U; l++) {
        score = match_level(&levels[l], ranges, count, angle0_rad, step_rad, max_range_m,
                            roll, pitch, prior, pose, &np);
    }
    s->score = score;
    s->jump_m = hypotf(pose[0] - s->pn, pose[1] - s->pe);
    if ((np < FC_SLAM_MIN_POINTS) || (score < FC_SLAM_MIN_SCORE) || (s->jump_m > FC_SLAM_MAX_JUMP_M)) {
        s->rejected++;
        s->yaw = yaw_pred;                  /* dead reckoning on the heading */
        return false;
    }
    /* alpha-beta on the position, the map gets the matched pose */
    const float rn = pose[0] - s->pn;
    const float re = pose[1] - s->pe;
    s->pn += ALPHA * rn;
    s->pe += ALPHA * re;
    s->vn += BETA * rn / T;
    s->ve += BETA * re / T;
    s->n = pose[0];
    s->e = pose[1];
    s->yaw = pose[2];
    s->matched++;
    s->since_match_s = 0.0f;
    if ((np >= INSERT_POINTS) &&
        ((hypotf(s->n - ins_n, s->e - ins_e) >= INSERT_MOVE_M) || (fabsf(wrap_pi(s->yaw - ins_yaw)) >= INSERT_TURN_RAD))) {
        insert(ranges, count, angle0_rad, step_rad, max_range_m, roll, pitch, s->n, s->e, s->yaw);
        ins_n = s->n; ins_e = s->e; ins_yaw = s->yaw;
    }
    return true;
}

bool FC_Slam_Valid(const fc_slam_t *s)
{
    return (s != NULL) && (s->inited != 0U) && (s->since_match_s < FC_SLAM_LOST_S);
}

float FC_Slam_MapValue(float n, float e)
{
    float dn, de;
    return interp(&levels[1], n, e, &dn, &de);
}

uint32_t FC_Slam_Occupied(float *out_ne, uint32_t max_cells)
{
    uint32_t k = 0U;
    if (out_ne == NULL) {
        return 0U;
    }
    for (uint32_t i = 0U; (i < FC_SLAM_CELLS) && (k < max_cells); i++) {
        for (uint32_t j = 0U; (j < FC_SLAM_CELLS) && (k < max_cells); j++) {
            if (fine_lo[i * FC_SLAM_CELLS + j] >= 20) {
                out_ne[2U * k] = org_n + ((float)i + 0.5f) * FC_SLAM_RES_M;
                out_ne[2U * k + 1U] = org_e + ((float)j + 0.5f) * FC_SLAM_RES_M;
                k++;
            }
        }
    }
    return k;
}
