/**
 * @file    fc_planner.c
 * @brief   Onboard occupancy grid + Hybrid A* planner (see fc_planner.h).
 */
#include "fc_planner.h"
#include "fc_mem.h"

#include <math.h>
#include <string.h>

#define N FC_PLANNER_N
#define CELLS (N * N)
#define OCC_HIT 3U       /* evidence added by a return in the cell */
#define OCC_MAX 12U
#define OCC_THR 5U       /* >= -> occupied: two returns, a lone noisy return is not an obstacle */
#define INFL_MAX_R 8     /* max inflation radius in cells */

static uint8_t occ[CELLS];          /* evidence per cell */
static uint8_t infl[CELLS];         /* number of occupied cells within the inflation disc */
static uint8_t dist_dm[CELLS];     /* distance to the nearest occupied cell, 0.1 m (chamfer) */
static bool dist_dirty = true;
static uint8_t held[(CELLS + 7) / 8]; /* cells seen while holding: rays through them do not clear them */
static bool hold_mode;
static uint8_t held_passed[(CELLS + 7) / 8]; /* held cells a ray has passed through */
static uint32_t held_passes;        /* number of those cells since the last Clear */
static uint16_t h2d[CELLS];         /* grid distance to the goal (10 per cell), Dijkstra */
FC_RAM_D2 static uint16_t closed_hdg[CELLS];  /* Hybrid A*: one closed bit per heading bin */
FC_RAM_DTCM static uint32_t heap[CELLS];        /* (key << 16) | index, min-heap (shared by both searches) */
static uint32_t heap_n;
static float origin_n;              /* north of cell (0,0) corner */
static float origin_e;
static int infl_r;
static uint32_t occupied_cells;

static int cell_of(float n, float e, int *i, int *j)
{
    *i = (int)floorf((n - origin_n) / FC_PLANNER_RES_M);
    *j = (int)floorf((e - origin_e) / FC_PLANNER_RES_M);
    return (*i >= 0) && (*i < N) && (*j >= 0) && (*j < N);
}

static void inflate(int i, int j, int delta)
{
    for (int di = -infl_r; di <= infl_r; di++) {
        for (int dj = -infl_r; dj <= infl_r; dj++) {
            if ((di * di + dj * dj) > (infl_r * infl_r)) { continue; }
            const int a = i + di;
            const int b = j + dj;
            if ((a < 0) || (a >= N) || (b < 0) || (b >= N)) { continue; }
            uint8_t *c = &infl[a * N + b];
            if (delta > 0) {
                if (*c < 255U) { (*c)++; }
            } else if (*c > 0U) {
                (*c)--;
            }
        }
    }
}

static void set_evidence(int i, int j, int delta)
{
    uint8_t *c = &occ[i * N + j];
    const bool was = *c >= OCC_THR;
    int v = (int)*c + delta;
    if (v < 0) { v = 0; }
    if (v > (int)OCC_MAX) { v = (int)OCC_MAX; }
    *c = (uint8_t)v;
    const bool is = *c >= OCC_THR;
    if (is && !was) {
        inflate(i, j, +1);
        occupied_cells++;
        dist_dirty = true;
    } else if (!is && was) {
        inflate(i, j, -1);
        occupied_cells--;
        dist_dirty = true;
    }
}

void FC_Planner_Init(float center_n, float center_e, float inflate_m)
{
    memset(occ, 0, sizeof(occ));
    memset(held, 0, sizeof(held));
    memset(held_passed, 0, sizeof(held_passed));
    held_passes = 0U;
    hold_mode = false;
    memset(infl, 0, sizeof(infl));
    occupied_cells = 0U;
    dist_dirty = true;
    origin_n = center_n - 0.5f * (float)N * FC_PLANNER_RES_M;
    origin_e = center_e - 0.5f * (float)N * FC_PLANNER_RES_M;
    infl_r = (int)ceilf(inflate_m / FC_PLANNER_RES_M);
    if (infl_r < 1) { infl_r = 1; }
    if (infl_r > INFL_MAX_R) { infl_r = INFL_MAX_R; }
}

void FC_Planner_Clear(void)
{
    memset(occ, 0, sizeof(occ));
    memset(held, 0, sizeof(held));
    memset(held_passed, 0, sizeof(held_passed));
    held_passes = 0U;
    memset(infl, 0, sizeof(infl));
    occupied_cells = 0U;
    dist_dirty = true;
}

void FC_Planner_SetHold(bool on)
{
    hold_mode = on;
}

uint32_t FC_Planner_HeldPasses(void)
{
    return held_passes;
}

float FC_Planner_GetInflation(void)
{
    return (float)infl_r * FC_PLANNER_RES_M;
}

void FC_Planner_SetInflation(float inflate_m)
{
    int r = (int)ceilf(inflate_m / FC_PLANNER_RES_M);
    if (r < 1) { r = 1; }
    if (r > INFL_MAX_R) { r = INFL_MAX_R; }
    if (r == infl_r) {
        return;
    }
    infl_r = r;
    memset(infl, 0, sizeof(infl));
    for (int i = 0; i < N; i++) {
        for (int j = 0; j < N; j++) {
            if (occ[i * N + j] >= OCC_THR) {
                inflate(i, j, +1);
            }
        }
    }
}

/* Rolling map: the grid follows the vehicle (whole cells, so what was seen
 * stays where it is in the world); cells that leave the grid are forgotten.
 * A fixed grid around the takeoff point made walls beyond 40 m invisible: a
 * Go here 47 m north flew at 3 m/s into a building at N 42 m (Gazebo). */
bool FC_Planner_Recenter(float n, float e)
{
    const float cn = origin_n + 0.5f * (float)N * FC_PLANNER_RES_M;
    const float ce = origin_e + 0.5f * (float)N * FC_PLANNER_RES_M;
    if ((fabsf(n - cn) < FC_PLANNER_RECENTER_M) && (fabsf(e - ce) < FC_PLANNER_RECENTER_M)) {
        return false;
    }
    const int di = (int)lroundf((n - cn) / FC_PLANNER_RES_M);
    const int dj = (int)lroundf((e - ce) / FC_PLANNER_RES_M);
    /* new cell (i, j) = old cell (i + di, j + dj); walk so no source is overwritten first */
    const int i0 = (di >= 0) ? 0 : (N - 1), i1 = (di >= 0) ? N : -1, si = (di >= 0) ? 1 : -1;
    const int j0 = (dj >= 0) ? 0 : (N - 1), j1 = (dj >= 0) ? N : -1, sj = (dj >= 0) ? 1 : -1;
    for (int i = i0; i != i1; i += si) {
        for (int j = j0; j != j1; j += sj) {
            const int a = i + di, b = j + dj;
            const bool in = (a >= 0) && (a < N) && (b >= 0) && (b < N);
            const int dst = i * N + j;
            const int src = a * N + b;
            occ[dst] = in ? occ[src] : 0U;
            const uint8_t hb = (uint8_t)(1U << (dst & 7));
            const bool h = in && ((held[src >> 3] >> (src & 7)) & 1U);
            const bool hp = in && ((held_passed[src >> 3] >> (src & 7)) & 1U);
            held[dst >> 3] = h ? (uint8_t)(held[dst >> 3] | hb) : (uint8_t)(held[dst >> 3] & (uint8_t)~hb);
            held_passed[dst >> 3] = hp ? (uint8_t)(held_passed[dst >> 3] | hb) : (uint8_t)(held_passed[dst >> 3] & (uint8_t)~hb);
        }
    }
    origin_n += (float)di * FC_PLANNER_RES_M;
    origin_e += (float)dj * FC_PLANNER_RES_M;
    memset(infl, 0, sizeof(infl));
    occupied_cells = 0U;
    for (int i = 0; i < N; i++) {
        for (int j = 0; j < N; j++) {
            if (occ[i * N + j] >= OCC_THR) {
                inflate(i, j, +1);
                occupied_cells++;
            }
        }
    }
    dist_dirty = true;
    return true;
}

uint32_t FC_Planner_OccupiedCount(void)
{
    return occupied_cells;
}

uint32_t FC_Planner_GetOccupied(float *out_ne, uint32_t max_cells)
{
    uint32_t k = 0U;
    for (int i = 0; (i < N) && (k < max_cells); i++) {
        for (int j = 0; (j < N) && (k < max_cells); j++) {
            if (occ[i * N + j] >= OCC_THR) {
                out_ne[2U * k] = origin_n + ((float)i + 0.5f) * FC_PLANNER_RES_M;
                out_ne[2U * k + 1U] = origin_e + ((float)j + 0.5f) * FC_PLANNER_RES_M;
                k++;
            }
        }
    }
    return k;
}

void FC_Planner_AddScan(const float *ranges, uint32_t count, float angle0_rad,
                        float step_rad, float max_range_m,
                        float pos_n, float pos_e, float yaw_rad)
{
    if ((ranges == NULL) || (max_range_m <= 0.0f)) {
        return;
    }
    const float step_m = 0.5f * FC_PLANNER_RES_M;
    for (uint32_t k = 0U; k < count; k++) {
        const float r = ranges[k];
        const bool hit = isfinite(r) && (r > 0.0f) && (r < max_range_m);
        const float len = hit ? r : max_range_m;
        const float b = yaw_rad + angle0_rad + (float)k * step_rad;
        const float cn = cosf(b);
        const float ce = sinf(b);
        int last_i = -1;
        int last_j = -1;
        int hi = -1;
        int hj = -1;
        if (hit) {
            (void)cell_of(pos_n + cn * r, pos_e + ce * r, &hi, &hj);
        }
        /* free space along the ray, stopping one cell short of the return */
        for (float d = 0.0f; d < (len - FC_PLANNER_RES_M); d += step_m) {
            int i;
            int j;
            if (!cell_of(pos_n + cn * d, pos_e + ce * d, &i, &j)) { break; }
            if ((i == last_i) && (j == last_j)) { continue; }
            last_i = i;
            last_j = j;
            if ((i == hi) && (j == hj)) { continue; }
            const uint32_t c = (uint32_t)(i * N + j);
            if (occ[c] > 0U) {
                const uint8_t bit = (uint8_t)(1U << (c & 7U));
                if ((held[c >> 3] & bit) != 0U) {
                    if ((held_passed[c >> 3] & bit) == 0U) {
                        held_passed[c >> 3] |= bit;
                        held_passes++;      /* seen in the band, not here: it ends in between */
                    }
                } else {
                    set_evidence(i, j, -1);
                }
            }
        }
        if (hit) {
            int i;
            int j;
            if (cell_of(pos_n + cn * r, pos_e + ce * r, &i, &j)) {
                set_evidence(i, j, (int)OCC_HIT);
                const uint32_t c = (uint32_t)(i * N + j);
                if (hold_mode && (occ[c] >= OCC_THR)) {
                    held[c >> 3] |= (uint8_t)(1U << (c & 7U));
                }
            }
        }
    }
}

void FC_Planner_Seed(const float *ne, uint32_t count)
{
    for (uint32_t k = 0U; (ne != NULL) && (k < count); k++) {
        int i;
        int j;
        if (cell_of(ne[2U * k], ne[2U * k + 1U], &i, &j)) {
            set_evidence(i, j, (int)OCC_MAX);
        }
    }
}

static bool cell_blocked(int i, int j)
{
    if ((i < 0) || (i >= N) || (j < 0) || (j >= N)) {
        return false;   /* outside the map: unknown, treated as free */
    }
    return infl[i * N + j] != 0U;
}

bool FC_Planner_Blocked(float n, float e)
{
    int i;
    int j;
    if (!cell_of(n, e, &i, &j)) { return false; }
    return cell_blocked(i, j);
}

bool FC_Planner_SegmentFree(float n0, float e0, float n1, float e1, float max_len_m)
{
    const float dn = n1 - n0;
    const float de = e1 - e0;
    float len = sqrtf(dn * dn + de * de);
    if (len < 1e-3f) {
        return !FC_Planner_Blocked(n1, e1);
    }
    const float un = dn / len;
    const float ue = de / len;
    if ((max_len_m > 0.0f) && (len > max_len_m)) { len = max_len_m; }
    for (float d = 0.0f; d <= len; d += 0.25f * FC_PLANNER_RES_M) {
        if (FC_Planner_Blocked(n0 + un * d, e0 + ue * d)) {
            return false;
        }
    }
    return true;
}

/* Like SegmentFree, but a start lying inside the inflation band may leave it:
 * blocked samples are ignored until the first free one. */
static void update_dist(void);
static float dist_at(float n, float e);

bool FC_Planner_PathClear(float n0, float e0, float n1, float e1, float max_len_m)
{
    const float dn = n1 - n0;
    const float de = e1 - e0;
    const float len = sqrtf(dn * dn + de * de);
    if (len < 1e-3f) {
        return true;
    }
    const float lim = ((max_len_m > 0.0f) && (max_len_m < len)) ? max_len_m : len;
    bool left_band = !FC_Planner_Blocked(n0, e0);
    float d_start = 0.0f;
    if (!left_band) {
        update_dist();
        d_start = dist_at(n0, e0);
    }
    for (float d = 0.0f; d <= lim; d += 0.25f * FC_PLANNER_RES_M) {
        const float pn = n0 + dn * d / len;
        const float pe = e0 + de * d / len;
        const bool b = FC_Planner_Blocked(pn, pe);
        if (!b) {
            left_band = true;
        } else if (left_band) {
            return false;
        } else if (dist_at(pn, pe) < (d_start - 0.15f)) {
            /* starting inside the safety margin, the leg may lead out of it
             * but not closer to the obstacle -- the start band can join the
             * band of the wall ahead, and the leg must not cross that wall */
            return false;
        }
    }
    return left_band || (lim < len);
}

/* ---- distance field (the "magnet" field) ---------------------------------
 * Two-pass chamfer transform from the occupied cells (not the inflated ones):
 * 0.5 m orthogonal = 5 dm, diagonal = 7 dm, capped at 25.5 m. Rebuilt lazily
 * when the occupancy changed. */
#define DIST_CAP_DM 255U

static void update_dist(void)
{
    if (!dist_dirty) { return; }
    dist_dirty = false;
    for (int k = 0; k < CELLS; k++) {
        dist_dm[k] = (occ[k] >= OCC_THR) ? 0U : (uint8_t)DIST_CAP_DM;
    }
    for (int i = 0; i < N; i++) {                   /* forward pass */
        for (int j = 0; j < N; j++) {
            uint32_t d = dist_dm[i * N + j];
            if (i > 0) {
                if (dist_dm[(i - 1) * N + j] + 5U < d) { d = dist_dm[(i - 1) * N + j] + 5U; }
                if ((j > 0) && (dist_dm[(i - 1) * N + j - 1] + 7U < d)) { d = dist_dm[(i - 1) * N + j - 1] + 7U; }
                if ((j < N - 1) && (dist_dm[(i - 1) * N + j + 1] + 7U < d)) { d = dist_dm[(i - 1) * N + j + 1] + 7U; }
            }
            if ((j > 0) && (dist_dm[i * N + j - 1] + 5U < d)) { d = dist_dm[i * N + j - 1] + 5U; }
            dist_dm[i * N + j] = (uint8_t)((d > DIST_CAP_DM) ? DIST_CAP_DM : d);
        }
    }
    for (int i = N - 1; i >= 0; i--) {              /* backward pass */
        for (int j = N - 1; j >= 0; j--) {
            uint32_t d = dist_dm[i * N + j];
            if (i < N - 1) {
                if (dist_dm[(i + 1) * N + j] + 5U < d) { d = dist_dm[(i + 1) * N + j] + 5U; }
                if ((j < N - 1) && (dist_dm[(i + 1) * N + j + 1] + 7U < d)) { d = dist_dm[(i + 1) * N + j + 1] + 7U; }
                if ((j > 0) && (dist_dm[(i + 1) * N + j - 1] + 7U < d)) { d = dist_dm[(i + 1) * N + j - 1] + 7U; }
            }
            if ((j < N - 1) && (dist_dm[i * N + j + 1] + 5U < d)) { d = dist_dm[i * N + j + 1] + 5U; }
            dist_dm[i * N + j] = (uint8_t)d;
        }
    }
}

/* bilinear interpolation between cell centres, in metres */
static float dist_at(float n, float e)
{
    const float x = (n - origin_n) / FC_PLANNER_RES_M - 0.5f;
    const float y = (e - origin_e) / FC_PLANNER_RES_M - 0.5f;
    int i0 = (int)floorf(x);
    int j0 = (int)floorf(y);
    const float fx = x - (float)i0;
    const float fy = y - (float)j0;
    if ((i0 < 0) || (j0 < 0) || (i0 >= (N - 1)) || (j0 >= (N - 1))) {
        return 0.1f * (float)DIST_CAP_DM;            /* outside the map: unknown = free */
    }
    const float d00 = dist_dm[i0 * N + j0];
    const float d10 = dist_dm[(i0 + 1) * N + j0];
    const float d01 = dist_dm[i0 * N + j0 + 1];
    const float d11 = dist_dm[(i0 + 1) * N + j0 + 1];
    return 0.1f * ((d00 * (1.0f - fx) + d10 * fx) * (1.0f - fy) + (d01 * (1.0f - fx) + d11 * fx) * fy);
}

float FC_Planner_Distance(float n, float e, float *grad_n, float *grad_e)
{
    update_dist();
    const float h = 0.5f * FC_PLANNER_RES_M;
    const float d = dist_at(n, e);
    if ((grad_n != NULL) && (grad_e != NULL)) {
        float gn = dist_at(n + h, e) - dist_at(n - h, e);
        float ge = dist_at(n, e + h) - dist_at(n, e - h);
        const float g = sqrtf(gn * gn + ge * ge);
        if (g > 1e-4f) { gn /= g; ge /= g; } else { gn = 0.0f; ge = 0.0f; }
        *grad_n = gn;                                  /* unit vector away from the obstacle */
        *grad_e = ge;
    }
    return d;
}

static bool los_free(float n0, float e0, float n1, float e1)
{
    return FC_Planner_PathClear(n0, e0, n1, e1, 0.0f);
}

/* line of sight against the obstacles themselves (margin ignored) */
static bool los_free_raw(float n0, float e0, float n1, float e1)
{
    const float dn = n1 - n0;
    const float de = e1 - e0;
    const float len = sqrtf(dn * dn + de * de);
    const int steps = (int)(len / (0.5f * FC_PLANNER_RES_M)) + 1;
    for (int k = 0; k <= steps; k++) {
        const float t = (float)k / (float)steps;
        int i;
        int j;
        if (cell_of(n0 + dn * t, e0 + de * t, &i, &j) && (occ[i * N + j] >= OCC_THR)) {
            return false;
        }
    }
    return true;
}

/* ---- binary min-heap of (key << 16) | index ------------------------------ */
static void heap_push(uint32_t key, uint32_t idx)
{
    if (heap_n >= CELLS) { return; }
    if (key > 0xFFFFU) { key = 0xFFFFU; }
    uint32_t k = heap_n++;
    const uint32_t v = (key << 16) | idx;
    while (k > 0U) {
        const uint32_t p = (k - 1U) / 2U;
        if (heap[p] <= v) { break; }
        heap[k] = heap[p];
        k = p;
    }
    heap[k] = v;
}

static uint32_t heap_pop(void)
{
    const uint32_t top = heap[0];
    const uint32_t last = heap[--heap_n];
    uint32_t k = 0U;
    for (;;) {
        uint32_t c = 2U * k + 1U;
        if (c >= heap_n) { break; }
        if (((c + 1U) < heap_n) && (heap[c + 1U] < heap[c])) { c++; }
        if (last <= heap[c]) { break; }
        heap[k] = heap[c];
        k = c;
    }
    if (heap_n > 0U) { heap[k] = last; }
    return top;
}

/* ---- heuristic: 8-connected Dijkstra from the goal over the inflated grid --
 * Hybrid A* uses max(euclidean, this): it knows about walls (no dead-end
 * pockets explored) but ignores the turning limit, so it stays a lower bound
 * of the obstacle-free part of the cost. */
#define H_INF 0xFFFFU

static void heuristic_from(int gi, int gj)
{
    static const int di8[8] = { 1, -1, 0, 0, 1, 1, -1, -1 };
    static const int dj8[8] = { 0, 0, 1, -1, 1, -1, 1, -1 };
    memset(h2d, 0xFF, sizeof(h2d));
    heap_n = 0U;
    const uint32_t g = (uint32_t)(gi * N + gj);
    h2d[g] = 0U;
    heap_push(0U, g);
    while (heap_n > 0U) {
        const uint32_t top = heap_pop();
        const uint32_t idx = top & 0xFFFFU;
        if ((top >> 16) > h2d[idx]) { continue; }       /* stale entry */
        const int ci = (int)(idx / N);
        const int cj = (int)(idx % N);
        for (int k = 0; k < 8; k++) {
            const int ni = ci + di8[k];
            const int nj = cj + dj8[k];
            if ((ni < 0) || (ni >= N) || (nj < 0) || (nj >= N) || cell_blocked(ni, nj)) { continue; }
            if ((k >= 4) && (cell_blocked(ci + di8[k], cj) || cell_blocked(ci, cj + dj8[k]))) { continue; }
            const uint32_t nidx = (uint32_t)(ni * N + nj);
            const uint32_t ng = (uint32_t)h2d[idx] + ((k < 4) ? 10U : 14U);
            if (ng < h2d[nidx]) {
                h2d[nidx] = (uint16_t)ng;
                heap_push(ng, nidx);
            }
        }
    }
}

/* ---- cost-to-go for the MPC fallback ---------------------------------------- */
static float gf_n;
static float gf_e;

bool FC_Planner_GoalField(float goal_n, float goal_e, float min_clear_m)
{
    static const int di8[8] = { 1, -1, 0, 0, 1, 1, -1, -1 };
    static const int dj8[8] = { 0, 0, 1, -1, 1, -1, 1, -1 };
    int gi;
    int gj;
    if (!cell_of(goal_n, goal_e, &gi, &gj)) {
        return false;
    }
    update_dist();
    const uint32_t lim = (uint32_t)(min_clear_m * 10.0f + 0.5f);
    gf_n = goal_n;
    gf_e = goal_e;
    memset(h2d, 0xFF, sizeof(h2d));
    heap_n = 0U;
    const uint32_t g = (uint32_t)(gi * N + gj);
    h2d[g] = 0U;               /* the goal itself is always a valid end */
    heap_push(0U, g);
    while (heap_n > 0U) {
        const uint32_t top = heap_pop();
        const uint32_t idx = top & 0xFFFFU;
        if ((top >> 16) > h2d[idx]) { continue; }
        const int ci = (int)(idx / N);
        const int cj = (int)(idx % N);
        for (int k = 0; k < 8; k++) {
            const int ni = ci + di8[k];
            const int nj = cj + dj8[k];
            if ((ni < 0) || (ni >= N) || (nj < 0) || (nj >= N)) { continue; }
            const uint32_t nidx = (uint32_t)(ni * N + nj);
            if (dist_dm[nidx] < lim) { continue; }
            const uint32_t ng = (uint32_t)h2d[idx] + ((k < 4) ? 10U : 14U);
            if (ng < h2d[nidx]) {
                h2d[nidx] = (uint16_t)ng;
                heap_push(ng, nidx);
            }
        }
    }
    return true;
}

bool FC_Planner_ClosestReachable(float n0, float e0, float goal_n, float goal_e,
                                 float min_gain_m, float *out_n, float *out_e)
{
    static const int di8[8] = { 1, -1, 0, 0, 1, 1, -1, -1 };
    static const int dj8[8] = { 0, 0, 1, -1, 1, -1, 1, -1 };
    int si;
    int sj;
    if ((out_n == NULL) || (out_e == NULL) || !cell_of(n0, e0, &si, &sj)) {
        return false;
    }
    /* breadth-first flood over free cells (h2d as the visited mark); the
     * start cell itself may lie in the margin */
    memset(h2d, 0xFF, sizeof(h2d));
    heap_n = 0U;
    const uint32_t s0 = (uint32_t)(si * N + sj);
    h2d[s0] = 0U;
    heap_push(0U, s0);
    const float d_start = hypotf(n0 - goal_n, e0 - goal_e);
    float best_d = d_start - min_gain_m;
    bool found = false;
    while (heap_n > 0U) {
        const uint32_t top = heap_pop();
        const uint32_t idx = top & 0xFFFFU;
        if ((top >> 16) > h2d[idx]) { continue; }
        const int ci = (int)(idx / N);
        const int cj = (int)(idx % N);
        const float cn = origin_n + ((float)ci + 0.5f) * FC_PLANNER_RES_M;
        const float ce = origin_e + ((float)cj + 0.5f) * FC_PLANNER_RES_M;
        const float dg = hypotf(cn - goal_n, ce - goal_e);
        if ((idx != s0) && (dg < best_d)) {
            best_d = dg;
            *out_n = cn;
            *out_e = ce;
            found = true;
        }
        for (int k = 0; k < 8; k++) {
            const int ni = ci + di8[k];
            const int nj = cj + dj8[k];
            if ((ni < 0) || (ni >= N) || (nj < 0) || (nj >= N) || cell_blocked(ni, nj)) { continue; }
            if ((k >= 4) && (cell_blocked(ci + di8[k], cj) || cell_blocked(ci, cj + dj8[k]))) { continue; }
            const uint32_t nidx = (uint32_t)(ni * N + nj);
            const uint32_t ng = (uint32_t)h2d[idx] + ((k < 4) ? 10U : 14U);
            if (ng < h2d[nidx]) {
                h2d[nidx] = (uint16_t)ng;
                heap_push(ng, nidx);
            }
        }
    }
    return found;
}

float FC_Planner_GoalCost(float n, float e)
{
    int i;
    int j;
    if (!cell_of(n, e, &i, &j)) {
        return INFINITY;
    }
    const uint16_t h = h2d[i * N + j];
    if (h == 0xFFFFU) {
        /* a blocked rim cell (too close to a wall): cost through the best
         * reachable neighbour, so a vehicle that drifted in can still be led
         * out; the MPC's own clearance check decides what is safe */
        float best = INFINITY;
        for (int di = -1; di <= 1; di++) {
            for (int dj = -1; dj <= 1; dj++) {
                const int ni = i + di;
                const int nj = j + dj;
                if ((ni < 0) || (ni >= N) || (nj < 0) || (nj >= N)) { continue; }
                const uint16_t hn = h2d[ni * N + nj];
                if (hn == 0xFFFFU) { continue; }
                const float dn = origin_n + ((float)ni + 0.5f) * FC_PLANNER_RES_M;
                const float de = origin_e + ((float)nj + 0.5f) * FC_PLANNER_RES_M;
                best = fminf(best, 0.05f * (float)hn + hypotf(n - dn, e - de));
            }
        }
        return best;
    }
    /* cell value (0.5 m per 10) plus the offset inside the cell, so the cost
     * is not flat across a cell */
    const float cn = origin_n + ((float)i + 0.5f) * FC_PLANNER_RES_M;
    const float ce = origin_e + ((float)j + 0.5f) * FC_PLANNER_RES_M;
    if (h == 0U) {
        return hypotf(n - gf_n, e - gf_e);
    }
    float best = INFINITY;
    for (int k = 0; k < 4; k++) {          /* the neighbour leading downhill */
        const int ni = i + ((k == 0) ? 1 : (k == 1) ? -1 : 0);
        const int nj = j + ((k == 2) ? 1 : (k == 3) ? -1 : 0);
        if ((ni < 0) || (ni >= N) || (nj < 0) || (nj >= N)) { continue; }
        const uint16_t hn = h2d[ni * N + nj];
        if (hn < h) {
            const float dn = origin_n + ((float)ni + 0.5f) * FC_PLANNER_RES_M;
            const float de = origin_e + ((float)nj + 0.5f) * FC_PLANNER_RES_M;
            best = fminf(best, 0.05f * (float)hn + hypotf(n - dn, e - de));
        }
    }
    if (isfinite(best)) {
        return best;
    }
    return 0.05f * (float)h + hypotf(n - cn, e - ce);
}

/* ---- Hybrid A* ------------------------------------------------------------
 * State (north, east, heading); heading is continuous inside a node and
 * binned (HA_BINS) only for the closed set. Expansions are arcs of HA_STEP_M
 * with curvature in {0, +-1/2R, +-1/R} (R = FC_PLANNER_TURN_R_M) plus a 45 deg
 * turn on the spot (a multirotor can yaw while hovering, at a cost).
 * Every node also tries an analytic expansion: one arc of radius R towards
 * the goal, then a straight line (Dubins CS with free final heading). */
#define HA_BINS      16
#define HA_STEP_M    1.0f
#define HA_SAMPLE_M  0.25f
#define HA_W_STEER   0.15f   /* extra cost per metre at full lock */
#define HA_W_SWITCH  0.3f    /* changing curvature */
#define HA_W_SPOT    1.5f    /* one 45 deg turn on the spot */
#define HA_GOAL_TOL  0.75f
#define HA_SIMPLIFY  0.6f    /* max deviation of the output polyline from the path (m); chords stay out of the margin (los_free), and fewer, longer legs are rounded faster */
#define HA_CHORD_CLEAR_M 1.5f /* the nominal margin: more room than this is not worth extra waypoints */
#define HA_PATH_MAX  512     /* points of the raw path (1 m apart) */
#define PI_F         3.14159265f

typedef struct {
    float n;
    float e;
    float th;          /* heading, rad, clockwise from north */
    float g;           /* cost so far (m) */
    uint16_t parent;
    int8_t steer;      /* -2..2 curvature index, 3 = turn on the spot */
    uint8_t pad;
} ha_node_t;

static ha_node_t nodes[FC_PLANNER_HA_NODES];
static float path_n[HA_PATH_MAX];
static float path_e[HA_PATH_MAX];

/* start position: inside the inflation band near it the vehicle may move out */
static float start_n;
static float start_e;
static float start_escape_m;
static float start_clear_m;      /* distance field at the start (m) */
#define ESCAPE_SLACK_M 0.15f     /* how much closer an escaping route may get */

static float wrap_pi(float a)
{
    while (a > PI_F) { a -= 2.0f * PI_F; }
    while (a < -PI_F) { a += 2.0f * PI_F; }
    return a;
}

static int hdg_bin(float th)
{
    float a = th;
    while (a < 0.0f) { a += 2.0f * PI_F; }
    int b = (int)floorf(a / (2.0f * PI_F / (float)HA_BINS) + 0.5f);
    return b % HA_BINS;
}

static bool pose_free(float n, float e)
{
    int i;
    int j;
    if (!cell_of(n, e, &i, &j)) {
        return false;                       /* the search stays inside the map */
    }
    if (!cell_blocked(i, j)) {
        return true;
    }
    /* inflation band around the start (vehicle already close to a wall):
     * allowed only without getting any closer to the obstacle than the
     * vehicle already is (minus a small slack) -- the route must lead out of
     * the band, not graze the obstacle (a thin pole once slipped through) */
    const float dn = n - start_n;
    const float de = e - start_e;
    if ((dn * dn + de * de) > (start_escape_m * start_escape_m)) {
        return false;
    }
    return dist_at(n, e) >= (start_clear_m - ESCAPE_SLACK_M);
}

/* pose after `s` metres along curvature k (exact arc) */
static void arc_pose(float n, float e, float th, float k, float s, float *on, float *oe, float *oth)
{
    if (fabsf(k) < 1e-6f) {
        *on = n + s * cosf(th);
        *oe = e + s * sinf(th);
        *oth = th;
    } else {
        const float t1 = th + k * s;
        *on = n + (sinf(t1) - sinf(th)) / k;
        *oe = e - (cosf(t1) - cosf(th)) / k;
        *oth = wrap_pi(t1);
    }
}

static bool arc_free(float n, float e, float th, float k, float len)
{
    for (float s = HA_SAMPLE_M; s <= (len + 1e-4f); s += HA_SAMPLE_M) {
        float an;
        float ae;
        float at;
        arc_pose(n, e, th, k, s, &an, &ae, &at);
        if (!pose_free(an, ae)) { return false; }
    }
    return true;
}

static float heuristic(float n, float e, float gn, float ge)
{
    const float dn = gn - n;
    const float de = ge - e;
    const float eu = sqrtf(dn * dn + de * de);
    int i;
    int j;
    if (!cell_of(n, e, &i, &j) || (h2d[i * N + j] == H_INF)) {
        return eu;
    }
    const float grid = 0.1f * (float)h2d[i * N + j] * FC_PLANNER_RES_M;
    return (grid > eu) ? grid : eu;
}

/* Analytic expansion: turn towards the goal on radius R, then straight.
 * Appends the sampled shot to the path buffer on success. */
static bool analytic_shot(const ha_node_t *a, float gn, float ge, int *np)
{
    const float r = FC_PLANNER_TURN_R_M;
    const float want = atan2f(ge - a->e, gn - a->n);
    const float d0 = wrap_pi(want - a->th);
    const float k = (d0 >= 0.0f) ? (1.0f / r) : (-1.0f / r);
    float n = a->n;
    float e = a->e;
    float th = a->th;
    int count = *np;
    /* arc until the goal is straight ahead (at most one full circle) */
    for (float s = 0.0f; s < (2.0f * PI_F * r); s += HA_SAMPLE_M) {
        const float err = wrap_pi(atan2f(ge - e, gn - n) - th);
        if (fabsf(err) <= (HA_SAMPLE_M / r)) { break; }
        if (((err >= 0.0f) != (k > 0.0f)) && (s > 0.0f)) { break; }   /* overshoot */
        arc_pose(n, e, th, k, HA_SAMPLE_M, &n, &e, &th);
        if (!pose_free(n, e)) { return false; }
        const float dn = gn - n;
        const float de = ge - e;
        if ((dn * dn + de * de) < (r * r * 0.25f)) { return false; }   /* goal inside the turn */
        if ((count < HA_PATH_MAX) && (fmodf(s, 1.0f) < HA_SAMPLE_M)) {
            path_n[count] = n;
            path_e[count] = e;
            count++;
        }
    }
    if (!FC_Planner_SegmentFree(n, e, gn, ge, 0.0f) || (count >= (HA_PATH_MAX - 1))) {
        return false;
    }
    path_n[count] = n;
    path_e[count] = e;
    count++;
    *np = count;
    return true;
}

/* ---- elastic band ("pull the rope tight") --------------------------------
 * The Hybrid A* path is a chain of beads. Each iteration a bead moves by
 *   tension:   towards the midpoint of its neighbours (the rope shortens and
 *              straightens, like pulling both ends),
 *   repulsion: away from obstacles, k (d0 - d) along the distance gradient,
 *              inside the clearance d0 (like two equal magnetic poles),
 * never into the inflated (forbidden) area. Ends stay fixed. Beads are
 * resampled to an even spacing so the rope does not bunch up. */
#define EB_ITER       80
#define EB_SPACING_M  0.75f
#define EB_STEP_MAX   0.2f
#define EB_K_TENSION  0.5f
#define EB_K_REPEL    0.6f

static int resample(int np, float spacing)
{
    static float rn[HA_PATH_MAX];
    static float re[HA_PATH_MAX];
    int out = 0;
    rn[out] = path_n[0];
    re[out] = path_e[0];
    out++;
    float carry = 0.0f;
    for (int k = 1; (k < np) && (out < (HA_PATH_MAX - 1)); k++) {
        const float dn = path_n[k] - path_n[k - 1];
        const float de = path_e[k] - path_e[k - 1];
        const float len = sqrtf(dn * dn + de * de);
        float s = spacing - carry;
        while ((s < len) && (out < (HA_PATH_MAX - 1))) {
            rn[out] = path_n[k - 1] + dn * s / len;
            re[out] = path_e[k - 1] + de * s / len;
            out++;
            s += spacing;
        }
        carry = len - (s - spacing);
    }
    rn[out] = path_n[np - 1];
    re[out] = path_e[np - 1];
    out++;
    for (int k = 0; k < out; k++) { path_n[k] = rn[k]; path_e[k] = re[k]; }
    return out;
}

static int elastic_band(int np)
{
    /* clearance wanted; at least 2 m also at the narrow margin: through the middle of a gap, not past its edge */
    const float d0 = fmaxf((float)infl_r * FC_PLANNER_RES_M + 1.0f, 2.0f);
    np = resample(np, EB_SPACING_M);
    for (int it = 0; it < EB_ITER; it++) {
        for (int k = 1; k < (np - 1); k++) {
            float mn = EB_K_TENSION * (0.5f * (path_n[k - 1] + path_n[k + 1]) - path_n[k]);
            float me = EB_K_TENSION * (0.5f * (path_e[k - 1] + path_e[k + 1]) - path_e[k]);
            float gn;
            float ge;
            const float d = FC_Planner_Distance(path_n[k], path_e[k], &gn, &ge);
            if (d < d0) {
                mn += EB_K_REPEL * (d0 - d) * gn;
                me += EB_K_REPEL * (d0 - d) * ge;
            }
            const float m = sqrtf(mn * mn + me * me);
            if (m > EB_STEP_MAX) { mn *= EB_STEP_MAX / m; me *= EB_STEP_MAX / m; }
            const float tn = path_n[k] + mn;
            const float te = path_e[k] + me;
            /* the bead and both rope segments must stay out of the forbidden area */
            if (pose_free(tn, te) && los_free(path_n[k - 1], path_e[k - 1], tn, te) &&
                los_free(tn, te, path_n[k + 1], path_e[k + 1])) {
                path_n[k] = tn;
                path_e[k] = te;
            }
        }
        if ((it % 20) == 19) {
            np = resample(np, EB_SPACING_M);
        }
    }
    return np;
}

/* the chord a -> m is nowhere closer to an obstacle than the path points a..m */
static bool chord_clear(int a, int m)
{
    float lim = HA_CHORD_CLEAR_M;
    for (int q = a; q <= m; q++) {
        lim = fminf(lim, FC_Planner_Distance(path_n[q], path_e[q], NULL, NULL));
    }
    const float dn = path_n[m] - path_n[a];
    const float de = path_e[m] - path_e[a];
    const int steps = (int)(sqrtf(dn * dn + de * de) / HA_SAMPLE_M) + 1;
    for (int k = 1; k < steps; k++) {
        const float t = (float)k / (float)steps;
        if (FC_Planner_Distance(path_n[a] + t * dn, path_e[a] + t * de, NULL, NULL) < (lim - 0.05f)) {
            return false;
        }
    }
    return true;
}

/* Reduce the dense path to waypoints: extend each segment while every skipped
 * point stays within `tol` of the chord and the chord is collision free. With
 * keep_clear a chord also stays as far from the obstacles as the points it
 * replaces (up to HA_CHORD_CLEAR_M): at the narrow margin "collision free" alone
 * let it cut the corner the elastic band had rounded, onto the wall end. */
static int simplify(int np, float tol, bool keep_clear, float *out_ne, int max_pts)
{
    int out = 0;
    int a = 0;
    while (a < (np - 1)) {
        int best = a + 1;
        for (int m = np - 1; m > (a + 1); m--) {
            const float cn = path_n[m] - path_n[a];
            const float ce = path_e[m] - path_e[a];
            const float len = sqrtf(cn * cn + ce * ce);
            bool ok = len > 1e-3f;
            for (int q = a + 1; ok && (q < m); q++) {
                const float dev = fabsf(((path_n[q] - path_n[a]) * ce - (path_e[q] - path_e[a]) * cn) / len);
                ok = dev <= tol;
            }
            if (ok && los_free(path_n[a], path_e[a], path_n[m], path_e[m]) &&
                (!keep_clear || chord_clear(a, m))) {
                best = m;
                break;
            }
        }
        if (out >= max_pts) { return -1; }
        out_ne[2 * out] = path_n[best];
        out_ne[2 * out + 1] = path_e[best];
        out++;
        a = best;
    }
    return out;
}

/* dedupe, pull tight (elastic band) and simplify path_n/e[0..np) into out_ne */
static int finish_route(int np, float n1, float e1, float *out_ne, int max_pts)
{
    /* drop repeated points (turns on the spot) */
    int w = 1;
    for (int r = 1; r < np; r++) {
        if ((fabsf(path_n[r] - path_n[w - 1]) > 1e-3f) || (fabsf(path_e[r] - path_e[w - 1]) > 1e-3f)) {
            path_n[w] = path_n[r];
            path_e[w] = path_e[r];
            w++;
        }
    }
    np = w;

    /* pull the rope tight between the obstacles (elastic band) */
    np = elastic_band(np);

    /* coarser simplification if the waypoint budget is too small */
    for (float tol = HA_SIMPLIFY; tol < 20.0f; tol *= 2.0f) {
        const int n = simplify(np, tol, tol == HA_SIMPLIFY, out_ne, max_pts);
        if (n > 0) {
            out_ne[2 * (n - 1)] = n1;           /* the last point is exactly the goal */
            out_ne[2 * (n - 1) + 1] = e1;
            return n;
        }
    }
    return -1;
}

/* Longer-way-round fallback: when the Hybrid A* budget runs out on a long
 * detour, the grid distance-to-goal (h2d, already computed over the whole map
 * for the heuristic) still says whether a route exists. Walk it downhill from
 * the start cell to the goal, then finish like a Hybrid A* path. */
static int grid_route(float n0, float e0, float n1, float e1, float *out_ne, int max_pts)
{
    static const int di8[8] = { 1, -1, 0, 0, 1, 1, -1, -1 };
    static const int dj8[8] = { 0, 0, 1, -1, 1, -1, 1, -1 };
    int ci;
    int cj;
    if (!cell_of(n0, e0, &ci, &cj)) {
        return -1;
    }
    if (h2d[ci * N + cj] == 0xFFFFU) {
        /* start inside the margin: step to the best reachable cell within
         * 2 cells that has a raw line of sight */
        int bi = -1;
        int bj = -1;
        uint32_t bh = 0xFFFFU;
        for (int di = -2; di <= 2; di++) {
            for (int dj = -2; dj <= 2; dj++) {
                const int ni = ci + di;
                const int nj = cj + dj;
                if ((ni < 0) || (ni >= N) || (nj < 0) || (nj >= N)) { continue; }
                const uint32_t h = h2d[ni * N + nj];
                const float cn = origin_n + ((float)ni + 0.5f) * FC_PLANNER_RES_M;
                const float ce = origin_e + ((float)nj + 0.5f) * FC_PLANNER_RES_M;
                if ((h < bh) && los_free_raw(n0, e0, cn, ce)) {
                    bh = h;
                    bi = ni;
                    bj = nj;
                }
            }
        }
        if (bi < 0) {
            return -1;
        }
        ci = bi;
        cj = bj;
    }
    int np = 0;
    path_n[np] = n0;
    path_e[np] = e0;
    np++;
    while (h2d[ci * N + cj] > 0U) {
        const uint32_t h = h2d[ci * N + cj];
        int bi = -1;
        int bj = -1;
        uint32_t bh = h;
        for (int k = 0; k < 8; k++) {
            const int ni = ci + di8[k];
            const int nj = cj + dj8[k];
            if ((ni < 0) || (ni >= N) || (nj < 0) || (nj >= N)) { continue; }
            const uint32_t hn = h2d[ni * N + nj];
            if (hn < bh) {
                bh = hn;
                bi = ni;
                bj = nj;
            }
        }
        if ((bi < 0) || (np >= (HA_PATH_MAX - 2))) {
            return -1;
        }
        ci = bi;
        cj = bj;
        path_n[np] = origin_n + ((float)ci + 0.5f) * FC_PLANNER_RES_M;
        path_e[np] = origin_e + ((float)cj + 0.5f) * FC_PLANNER_RES_M;
        np++;
    }
    path_n[np] = n1;
    path_e[np] = e1;
    np++;
    return finish_route(np, n1, e1, out_ne, max_pts);
}

static int plan_core(float n0, float e0, float yaw0, float n1, float e1, float *out_ne, int max_pts);

int FC_Planner_Plan(float n0, float e0, float yaw0, float n1, float e1, float *out_ne, int max_pts)
{
    int gi;
    int gj;
    if ((out_ne == NULL) || (max_pts < 1) || !cell_of(n1, e1, &gi, &gj)) {
        return -1;
    }
    if (!cell_blocked(gi, gj)) {
        return plan_core(n0, e0, yaw0, n1, e1, out_ne, max_pts);
    }
    if (occ[gi * N + gj] >= OCC_THR) {
        return -1;   /* the goal itself is an obstacle */
    }
    /* goal inside the safety margin of an obstacle (a mission point close to
     * a wall): plan to the nearest free cell, then fly the last straight bit */
    int best = -1;
    int bd = 0x7FFFFFFF;
    const int r = infl_r + 1;
    for (int di = -r; di <= r; di++) {
        for (int dj = -r; dj <= r; dj++) {
            const int a = gi + di;
            const int b = gj + dj;
            const int d2 = di * di + dj * dj;
            if ((a < 0) || (a >= N) || (b < 0) || (b >= N) || (d2 > r * r) || (d2 >= bd)) { continue; }
            if (cell_blocked(a, b)) { continue; }
            if (!los_free_raw(origin_n + ((float)a + 0.5f) * FC_PLANNER_RES_M,
                              origin_e + ((float)b + 0.5f) * FC_PLANNER_RES_M, n1, e1)) { continue; }
            bd = d2;
            best = a * N + b;
        }
    }
    if ((best < 0) || (max_pts < 2)) {
        return -1;
    }
    const float an = origin_n + ((float)(best / N) + 0.5f) * FC_PLANNER_RES_M;
    const float ae = origin_e + ((float)(best % N) + 0.5f) * FC_PLANNER_RES_M;
    const int n = plan_core(n0, e0, yaw0, an, ae, out_ne, max_pts - 1);
    if (n < 1) {
        return -1;
    }
    out_ne[2 * n] = n1;
    out_ne[2 * n + 1] = e1;
    return n + 1;
}

static int plan_core(float n0, float e0, float yaw0, float n1, float e1, float *out_ne, int max_pts)
{
    int si;
    int sj;
    int gi;
    int gj;
    if ((out_ne == NULL) || (max_pts < 1) ||
        !cell_of(n0, e0, &si, &sj) || !cell_of(n1, e1, &gi, &gj)) {
        return -1;
    }
    if (cell_blocked(gi, gj)) {
        return -1;   /* the goal itself is inside an obstacle */
    }
    start_n = n0;
    start_e = e0;
    start_escape_m = ((float)infl_r + 1.0f) * FC_PLANNER_RES_M;
    update_dist();
    start_clear_m = dist_at(n0, e0);
    if (los_free(n0, e0, n1, e1)) {
        path_n[0] = n0;
        path_e[0] = e0;
        path_n[1] = n1;
        path_e[1] = e1;
        if ((((float)infl_r * FC_PLANNER_RES_M) < HA_CHORD_CLEAR_M) && !chord_clear(0, 1)) {
            /* narrow margin: the straight line grazes something, let the band push it off */
            return finish_route(2, n1, e1, out_ne, max_pts);
        }
        out_ne[0] = n1;
        out_ne[1] = e1;
        return 1;
    }
    heuristic_from(gi, gj);
    if (!cell_blocked(si, sj) && (h2d[si * N + sj] == H_INF)) {
        return -1;   /* no grid path at all: Hybrid A* cannot find one either */
    }

    static const float k_of[5] = { -1.0f, -0.5f, 0.0f, 0.5f, 1.0f };
    memset(closed_hdg, 0, sizeof(closed_hdg));
    heap_n = 0U;
    uint32_t used = 1U;
    const bool any_heading = !isfinite(yaw0);
    nodes[0] = (ha_node_t){ n0, e0, any_heading ? 0.0f : wrap_pi(yaw0), 0.0f, 0U, 0, 0U };
    heap_push((uint32_t)(100.0f * heuristic(n0, e0, n1, e1)), 0U);
    if (any_heading) {
        /* hovering: every heading is a free start (children of node 0, same spot) */
        for (int b = 1; b < HA_BINS; b++) {
            nodes[used] = (ha_node_t){ n0, e0, wrap_pi((float)b * (2.0f * PI_F / (float)HA_BINS)),
                                       0.0f, 0U, 0, 0U };
            heap_push((uint32_t)(100.0f * heuristic(n0, e0, n1, e1)), used);
            used++;
        }
    }
    int goal_node = -1;
    int np = 0;

    while ((heap_n > 0U) && (goal_node < 0)) {
        const uint32_t idx = heap_pop() & 0xFFFFU;
        const ha_node_t cur = nodes[idx];
        int ci;
        int cj;
        (void)cell_of(cur.n, cur.e, &ci, &cj);
        const uint16_t bit = (uint16_t)(1U << hdg_bin(cur.th));
        if ((closed_hdg[ci * N + cj] & bit) != 0U) { continue; }
        closed_hdg[ci * N + cj] |= bit;

        const float dgn = n1 - cur.n;
        const float dge = e1 - cur.e;
        if ((dgn * dgn + dge * dge) <= (HA_GOAL_TOL * HA_GOAL_TOL)) {
            goal_node = (int)idx;
            break;
        }

        for (int a = 0; a < 7; a++) {
            ha_node_t nx;
            nx.parent = (uint16_t)idx;
            nx.pad = 0U;
            if (a < 5) {
                const float k = k_of[a] / FC_PLANNER_TURN_R_M;
                if (!arc_free(cur.n, cur.e, cur.th, k, HA_STEP_M)) { continue; }
                arc_pose(cur.n, cur.e, cur.th, k, HA_STEP_M, &nx.n, &nx.e, &nx.th);
                nx.steer = (int8_t)(a - 2);
                nx.g = cur.g + HA_STEP_M * (1.0f + HA_W_STEER * fabsf(k_of[a]))
                       + ((nx.steer != cur.steer) ? HA_W_SWITCH : 0.0f);
            } else {
                nx.n = cur.n;
                nx.e = cur.e;
                nx.th = wrap_pi(cur.th + ((a == 5) ? 0.25f : -0.25f) * PI_F);
                nx.steer = 3;
                nx.g = cur.g + HA_W_SPOT;
            }
            int ni;
            int nj;
            if (!cell_of(nx.n, nx.e, &ni, &nj) ||
                ((closed_hdg[ni * N + nj] & (1U << hdg_bin(nx.th))) != 0U)) {
                continue;
            }
            if (used >= FC_PLANNER_HA_NODES) {              /* search budget exhausted */
                return grid_route(n0, e0, n1, e1, out_ne, max_pts);
            }
            nodes[used] = nx;
            heap_push((uint32_t)(100.0f * (nx.g + heuristic(nx.n, nx.e, n1, e1))), used);
            used++;
        }

        /* analytic expansion towards the goal */
        np = 0;
        if (analytic_shot(&cur, n1, e1, &np)) {
            goal_node = (int)idx;
            break;
        }
    }
    if (goal_node < 0) {
        return grid_route(n0, e0, n1, e1, out_ne, max_pts);
    }

    /* node chain (goal side first) -> path buffer in start..goal order */
    const int shot = np;                    /* analytic samples already in path_n[0..shot) */
    static float shot_n[HA_PATH_MAX];
    static float shot_e[HA_PATH_MAX];
    for (int q = 0; q < shot; q++) { shot_n[q] = path_n[q]; shot_e[q] = path_e[q]; }
    int chain = 0;
    for (uint32_t c = (uint32_t)goal_node; ; c = nodes[c].parent) {
        chain++;
        if ((c == 0U) || (chain >= HA_PATH_MAX)) { break; }
    }
    if ((chain + shot + 1) > HA_PATH_MAX) { return -1; }
    int q = chain - 1;
    for (uint32_t c = (uint32_t)goal_node; q >= 0; c = nodes[c].parent, q--) {
        path_n[q] = nodes[c].n;
        path_e[q] = nodes[c].e;
    }
    np = chain;
    for (int k = 0; k < shot; k++) {
        path_n[np] = shot_n[k];
        path_e[np] = shot_e[k];
        np++;
    }
    path_n[np] = n1;
    path_e[np] = e1;
    np++;

    return finish_route(np, n1, e1, out_ne, max_pts);
}
