/**
 * @file    fc_planner.c
 * @brief   Onboard occupancy grid + Hybrid A* planner (see fc_planner.h).
 */
#include "fc_planner.h"

#include <math.h>
#include <string.h>

#define N FC_PLANNER_N
#define CELLS (N * N)
#define OCC_HIT 3U       /* evidence added by a return in the cell */
#define OCC_MAX 12U
#define OCC_THR 3U       /* >= -> occupied */
#define INFL_MAX_R 8     /* max inflation radius in cells */

static uint8_t occ[CELLS];          /* evidence per cell */
static uint8_t infl[CELLS];         /* number of occupied cells within the inflation disc */
static uint16_t h2d[CELLS];         /* grid distance to the goal (10 per cell), Dijkstra */
static uint16_t closed_hdg[CELLS];  /* Hybrid A*: one closed bit per heading bin */
static uint32_t heap[CELLS];        /* (key << 16) | index, min-heap (shared by both searches) */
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
    } else if (!is && was) {
        inflate(i, j, -1);
        occupied_cells--;
    }
}

void FC_Planner_Init(float center_n, float center_e, float inflate_m)
{
    memset(occ, 0, sizeof(occ));
    memset(infl, 0, sizeof(infl));
    occupied_cells = 0U;
    origin_n = center_n - 0.5f * (float)N * FC_PLANNER_RES_M;
    origin_e = center_e - 0.5f * (float)N * FC_PLANNER_RES_M;
    infl_r = (int)ceilf(inflate_m / FC_PLANNER_RES_M);
    if (infl_r < 1) { infl_r = 1; }
    if (infl_r > INFL_MAX_R) { infl_r = INFL_MAX_R; }
}

uint32_t FC_Planner_OccupiedCount(void)
{
    return occupied_cells;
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
            if (occ[i * N + j] > 0U) { set_evidence(i, j, -1); }
        }
        if (hit) {
            int i;
            int j;
            if (cell_of(pos_n + cn * r, pos_e + ce * r, &i, &j)) {
                set_evidence(i, j, (int)OCC_HIT);
            }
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
    for (float d = 0.0f; d <= lim; d += 0.25f * FC_PLANNER_RES_M) {
        const bool b = FC_Planner_Blocked(n0 + dn * d / len, e0 + de * d / len);
        if (!b) {
            left_band = true;
        } else if (left_band) {
            return false;
        }
    }
    return left_band || (lim < len);
}

static bool los_free(float n0, float e0, float n1, float e1)
{
    return FC_Planner_PathClear(n0, e0, n1, e1, 0.0f);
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
#define HA_SIMPLIFY  0.3f    /* max deviation of the output polyline from the path (m) */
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
    /* inflation band around the start (vehicle already close to a wall) */
    const float dn = n - start_n;
    const float de = e - start_e;
    return (occ[i * N + j] < OCC_THR) && ((dn * dn + de * de) <= (start_escape_m * start_escape_m));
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

/* Reduce the dense path to waypoints: extend each segment while every skipped
 * point stays within `tol` of the chord and the chord is collision free. */
static int simplify(int np, float tol, float *out_ne, int max_pts)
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
            if (ok && los_free(path_n[a], path_e[a], path_n[m], path_e[m])) {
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

int FC_Planner_Plan(float n0, float e0, float yaw0, float n1, float e1, float *out_ne, int max_pts)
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
    if (los_free(n0, e0, n1, e1)) {
        out_ne[0] = n1;
        out_ne[1] = e1;
        return 1;
    }

    start_n = n0;
    start_e = e0;
    start_escape_m = ((float)infl_r + 1.0f) * FC_PLANNER_RES_M;
    heuristic_from(gi, gj);
    if (!cell_blocked(si, sj) && (h2d[si * N + sj] == H_INF)) {
        return -1;   /* no grid path at all: Hybrid A* cannot find one either */
    }

    static const float k_of[5] = { -1.0f, -0.5f, 0.0f, 0.5f, 1.0f };
    memset(closed_hdg, 0, sizeof(closed_hdg));
    heap_n = 0U;
    uint32_t used = 1U;
    nodes[0] = (ha_node_t){ n0, e0, wrap_pi(yaw0), 0.0f, 0U, 0, 0U };
    heap_push((uint32_t)(100.0f * heuristic(n0, e0, n1, e1)), 0U);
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
            if (used >= FC_PLANNER_HA_NODES) { return -1; }   /* search budget exhausted */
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
        return -1;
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

    /* coarser simplification if the waypoint budget is too small */
    for (float tol = HA_SIMPLIFY; tol < 20.0f; tol *= 2.0f) {
        const int n = simplify(np, tol, out_ne, max_pts);
        if (n > 0) {
            out_ne[2 * (n - 1)] = n1;           /* the last point is exactly the goal */
            out_ne[2 * (n - 1) + 1] = e1;
            return n;
        }
    }
    return -1;
}
