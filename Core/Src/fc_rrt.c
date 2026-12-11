/**
 * @file    fc_rrt.c
 * @brief   RRT* route search with distinct alternatives (see fc_rrt.h).
 */
#include "fc_rrt.h"
#include "fc_planner.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

typedef struct {
    float n;
    float e;
    float cost;        /* path length from the start (m) */
    int16_t parent;
} rrt_node_t;

static rrt_node_t tree[FC_RRT_NODES];
static uint32_t rng;

/* clearance rules of one search */
static float s_n0, s_e0, s_d0;     /* start and its clearance */
static float s_n1, s_e1, s_d1;     /* goal and its clearance */
static float s_clear;
/* corridors of the routes already found: later runs keep out of them so they
 * look for another way round */
static const fc_rrt_route_t *s_avoid;
static int s_n_avoid;

static float dist_to_segment(float pn, float pe, float an, float ae, float bn, float be)
{
    const float dn = bn - an;
    const float de = be - ae;
    const float l2 = dn * dn + de * de;
    float t = (l2 > 1e-6f) ? (((pn - an) * dn + (pe - ae) * de) / l2) : 0.0f;
    t = fmaxf(0.0f, fminf(1.0f, t));
    return hypotf(pn - (an + t * dn), pe - (ae + t * de));
}

static bool in_known_corridor(float n, float e)
{
    if ((hypotf(n - s_n0, e - s_e0) < FC_RRT_DISTINCT_M) || (hypotf(n - s_n1, e - s_e1) < FC_RRT_DISTINCT_M)) {
        return false;          /* every route shares its two ends */
    }
    for (int r = 0; r < s_n_avoid; r++) {
        float pn = s_n0;
        float pe = s_e0;
        for (int k = 0; k < s_avoid[r].n_pts; k++) {
            if (dist_to_segment(n, e, pn, pe, s_avoid[r].pts[2 * k], s_avoid[r].pts[2 * k + 1]) <
                (0.5f * FC_RRT_DISTINCT_M)) {
                return true;
            }
            pn = s_avoid[r].pts[2 * k];
            pe = s_avoid[r].pts[2 * k + 1];
        }
    }
    return false;
}

static float urand(void)
{
    rng = rng * 1664525U + 1013904223U;
    return ((float)(rng >> 8) + 0.5f) * (1.0f / 16777216.0f);
}

/* required clearance at a point: the margin, relaxed next to a start or goal
 * that is itself closer (leave / arrive without getting any closer) */
static float need_at(float n, float e)
{
    float lim = s_clear;
    if (hypotf(n - s_n0, e - s_e0) < (s_clear + 1.0f)) {
        lim = fminf(lim, s_d0 - 0.05f);
    }
    if (hypotf(n - s_n1, e - s_e1) < (s_clear + 1.0f)) {
        lim = fminf(lim, s_d1 - 0.05f);
    }
    return lim;
}

static bool edge_free(float n0, float e0, float n1, float e1)
{
    const float len = hypotf(n1 - n0, e1 - e0);
    const int steps = (int)(len / 0.2f) + 1;
    for (int k = 0; k <= steps; k++) {
        const float t = (float)k / (float)steps;
        const float n = n0 + t * (n1 - n0);
        const float e = e0 + t * (e1 - e0);
        if (FC_Planner_Distance(n, e, NULL, NULL) < need_at(n, e)) {
            return false;
        }
    }
    return true;
}

static float route_min_clear(float n0, float e0, const float *pts, int n)
{
    float m = 1e9f;
    float pn = n0;
    float pe = e0;
    for (int k = 0; k < n; k++) {
        const float len = hypotf(pts[2 * k] - pn, pts[2 * k + 1] - pe);
        const int steps = (int)(len / 0.2f) + 1;
        for (int q = 0; q <= steps; q++) {
            const float t = (float)q / (float)steps;
            m = fminf(m, FC_Planner_Distance(pn + t * (pts[2 * k] - pn), pe + t * (pts[2 * k + 1] - pe), NULL, NULL));
        }
        pn = pts[2 * k];
        pe = pts[2 * k + 1];
    }
    return m;
}

/* one RRT* run; returns the goal-connected node with the lowest cost or -1 */
static int grow(uint32_t seed, int *count)
{
    rng = seed;
    const float lo_n = fminf(s_n0, s_n1) - FC_RRT_MARGIN_M;
    const float hi_n = fmaxf(s_n0, s_n1) + FC_RRT_MARGIN_M;
    const float lo_e = fminf(s_e0, s_e1) - FC_RRT_MARGIN_M;
    const float hi_e = fmaxf(s_e0, s_e1) + FC_RRT_MARGIN_M;
    int used = 1;
    tree[0].n = s_n0;
    tree[0].e = s_e0;
    tree[0].cost = 0.0f;
    tree[0].parent = -1;
    int best = -1;
    float best_cost = 1e9f;
    for (int it = 0; (it < (4 * FC_RRT_NODES)) && (used < FC_RRT_NODES); it++) {
        float sn;
        float se;
        if (urand() < FC_RRT_GOAL_BIAS) {
            sn = s_n1;
            se = s_e1;
        } else {
            sn = lo_n + urand() * (hi_n - lo_n);
            se = lo_e + urand() * (hi_e - lo_e);
        }
        /* nearest node, steer one step towards the sample */
        int near = 0;
        float nd = 1e18f;
        for (int k = 0; k < used; k++) {
            const float d = (tree[k].n - sn) * (tree[k].n - sn) + (tree[k].e - se) * (tree[k].e - se);
            if (d < nd) { nd = d; near = k; }
        }
        nd = sqrtf(nd);
        if (nd < 1e-3f) {
            continue;
        }
        const float f = fminf(1.0f, FC_RRT_STEP_M / nd);
        const float xn = tree[near].n + f * (sn - tree[near].n);
        const float xe = tree[near].e + f * (se - tree[near].e);
        if (in_known_corridor(xn, xe) || !edge_free(tree[near].n, tree[near].e, xn, xe)) {
            continue;
        }
        /* choose the cheapest parent in the radius */
        int parent = near;
        float cost = tree[near].cost + hypotf(xn - tree[near].n, xe - tree[near].e);
        for (int k = 0; k < used; k++) {
            const float d = hypotf(tree[k].n - xn, tree[k].e - xe);
            if ((d < FC_RRT_RADIUS_M) && ((tree[k].cost + d) < cost) &&
                edge_free(tree[k].n, tree[k].e, xn, xe)) {
                parent = k;
                cost = tree[k].cost + d;
            }
        }
        const int x = used++;
        tree[x].n = xn;
        tree[x].e = xe;
        tree[x].cost = cost;
        tree[x].parent = (int16_t)parent;
        /* rewire: neighbours that are cheaper through the new node */
        for (int k = 1; k < x; k++) {
            const float d = hypotf(tree[k].n - xn, tree[k].e - xe);
            if ((d < FC_RRT_RADIUS_M) && ((cost + d) < (tree[k].cost - 1e-3f)) &&
                edge_free(xn, xe, tree[k].n, tree[k].e)) {
                /* (descendant costs are left stale; the goal branch is
                 * re-measured at the end) */
                tree[k].parent = (int16_t)x;
                tree[k].cost = cost + d;
            }
        }
        /* reaches the goal? */
        const float dg = hypotf(xn - s_n1, xe - s_e1);
        if ((dg < FC_RRT_STEP_M) && ((cost + dg) < best_cost) && edge_free(xn, xe, s_n1, s_e1)) {
            best = x;
            best_cost = cost + dg;
        }
    }
    *count = used;
    /* the rewiring may have made another goal branch cheaper: re-measure
     * every node next to the goal along its real parent chain */
    best_cost = 1e9f;
    for (int k = 0; k < used; k++) {
        const float dg = hypotf(tree[k].n - s_n1, tree[k].e - s_e1);
        if ((dg >= FC_RRT_STEP_M) || !edge_free(tree[k].n, tree[k].e, s_n1, s_e1)) {
            continue;
        }
        float c = dg;
        int depth = 0;
        for (int a = k; (tree[a].parent >= 0) && (depth <= FC_RRT_NODES); a = tree[a].parent, depth++) {
            const int p = tree[a].parent;
            c += hypotf(tree[a].n - tree[p].n, tree[a].e - tree[p].e);
        }
        if (c < best_cost) {
            best = k;
            best_cost = c;
        }
    }
    return best;
}

/* branch -> start..goal polyline, shortcut greedily, write the route */
static bool extract(int leaf, fc_rrt_route_t *r)
{
    static float bn[FC_RRT_NODES + 2];
    static float be[FC_RRT_NODES + 2];
    int m = 0;
    for (int k = leaf; k >= 0; k = tree[k].parent) {
        bn[m] = tree[k].n;
        be[m] = tree[k].e;
        m++;
        if (m > FC_RRT_NODES) { return false; }
    }
    /* reverse to start..goal, append the goal */
    for (int a = 0, b = m - 1; a < b; a++, b--) {
        const float tn = bn[a]; bn[a] = bn[b]; bn[b] = tn;
        const float te = be[a]; be[a] = be[b]; be[b] = te;
    }
    bn[m] = s_n1;
    be[m] = s_e1;
    m++;
    int n = 0;
    int i = 0;
    float len = 0.0f;
    while (i < (m - 1)) {
        int j = m - 1;
        while ((j > (i + 1)) && !edge_free(bn[i], be[i], bn[j], be[j])) { j--; }
        if (n >= FC_RRT_MAX_PTS) { return false; }
        r->pts[2 * n] = bn[j];
        r->pts[2 * n + 1] = be[j];
        len += hypotf(bn[j] - bn[i], be[j] - be[i]);
        n++;
        i = j;
    }
    r->n_pts = n;
    r->length_m = len;
    r->min_clear_m = route_min_clear(s_n0, s_e0, r->pts, n);
    return n >= 1;
}

/* point at fraction t of a route's length */
static void at_fraction(const fc_rrt_route_t *r, float t, float *on, float *oe)
{
    float target = t * r->length_m;
    float pn = s_n0;
    float pe = s_e0;
    for (int k = 0; k < r->n_pts; k++) {
        const float l = hypotf(r->pts[2 * k] - pn, r->pts[2 * k + 1] - pe);
        if ((target <= l) && (l > 1e-4f)) {
            *on = pn + target / l * (r->pts[2 * k] - pn);
            *oe = pe + target / l * (r->pts[2 * k + 1] - pe);
            return;
        }
        target -= l;
        pn = r->pts[2 * k];
        pe = r->pts[2 * k + 1];
    }
    *on = pn;
    *oe = pe;
}

static bool distinct(const fc_rrt_route_t *a, const fc_rrt_route_t *b)
{
    for (int q = 1; q < 30; q++) {
        float an;
        float ae;
        float bn2;
        float be2;
        at_fraction(a, (float)q / 30.0f, &an, &ae);
        at_fraction(b, (float)q / 30.0f, &bn2, &be2);
        if (hypotf(an - bn2, ae - be2) > FC_RRT_DISTINCT_M) {
            return true;
        }
    }
    return false;
}

int FC_Rrt_Plan(float n0, float e0, float n1, float e1, float clearance_m,
                fc_rrt_route_t *routes, int max_routes)
{
    if ((routes == NULL) || (max_routes < 1)) {
        return 0;
    }
    if (max_routes > FC_RRT_MAX_ROUTES) {
        max_routes = FC_RRT_MAX_ROUTES;
    }
    s_n0 = n0; s_e0 = e0; s_n1 = n1; s_e1 = e1;
    s_clear = clearance_m;
    s_d0 = FC_Planner_Distance(n0, e0, NULL, NULL);
    s_d1 = FC_Planner_Distance(n1, e1, NULL, NULL);
    int found = 0;
    s_avoid = routes;
    for (int run = 0; run < FC_RRT_RUNS; run++) {
        int count = 0;
        /* first run free; the others keep out of what is known (a run that finds
         * nothing new is retried without the constraint on the last run) */
        s_n_avoid = (run == (FC_RRT_RUNS - 1)) ? 0 : found;
        const int leaf = grow(0x9E3779B9U * (uint32_t)(run + 1), &count);
        fc_rrt_route_t r;
        if ((leaf < 0) || !extract(leaf, &r)) {
            continue;
        }
        /* keep it if it is a new way round, or a shorter copy of a known one */
        int same = -1;
        for (int k = 0; k < found; k++) {
            if (!distinct(&r, &routes[k])) { same = k; break; }
        }
        if (same >= 0) {
            if (r.length_m < routes[same].length_m) { routes[same] = r; }
        } else if (found < max_routes) {
            routes[found++] = r;
        } else if (r.length_m < routes[found - 1].length_m) {
            routes[found - 1] = r;
        }
        /* shortest first */
        for (int a = 0; a < found; a++) {
            for (int b = a + 1; b < found; b++) {
                if (routes[b].length_m < routes[a].length_m) {
                    const fc_rrt_route_t t = routes[a];
                    routes[a] = routes[b];
                    routes[b] = t;
                }
            }
        }
    }
    return found;
}
