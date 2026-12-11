/**
 * @file    fc_rrt.h
 * @brief   RRT* route search on the continuous distance field, several distinct
 *          routes per call.
 *
 * Used after the grid search (Hybrid A*) finds nothing: instead of inflated
 * cells it checks every edge against the distance field (clearance >= the
 * requested margin), so it can use passages the inflated grid closes, and it
 * returns whole routes to the goal.
 *
 * Each run grows a tree from the start (goal bias, steering step, choose-parent
 * and rewire inside a radius: RRT*), then shortcuts the best branch to the goal.
 * Several runs with different seeds give routes that may go round obstacles on
 * different sides; routes that differ by more than FC_RRT_DISTINCT_M somewhere
 * are kept as alternatives, sorted by length. Deterministic (fixed seeds).
 */
#ifndef FC_RRT_H
#define FC_RRT_H

#include <stdbool.h>
#include <stdint.h>

#define FC_RRT_NODES        900     /* tree size per run */
#define FC_RRT_STEP_M       1.5f    /* steering step */
#define FC_RRT_RADIUS_M     3.5f    /* choose-parent / rewire radius */
#define FC_RRT_GOAL_BIAS    0.1f
#define FC_RRT_MARGIN_M     15.0f   /* sampling box: start/goal box grown by this */
#define FC_RRT_RUNS         4       /* seeds per call */
#define FC_RRT_MAX_ROUTES   3       /* distinct routes kept */
#define FC_RRT_DISTINCT_M   3.0f    /* routes this far apart somewhere are different */
#define FC_RRT_MAX_PTS      20

typedef struct {
    int n_pts;                       /* points after the start, the last is the goal */
    float pts[2 * FC_RRT_MAX_PTS];   /* north, east pairs */
    float length_m;
    float min_clear_m;
} fc_rrt_route_t;

#ifdef __cplusplus
extern "C" {
#endif

/* Search routes from (n0, e0) to (n1, e1) keeping clearance_m from mapped
 * obstacles (a start already closer may only move away). Returns the number of
 * distinct routes written to routes[] (shortest first), 0 if none was found. */
int FC_Rrt_Plan(float n0, float e0, float n1, float e1, float clearance_m,
                fc_rrt_route_t *routes, int max_routes);

#ifdef __cplusplus
}
#endif

#endif /* FC_RRT_H */
