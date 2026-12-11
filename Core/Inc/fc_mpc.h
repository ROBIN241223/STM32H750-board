/**
 * @file    fc_mpc.h
 * @brief   Sampling MPC fallback route search on the vehicle dynamics.
 *
 * Used when the grid search (Hybrid A*) finds no route: its inflated cells can
 * close a passage that the vehicle still fits through. The MPC optimises the
 * horizontal acceleration over a short horizon (receding: re-solved about once
 * a second) on a double-integrator model with acceleration and speed limits,
 * using the continuous distance field instead of inflated cells:
 *
 *   cost = sum  w_clear * max(0, SOFT - d)^2 + w_acc * |a|^2 + w_du * |da|^2 + w_prog * togo(p)
 *        + w_goal * togo(p_end)
 *   hard: d >= FC_MPC_HARD_CLEAR_M on every step
 *
 * togo() is a grid Dijkstra cost-to-go to the goal where only cells closer than
 * FC_MPC_HARD_CLEAR_M to an obstacle are blocked. The optimiser is the
 * cross-entropy method over piecewise-constant accelerations, warm-started from
 * the previous solution; it is deterministic (fixed pseudo-random sequence).
 */
#ifndef FC_MPC_H
#define FC_MPC_H

#include <stdbool.h>
#include <stdint.h>

#define FC_MPC_DT            0.2f    /* model step (s) */
#define FC_MPC_STEPS         30      /* 6 s horizon */
#define FC_MPC_SEGS          6       /* piecewise-constant acceleration, 1 s each */
#define FC_MPC_SAMPLES       96
#define FC_MPC_ELITES        10
#define FC_MPC_ITERS         5
#define FC_MPC_VMAX          1.0f    /* speed limit in the passage (m/s) */
#define FC_MPC_AMAX          1.5f    /* acceleration limit (m/s^2) */
#define FC_MPC_HARD_CLEAR_M  0.85f   /* to mapped cell centres: frame 0.35 + half cell 0.25 + 0.25 m */
#define FC_MPC_SOFT_CLEAR_M  1.5f
#define FC_MPC_MAX_PTS       FC_MPC_SEGS

#ifdef __cplusplus
extern "C" {
#endif

void FC_Mpc_Reset(void);

/* Solve from (pos, vel) towards the goal. Returns the number of route points
 * written to out_ne (north, east pairs, one per second of the trajectory), or 0
 * when no trajectory both keeps the hard clearance and gets closer to the goal.
 * min_clear_m (optional) receives the smallest clearance along the result. */
int FC_Mpc_Plan(const float pos_ne[2], const float vel_ne[2], float goal_n, float goal_e,
                float *out_ne, int max_pts, float *min_clear_m);

#ifdef __cplusplus
}
#endif

#endif /* FC_MPC_H */
