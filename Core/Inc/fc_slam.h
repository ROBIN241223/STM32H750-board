/* Lidar SLAM (2-D, Hector-style): localisation without GPS.
 *
 * Every lidar scan is matched against the occupancy map built from the
 * previous scans: Gauss-Newton on the scan end points over the bilinearly
 * interpolated map, coarse (0.4 m) then fine (0.2 m) grid, for the pose
 * (north, east, heading). A good match then adds the scan to the map. Between
 * scans the accelerometer (rotated to north/east) predicts velocity and
 * position, corrected by every match (alpha-beta); along a direction the
 * walls do not constrain (a street) the match keeps that prediction. The
 * estimator gets that position and velocity in place of GPS.
 *
 * The map frame is NED with its origin at the pose given to FC_Slam_Init (the
 * takeoff point = home) and north from the estimator's heading then. Altitude
 * is not estimated here (barometer). The lidar scans one horizontal plane:
 * walls are taken as vertical, so the map holds for every altitude.
 */
#ifndef FC_SLAM_H
#define FC_SLAM_H

#include <stdbool.h>
#include <stdint.h>

#define FC_SLAM_RES_M        0.2f      /* fine grid; the coarse one is twice that */
#define FC_SLAM_CELLS        400U      /* 80 x 80 m around the takeoff point */
#define FC_SLAM_MIN_POINTS   20U       /* fewer end points in the map: no match */
#define FC_SLAM_MIN_SCORE    0.35f     /* mean map value at the end points for a good match */
#define FC_SLAM_MAX_JUMP_M   1.0f      /* a match further than this from the prediction is refused */
#define FC_SLAM_LOST_S       2.0f      /* without a good match this long: position not valid */

typedef struct {
    float n, e, yaw;          /* pose of the last scan (map frame) */
    float pn, pe;             /* predicted position now */
    float vn, ve;             /* velocity (alpha-beta filter) */
    float yaw_est_prev;       /* the estimator's heading at the last scan */
    float since_match_s;      /* time since the last good match */
    float since_scan_s;
    float score;              /* last match quality, 0..1 */
    float jump_m;             /* last correction from the prediction */
    uint32_t scans;
    uint32_t matched;
    uint32_t rejected;
    uint32_t inited;
} fc_slam_t;

void FC_Slam_Init(fc_slam_t *s, float n, float e, float yaw);

/* control rate: predicts position and velocity with the horizontal
 * acceleration (acc_ne, m/s^2, NULL = none), see FC_Slam_AccelNed */
void FC_Slam_Propagate(fc_slam_t *s, const float acc_ne[2], float dt);

/* horizontal acceleration (north, east) from the accelerometer's specific
 * force (body FRD, m/s^2) and the attitude: gravity is vertical, so the
 * horizontal part of R*f is the vehicle's horizontal acceleration */
void FC_Slam_AccelNed(float roll, float pitch, float yaw, const float f_body[3], float acc_ne[2]);

/* one scan: ranges (m, <= 0 none) of `count` beams, body FRD clockwise from
 * the nose, angle0 + k*step; yaw_est/roll/pitch from the estimator. Returns
 * true when it matched (and the map was updated). */
bool FC_Slam_AddScan(fc_slam_t *s, const float *ranges, uint32_t count, float angle0_rad,
                     float step_rad, float max_range_m, float yaw_est, float roll, float pitch);

/* position valid: a good match within FC_SLAM_LOST_S */
bool FC_Slam_Valid(const fc_slam_t *s);

/* occupied cells of the fine map (centres, north/east pairs) into out, at
 * most max_cells; returns how many (display) */
uint32_t FC_Slam_Occupied(float *out_ne, uint32_t max_cells);

/* map value 0..1 (occupied) at a point, for display and tests */
float FC_Slam_MapValue(float n, float e);

#endif
