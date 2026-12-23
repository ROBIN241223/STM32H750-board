#include "flight_controller.h"
#include "ros2_motor.h"
#include "fc_position.h"
#include "fc_rate.h"
#include "fc_sched.h"
#include "fc_orb.h"
#include "fc_param.h"
#include "fc_gps.h"
#include "fc_compass.h"
#include "fc_mission.h"
#include "fc_hover.h"
#include "fc_adapt.h"
#include "ros2_sensor.h"
#include "gps_port.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>

/* In-air companion link loss timeout before the fallback (PX4 COM_OF_LOSS_T). */
#define FC_LINK_LOSS_AIR_MS 1000U

static imu_port_t primary_imu;
static imu_port_t secondary_imu;
static fc_estimator_config_t estimator_config;
static fc_estimator_state_t estimator_state;
static fc_gps_config_t gps_config;
static fc_gps_state_t gps_state;
static fc_compass_config_t compass_config;
static fc_compass_state_t compass_state;
static gps_port_t gps_port;
static uint32_t gps_fuse_enabled;
static fc_attitude_config_t attitude_config;
static fc_rate_config_t rate_config;
static fc_mixer_config_t mixer_config;
static fc_position_config_t position_config;
static fc_position_setpoint_t position_setpoint;
static fc_position_out_t position_out;
static fc_land_config_t land_config;
static fc_land_state_t land_state;
static fc_land_out_t land_out;
static fc_guard_config_t guard_config;
static fc_guard_state_t guard_state;
static fc_guard_out_t guard_out;
static fc_setpoint_t setpoint;
static fc_health_t health;
static bool position_mode;
static TickType_t last_control_tick;
static fc_sched_t control_sched;
static fc_mission_config_t mission_config;
static fc_mission_t mission;
static fc_mission_item_t mission_staging[FC_MISSION_MAX_ITEMS];
static uint32_t mission_staging_count;
static uint32_t mission_staging_expected;
static bool mission_start_requested;
static fc_hover_t hover;            /* hover thrust (mass) estimate of this flight */
static fc_adapt_t adapt;
static float batt_v_nom;            /* BAT_V_NOM, 0 = no sag compensation */
static float batt_v_filt;
static float hover_param;           /* MPC_THR_HOVER: where each flight starts */

/* Latest state snapshot shared with the telemetry scheduler callbacks.      */
typedef struct {
    fc_estimator_state_t estimator;
    fc_gps_state_t gps;
    fc_motor_output_t output;
    uint32_t output_valid;
    uint32_t armed;
    uint32_t guard_mode;
    uint32_t landed;
    uint32_t nav_state;
    /* control chain of the last cycle, for the ground link (zero while not flying) */
    float rate_sp[3];
    float torque[3];
    float thrust_norm;
    float attitude_sp[4];
    float yaw_rate_sp;
    fc_position_setpoint_t trajectory;
    uint32_t trajectory_valid;
    uint32_t mission_cmd;
    float mag_ut[3];
    uint32_t mag_valid;
    float gyro_bias_rad_s[3];
} fc_telemetry_ctx_t;
static fc_telemetry_ctx_t telemetry;

/* Rate PID tuning requests from other tasks (RF link), applied in FC_Task. */
static const char *const rate_pid_names[3][3] = {
    { "MC_ROLLRATE_P", "MC_ROLLRATE_I", "MC_ROLLRATE_D" },
    { "MC_PITCHRATE_P", "MC_PITCHRATE_I", "MC_PITCHRATE_D" },
    { "MC_YAWRATE_P", "MC_YAWRATE_I", "MC_YAWRATE_D" },
};
static volatile uint32_t rate_pid_pending;   /* bit n = axis n waiting */
static float rate_pid_req[3][3];

bool FC_RatePid_Request(uint32_t axis, float kp, float ki, float kd)
{
    const float g[3] = { kp, ki, kd };
    bool ok = axis < 3U;
    for (uint32_t i = 0U; ok && (i < 3U); i++) {
        ok = isfinite(g[i]) && (g[i] >= 0.0f) && (g[i] <= 10.0f);
    }
    if (!ok) {
        return false;
    }
    taskENTER_CRITICAL();
    ok = (rate_pid_pending & (1UL << axis)) == 0U;
    if (ok) {
        memcpy(rate_pid_req[axis], g, sizeof(g));
        rate_pid_pending |= (1UL << axis);
    }
    taskEXIT_CRITICAL();
    return ok;
}

bool FC_RatePid_Get(uint32_t axis, float *kp, float *ki, float *kd)
{
    if ((axis >= 3U) || (kp == NULL) || (ki == NULL) || (kd == NULL)) {
        return false;
    }
    return FC_Param_GetFloat(rate_pid_names[axis][0], kp) &&
           FC_Param_GetFloat(rate_pid_names[axis][1], ki) &&
           FC_Param_GetFloat(rate_pid_names[axis][2], kd);
}

/* Called from FC_Task only. The guard snapshots P/D as its base gains and
 * restores them when it leaves STAB/RECOVER, so the snapshot is updated too. */
static void apply_rate_pid_requests(void)
{
    if ((rate_pid_pending == 0U) || (guard_state.mode != FC_GUARD_MODE_NORMAL)) {
        return;
    }
    taskENTER_CRITICAL();
    for (uint32_t a = 0U; a < 3U; a++) {
        if ((rate_pid_pending & (1UL << a)) == 0U) {
            continue;
        }
        rate_config.gain_rate_p[a] = rate_pid_req[a][0];
        rate_config.gain_rate_i[a] = rate_pid_req[a][1];
        rate_config.gain_rate_d[a] = rate_pid_req[a][2];
        guard_state.base_gain_rate_p[a] = rate_pid_req[a][0];
        guard_state.base_gain_rate_d[a] = rate_pid_req[a][2];
        for (uint32_t k = 0U; k < 3U; k++) {
            (void)FC_Param_SetFloat(rate_pid_names[a][k], rate_pid_req[a][k]);
        }
    }
    rate_pid_pending = 0U;
    taskEXIT_CRITICAL();
}

/* PX4 work-queue style callbacks, run cooperatively by FC_Sched_Tick.       */
static void publish_sensors(void *ctx, uint32_t elapsed_us)
{
    fc_telemetry_ctx_t *t = (fc_telemetry_ctx_t *)ctx;
    fc_orb_sensor_gyro_t gyro;
    fc_orb_sensor_accel_t accel;
    uint64_t ts_us = (uint64_t)xTaskGetTickCount() * 1000U;
    (void)elapsed_us;

    memset(&gyro, 0, sizeof(gyro));
    gyro.timestamp_us = ts_us;
    memcpy(gyro.gyro_rad_s, t->estimator.gyro_rad_s, sizeof(gyro.gyro_rad_s));
    FC_Orb_Publish(FC_ORB_SENSOR_GYRO, &gyro);

    memset(&accel, 0, sizeof(accel));
    accel.timestamp_us = ts_us;
    memcpy(accel.accel_mps2, t->estimator.accel_mps2, sizeof(accel.accel_mps2));
    FC_Orb_Publish(FC_ORB_SENSOR_ACCEL, &accel);
}

/* Published on its own slower slot: a receiver runs at 1-10 Hz, so republishing
 * the same fix at 500 Hz would tell subscribers nothing new while flooding the
 * bus. Without this the topic stays invalid forever and a ground station has no
 * way to tell "no receiver" from "topic never wired up". */
static void publish_gps(void *ctx, uint32_t elapsed_us)
{
    fc_telemetry_ctx_t *t = (fc_telemetry_ctx_t *)ctx;
    fc_orb_sensor_gps_t gps;
    (void)elapsed_us;

    memset(&gps, 0, sizeof(gps));
    gps.timestamp_us = (uint64_t)xTaskGetTickCount() * 1000U;
    gps.lat_deg = t->gps.last_lat_deg;
    gps.lon_deg = t->gps.last_lon_deg;
    gps.alt_m = t->gps.alt_m;
    gps.hdop = t->gps.hdop;
    gps.num_sats = t->gps.num_sats;
    gps.fix_type = t->gps.fix_type;
    memcpy(gps.vel_ned, t->gps.vel_ned, sizeof(gps.vel_ned));
    if (FC_GPS_GetLocal(&t->gps, gps.pos_ned, NULL)) {
        gps.pos_valid = 1U;
    }
    FC_Orb_Publish(FC_ORB_SENSOR_GPS, &gps);
}

static void publish_attitude(void *ctx, uint32_t elapsed_us)
{
    fc_telemetry_ctx_t *t = (fc_telemetry_ctx_t *)ctx;
    fc_orb_vehicle_attitude_t att;
    (void)elapsed_us;

    memset(&att, 0, sizeof(att));
    att.timestamp_us = (uint64_t)xTaskGetTickCount() * 1000U;
    att.q[0] = t->estimator.q_w;
    att.q[1] = t->estimator.q_x;
    att.q[2] = t->estimator.q_y;
    att.q[3] = t->estimator.q_z;
    att.roll_rad = t->estimator.roll_rad;
    att.pitch_rad = t->estimator.pitch_rad;
    att.yaw_rad = t->estimator.yaw_rad;
    memcpy(att.gyro_rad_s, t->estimator.gyro_rad_s, sizeof(att.gyro_rad_s));
    FC_Orb_Publish(FC_ORB_VEHICLE_ATTITUDE, &att);
}

static void publish_actuators(void *ctx, uint32_t elapsed_us)
{
    fc_telemetry_ctx_t *t = (fc_telemetry_ctx_t *)ctx;
    (void)elapsed_us;
    if (t->output_valid != 0U) {
        FC_Orb_Publish(FC_ORB_ACTUATOR_OUTPUTS, &t->output);
    }
}

static void publish_status(void *ctx, uint32_t elapsed_us)
{
    fc_telemetry_ctx_t *t = (fc_telemetry_ctx_t *)ctx;
    fc_orb_vehicle_status_t status;
    (void)elapsed_us;

    memset(&status, 0, sizeof(status));
    status.timestamp_us = (uint64_t)xTaskGetTickCount() * 1000U;
    status.armed = t->armed;
    status.guard_mode = t->guard_mode;
    status.landed = t->landed;
    status.nav_state = t->nav_state;
    FC_Orb_Publish(FC_ORB_VEHICLE_STATUS, &status);
}

/* setpoints, torque and estimator internals for the RF link (rf_link.c) */
static void publish_control(void *ctx, uint32_t elapsed_us)
{
    fc_telemetry_ctx_t *t = (fc_telemetry_ctx_t *)ctx;
    const uint64_t ts_us = (uint64_t)xTaskGetTickCount() * 1000U;
    fc_orb_vehicle_local_position_t lp;
    fc_orb_attitude_setpoint_t att_sp;
    fc_orb_rates_setpoint_t rates_sp;
    fc_orb_torque_setpoint_t torque_sp;
    fc_orb_thrust_setpoint_t thrust_sp;
    fc_orb_trajectory_setpoint_t traj;
    fc_orb_estimator_status_t est;
    (void)elapsed_us;

    memset(&lp, 0, sizeof(lp));
    lp.timestamp_us = ts_us;
    memcpy(lp.pos_ned, t->estimator.pos_ned, sizeof(lp.pos_ned));
    memcpy(lp.vel_ned, t->estimator.vel_ned, sizeof(lp.vel_ned));
    lp.pos_valid = t->estimator.pos_valid;
    FC_Orb_Publish(FC_ORB_VEHICLE_LOCAL_POSITION, &lp);

    memset(&att_sp, 0, sizeof(att_sp));
    att_sp.timestamp_us = ts_us;
    memcpy(att_sp.q, t->attitude_sp, sizeof(att_sp.q));
    att_sp.yaw_rate_sp = t->yaw_rate_sp;
    FC_Orb_Publish(FC_ORB_VEHICLE_ATTITUDE_SETPOINT, &att_sp);

    rates_sp.timestamp_us = ts_us;
    rates_sp.roll_rate = t->rate_sp[0];
    rates_sp.pitch_rate = t->rate_sp[1];
    rates_sp.yaw_rate = t->rate_sp[2];
    FC_Orb_Publish(FC_ORB_VEHICLE_RATES_SETPOINT, &rates_sp);

    torque_sp.timestamp_us = ts_us;
    torque_sp.x = t->torque[0];
    torque_sp.y = t->torque[1];
    torque_sp.z = t->torque[2];
    FC_Orb_Publish(FC_ORB_VEHICLE_TORQUE_SETPOINT, &torque_sp);

    thrust_sp.timestamp_us = ts_us;
    thrust_sp.x = 0.0f;
    thrust_sp.y = 0.0f;
    thrust_sp.z = -t->thrust_norm;   /* PX4 convention: body FRD, up is -z */
    FC_Orb_Publish(FC_ORB_VEHICLE_THRUST_SETPOINT, &thrust_sp);

    memset(&traj, 0, sizeof(traj));
    traj.timestamp_us = ts_us;
    memcpy(traj.pos_ned, t->trajectory.position_ned, sizeof(traj.pos_ned));
    memcpy(traj.vel_ned, t->trajectory.velocity_ned, sizeof(traj.vel_ned));
    traj.valid = t->trajectory_valid;
    traj.mission_cmd = t->mission_cmd;
    FC_Orb_Publish(FC_ORB_TRAJECTORY_SETPOINT, &traj);

    memset(&est, 0, sizeof(est));
    est.timestamp_us = ts_us;
    memcpy(est.gyro_bias_rad_s, t->gyro_bias_rad_s, sizeof(est.gyro_bias_rad_s));
    memcpy(est.mag_ut, t->mag_ut, sizeof(est.mag_ut));
    est.mag_valid = t->mag_valid;
    FC_Orb_Publish(FC_ORB_ESTIMATOR_STATUS, &est);
}

static float absolute_difference(float a, float b)
{
    return fabsf(a - b);
}

static bool samples_consistent(const fc_imu_sample_t *primary, const fc_imu_sample_t *secondary)
{
    float gyro_delta = 0.0f;
    float accel_delta = 0.0f;
    for (uint32_t i = 0U; i < 3U; i++) {
        gyro_delta += absolute_difference(primary->gyro_rad_s[i], secondary->gyro_rad_s[i]);
        accel_delta += absolute_difference(primary->accel_mps2[i], secondary->accel_mps2[i]);
    }
    return (gyro_delta < 2.0f) && (accel_delta < 5.0f);
}

static void setpoint_attitude_from_angles(float roll, float pitch, float yaw, float attitude_sp[4])
{
    float cr = cosf(roll * 0.5f);
    float sr = sinf(roll * 0.5f);
    float cp = cosf(pitch * 0.5f);
    float sp = sinf(pitch * 0.5f);
    float cy = cosf(yaw * 0.5f);
    float sy = sinf(yaw * 0.5f);
    attitude_sp[0] = cr * cp * cy + sr * sp * sy;
    attitude_sp[1] = sr * cp * cy - cr * sp * sy;
    attitude_sp[2] = cr * sp * cy + sr * cp * sy;
    attitude_sp[3] = cr * cp * sy - sr * sp * cy;
}

bool FC_Init(const imu_port_t *primary, const imu_port_t *secondary)
{
    if ((primary == NULL) || (secondary == NULL)) {
        return false;
    }
    primary_imu = *primary;
    secondary_imu = *secondary;
    if (primary_imu.init != NULL) {
        (void)primary_imu.init(primary_imu.context);
    }
    if (secondary_imu.init != NULL) {
        (void)secondary_imu.init(secondary_imu.context);
    }
    FC_Estimator_ConfigDefault(&estimator_config);
    FC_Estimator_Init(&estimator_config, &estimator_state);
    FC_GPS_ConfigDefault(&gps_config);
    FC_GPS_Init(&gps_config, &gps_state);
    FC_Compass_ConfigDefault(&compass_config);
    FC_Compass_Init(&compass_config, &compass_state);
    GPS_Port_UartBind(&gps_port);
    if ((gps_port.init != NULL) && !gps_port.init(gps_port.context)) {
        /* No receiver: keep the null port so the loop sees "no fix" instead of
         * dereferencing a port that was never bound. */
        GPS_Port_Null_Init(&gps_port);
    }
    FC_Position_ConfigDefault(&position_config);
    FC_Mission_ConfigDefault(&mission_config);
    FC_Mission_Init(&mission);
    mission_staging_count = mission_staging_expected = 0U;
    mission_start_requested = false;
    FC_Attitude_ConfigDefault(&attitude_config);
    FC_RateControl_ConfigDefault(&rate_config);
    FC_Mixer_ConfigDefault(&mixer_config);
    FC_Land_ConfigDefault(&land_config);
    FC_Guard_ConfigDefault(&guard_config);
    /* Params are the single source of tuning; Apply runs before *_Init so the
     * guard's base-config snapshot contains the parameter-applied gains.     */
    FC_Param_Init();
    FC_Param_Apply(&attitude_config, &rate_config, &position_config,
                   &land_config, &guard_config, &mixer_config,
                   &gps_config, &compass_config);
    FC_Adapt_ConfigDefault(&adapt);
    FC_Param_ApplyAdapt(&adapt);
    batt_v_filt = 0.0f;
    (void)FC_Param_GetFloat("BAT_V_NOM", &batt_v_nom);
    hover_param = position_config.hover_thrust;
    FC_Hover_Init(&hover, hover_param);
    {
        int32_t fuse = 0;
        gps_fuse_enabled = (FC_Param_GetInt("GPS_FUSE", &fuse) && (fuse != 0)) ? 1U : 0U;
    }
    FC_Orb_Init();
    FC_Sched_Init(&control_sched);
    FC_Sched_Add(&control_sched, 2000U, publish_sensors, &telemetry);
    FC_Sched_Add(&control_sched, 200000U, publish_gps, &telemetry);
    FC_Sched_Add(&control_sched, 20000U, publish_attitude, &telemetry);
    FC_Sched_Add(&control_sched, 20000U, publish_actuators, &telemetry);
    FC_Sched_Add(&control_sched, 100000U, publish_status, &telemetry);
    FC_Sched_Add(&control_sched, 20000U, publish_control, &telemetry);
    memset(&telemetry, 0, sizeof(telemetry));
    FC_Estimator_Init(&estimator_config, &estimator_state);
    FC_Land_Init(&land_config, &land_state);
    memset(&land_out, 0, sizeof(land_out));
    FC_Guard_Init(&guard_config, &guard_state, &attitude_config, &rate_config);
    memset(&guard_out, 0, sizeof(guard_out));
    memset(&setpoint, 0, sizeof(setpoint));
    memset(&position_setpoint, 0, sizeof(position_setpoint));
    memset(&position_out, 0, sizeof(position_out));
    memset(&health, 0, sizeof(health));
    position_mode = false;
    last_control_tick = xTaskGetTickCount();
    return true;
}

void FC_Setpoint_Update(const fc_setpoint_t *new_setpoint)
{
    if (new_setpoint == NULL) {
        return;
    }
    taskENTER_CRITICAL();
    setpoint = *new_setpoint;
    setpoint.thrust_norm = fminf(fmaxf(setpoint.thrust_norm, 0.0f), 1.0f);
    if (!setpoint.armed) {
        position_mode = false;
    }
    taskEXIT_CRITICAL();
}

void FC_PositionSetpoint_Update(const fc_position_setpoint_t *new_setpoint)
{
    if ((new_setpoint == NULL) || !setpoint.armed) {
        return;
    }
    taskENTER_CRITICAL();
    mission_start_requested = false;
    position_setpoint = *new_setpoint;
    position_mode = true;
    taskEXIT_CRITICAL();
}

bool FC_Mission_Begin(uint32_t count)
{
    if ((count == 0U) || (count > FC_MISSION_MAX_ITEMS) || setpoint.armed) return false;
    taskENTER_CRITICAL();
    mission_staging_count = 0U;
    mission_staging_expected = count;
    mission_start_requested = false;
    FC_Mission_Reset(&mission);
    taskEXIT_CRITICAL();
    return true;
}

bool FC_Mission_Add(uint32_t seq, const fc_mission_item_t *item)
{
    if ((item == NULL) || (seq >= mission_staging_expected) || setpoint.armed) return false;
    taskENTER_CRITICAL();
    if (seq != mission_staging_count) { taskEXIT_CRITICAL(); return false; }
    mission_staging[seq] = *item;
    mission_staging_count++;
    taskEXIT_CRITICAL();
    return true;
}

bool FC_Mission_Commit(void)
{
    if (setpoint.armed || mission_staging_expected == 0U ||
        mission_staging_count != mission_staging_expected) return false;
    taskENTER_CRITICAL();
    FC_Mission_Reset(&mission);
    for (uint32_t i = 0U; i < mission_staging_count; i++) {
        const fc_mission_item_t *it = &mission_staging[i];
        if (!FC_Mission_Append(&mission, it->cmd, it->p1, it->p2, it->p3,
                               it->p4, it->x, it->y, it->z)) {
            FC_Mission_Reset(&mission);
            taskEXIT_CRITICAL();
            return false;
        }
    }
    FC_Mission_RoundWaypoints(&mission);
    taskEXIT_CRITICAL();
    return true;
}

bool FC_Mission_StartCommand(void)
{
    if (FC_Mission_Count(&mission) == 0U) return false;
    taskENTER_CRITICAL();
    mission_start_requested = true;
    taskEXIT_CRITICAL();
    return true;
}

void FC_Mission_Abort(void)
{
    taskENTER_CRITICAL();
    mission_start_requested = false;
    position_mode = false;
    FC_Mission_Reset(&mission);
    taskEXIT_CRITICAL();
}

void FC_Request_Disarm(void)
{
    taskENTER_CRITICAL();
    setpoint.armed = false;
    position_mode = false;
    taskEXIT_CRITICAL();
    FC_Attitude_Reset(&attitude_config);
    FC_RateControl_Reset(&rate_config);
    FC_Position_Reset(&position_config);
    FC_Guard_Reset(&guard_config, &guard_state, &attitude_config, &rate_config);
    FC_Land_Init(&land_config, &land_state);
    ROS2_Motor_FlightFault();
}

const fc_health_t *FC_GetHealth(void)
{
    return &health;
}

void FC_Task(void *argument)
{
    TickType_t last_wake = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(2U);
    fc_imu_sample_t primary_sample;
    fc_imu_sample_t secondary_sample;
    fc_imu_sample_t corrected_sample;
    fc_imu_sample_t *selected_sample;
    fc_gps_sample_t gps_sample;
    float gps_pos_ned[3] = {0.0f, 0.0f, 0.0f};
    float gps_vel_ned[3] = {0.0f, 0.0f, 0.0f};
    bool adapt_air = false;         /* from 0.5 m up until ground contact */
    bool was_airborne = false;      /* above 0.3 m at the last known position of this flight */
    fc_torque_cmd_t torque;
    fc_motor_output_t output;

    (void)argument;
    /* Watchdog: if this loop stops for 250 ms the chip resets, and reset stops the PWM. */
    DBGMCU->APB4FZ1 |= DBGMCU_APB4FZ1_DBG_IWDG1;   /* but not while a debugger holds the core */
    IWDG1->KR = 0xCCCCU;
    IWDG1->KR = 0x5555U;
    IWDG1->PR = 3U;                               /* LSI 32 kHz / 32 = 1 kHz */
    IWDG1->RLR = 250U;
    while (IWDG1->SR != 0U) {}
    IWDG1->KR = 0xAAAAU;
    for (;;) {
        IWDG1->KR = 0xAAAAU;
        /* Single cooperative tick source; callbacks publish orb topics.     */
        FC_Sched_Tick(&control_sched, 2000U);
        apply_rate_pid_requests();
        telemetry.armed = setpoint.armed ? 1U : 0U;
        telemetry.guard_mode = health.guard_mode;
        telemetry.landed = health.land_landed;
        telemetry.nav_state = position_mode ? 1U : 0U;
        bool primary_ok = (primary_imu.read_latest != NULL) &&
            (primary_imu.read_latest(primary_imu.context, &primary_sample) == IMU_PORT_OK);
        bool secondary_ok = (secondary_imu.read_latest != NULL) &&
            (secondary_imu.read_latest(secondary_imu.context, &secondary_sample) == IMU_PORT_OK);
        float dt;
        health.last_update_tick = xTaskGetTickCount();
        health.imu_ready = primary_ok || secondary_ok;
        health.dual_imu_consistent = true;

        if (primary_ok && secondary_ok) {
            health.dual_imu_consistent = samples_consistent(&primary_sample, &secondary_sample);
        }
        if (!health.imu_ready || !health.dual_imu_consistent) {
            health.fault_flags = !health.imu_ready ? FC_FAULT_IMU_NOT_READY : FC_FAULT_DUAL_DISAGREEMENT;
            health.estimator_ready = false;
            health.output_valid = false;
            ROS2_Motor_FlightFault();
            vTaskDelayUntil(&last_wake, period);
            continue;
        }

        /* Companion link loss, as PX4 handles offboard loss:
         * - on the ground: stop the motors after 100 ms (no commands, no spin);
         * - in the air: keep the last setpoint for FC_LINK_LOSS_AIR_MS
         *   (PX4 COM_OF_LOSS_T, default 1 s), then fall back to position
         *   hold (PX4 COM_OBL_RC_ACT = 0, Position mode), or level flight if
         *   there is no position (PX4 falls back to Stabilized). Missions and
         *   position setpoints do not need the link (PX4 only fails modes that
         *   require the offboard signal). Like PX4, the drone does not go back
         *   to attitude setpoints by itself when the link returns. */
        TickType_t link_age = xTaskGetTickCount() - setpoint.timestamp_ms;
        bool on_ground = (health.land_landed != 0U) ||
            ((estimator_state.pos_valid != 0U) ? (-estimator_state.pos_ned[2] < 0.3f)
                                               : (!was_airborne && (setpoint.thrust_norm < 0.15f)));
        bool link_lost = setpoint.armed &&
            (link_age > pdMS_TO_TICKS(on_ground ? 100U : FC_LINK_LOSS_AIR_MS));
        if (link_lost && on_ground) {
            health.fault_flags = FC_FAULT_OUTPUT;
            health.estimator_ready = false;
            health.output_valid = false;
            ROS2_Motor_FlightFault();
            vTaskDelayUntil(&last_wake, period);
            continue;
        }

        selected_sample = primary_ok ? &primary_sample : &secondary_sample;

        /* --- GNSS: convert and gate the fix before the estimator sees it --- */
        if ((gps_port.read_latest != NULL) &&
            (gps_port.read_latest(gps_port.context, &gps_sample) == GPS_PORT_OK)) {
            gps_sample.timestamp_us = (uint64_t)xTaskGetTickCount() *
                                     (1000000U / configTICK_RATE_HZ);
        /* Keep re-freezing home to the newest good fix while the vehicle is
         * parked, so arming always starts from the position we are actually
         * standing in. Once armed, home is frozen for the rest of the flight.
         * The quality gate matters here: a receiver that has not acquired yet
         * still reports a position, and freezing that would place home
         * hundreds of metres from the launch point. */
            if (!setpoint.armed && FC_GPS_SampleAcceptable(&gps_config, &gps_sample)) {
                (void)FC_GPS_SetHome(&gps_config, &gps_state,
                                     gps_sample.lat_deg, gps_sample.lon_deg, gps_sample.alt_m);
            }
            (void)FC_GPS_Update(&gps_config, &gps_state, &gps_sample);
        }
        FC_GPS_CheckTimeout(&gps_state, (uint64_t)xTaskGetTickCount() *
                                        (1000000U / configTICK_RATE_HZ));
        /* With GPS_FUSE the fix *is* the position estimate; without it the
         * position comes from wherever the caller feeds it (sim ground truth),
         * so existing behaviour is untouched. */
        if (gps_fuse_enabled != 0U) {
            if (FC_GPS_IsValid(&gps_state)) {
                (void)FC_GPS_GetLocal(&gps_state, gps_pos_ned, gps_vel_ned);
                FC_Estimator_FeedPosition(&estimator_state, gps_pos_ned, gps_vel_ned);
            } else {
                estimator_state.pos_valid = 0U;   /* expired: do not fly on an old position */
            }
        }
        if (!setpoint.armed) {
            was_airborne = false;
        } else if (estimator_state.pos_valid != 0U) {
            was_airborne = (-estimator_state.pos_ned[2] > 0.3f);
        }
        /* Published here rather than next to the estimator snapshot so the topic
         * still reports fix quality when an unrelated fault cuts the loop short:
         * a dead GPS is exactly the case an operator needs to see. */
        telemetry.gps = gps_state;

        /* --- magnetometer: correct, rotate, then let the estimator fuse ---- */
        corrected_sample = *selected_sample;
        if (FC_Compass_Update(&compass_config, &compass_state,
                              selected_sample->mag_ut, 0.0f) &&
            FC_Compass_Field(&compass_state, corrected_sample.mag_ut)) {
            corrected_sample.mag_valid = FC_Compass_IsValid(&compass_state) ? 1U : 0U;
        } else {
            corrected_sample.mag_valid = 0U;
        }
        selected_sample = &corrected_sample;

        /* gyro bias is learned on the ground only (armed = motors may spin) */
        FC_Estimator_SetInAir(&estimator_config, setpoint.armed);
        if (!FC_Estimator_Update(&estimator_config, &estimator_state, selected_sample)) {
            health.fault_flags = FC_FAULT_ESTIMATOR;
            health.estimator_ready = false;
            health.output_valid = false;
            ROS2_Motor_FlightFault();
            vTaskDelayUntil(&last_wake, period);
            continue;
        }
        health.estimator_ready = true;
        telemetry.estimator = estimator_state;
        memcpy(telemetry.mag_ut, corrected_sample.mag_ut, sizeof(telemetry.mag_ut));
        telemetry.mag_valid = corrected_sample.mag_valid;
        memcpy(telemetry.gyro_bias_rad_s, estimator_config.gyro_bias_rad_s, sizeof(telemetry.gyro_bias_rad_s));
        /* cleared here, filled in again below only by a cycle that reaches the mixer */
        memset(telemetry.rate_sp, 0, sizeof(telemetry.rate_sp));
        memset(telemetry.torque, 0, sizeof(telemetry.torque));
        telemetry.thrust_norm = 0.0f;
        telemetry.trajectory_valid = 0U;
        telemetry.mission_cmd = FC_Mission_Active(&mission) ? mission.items[mission.index].cmd : 0U;
        if (!setpoint.armed) {
            /* weighed again each flight: the payload may have changed */
            FC_Hover_Init(&hover, hover_param);
            FC_Adapt_Reset(&adapt);
            adapt_air = false;
            position_config.hover_thrust = hover_param;
            land_config.thr_hover = hover_param;
            health.output_valid = false;
            ROS2_Motor_FlightDisarm();
            vTaskDelayUntil(&last_wake, period);
            continue;
        }

        dt = (float)(xTaskGetTickCount() - last_control_tick) / (float)configTICK_RATE_HZ;
        last_control_tick = xTaskGetTickCount();
        if (!isfinite(dt) || (dt < 0.000125f) || (dt > 0.02f)) {
            dt = 0.002f;
        }

        if (mission_start_requested && (estimator_state.pos_valid != 0U)) {
            if (FC_Mission_Start(&mission, &estimator_state)) {
                mission_start_requested = false;
            }
        }

        if (link_lost && !position_mode) {
            /* Attitude setpoints stopped coming: hold where we are if the
             * position is known, otherwise level out on the last thrust. */
            taskENTER_CRITICAL();
            if (estimator_state.pos_valid != 0U) {
                memset(&position_setpoint, 0, sizeof(position_setpoint));
                memcpy(position_setpoint.position_ned, estimator_state.pos_ned,
                       sizeof(position_setpoint.position_ned));
                position_setpoint.yaw_ned = estimator_state.yaw_rad;
                position_mode = true;
            } else {
                setpoint.roll_rad = 0.0f;
                setpoint.pitch_rad = 0.0f;
                setpoint.yaw_rate_rad_s = 0.0f;
            }
            taskEXIT_CRITICAL();
        }

        if (FC_Mission_Active(&mission)) {
            fc_position_setpoint_t mission_sp;
            mission_config.load_ratio = hover.hover / hover.hover0;
            if (FC_Mission_Update(&mission_config, &mission, &estimator_state, dt, &mission_sp)) {
                position_setpoint = mission_sp;
                position_mode = true;
            }
        }

        {
            /* A.1: guard checks |roll| and |pitch| separately (FD_FAIL_R/P) */
            float roll_rad = estimator_state.roll_rad;
            float pitch_rad = estimator_state.pitch_rad;
            float gx = estimator_state.gyro_rad_s[0];
            float gy = estimator_state.gyro_rad_s[1];
            float gz = estimator_state.gyro_rad_s[2];
            float body_rate_rad_s = sqrtf(gx * gx + gy * gy + gz * gz);
            float alt_m = (estimator_state.pos_valid != 0U) ? -estimator_state.pos_ned[2] : 1.0e6f;
            bool ok_g = FC_Guard_Update(&guard_config, &guard_state, &attitude_config,
                                        &rate_config, roll_rad, pitch_rad,
                                        body_rate_rad_s, alt_m, dt, &guard_out);
            health.guard_mode = ok_g ? guard_out.mode : FC_GUARD_MODE_NORMAL;
            health.guard_teleport = ok_g ? guard_out.teleport_now : 0U;
        }
        bool normal_flight = (guard_out.mode == FC_GUARD_MODE_NORMAL);
        float attitude_sp[4];
        float thrust_norm;
        float yaw_rate_sp;

        if (normal_flight && position_mode && (estimator_state.pos_valid != 0U) &&
            FC_Position_Update(&position_config, &estimator_state, &position_setpoint,
                               dt, &position_out)) {
            if (position_config.z_up != 0U) {
                thrust_norm = position_out.thrust_ned[2];
            } else {
                thrust_norm = -position_out.thrust_ned[2];
            }
            thrust_norm = fminf(fmaxf(thrust_norm, 0.0f), 1.0f);
            memcpy(attitude_sp, position_out.attitude_sp, sizeof(attitude_sp));
            yaw_rate_sp = position_out.yaw_rate_sp;
            {
                /* mass estimation: the loops output m/s^2 and thrust = acc * T_h / g,
                 * so the hover feed-forward and the gains follow the mass via T_h */
                float alt_m = -estimator_state.pos_ned[2];
                float vz_up = -estimator_state.vel_ned[2];
                float sp_alt = -position_setpoint.position_ned[2];
                if (isfinite(sp_alt) && (sp_alt > alt_m + 0.3f) && (alt_m < 0.5f) && (vz_up < 0.1f)) {
                    FC_Hover_TakeoffSearch(&hover, dt);  /* takeoff, heavier than MPC_THR_HOVER */
                }
                FC_Hover_Update(&hover, thrust_norm, vz_up, dt,
                                (alt_m > 0.5f) && (health.land_landed == 0U));
                position_config.hover_thrust = FC_Hover_Thrust(&hover);
                land_config.thr_hover = position_config.hover_thrust;
            }
            telemetry.trajectory = position_setpoint;
            telemetry.trajectory_valid = 1U;
        } else if (normal_flight && position_mode && was_airborne) {
            /* position lost in the air: the attitude setpoint is stale (thrust may be 0).
             * Level out and sink slowly, as PX4's descend failsafe does.
             * shortcut: open-loop descent, no height sensor; use the barometer once there is one */
            setpoint_attitude_from_angles(0.0f, 0.0f, estimator_state.yaw_rad, attitude_sp);
            thrust_norm = 0.97f * position_config.hover_thrust;
            yaw_rate_sp = 0.0f;
        } else if (normal_flight) {
            setpoint_attitude_from_angles(setpoint.roll_rad, setpoint.pitch_rad,
                                          estimator_state.yaw_rad, attitude_sp);
            thrust_norm = fminf(fmaxf(setpoint.thrust_norm, 0.0f), 1.0f);
            yaw_rate_sp = setpoint.yaw_rate_rad_s;
        } else {
            attitude_sp[0] = 1.0f;
            attitude_sp[1] = 0.0f;
            attitude_sp[2] = 0.0f;
            attitude_sp[3] = 0.0f;
            thrust_norm = fminf(fmaxf(guard_out.thrust_hold, 0.0f), 1.0f);
            yaw_rate_sp = 0.0f;
        }

        {
            float vz = estimator_state.vel_ned[2];
            float vx = estimator_state.vel_ned[0];
            float vy = estimator_state.vel_ned[1];
            float vxy = sqrtf(vx * vx + vy * vy);
            float rot_xy_rad_s = sqrtf(estimator_state.gyro_rad_s[0] * estimator_state.gyro_rad_s[0] +
                                       estimator_state.gyro_rad_s[1] * estimator_state.gyro_rad_s[1]);
            float ax = estimator_state.accel_mps2[0];
            float ay = estimator_state.accel_mps2[1];
            float az = estimator_state.accel_mps2[2];
            float accel_norm = sqrtf(ax * ax + ay * ay + az * az);
            float alt_m = (estimator_state.pos_valid != 0U) ? -estimator_state.pos_ned[2] : 1.0e6f;
            if (!FC_Land_Update(&land_config, &land_state, thrust_norm, vz, vxy,
                                rot_xy_rad_s, accel_norm, alt_m, dt, &land_out)) {
                health.fault_flags = FC_FAULT_CONTROLLER;
                health.output_valid = false;
                ROS2_Motor_FlightFault();
                vTaskDelayUntil(&last_wake, period);
                continue;
            }
        }
        bool landed = (land_out.landed != 0U);
        health.land_landed = landed ? 1U : 0U;

        if (landed) {
            health.output_valid = false;
            ROS2_Motor_FlightDisarm();
            vTaskDelayUntil(&last_wake, period);
            continue;
        }

        {
            float rate_sp[3];
            float torque_axis[3];
            float torque_pid[3];
            float u_applied[3];
            const float batt = FC_Battery_Scale(&batt_v_filt, ROS2_Sensor_LastVbatMv() * 0.001f,
                                                batt_v_nom, dt);
            /* without a position, a thrust near hover is the best sign of flight */
            const float height = (estimator_state.pos_valid != 0U) ? -estimator_state.pos_ned[2] :
                ((thrust_norm > 0.7f * hover_param) ? 1.0f : 0.0f);
            /* until ground contact, not a height: with an off-centre load, dropping the
             * cancelled torque just above the ground makes the vehicle lurch */
            adapt_air = adapt_air ? (land_out.ground_contact == 0U) : (height > 0.5f);
            for (uint32_t i = 0U; i < 3U; i++) {
                u_applied[i] = mixer_config.achieved_torque[i] / batt;
            }
            bool ok = FC_Attitude_Update(&attitude_config, &estimator_state, attitude_sp,
                                         yaw_rate_sp, rate_sp) &&
                FC_RateControl_Update(&rate_config, rate_sp, estimator_state.gyro_rad_s, dt,
                                      landed || FC_Adapt_TakeIntegrator(&adapt, rate_config.rate_int), torque_pid);
            /* STAB / RECOVER fly on the plain PID with the guard's own gains */
            FC_Adapt_Update(&adapt, torque_pid, estimator_state.gyro_rad_s, u_applied,
                            hover.hover / hover.hover0, dt, adapt_air && normal_flight, torque_axis);
            torque.roll_torque = torque_axis[0] * batt;
            torque.pitch_torque = torque_axis[1] * batt;
            torque.yaw_torque = torque_axis[2] * batt;
            if (ok) {
                memcpy(telemetry.rate_sp, rate_sp, sizeof(telemetry.rate_sp));
                memcpy(telemetry.torque, torque_axis, sizeof(telemetry.torque));
                memcpy(telemetry.attitude_sp, attitude_sp, sizeof(telemetry.attitude_sp));
                telemetry.yaw_rate_sp = yaw_rate_sp;
                telemetry.thrust_norm = thrust_norm;
            }
            ok = ok &&
                FC_Mixer_Compute(&mixer_config, &torque, thrust_norm * batt, true, &output);
            if (!ok) {
                health.fault_flags = FC_FAULT_CONTROLLER;
                health.output_valid = false;
                ROS2_Motor_FlightFault();
                vTaskDelayUntil(&last_wake, period);
                continue;
            }
        }

        ROS2_Motor_RequestFlightArm();
        ROS2_Motor_SubmitFlightOutput(&output);
        telemetry.output = output;
        telemetry.output_valid = 1U;
        health.fault_flags = 0U;
        health.output_valid = true;
        vTaskDelayUntil(&last_wake, period);
    }
}
