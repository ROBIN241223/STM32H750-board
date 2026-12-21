#include "rf_link.h"
#include "fc_rftlm.h"
#include "fc_orb.h"
#include "flight_controller.h"
#include "ros2_motor.h"
#include "ros2_sensor.h"
#include "devscan_hal.h"
#include "debug_uart.h"
#include "nrf24.h"
#include "main.h"
#include "stm32h7xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"
#include <math.h>
#include <string.h>

extern SPI_HandleTypeDef hspi4;

#define RAD2DEG 57.29577951f
#define TX_QUEUE 12U  /* TLM + STATE + SETPOINT + SENSORS + periodic PID + a GET_PID burst (3) + ACK + DEVICES + NRFCFG */
#define MAX_DEVICES 16U
#define NRF_CE_PORT GPIOD
#define NRF_CE_PIN GPIO_PIN_4
#define NRF_CSN_PORT LCD_CS_GPIO_Port   /* PE11, labelled LCD_CS in CubeMX */
#define NRF_CSN_PIN LCD_CS_Pin
#define NRF_SEND_TIMEOUT_MS 5U          /* 4 tries x 1.25 ms retry delay */

static rftlm_decoder_t decoder;
static nrf24_t radio;
static bool radio_ok;

static uint8_t tx_frames[TX_QUEUE][RFTLM_MAX_FRAME];
static uint8_t tx_len[TX_QUEUE];
static uint32_t tx_count;

static devscan_entry_t devices[MAX_DEVICES];
static uint32_t device_count;
static devscan_nrf_cfg_t nrf_cfg;
static volatile bool devices_requested;

static void nrf_xfer(void *ctx, const uint8_t *tx, uint8_t *rx, uint32_t n)
{
    (void)ctx;
    HAL_GPIO_WritePin(NRF_CSN_PORT, NRF_CSN_PIN, GPIO_PIN_RESET);
    if (HAL_SPI_TransmitReceive(&hspi4, (uint8_t *)tx, rx, (uint16_t)n, 2U) != HAL_OK) {
        memset(rx, 0xFF, n);   /* reads as "chip gone" */
    }
    HAL_GPIO_WritePin(NRF_CSN_PORT, NRF_CSN_PIN, GPIO_PIN_SET);
}

static void nrf_ce(void *ctx, bool high)
{
    (void)ctx;
    HAL_GPIO_WritePin(NRF_CE_PORT, NRF_CE_PIN, high ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static uint32_t nrf_millis(void *ctx)
{
    (void)ctx;
    return HAL_GetTick();
}

/* CubeMX left SPI4 at 4-bit frames, 60 MHz, pulsed hardware NSS and PD4 as an EXTI input:
 * the nRF24 needs 8-bit frames, <= 10 MHz, a software CSN held for the whole command and CE
 * as an output. Fix it here so a CubeMX regenerate cannot undo it. */
static void radio_hw_init(void)
{
    GPIO_InitTypeDef g = { 0 };
    hspi4.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi4.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;   /* 120 MHz / 16 = 7.5 MHz */
    hspi4.Init.NSS = SPI_NSS_SOFT;
    hspi4.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
    (void)HAL_SPI_Init(&hspi4);
    g.Pin = NRF_CE_PIN;
    g.Mode = GPIO_MODE_OUTPUT_PP;
    g.Pull = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(NRF_CE_PORT, &g);
    HAL_GPIO_WritePin(NRF_CE_PORT, NRF_CE_PIN, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(NRF_CSN_PORT, NRF_CSN_PIN, GPIO_PIN_SET);
    radio.io = (nrf24_io_t){ nrf_xfer, nrf_ce, nrf_millis, NULL };
    radio.channel = NRF24_DEFAULT_CHANNEL;
    radio.rf_setup = NRF24_RF_1MBPS;
    memcpy(radio.addr, NRF24_DEFAULT_ADDR, 5);
}

/* Plug-and-play for the radio itself: (re)configure it whenever it (re)appears. */
static void radio_check(void)
{
    bool ok = radio_ok ? NRF24_Present(&radio) : NRF24_Init(&radio, false);
    if (ok != radio_ok) {
        radio_ok = ok;
        if (ok) {
            NRF24_GetConfig(&radio, &nrf_cfg);
            DEBUG_INFO("[RF] nRF24 on SPI4: %u MHz, %u kbps", nrf_cfg.freq_mhz, nrf_cfg.rate_kbps);
        } else {
            memset(&nrf_cfg, 0, sizeof(nrf_cfg));
            DEBUG_INFO("[RF] nRF24 not found on SPI4 (CSN PE11, CE PD4) - retrying");
        }
    }
}

void RF_Link_Init(void)
{
    RFTLM_DecoderInit(&decoder);
    tx_count = 0U;
    radio_hw_init();
    radio_check();
}

static void queue_frame(const uint8_t *frame, size_t len)
{
    if ((len == 0U) || (len > NRF24_MAX_PAYLOAD) || (tx_count >= TX_QUEUE)) {
        return;   /* drop rather than block: telemetry is periodic, the PC re-asks */
    }
    memcpy(tx_frames[tx_count], frame, len);
    tx_len[tx_count] = (uint8_t)len;
    tx_count++;
}

static void handle_frame(void);

/* One frame per packet; PC->FC frames come back in the ACK payloads. */
static void radio_pump(void)
{
    uint8_t pkt[NRF24_MAX_PAYLOAD];
    uint8_t ack[NRF24_MAX_PAYLOAD];
    uint8_t ack_len;
    uint32_t sent = 0U;
    while ((tx_count > 0U) && (sent < TX_QUEUE)) {
        uint8_t len = tx_len[0];
        memcpy(pkt, tx_frames[0], len);
        for (uint32_t i = 1U; i < tx_count; i++) {
            memcpy(tx_frames[i - 1U], tx_frames[i], tx_len[i]);
            tx_len[i - 1U] = tx_len[i];
        }
        tx_count--;
        sent++;
        if (!radio_ok) {
            continue;   /* no radio: drop, telemetry is rebuilt every cycle */
        }
        if (NRF24_Send(&radio, pkt, len, ack, &ack_len, NRF_SEND_TIMEOUT_MS) < 0) {
            radio_ok = false;   /* re-initialised by radio_check() when it answers again */
            memset(&nrf_cfg, 0, sizeof(nrf_cfg));
            DEBUG_INFO("[RF] nRF24 stopped answering");
        }
        for (uint32_t i = 0U; i < ack_len; i++) {
            if (RFTLM_DecoderPush(&decoder, ack[i])) {
                handle_frame();
            }
        }
    }
}

static void send_pid(uint32_t axis)
{
    rftlm_pid_t pid = { (uint8_t)axis, 0.0f, 0.0f, 0.0f };
    uint8_t frame[RFTLM_MAX_FRAME];
    if (FC_RatePid_Get(axis, &pid.kp, &pid.ki, &pid.kd)) {
        queue_frame(frame, RFTLM_EncodePid(RFTLM_PID, &pid, frame));
    }
}

static void handle_frame(void)
{
    uint8_t frame[RFTLM_MAX_FRAME];
    if (decoder.type == RFTLM_GET_DEVICES) {
        devices_requested = true;   /* answered from the task loop, after a rescan if disarmed */
    } else if (decoder.type == RFTLM_GET_PID) {
        for (uint32_t a = 0U; a < 3U; a++) {
            send_pid(a);
        }
    } else if (decoder.type == RFTLM_SET_PID) {
        rftlm_pid_t pid;
        rftlm_ack_t ack = { RFTLM_SET_PID, RFTLM_ACK_BAD_VALUE, 0U };
        if (RFTLM_ParsePid(&decoder, &pid)) {
            ack.axis = pid.axis;
            if (pid.axis >= 3U) {
                ack.status = RFTLM_ACK_BAD_AXIS;
            } else if (!RFTLM_PidValid(&pid)) {
                ack.status = RFTLM_ACK_BAD_VALUE;
            } else {
                ack.status = FC_RatePid_Request(pid.axis, pid.kp, pid.ki, pid.kd) ? RFTLM_ACK_OK : RFTLM_ACK_BUSY;
            }
        }
        queue_frame(frame, RFTLM_EncodeAck(&ack, frame));
    }
}

static void build_telemetry(uint16_t seq, uint8_t *frame, size_t *len)
{
    rftlm_tlm_t t;
    fc_orb_vehicle_attitude_t att;
    fc_motor_output_t out;
    bool have_att;
    bool have_out;
    const motor_state_t *ms = ROS2_Motor_GetState();

    memset(&t, 0, sizeof(t));
    t.seq = seq;
    t.t_ms = (uint32_t)xTaskGetTickCount() * portTICK_PERIOD_MS;
    /* FC_Task (higher priority) publishes these; copy without being preempted mid-struct. */
    taskENTER_CRITICAL();
    have_att = FC_Orb_Copy(FC_ORB_VEHICLE_ATTITUDE, &att);
    have_out = FC_Orb_Copy(FC_ORB_ACTUATOR_OUTPUTS, &out);
    for (int i = 0; i < 4; i++) {
        t.pulse_us[i] = ms->pwm_us[i];   /* what TIM2 is outputting now, 0 = no pulse */
    }
    t.flags = ms->armed ? RFTLM_FLAG_ARMED : 0U;
    taskEXIT_CRITICAL();
    if (have_att) {
        t.roll_deg = att.roll_rad * RAD2DEG;
        t.pitch_deg = att.pitch_rad * RAD2DEG;
        t.yaw_deg = att.yaw_rad * RAD2DEG;
    }
    if (have_out && out.valid) {
        t.flags |= RFTLM_FLAG_OUTPUT_VALID;
    }
    *len = RFTLM_EncodeTlm(&t, frame);
}

/* body rates, rate setpoint, torque, thrust, position and velocity */
static size_t build_state(uint8_t *frame)
{
    rftlm_state_t s;
    fc_orb_vehicle_attitude_t att;
    fc_orb_rates_setpoint_t rates;
    fc_orb_torque_setpoint_t torque;
    fc_orb_thrust_setpoint_t thrust;
    fc_orb_vehicle_local_position_t lp;
    bool have_att, have_rates, have_torque, have_thrust, have_lp;

    taskENTER_CRITICAL();
    have_att = FC_Orb_Copy(FC_ORB_VEHICLE_ATTITUDE, &att);
    have_rates = FC_Orb_Copy(FC_ORB_VEHICLE_RATES_SETPOINT, &rates);
    have_torque = FC_Orb_Copy(FC_ORB_VEHICLE_TORQUE_SETPOINT, &torque);
    have_thrust = FC_Orb_Copy(FC_ORB_VEHICLE_THRUST_SETPOINT, &thrust);
    have_lp = FC_Orb_Copy(FC_ORB_VEHICLE_LOCAL_POSITION, &lp);
    taskEXIT_CRITICAL();
    memset(&s, 0, sizeof(s));   /* missing topics travel as 0 */
    for (int i = 0; i < 3; i++) {
        if (have_att) { s.rate_deg_s[i] = att.gyro_rad_s[i] * RAD2DEG; }
        if (have_lp && (lp.pos_valid != 0U)) {
            s.pos_ned_m[i] = lp.pos_ned[i];
            s.vel_ned_mps[i] = lp.vel_ned[i];
        }
    }
    if (have_rates) {
        s.rate_sp_deg_s[0] = rates.roll_rate * RAD2DEG;
        s.rate_sp_deg_s[1] = rates.pitch_rate * RAD2DEG;
        s.rate_sp_deg_s[2] = rates.yaw_rate * RAD2DEG;
    }
    if (have_torque) {
        s.torque[0] = torque.x;
        s.torque[1] = torque.y;
        s.torque[2] = torque.z;
    }
    if (have_thrust) { s.thrust = -thrust.z; }
    return RFTLM_EncodeState(&s, frame);
}

/* attitude setpoint (quaternion -> roll/pitch/yaw), trajectory setpoint, mission item, guard */
static size_t build_setpoint(uint8_t *frame)
{
    rftlm_setpoint_t sp;
    fc_orb_attitude_setpoint_t att_sp;
    fc_orb_trajectory_setpoint_t traj;
    fc_orb_vehicle_status_t status;
    bool have_att_sp, have_traj, have_status;

    taskENTER_CRITICAL();
    have_att_sp = FC_Orb_Copy(FC_ORB_VEHICLE_ATTITUDE_SETPOINT, &att_sp);
    have_traj = FC_Orb_Copy(FC_ORB_TRAJECTORY_SETPOINT, &traj);
    have_status = FC_Orb_Copy(FC_ORB_VEHICLE_STATUS, &status);
    taskEXIT_CRITICAL();
    memset(&sp, 0, sizeof(sp));
    if (have_att_sp && ((att_sp.q[0] != 0.0f) || (att_sp.q[1] != 0.0f) || (att_sp.q[2] != 0.0f) || (att_sp.q[3] != 0.0f))) {
        const float w = att_sp.q[0], x = att_sp.q[1], y = att_sp.q[2], z = att_sp.q[3];
        float sinp = 2.0f * (w * y - z * x);
        sinp = fminf(fmaxf(sinp, -1.0f), 1.0f);
        sp.att_sp_deg[0] = atan2f(2.0f * (w * x + y * z), 1.0f - 2.0f * (x * x + y * y)) * RAD2DEG;
        sp.att_sp_deg[1] = asinf(sinp) * RAD2DEG;
        sp.att_sp_deg[2] = atan2f(2.0f * (w * z + x * y), 1.0f - 2.0f * (y * y + z * z)) * RAD2DEG;
    }
    if (have_traj && (traj.valid != 0U)) {
        memcpy(sp.pos_sp_ned_m, traj.pos_ned, sizeof(sp.pos_sp_ned_m));
        memcpy(sp.vel_sp_ned_mps, traj.vel_ned, sizeof(sp.vel_sp_ned_mps));
    }
    if (have_traj) { sp.mode = (uint8_t)traj.mission_cmd; }
    if (have_status) { sp.guard = (uint8_t)status.guard_mode; }
    return RFTLM_EncodeSetpoint(&sp, frame);
}

/* raw IMU, estimator internals, battery, GPS. The FC has no truth reference: errors are n/a. */
static size_t build_sensors(uint8_t *frame)
{
    rftlm_sensors_t sn;
    fc_orb_sensor_accel_t accel;
    fc_orb_estimator_status_t est;
    fc_orb_sensor_gps_t gps;
    bool have_accel, have_est, have_gps;

    taskENTER_CRITICAL();
    have_accel = FC_Orb_Copy(FC_ORB_SENSOR_ACCEL, &accel);
    have_est = FC_Orb_Copy(FC_ORB_ESTIMATOR_STATUS, &est);
    have_gps = FC_Orb_Copy(FC_ORB_SENSOR_GPS, &gps);
    taskEXIT_CRITICAL();
    memset(&sn, 0, sizeof(sn));
    for (int i = 0; i < 3; i++) {
        if (have_accel) { sn.accel_mps2[i] = accel.accel_mps2[i]; }
        if (have_est) {
            sn.mag_ut[i] = (est.mag_valid != 0U) ? est.mag_ut[i] : 0.0f;
            sn.gyro_bias_deg_s[i] = est.gyro_bias_rad_s[i] * RAD2DEG;
        }
    }
    const float vbat_mv = ROS2_Sensor_LastVbatMv();
    sn.battery_v = vbat_mv / 1000.0f;   /* ADC3 ch0 x SENSOR_VBAT_DIVIDER_RATIO; NAN until read */
    sn.current_a = NAN;                 /* no current sensor on this board */
    sn.gps_sats = have_gps ? (uint8_t)fminf((float)gps.num_sats, 254.0f) : 255U;
    sn.gps_fix = have_gps ? (uint8_t)gps.fix_type : 255U;
    sn.gps_hdop = have_gps ? gps.hdop : NAN;
    sn.est_yaw_err_deg = NAN;
    sn.est_pos_err_m = NAN;
    return RFTLM_EncodeSensors(&sn, frame);
}

static bool motors_armed(void)
{
    const motor_state_t *ms = ROS2_Motor_GetState();
    return (ms != NULL) && ms->armed;
}

/* Rescan the buses; returns true if the set of devices changed (something plugged/unplugged). */
static bool rescan_devices(void)
{
    devscan_entry_t found[MAX_DEVICES];
    uint32_t n = DevScan_Hal_Run(found, MAX_DEVICES);
    bool changed = (n != device_count) || (memcmp(found, devices, n * sizeof(found[0])) != 0);
    if (changed) {
        memcpy(devices, found, n * sizeof(found[0]));
        device_count = n;
        DEBUG_INFO("[DEV] %lu device(s):", (unsigned long)n);
        for (uint32_t i = 0U; i < n; i++) {
            DEBUG_INFO("[DEV]   %s addr 0x%02X id 0x%02X %s", DevScan_BusName(devices[i].bus),
                       devices[i].addr, devices[i].id, DevScan_KindName(devices[i].kind));
        }
    }
    return changed;
}

static void send_devices(void)
{
    uint8_t frame[RFTLM_MAX_FRAME];
    queue_frame(frame, RFTLM_EncodeDevices(devices, device_count, frame));
    queue_frame(frame, RFTLM_EncodeNrfCfg(&nrf_cfg, frame));
}

void RF_Link_Task(void *argument)
{
    const TickType_t period = pdMS_TO_TICKS(1000U / RF_LINK_TLM_HZ);
    TickType_t last_wake = xTaskGetTickCount();
    TickType_t last_pid = last_wake;
    uint16_t seq = 0U;
    uint32_t pid_axis = 0U;
    uint8_t frame[RFTLM_MAX_FRAME];
    size_t len;

    TickType_t last_scan;
    TickType_t last_dev_tx;

    (void)argument;
    RF_Link_Init();
    (void)rescan_devices();
    send_devices();
    last_scan = last_dev_tx = xTaskGetTickCount();
    for (;;) {
        /* plug-and-play: rescan while disarmed, report at once when something changes */
        {
            TickType_t now = xTaskGetTickCount();
            bool due = (now - last_scan) >= pdMS_TO_TICKS(RF_LINK_SCAN_PERIOD_MS);
            bool send = devices_requested || ((now - last_dev_tx) >= pdMS_TO_TICKS(RF_LINK_DEV_TX_PERIOD_MS));
            if (due) {
                radio_check();   /* SPI4 only: safe while armed */
            }
            if ((due || devices_requested) && !motors_armed()) {
                last_scan = now;
                send = rescan_devices() || send;
            } else if (due) {
                last_scan = now;
            }
            if (send) {
                devices_requested = false;
                last_dev_tx = now;
                send_devices();
            }
        }
        build_telemetry(seq++, frame, &len);
        queue_frame(frame, len);
        queue_frame(frame, build_state(frame));
        queue_frame(frame, build_setpoint(frame));
        if ((seq % (RF_LINK_TLM_HZ / 10U)) == 0U) {   /* sensors at 10 Hz */
            queue_frame(frame, build_sensors(frame));
        }
        /* one PID axis per slot so a frame burst never exceeds the TX queue */
        if ((xTaskGetTickCount() - last_pid) >= pdMS_TO_TICKS(RF_LINK_PID_PERIOD_MS / 3U)) {
            last_pid = xTaskGetTickCount();
            send_pid(pid_axis);
            pid_axis = (pid_axis + 1U) % 3U;
        }
        radio_pump();
        vTaskDelayUntil(&last_wake, period);
    }
}
