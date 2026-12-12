#include "rf_link.h"
#include "fc_rftlm.h"
#include "fc_orb.h"
#include "flight_controller.h"
#include "ros2_motor.h"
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
#define TX_QUEUE 8U   /* telemetry + periodic PID + a GET_PID burst (3) + ACK + DEVICES + NRFCFG */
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
