/**
 * @file rf_link.h
 * @brief RF telemetry + PID tuning over an nRF24L01 on SPI4 (CSN PE11, CE PD4).
 *
 * Sends, at RF_LINK_TLM_HZ: the PWM pulse width each motor is actually getting from
 * TIM2 (us), roll/pitch/yaw from the estimator, and every RF_LINK_PID_PERIOD_MS the
 * rate-loop Kp/Ki/Kd of each axis. Receives SET_PID / GET_PID from the PC tuner
 * (tools/rf_tuner). Protocol: fc_rftlm.h.
 * The PC side is an ESP32 + nRF24 USB bridge (tools/esp32_nrf_bridge); PC->FC frames arrive
 * in the ACK payloads. The radio is re-initialised whenever it is (re)plugged; SPI1/SPI2/I2C1
 * are rescanned every RF_LINK_SCAN_PERIOD_MS while disarmed and changes reported at once.
 */
#ifndef RF_LINK_H
#define RF_LINK_H

#include <stdint.h>

#define RF_LINK_TLM_HZ        50U    /* one 27-byte packet each */
#define RF_LINK_PID_PERIOD_MS 1000U
#define RF_LINK_SCAN_PERIOD_MS   2000U  /* bus rescan while disarmed (plug-and-play) */
#define RF_LINK_DEV_TX_PERIOD_MS 5000U  /* device list re-sent for PCs that connect later */

#ifdef __cplusplus
extern "C" {
#endif

void RF_Link_Init(void);
void RF_Link_Task(void *argument);

#ifdef __cplusplus
}
#endif

#endif /* RF_LINK_H */
