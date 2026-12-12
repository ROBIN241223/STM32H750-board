/**
 * @file nrf24.h
 * @brief Minimal nRF24L01(+) driver, portable C: the same file runs on the FC (STM32 SPI4)
 *        and on the ESP32 USB bridge (tools/esp32_nrf_bridge).
 *
 * Link layout: the FC is PTX and sends one frame per packet; the bridge is PRX and returns
 * PC->FC frames in ACK payloads, so both directions work without switching roles.
 * Dynamic payload length, auto-ack on pipe 0, 5-byte address, CRC16.
 */
#ifndef NRF24_H
#define NRF24_H

#include <stdbool.h>
#include <stdint.h>
#include "fc_devscan.h"

#ifdef __cplusplus
extern "C" {
#endif

#define NRF24_MAX_PAYLOAD 32U
#define NRF24_DEFAULT_CHANNEL 76U          /* 2476 MHz, above most Wi-Fi traffic */
#define NRF24_RF_1MBPS 0x06U               /* RF_SETUP: 1 Mbps, 0 dBm (works on non-plus clones) */

typedef struct {
    /* full-duplex transfer of n bytes with CSN held low for the whole transfer */
    void (*xfer)(void *ctx, const uint8_t *tx, uint8_t *rx, uint32_t n);
    void (*ce)(void *ctx, bool high);
    uint32_t (*millis)(void *ctx);
    void *ctx;
} nrf24_io_t;

typedef struct {
    nrf24_io_t io;
    uint8_t channel;                       /* 0..125 -> 2400 + channel MHz */
    uint8_t rf_setup;
    uint8_t addr[5];
    bool prx;
} nrf24_t;

extern const uint8_t NRF24_DEFAULT_ADDR[5];

/* Configure the chip; false if no nRF24 answers (unplugged or wiring fault). */
bool NRF24_Init(nrf24_t *n, bool prx);
/* Cheap presence check (RF_CH reads back what Init wrote): call it to detect a replug. */
bool NRF24_Present(nrf24_t *n);
void NRF24_SetChannel(nrf24_t *n, uint8_t channel);

/* PTX: send one packet and wait for its ACK (<= timeout_ms).
 * Returns 1 delivered, 0 lost (no ACK after retries), -1 timeout / chip gone.
 * If the ACK carried a payload it is copied to ack (>= 32 bytes) and *ack_len is set, else 0. */
int NRF24_Send(nrf24_t *n, const uint8_t *data, uint8_t len, uint8_t *ack, uint8_t *ack_len,
               uint32_t timeout_ms);

/* PRX: returns the length of a received packet copied to buf (>= 32 bytes), 0 if none. */
uint8_t NRF24_Receive(nrf24_t *n, uint8_t *buf);
/* PRX: queue a payload for the next ACK; false if the 3-deep ACK FIFO is full. */
bool NRF24_QueueAck(nrf24_t *n, const uint8_t *data, uint8_t len);
void NRF24_FlushAcks(nrf24_t *n);

/* Report the configuration in the telemetry form (freq, rate, addresses; baud = 0). */
void NRF24_GetConfig(const nrf24_t *n, devscan_nrf_cfg_t *cfg);

#ifdef __cplusplus
}
#endif

#endif /* NRF24_H */
