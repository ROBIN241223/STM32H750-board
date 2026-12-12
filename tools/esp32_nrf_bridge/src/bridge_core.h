/* Host-testable part of the ESP32 bridge: split the USB byte stream into radio frames and
 * AT command lines, and answer the AT commands the PC tuner sends. */
#ifndef BRIDGE_CORE_H
#define BRIDGE_CORE_H

#include <stddef.h>
#include <stdint.h>
#include "nrf24.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t frame[NRF24_MAX_PAYLOAD];
    uint8_t n, need;
    char line[64];
    uint8_t ln;
} bridge_in_t;

enum { BRIDGE_NONE = 0, BRIDGE_FRAME = 1, BRIDGE_LINE = 2 };

/* Feed one USB byte. BRIDGE_FRAME: in->frame holds in->n bytes (one A5 5A frame <= 32 bytes).
 * BRIDGE_LINE: in->line holds a NUL-terminated text line (CR/LF stripped). */
int Bridge_Push(bridge_in_t *in, uint8_t b);

/* Handle an AT line; writes the reply to out. Returns the reply length (0 = not an AT line).
 * *auto_scan is cleared by AT+FREQ= and set by AT+SCAN. */
size_t Bridge_At(nrf24_t *radio, const char *line, bool *auto_scan, char *out, size_t cap);

#ifdef __cplusplus
}
#endif

#endif
