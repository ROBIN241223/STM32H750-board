#include "bridge_core.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

#define SYNC0 0xA5U
#define SYNC1 0x5AU
#define OVERHEAD 6U   /* sync(2) type len crc(2), as in fc_rftlm.h */

int Bridge_Push(bridge_in_t *in, uint8_t b)
{
    if (in->need != 0U || in->n == 1U) {          /* inside a frame */
        if (in->n == 1U && b != SYNC1) {
            in->n = 0U;                           /* lone A5: not a frame */
            return BRIDGE_NONE;
        }
        in->frame[in->n++] = b;
        if (in->n == 4U) {
            if (b > NRF24_MAX_PAYLOAD - OVERHEAD) {
                in->n = 0U;                       /* would not fit one packet: drop */
                in->need = 0U;
                return BRIDGE_NONE;
            }
            in->need = (uint8_t)(b + OVERHEAD);
        } else if (in->n == 2U) {
            in->need = 4U;
        }
        if (in->n == in->need) {
            in->need = 0U;
            return BRIDGE_FRAME;                  /* caller reads in->n, next byte resets it */
        }
        return BRIDGE_NONE;
    }
    in->n = 0U;
    if (b == SYNC0) {
        in->frame[0] = b;
        in->n = 1U;
        return BRIDGE_NONE;
    }
    if (b == '\r' || b == '\n') {
        if (in->ln == 0U) {
            return BRIDGE_NONE;
        }
        in->line[in->ln] = '\0';
        in->ln = 0U;
        return BRIDGE_LINE;
    }
    if (b >= 32U && b < 127U && in->ln < sizeof(in->line) - 1U) {
        in->line[in->ln++] = (char)b;
    }
    return BRIDGE_NONE;
}

static void addr_text(const uint8_t a[5], char *out)
{
    sprintf(out, "0x%02X,0x%02X,0x%02X,0x%02X,0x%02X", a[0], a[1], a[2], a[3], a[4]);
}

size_t Bridge_At(nrf24_t *radio, const char *line, bool *auto_scan, char *out, size_t cap)
{
    char a[32];
    int n = 0;
    if (strncasecmp(line, "AT", 2) != 0) {
        return 0U;
    }
    if (strcasecmp(line, "AT?") == 0) {
        devscan_nrf_cfg_t c;
        NRF24_GetConfig(radio, &c);
        addr_text(c.rx_addr, a);
        /* same keys the tuner's DevScan_ParseNrfConfig reads */
        n = snprintf(out, cap, "BAUD=115200\r\nRATE=%uKbps\r\nRX_ADDR=%s\r\nTX_ADDR=%s\r\nFreq=%u.%03uGHz\r\nSCAN=%s\r\n",
                     c.rate_kbps, a, a, c.freq_mhz / 1000U, c.freq_mhz % 1000U, *auto_scan ? "auto" : "fixed");
    } else if (strncasecmp(line, "AT+FREQ=", 8) == 0) {
        double ghz = strtod(line + 8, NULL);
        long mhz = (long)(ghz * 1000.0 + 0.5);
        if (mhz >= 2400L && mhz <= 2525L) {
            NRF24_SetChannel(radio, (uint8_t)(mhz - 2400L));
            *auto_scan = false;
            n = snprintf(out, cap, "OK\r\n");
        } else {
            n = snprintf(out, cap, "ERROR\r\n");
        }
    } else if (strcasecmp(line, "AT+SCAN") == 0) {
        *auto_scan = true;
        n = snprintf(out, cap, "OK\r\n");
    } else {
        n = snprintf(out, cap, "ERROR\r\n");
    }
    return (n > 0) ? (size_t)n : 0U;
}
