/* gcc -I../../Core/Inc -Isrc test/test_bridge_core.c src/bridge_core.c ../../Core/Src/nrf24.c ../../Core/Src/fc_devscan.c */
#include "bridge_core.h"
#include "fc_rftlm.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

static uint8_t regs[32];
static void xfer(void *c, const uint8_t *tx, uint8_t *rx, uint32_t n)
{
    (void)c;
    memset(rx, 0, n);
    if (tx[0] >= 0x20 && tx[0] < 0x40) regs[tx[0] & 0x1F] = tx[1];
    else if (tx[0] < 0x20) rx[1] = regs[tx[0]];
}
static void ce(void *c, bool h) { (void)c; (void)h; }
static uint32_t ms(void *c) { (void)c; return 0; }

int main(void)
{
    nrf24_t r = { { xfer, ce, ms, NULL }, NRF24_DEFAULT_CHANNEL, NRF24_RF_1MBPS, { 0 }, true };
    memcpy(r.addr, NRF24_DEFAULT_ADDR, 5);
    bridge_in_t in;
    memset(&in, 0, sizeof(in));

    /* what the tuner sends: CRLF, AT?, CRLF, then a SET_PID frame, then a GET_PID frame */
    uint8_t setpid[RFTLM_MAX_FRAME], getpid[RFTLM_MAX_FRAME];
    rftlm_pid_t p = { 0, 0.12345f, 0.0678f, 0.00123f };
    size_t sl = RFTLM_EncodePid(RFTLM_SET_PID, &p, setpid);
    size_t gl = RFTLM_EncodeGetPid(getpid);
    uint8_t stream[128];
    size_t n = 0;
    memcpy(stream + n, "\r\nAT?\r\n", 7); n += 7;
    memcpy(stream + n, setpid, sl); n += sl;
    stream[n++] = 0xA5;   /* stray sync byte followed by text */
    stream[n++] = 'x';
    memcpy(stream + n, getpid, gl); n += gl;
    int frames = 0, lines = 0;
    for (size_t i = 0; i < n; i++) {
        int k = Bridge_Push(&in, stream[i]);
        if (k == BRIDGE_LINE) { lines++; assert(strcmp(in.line, "AT?") == 0); }
        if (k == BRIDGE_FRAME) {
            frames++;
            if (frames == 1) assert(in.n == sl && memcmp(in.frame, setpid, sl) == 0);
            else assert(in.n == gl && memcmp(in.frame, getpid, gl) == 0);
        }
    }
    assert(frames == 2 && lines == 1);

    /* oversize length byte is dropped, parser recovers */
    const uint8_t bad[] = { 0xA5, 0x5A, 0x01, 40, 'A', 'T', '\n' };
    for (size_t i = 0; i < sizeof(bad); i++) assert(Bridge_Push(&in, bad[i]) != BRIDGE_FRAME);

    /* AT? reply parses back with the tuner's parser */
    bool scan = true;
    char out[256];
    assert(Bridge_At(&r, "AT?", &scan, out, sizeof(out)) > 0);
    devscan_nrf_cfg_t c;
    assert(DevScan_ParseNrfConfig(out, &c));
    assert(c.freq_mhz == 2476 && c.rate_kbps == 1000 && c.baud == 115200 && c.has_rx_addr && c.rx_addr[0] == 0xD7);

    /* AT+FREQ retunes and stops auto-scan; AT+SCAN resumes it */
    assert(Bridge_At(&r, "AT+FREQ=2.440G", &scan, out, sizeof(out)) && strcmp(out, "OK\r\n") == 0);
    assert(!scan && r.channel == 40 && regs[5] == 40);
    assert(Bridge_At(&r, "AT+FREQ=2.600G", &scan, out, sizeof(out)) && strcmp(out, "ERROR\r\n") == 0);
    assert(Bridge_At(&r, "AT+SCAN", &scan, out, sizeof(out)) && scan);
    assert(Bridge_At(&r, "hello", &scan, out, sizeof(out)) == 0);

    puts("test_bridge_core: ALL TESTS PASSED");
    return 0;
}
