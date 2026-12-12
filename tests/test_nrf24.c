/* Host test for nrf24.c: two simulated chips (FC = PTX, bridge = PRX) share one "air". */
#include "nrf24.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

typedef struct chip {
    uint8_t reg[32];
    uint8_t rx_p0[5], tx_addr[5];
    uint8_t txq[3][32], txl[3]; int ntx;
    uint8_t rxq[3][32], rxl[3]; int nrx;
    bool ce, present, activated;
    struct chip *peer;
} chip_t;

static uint32_t now_ms;
static bool air_drop;

static void push_rx(chip_t *c, const uint8_t *d, uint8_t l)
{
    if (c->nrx < 3) { memcpy(c->rxq[c->nrx], d, l); c->rxl[c->nrx++] = l; }
}
static void pop(uint8_t q[3][32], uint8_t *ql, int *n)
{
    for (int i = 1; i < *n; i++) { memcpy(q[i - 1], q[i], 32); ql[i - 1] = ql[i]; }
    (*n)--;
}

static void transmit(chip_t *c)
{
    chip_t *p = c->peer;
    bool ok = !air_drop && p && p->present && (p->reg[0] & 0x03) == 0x03 && p->ce &&
              p->reg[5] == c->reg[5] && memcmp(p->rx_p0, c->tx_addr, 5) == 0;
    if (!ok) { c->reg[7] |= 0x10; return; }
    push_rx(p, c->txq[0], c->txl[0]);
    p->reg[7] |= 0x40;
    pop(c->txq, c->txl, &c->ntx);
    c->reg[7] |= 0x20;
    if (p->ntx > 0) {   /* ACK payload */
        push_rx(c, p->txq[0], p->txl[0]);
        pop(p->txq, p->txl, &p->ntx);
        c->reg[7] |= 0x40;
    }
}

static void xfer(void *ctx, const uint8_t *tx, uint8_t *rx, uint32_t n)
{
    chip_t *c = ctx;
    if (!c->present) { memset(rx, 0xFF, n); return; }
    uint8_t cmd = tx[0];
    c->reg[0x17] = (uint8_t)((c->nrx == 0 ? 1 : 0) | (c->ntx == 3 ? 0x20 : 0) | (c->ntx == 0 ? 0x10 : 0));
    rx[0] = c->reg[7];
    memset(rx + 1, 0, n - 1);
    if (cmd < 0x20) {
        uint8_t r = cmd & 0x1F;
        if (r == 0x0A) memcpy(rx + 1, c->rx_p0, 5);
        else if (r == 0x10) memcpy(rx + 1, c->tx_addr, 5);
        else rx[1] = c->reg[r];
    } else if (cmd < 0x40) {
        uint8_t r = cmd & 0x1F;
        if (r == 0x0A) memcpy(c->rx_p0, tx + 1, 5);
        else if (r == 0x10) memcpy(c->tx_addr, tx + 1, 5);
        else if (r == 0x07) c->reg[7] &= (uint8_t)~(tx[1] & 0x70);
        else if (r == 0x1D) { if (c->activated) c->reg[r] = tx[1]; }
        else c->reg[r] = tx[1];
    } else if (cmd == 0x50) c->activated = true;
    else if (cmd == 0x60) rx[1] = c->nrx ? c->rxl[0] : 0;
    else if (cmd == 0x61) { if (c->nrx) { memcpy(rx + 1, c->rxq[0], n - 1); pop(c->rxq, c->rxl, &c->nrx); } }
    else if (cmd == 0xA0 || cmd == 0xA8) { if (c->ntx < 3) { memcpy(c->txq[c->ntx], tx + 1, n - 1); c->txl[c->ntx++] = (uint8_t)(n - 1); } }
    else if (cmd == 0xE1) c->ntx = 0;
    else if (cmd == 0xE2) c->nrx = 0;
}
static void ce(void *ctx, bool h)
{
    chip_t *c = ctx;
    bool rise = h && !c->ce;
    c->ce = h;
    if (rise && c->present && (c->reg[0] & 0x03) == 0x02 && c->ntx > 0) transmit(c);
}
static uint32_t millis(void *ctx) { (void)ctx; return now_ms++; }

static void setup(nrf24_t *n, chip_t *c)
{
    memset(n, 0, sizeof(*n));
    n->io = (nrf24_io_t){ xfer, ce, millis, c };
    n->channel = NRF24_DEFAULT_CHANNEL;
    n->rf_setup = NRF24_RF_1MBPS;
    memcpy(n->addr, NRF24_DEFAULT_ADDR, 5);
}

int main(void)
{
    static chip_t fc_chip, br_chip;
    nrf24_t fc, br;
    uint8_t buf[32], ack[32], al = 0;

    /* no chip -> Init fails */
    setup(&fc, &fc_chip);
    assert(!NRF24_Init(&fc, false));

    fc_chip.present = br_chip.present = true;
    fc_chip.peer = &br_chip; br_chip.peer = &fc_chip;
    assert(NRF24_Init(&fc, false));
    assert(fc_chip.activated && fc_chip.reg[0x1D] == 0x06 && fc_chip.reg[0x1C] == 0x01);

    /* receiver not up yet: packet is lost, FIFO flushed */
    assert(NRF24_Send(&fc, (const uint8_t *)"hello", 5, ack, &al, 10) == 0);
    assert(fc_chip.ntx == 0 && al == 0);

    setup(&br, &br_chip);
    br_chip.activated = true;   /* a plus part: FEATURE writable without ACTIVATE */
    assert(NRF24_Init(&br, true));
    assert(br_chip.ce);

    /* FC -> PC, PC -> FC via ACK payload */
    assert(NRF24_QueueAck(&br, (const uint8_t *)"SETPID", 6));
    assert(NRF24_Send(&fc, (const uint8_t *)"telemetry", 9, ack, &al, 10) == 1);
    assert(al == 6 && memcmp(ack, "SETPID", 6) == 0);
    assert(NRF24_Receive(&br, buf) == 9 && memcmp(buf, "telemetry", 9) == 0);
    assert(NRF24_Receive(&br, buf) == 0);

    /* full 32-byte packet, no ACK payload pending */
    uint8_t big[32];
    for (int i = 0; i < 32; i++) big[i] = (uint8_t)i;
    assert(NRF24_Send(&fc, big, 32, ack, &al, 10) == 1 && al == 0);
    assert(NRF24_Receive(&br, buf) == 32 && memcmp(buf, big, 32) == 0);
    assert(NRF24_Send(&fc, big, 33, ack, &al, 10) == 0);   /* too long: rejected */

    /* ACK FIFO depth 3 */
    assert(NRF24_QueueAck(&br, big, 4) && NRF24_QueueAck(&br, big, 4) && NRF24_QueueAck(&br, big, 4));
    assert(!NRF24_QueueAck(&br, big, 4));
    NRF24_FlushAcks(&br);
    assert(br_chip.ntx == 0);

    /* RF loss */
    air_drop = true;
    assert(NRF24_Send(&fc, big, 8, ack, &al, 10) == 0);
    air_drop = false;

    /* channel mismatch until the bridge retunes (what its channel scan does) */
    NRF24_SetChannel(&br, 10);
    assert(NRF24_Send(&fc, big, 8, ack, &al, 10) == 0);
    NRF24_SetChannel(&br, NRF24_DEFAULT_CHANNEL);
    assert(NRF24_Send(&fc, big, 8, ack, &al, 10) == 1);
    (void)NRF24_Receive(&br, buf);

    /* unplug / replug: Present() notices, Init() brings it back */
    fc_chip.present = false;
    assert(!NRF24_Present(&fc));
    assert(NRF24_Send(&fc, big, 8, ack, &al, 10) == -1);
    fc_chip.present = true;
    memset(fc_chip.reg, 0, sizeof(fc_chip.reg));   /* power cycle: registers reset */
    assert(!NRF24_Present(&fc));
    assert(NRF24_Init(&fc, false) && NRF24_Present(&fc));
    assert(NRF24_Send(&fc, big, 8, ack, &al, 10) == 1);

    devscan_nrf_cfg_t cfg;
    NRF24_GetConfig(&fc, &cfg);
    assert(cfg.valid && cfg.freq_mhz == 2476 && cfg.rate_kbps == 1000 && cfg.tx_addr[0] == 0xD7);

    puts("test_nrf24: ALL TESTS PASSED");
    return 0;
}
