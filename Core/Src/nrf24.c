#include "nrf24.h"
#include <string.h>

/* registers */
#define R_CONFIG      0x00U
#define R_EN_AA       0x01U
#define R_EN_RXADDR   0x02U
#define R_SETUP_AW    0x03U
#define R_SETUP_RETR  0x04U
#define R_RF_CH       0x05U
#define R_RF_SETUP    0x06U
#define R_STATUS      0x07U
#define R_RX_ADDR_P0  0x0AU
#define R_TX_ADDR     0x10U
#define R_FIFO_STATUS 0x17U
#define R_DYNPD       0x1CU
#define R_FEATURE     0x1DU
/* commands */
#define C_W_REGISTER  0x20U
#define C_R_RX_PL_WID 0x60U
#define C_R_RX_PAYLOAD 0x61U
#define C_W_TX_PAYLOAD 0xA0U
#define C_W_ACK_PAYLOAD 0xA8U   /* | pipe */
#define C_FLUSH_TX    0xE1U
#define C_FLUSH_RX    0xE2U
#define C_ACTIVATE    0x50U
#define C_NOP         0xFFU
/* bits */
#define ST_RX_DR  0x40U
#define ST_TX_DS  0x20U
#define ST_MAX_RT 0x10U
#define FIFO_TX_FULL 0x20U
#define FIFO_RX_EMPTY 0x01U

const uint8_t NRF24_DEFAULT_ADDR[5] = { 0xD7U, 0x0EU, 0x24U, 0xC3U, 0x5AU };

static uint8_t cmd(nrf24_t *n, uint8_t c, const uint8_t *tx, uint8_t *rx, uint8_t len)
{
    uint8_t out[1U + NRF24_MAX_PAYLOAD];
    uint8_t in[1U + NRF24_MAX_PAYLOAD];
    out[0] = c;
    if (tx != NULL) {
        memcpy(&out[1], tx, len);
    } else {
        memset(&out[1], C_NOP, len);
    }
    n->io.xfer(n->io.ctx, out, in, 1U + len);
    if (rx != NULL) {
        memcpy(rx, &in[1], len);
    }
    return in[0];   /* STATUS is clocked out with every command byte */
}

static uint8_t rreg(nrf24_t *n, uint8_t r)
{
    uint8_t v = 0U;
    (void)cmd(n, r, NULL, &v, 1U);
    return v;
}

static void wreg(nrf24_t *n, uint8_t r, uint8_t v)
{
    (void)cmd(n, (uint8_t)(C_W_REGISTER | r), &v, NULL, 1U);
}

bool NRF24_Init(nrf24_t *n, bool prx)
{
    n->prx = prx;
    n->io.ce(n->io.ctx, false);
    wreg(n, R_CONFIG, 0x0CU);                   /* CRC16, powered down while configuring */
    wreg(n, R_SETUP_AW, 0x03U);                 /* 5-byte address */
    if (rreg(n, R_SETUP_AW) != 0x03U) {
        return false;                           /* MISO floating: no chip */
    }
    wreg(n, R_EN_AA, 0x01U);
    wreg(n, R_EN_RXADDR, 0x01U);
    /* 1250 us between retries leaves room for a 32-byte ACK payload at 1 Mbps; 3 retries */
    wreg(n, R_SETUP_RETR, 0x43U);
    wreg(n, R_RF_CH, n->channel);
    wreg(n, R_RF_SETUP, n->rf_setup);
    (void)cmd(n, (uint8_t)(C_W_REGISTER | R_RX_ADDR_P0), n->addr, NULL, 5U);
    (void)cmd(n, (uint8_t)(C_W_REGISTER | R_TX_ADDR), n->addr, NULL, 5U);
    wreg(n, R_FEATURE, 0x06U);                  /* dynamic payload length + ACK payloads */
    if (rreg(n, R_FEATURE) != 0x06U) {          /* original nRF24L01 needs ACTIVATE first */
        uint8_t key = 0x73U;
        (void)cmd(n, C_ACTIVATE, &key, NULL, 1U);
        wreg(n, R_FEATURE, 0x06U);
    }
    wreg(n, R_DYNPD, 0x01U);
    (void)cmd(n, C_FLUSH_TX, NULL, NULL, 0U);
    (void)cmd(n, C_FLUSH_RX, NULL, NULL, 0U);
    wreg(n, R_STATUS, ST_RX_DR | ST_TX_DS | ST_MAX_RT);
    wreg(n, R_CONFIG, (uint8_t)(prx ? 0x0FU : 0x0EU));   /* power up, PRIM_RX */
    if (prx) {
        n->io.ce(n->io.ctx, true);              /* listen continuously */
    }
    return NRF24_Present(n);
}

bool NRF24_Present(nrf24_t *n)
{
    return (rreg(n, R_SETUP_AW) == 0x03U) && (rreg(n, R_RF_CH) == n->channel);
}

void NRF24_SetChannel(nrf24_t *n, uint8_t channel)
{
    n->channel = (channel > 125U) ? 125U : channel;
    wreg(n, R_RF_CH, n->channel);
}

static uint8_t read_payload(nrf24_t *n, uint8_t *buf)
{
    uint8_t w = 0U;
    (void)cmd(n, C_R_RX_PL_WID, NULL, &w, 1U);
    if ((w == 0U) || (w > NRF24_MAX_PAYLOAD)) {
        (void)cmd(n, C_FLUSH_RX, NULL, NULL, 0U);   /* corrupt width: datasheet says flush */
        return 0U;
    }
    (void)cmd(n, C_R_RX_PAYLOAD, NULL, buf, w);
    return w;
}

int NRF24_Send(nrf24_t *n, const uint8_t *data, uint8_t len, uint8_t *ack, uint8_t *ack_len,
               uint32_t timeout_ms)
{
    uint8_t st = 0U;
    int result = -1;
    if (ack_len != NULL) {
        *ack_len = 0U;
    }
    if ((len == 0U) || (len > NRF24_MAX_PAYLOAD)) {
        return 0;
    }
    (void)cmd(n, C_W_TX_PAYLOAD, data, NULL, len);
    n->io.ce(n->io.ctx, true);                  /* held high until done: >= 10 us pulse guaranteed */
    const uint32_t start = n->io.millis(n->io.ctx);
    do {
        st = cmd(n, C_NOP, NULL, NULL, 0U);
        if ((st & 0x80U) != 0U) {
            break;                              /* STATUS bit 7 is always 0: chip gone */
        }
        if ((st & (ST_TX_DS | ST_MAX_RT)) != 0U) {
            result = ((st & ST_TX_DS) != 0U) ? 1 : 0;
            break;
        }
    } while ((n->io.millis(n->io.ctx) - start) <= timeout_ms);
    n->io.ce(n->io.ctx, false);
    if (result != 1) {
        (void)cmd(n, C_FLUSH_TX, NULL, NULL, 0U);   /* a lost packet must not block the FIFO */
    }
    if (((st & 0x80U) == 0U) && ((st & ST_RX_DR) != 0U) && (ack != NULL) && (ack_len != NULL)) {
        *ack_len = read_payload(n, ack);
    }
    wreg(n, R_STATUS, ST_RX_DR | ST_TX_DS | ST_MAX_RT);
    return result;
}

uint8_t NRF24_Receive(nrf24_t *n, uint8_t *buf)
{
    if ((rreg(n, R_FIFO_STATUS) & FIFO_RX_EMPTY) != 0U) {
        return 0U;
    }
    uint8_t w = read_payload(n, buf);
    wreg(n, R_STATUS, ST_RX_DR);
    return w;
}

bool NRF24_QueueAck(nrf24_t *n, const uint8_t *data, uint8_t len)
{
    if ((len == 0U) || (len > NRF24_MAX_PAYLOAD) || ((rreg(n, R_FIFO_STATUS) & FIFO_TX_FULL) != 0U)) {
        return false;
    }
    (void)cmd(n, C_W_ACK_PAYLOAD, data, NULL, len);   /* pipe 0 */
    return true;
}

void NRF24_FlushAcks(nrf24_t *n)
{
    (void)cmd(n, C_FLUSH_TX, NULL, NULL, 0U);
}

void NRF24_GetConfig(const nrf24_t *n, devscan_nrf_cfg_t *cfg)
{
    memset(cfg, 0, sizeof(*cfg));
    cfg->valid = true;
    cfg->freq_mhz = (uint16_t)(2400U + n->channel);
    cfg->rate_kbps = ((n->rf_setup & 0x20U) != 0U) ? 250U : (((n->rf_setup & 0x08U) != 0U) ? 2000U : 1000U);
    memcpy(cfg->rx_addr, n->addr, 5);
    memcpy(cfg->tx_addr, n->addr, 5);
    cfg->has_rx_addr = true;
    cfg->has_tx_addr = true;
}
