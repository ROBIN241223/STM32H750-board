/* Host test for device detection:
 *   gcc -std=c11 -Wall -Wextra -ICore/Inc tests/test_fc_devscan.c Core/Src/fc_devscan.c -o /tmp/t && /tmp/t
 */
#include "fc_devscan.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

/* fake I2C bus: 128 addresses x 256 registers, present[] marks responding devices */
typedef struct {
    bool present[128];
    uint8_t reg[128][256];
    bool bmm_powered;
    int writes;
} fake_i2c_t;

static bool f_probe(void *c, uint8_t a) { return ((fake_i2c_t *)c)->present[a]; }
static bool f_read(void *c, uint8_t a, uint8_t r, uint8_t *v)
{
    fake_i2c_t *f = c;
    if (!f->present[a]) return false;
    *v = (a >= 0x10 && a <= 0x13 && r == 0x40 && !f->bmm_powered) ? 0x00 : f->reg[a][r];
    return true;
}
static bool f_write(void *c, uint8_t a, uint8_t r, uint8_t v)
{
    fake_i2c_t *f = c;
    f->writes++;
    if (a >= 0x10 && a <= 0x13 && r == 0x4B && (v & 1)) f->bmm_powered = true;
    return f->present[a];
}

typedef struct { uint8_t r75, r00; bool ok; int reads; } fake_spi_t;
static bool s_read(void *c, uint8_t reg, uint8_t *v)
{
    fake_spi_t *s = c;
    s->reads++;
    *v = reg == 0x75 ? s->r75 : s->r00;
    return s->ok;
}

static const devscan_entry_t *find(const devscan_entry_t *e, uint32_t n, uint8_t addr)
{
    for (uint32_t i = 0; i < n; i++) if (e[i].addr == addr) return &e[i];
    return NULL;
}

int main(void)
{
    static fake_i2c_t f;
    memset(&f, 0, sizeof(f));
    f.present[0x10] = true; f.reg[0x10][0x40] = 0x32;   /* BMM150, suspended at power-up */
    f.present[0x76] = true; f.reg[0x76][0xD0] = 0x58;   /* BMP280 */
    f.present[0x77] = true;                              /* MS5611: no ID register */
    f.present[0x0E] = true; f.reg[0x0E][0x00] = 0x10;   /* IST8310 */
    f.present[0x68] = true; f.reg[0x68][0x75] = 0x68;   /* MPU-6050 */
    f.present[0x50] = true;                              /* EEPROM: unknown */
    f.present[0x07] = true;                              /* reserved address, never probed */
    devscan_i2c_t bus = { f_probe, f_read, f_write, NULL, &f };
    devscan_entry_t e[16];
    uint32_t n = DevScan_I2C(&bus, e, 16);
    assert(n == 6);
    assert(find(e, n, 0x10)->kind == DEV_BMM150 && f.bmm_powered);
    assert(find(e, n, 0x76)->kind == DEV_BMP280 && find(e, n, 0x76)->id == 0x58);
    assert(find(e, n, 0x77)->kind == DEV_MS5611_OR_UNKNOWN_BARO);
    assert(find(e, n, 0x0E)->kind == DEV_IST8310);
    assert(find(e, n, 0x68)->kind == DEV_MPU6050);
    assert(find(e, n, 0x50)->kind == DEV_UNKNOWN);
    assert(find(e, n, 0x07) == NULL);
    assert(DevScan_I2C(&bus, e, 2) == 2);   /* max respected */
    assert(strcmp(DevScan_KindName(DEV_BMM150), "BMM150") == 0);

    /* SPI */
    devscan_entry_t s;
    fake_spi_t sp = { 0x47, 0x00, true, 0 };
    devscan_spi_t spi = { s_read, &sp };
    assert(DevScan_Spi(&spi, DEVSCAN_BUS_SPI1, &s) && s.kind == DEV_ICM42688P && s.bus == DEVSCAN_BUS_SPI1);
    sp = (fake_spi_t){ 0xFF, 0x24, true, 0 };
    assert(DevScan_Spi(&spi, DEVSCAN_BUS_SPI2, &s) && s.kind == DEV_BMI270);
    assert(sp.reads == 3);                     /* dummy read first for Bosch parts */
    sp = (fake_spi_t){ 0xFF, 0xFF, true, 0 };
    assert(!DevScan_Spi(&spi, DEVSCAN_BUS_SPI1, &s));   /* nothing fitted */
    sp = (fake_spi_t){ 0x00, 0x00, true, 0 };
    assert(!DevScan_Spi(&spi, DEVSCAN_BUS_SPI1, &s));
    sp = (fake_spi_t){ 0x33, 0x00, true, 0 };
    assert(DevScan_Spi(&spi, DEVSCAN_BUS_SPI1, &s) && s.kind == DEV_UNKNOWN && s.id == 0x33);
    sp = (fake_spi_t){ 0x47, 0x00, false, 0 };
    assert(!DevScan_Spi(&spi, DEVSCAN_BUS_SPI1, &s));   /* bus error */

    /* NRF24 AT? replies, two common layouts */
    devscan_nrf_cfg_t c;
    const char *r1 = "BAUD=115200\r\nRATE=2Mbps\r\nRX_ADDR=0x12,0x34,0x56,0x78,0x9A\r\n"
                     "TX_ADDR=0xFF,0xFF,0xFF,0xFF,0xFF\r\nFreq=2.440GHz\r\nCheck:CRC16\r\n";
    assert(DevScan_ParseNrfConfig(r1, &c));
    assert(c.baud == 115200 && c.rate_kbps == 2000 && c.freq_mhz == 2440);
    assert(c.has_rx_addr && c.rx_addr[0] == 0x12 && c.rx_addr[4] == 0x9A);
    assert(c.has_tx_addr && c.tx_addr[2] == 0xFF);
    const char *r2 = "Baud rate: 9600\nRate: 250Kbps\nRX Address: 0xE7,0xE7,0xE7,0xE7,0xE7\nFREQ: 2476MHz\n";
    assert(DevScan_ParseNrfConfig(r2, &c));
    assert(c.baud == 9600 && c.rate_kbps == 250 && c.freq_mhz == 2476 && c.has_rx_addr && !c.has_tx_addr);
    assert(!DevScan_ParseNrfConfig("ERROR\r\n", &c) && !c.valid);
    assert(!DevScan_ParseNrfConfig("RX=0x01,0x02\n", &c));   /* short address rejected */

    printf("test_fc_devscan: ALL TESTS PASSED\n");
    return 0;
}
