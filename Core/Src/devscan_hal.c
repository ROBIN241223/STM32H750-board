/* HAL glue for fc_devscan: I2C1 probe/read/write and SPI1/SPI2 register reads. */
#include "devscan_hal.h"
#include "stm32h7xx_hal.h"
#include "FreeRTOS.h"
#include "task.h"

extern I2C_HandleTypeDef hi2c1;
extern SPI_HandleTypeDef hspi1;
extern SPI_HandleTypeDef hspi2;

#define I2C_TIMEOUT_MS 3U
#define SPI_TIMEOUT_MS 3U

static bool i2c_probe(void *ctx, uint8_t addr)
{
    (void)ctx;
    return HAL_I2C_IsDeviceReady(&hi2c1, (uint16_t)(addr << 1), 1U, I2C_TIMEOUT_MS) == HAL_OK;
}

static bool i2c_read(void *ctx, uint8_t addr, uint8_t reg, uint8_t *val)
{
    (void)ctx;
    return HAL_I2C_Mem_Read(&hi2c1, (uint16_t)(addr << 1), reg, I2C_MEMADD_SIZE_8BIT, val, 1U,
                            I2C_TIMEOUT_MS) == HAL_OK;
}

static bool i2c_write(void *ctx, uint8_t addr, uint8_t reg, uint8_t val)
{
    (void)ctx;
    return HAL_I2C_Mem_Write(&hi2c1, (uint16_t)(addr << 1), reg, I2C_MEMADD_SIZE_8BIT, &val, 1U,
                             I2C_TIMEOUT_MS) == HAL_OK;
}

static void delay_ms(void *ctx, uint32_t ms)
{
    (void)ctx;
    vTaskDelay(pdMS_TO_TICKS(ms));
}

/* Register read: address byte with the read bit, then one data byte, CS held low. */
static bool spi_read(void *ctx, uint8_t reg, uint8_t *val)
{
    SPI_HandleTypeDef *h = (SPI_HandleTypeDef *)ctx;
    uint8_t tx[2] = { (uint8_t)(reg | 0x80U), 0x00U };
    uint8_t rx[2] = { 0U, 0U };
    /* FC_Task reads the same IMU: it must not run in the middle of this transfer */
    vTaskSuspendAll();
    const HAL_StatusTypeDef st = HAL_SPI_TransmitReceive(h, tx, rx, 2U, SPI_TIMEOUT_MS);
    (void)xTaskResumeAll();
    if (st != HAL_OK) {
        return false;
    }
    *val = rx[1];
    return true;
}

/* CubeMX set NSS pulse mode, which raises CS between the two bytes of a register read
 * and breaks every IMU transaction. Switch it off once (the IMUs have no other user). */
static void spi_fix_nss(SPI_HandleTypeDef *h)
{
    if (h->Init.NSSPMode != SPI_NSS_PULSE_DISABLE) {
        h->Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
        (void)HAL_SPI_Init(h);
    }
}

uint32_t DevScan_Hal_Run(devscan_entry_t *out, uint32_t max)
{
    uint32_t n = 0U;
    const devscan_i2c_t i2c = { i2c_probe, i2c_read, i2c_write, delay_ms, NULL };
    devscan_spi_t spi = { spi_read, NULL };

    if ((out == NULL) || (max == 0U)) {
        return 0U;
    }
    spi_fix_nss(&hspi1);
    spi_fix_nss(&hspi2);
    spi.ctx = &hspi1;
    if ((n < max) && DevScan_Spi(&spi, DEVSCAN_BUS_SPI1, &out[n])) {
        n++;
    }
    spi.ctx = &hspi2;
    if ((n < max) && DevScan_Spi(&spi, DEVSCAN_BUS_SPI2, &out[n])) {
        n++;
    }
    n += DevScan_I2C(&i2c, &out[n], max - n);
    return n;
}
