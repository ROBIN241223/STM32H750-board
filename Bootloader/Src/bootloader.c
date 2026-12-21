/**
 * @file bootloader.c
 * @brief Minimal bootloader for STM32H750
 *
 * Runs from internal flash (0x08000000, 16KB max).
 * Initializes QSPI W25Q64, configures memory-mapped mode,
 * and jumps to application running from QSPI at 0x90000000.
 */

#include "stm32h7xx.h"
#include <stdint.h>
#include <string.h>

/* ===========================================================================
 * CONFIGURATION
 * =========================================================================== */

#define QSPI_BASE_ADDR         0x90000000UL
#define QSPI_W25Q64_SIZE       0x800000UL   /* 8MB */

/* QSPI Flash layout offsets */
/* Must match Core/Inc/ota_update.h */
#define OTA_ADDR_CONFIG        0x0FC000UL
#define OTA_ADDR_APP_A         0x000000UL
#define OTA_ADDR_APP_B         0x100000UL
#define OTA_ADDR_BOOT_META     0x1FC000UL

/* W25Q64 Commands */
#define W25Q_CMD_WRITE_ENABLE  0x06
#define W25Q_CMD_READ_STATUS1  0x05
#define W25Q_CMD_READ_DATA     0x03
#define W25Q_CMD_JEDEC_ID      0x9F
#define W25Q_CMD_RELEASE_PD    0xAB
#define W25Q_CMD_QPI_ENABLE    0x38
#define W25Q_CMD_QPI_DISABLE   0xFF
#define W25Q_STATUS_BUSY       0x01

/* Config magic */
#define OTA_CONFIG_MAGIC       0x4F544131UL

/* LED for status indication */
#define LED_PORT               GPIOD
#define LED_PIN                6

/* Boot status */
#define BOOT_OK               0
#define BOOT_NO_FLASH         1
#define BOOT_NO_VALID_APP     2
#define BOOT_JUMP_FAILED      3

/* ===========================================================================
 * OTA Config Structure (must match ota_update.h)
 * =========================================================================== */

typedef struct {
    uint32_t magic;
    uint32_t version;
    uint8_t active_bank;         /* 0=A, 1=B */
    uint32_t app_a_size;
    uint32_t app_a_crc32;
    uint32_t app_b_size;
    uint32_t app_b_crc32;
    uint32_t boot_count;
    uint32_t max_boot_count;
    uint8_t app_a_valid;
    uint8_t app_b_valid;
    uint8_t reserved[16];
} ota_config_t;

/* ===========================================================================
 * FORWARD DECLARATIONS
 * =========================================================================== */

static uint32_t QSPI_Init(void);
static void QSPI_MemoryMappedMode(void);
static uint32_t QSPI_ReadConfig(ota_config_t *cfg);
static void LED_Init(void);
static void LED_On(void);
static void LED_Off(void);
static void LED_Blink(int count, int delay_ms);
static void JumpToApp(uint32_t addr);

/* ===========================================================================
 * BOOT LOG on USART1 (PA9 TX, 115200 8N1). Runs on HSI 64 MHz = PCLK2 at reset.
 * =========================================================================== */

static void pin_af(GPIO_TypeDef *g, uint32_t pin, uint32_t af)
{
    g->MODER = (g->MODER & ~(3UL << (pin * 2))) | (2UL << (pin * 2));
    g->OSPEEDR |= 3UL << (pin * 2);
    g->AFR[pin >> 3] = (g->AFR[pin >> 3] & ~(0xFUL << ((pin & 7) * 4))) | (af << ((pin & 7) * 4));
}

static void log_init(void)
{
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOAEN;
    RCC->APB2ENR |= RCC_APB2ENR_USART1EN;
    (void)RCC->APB2ENR;
    pin_af(GPIOA, 9, 7);
    USART1->BRR = 64000000UL / 115200UL;
    USART1->CR1 = USART_CR1_TE | USART_CR1_UE;
}

static void log_str(const char *s)
{
    while (*s) {
        while (!(USART1->ISR & USART_ISR_TXE_TXFNF)) {}
        USART1->TDR = (uint8_t)*s++;
    }
}

static void log_hex(uint32_t v)
{
    char b[11] = "0x";
    for (int i = 0; i < 8; i++) b[2 + i] = "0123456789ABCDEF"[(v >> (28 - 4 * i)) & 0xF];
    b[10] = 0;
    log_str(b);
}

/* ===========================================================================
 * QSPI (W25Q64, 1-line SPI). CMSIS QUADSPI at 0x52005000.
 * Pins as CubeMX: PB2 CLK, PB6 NCS (AF10), PD11 IO0, PD12 IO1, PE2 IO2, PD13 IO3 (AF9).
 * =========================================================================== */

#define QSPI_TIMEOUT        1000000UL
/* 1-line instruction / 24-bit 1-line address / 1-line data */
#define CCR_INSTR(i)        ((uint32_t)(i) | QUADSPI_CCR_IMODE_0)
#define CCR_ADDR24          (QUADSPI_CCR_ADMODE_0 | QUADSPI_CCR_ADSIZE_1)
#define CCR_DATA            QUADSPI_CCR_DMODE_0
#define CCR_INDIRECT_READ   QUADSPI_CCR_FMODE_0
#define CCR_MEMORY_MAPPED   QUADSPI_CCR_FMODE

static int qspi_wait_idle(void)
{
    for (uint32_t t = QSPI_TIMEOUT; t; t--)
        if (!(QUADSPI->SR & QUADSPI_SR_BUSY)) return 0;
    return -1;
}

/* Indirect read of len bytes (len 0 = instruction only, as a write). */
static int qspi_xfer_read(uint32_t ccr, uint32_t addr, uint8_t *data, uint32_t len)
{
    if (qspi_wait_idle()) return -1;
    QUADSPI->FCR = QUADSPI_FCR_CTCF;
    if (len) QUADSPI->DLR = len - 1;       /* DLR holds byte count - 1 */
    QUADSPI->CCR = ccr;
    if (ccr & QUADSPI_CCR_ADMODE) QUADSPI->AR = addr;
    for (uint32_t i = 0; i < len; i++) {
        uint32_t t = QSPI_TIMEOUT;
        while (!(QUADSPI->SR & QUADSPI_SR_FLEVEL) && --t) {}
        if (!t) return -1;
        data[i] = *(volatile uint8_t *)&QUADSPI->DR;
    }
    return qspi_wait_idle();
}

static uint32_t QSPI_Init(void)
{
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIOBEN | RCC_AHB4ENR_GPIODEN | RCC_AHB4ENR_GPIOEEN;
    RCC->AHB3ENR |= RCC_AHB3ENR_QSPIEN;
    RCC->AHB3RSTR |= RCC_AHB3RSTR_QSPIRST;
    RCC->AHB3RSTR &= ~RCC_AHB3RSTR_QSPIRST;
    (void)RCC->AHB3ENR;

    pin_af(GPIOB, 2, 9);
    pin_af(GPIOB, 6, 10);
    GPIOB->PUPDR = (GPIOB->PUPDR & ~(3UL << 12)) | (1UL << 12);  /* NCS idle high */
    pin_af(GPIOD, 11, 9);
    pin_af(GPIOD, 12, 9);
    pin_af(GPIOD, 13, 9);
    pin_af(GPIOE, 2, 9);

    /* Kernel clock = HCLK3. /6: 10.7 MHz on HSI here, 40 MHz once the app sets HCLK to
     * 240 MHz -- both under the 50 MHz limit of the 0x03 READ used for XIP. */
    QUADSPI->CR = (5UL << QUADSPI_CR_PRESCALER_Pos) | QUADSPI_CR_SSHIFT;
    QUADSPI->DCR = (22UL << QUADSPI_DCR_FSIZE_Pos) | (1UL << QUADSPI_DCR_CSHT_Pos); /* 8 MB */
    QUADSPI->CR |= QUADSPI_CR_EN;

    /* MCU reset does not reset the flash: the external loader can leave it in continuous-read
     * or QPI mode, where it ignores 1-line commands (JEDEC reads 0). Mode-bit reset (0xFF),
     * then Enable Reset + Reset (0x66/0x99) on 4 lines and on 1 line, then wait tRST. */
    (void)qspi_xfer_read(0xFFUL | QUADSPI_CCR_IMODE, 0, 0, 0);
    (void)qspi_xfer_read(0x66UL | QUADSPI_CCR_IMODE, 0, 0, 0);
    (void)qspi_xfer_read(0x99UL | QUADSPI_CCR_IMODE, 0, 0, 0);
    (void)qspi_xfer_read(CCR_INSTR(0xFF), 0, 0, 0);
    (void)qspi_xfer_read(CCR_INSTR(0x66), 0, 0, 0);
    (void)qspi_xfer_read(CCR_INSTR(0x99), 0, 0, 0);
    for (volatile int i = 0; i < 2000; i++) {}  /* tRST = 30 us */

    uint8_t id[3] = {0};
    (void)qspi_xfer_read(CCR_INSTR(W25Q_CMD_RELEASE_PD), 0, 0, 0);
    for (volatile int i = 0; i < 1000; i++) {}  /* tRES1 = 3 us */
    if (qspi_xfer_read(CCR_INSTR(W25Q_CMD_JEDEC_ID) | CCR_DATA | CCR_INDIRECT_READ, 0, id, 3))
        return 0;
    return ((uint32_t)id[0] << 16) | ((uint32_t)id[1] << 8) | id[2];
}

static void QSPI_MemoryMappedMode(void)
{
    (void)qspi_wait_idle();
    QUADSPI->CCR = CCR_INSTR(W25Q_CMD_READ_DATA) | CCR_ADDR24 | CCR_DATA | CCR_MEMORY_MAPPED;
}

/* ===========================================================================
 * LED HELPERS
 * =========================================================================== */

static void LED_Init(void)
{
    /* Enable GPIOD clock */
    RCC->AHB4ENR |= RCC_AHB4ENR_GPIODEN;

    /* Configure PD6 as output push-pull */
    GPIOD->MODER &= ~(3UL << (LED_PIN * 2));
    GPIOD->MODER |= (1UL << (LED_PIN * 2));  /* Output mode */
    GPIOD->OTYPER &= ~(1UL << LED_PIN);      /* Push-pull */
    GPIOD->OSPEEDR |= (3UL << (LED_PIN * 2)); /* Very high speed */
}

static void LED_On(void)  { GPIOD->BSRR = (1UL << (LED_PIN + 16)); }
static void LED_Off(void) { GPIOD->BSRR = (1UL << LED_PIN); }

static void LED_Blink(int count, int delay_ms)
{
    for (int i = 0; i < count; i++) {
        LED_On();
        for (volatile int d = 0; d < delay_ms * 1000; d++) __asm__("nop");
        LED_Off();
        for (volatile int d = 0; d < delay_ms * 1000; d++) __asm__("nop");
    }
}

/* ===========================================================================
 * OTA CONFIG READ
 * =========================================================================== */

static uint32_t QSPI_ReadConfig(ota_config_t *cfg)
{
    if (qspi_xfer_read(CCR_INSTR(W25Q_CMD_READ_DATA) | CCR_ADDR24 | CCR_DATA | CCR_INDIRECT_READ,
                       OTA_ADDR_CONFIG, (uint8_t *)cfg, sizeof(ota_config_t)))
        return 0;
    return cfg->magic;
}

/* ===========================================================================
 * JUMP TO APPLICATION
 * =========================================================================== */

static void JumpToApp(uint32_t app_addr)
{
    /* Check if valid stack pointer */
    uint32_t sp = *(volatile uint32_t *)app_addr;
    if ((sp & 0x2FF00000UL) != 0x20000000UL &&     /* DTCMRAM */
        (sp & 0x24000000UL) != 0x24000000UL &&     /* RAM */
        (sp & 0x30000000UL) != 0x30000000UL) {      /* RAM_D2 */
        return;  /* Invalid stack pointer */
    }

    /* Check if valid reset handler */
    uint32_t reset_handler = *(volatile uint32_t *)(app_addr + 4);
    if (reset_handler < QSPI_BASE_ADDR || reset_handler >= (QSPI_BASE_ADDR + QSPI_W25Q64_SIZE)) {
        return;  /* Invalid reset handler */
    }

    /* Disable all interrupts */
    __disable_irq();

    /* Disable SysTick */
    SysTick->CTRL = 0;

    /* Set vector table offset (to application in QSPI) */
    SCB->VTOR = app_addr;

    /* PRIMASK survives the jump: the app's HAL_Delay (SD init, ...) would wait forever */
    __enable_irq();

    /* Set stack pointer */
    __set_MSP(sp);

    /* Jump to application reset handler */
    void (*app_entry)(void) = (void (*)(void))reset_handler;
    app_entry();

    /* Should never reach here */
    while (1);
}

/* ===========================================================================
 * MAIN BOOTLOADER
 * =========================================================================== */

int main(void)
{
    /* Enable FPU and I-Cache */
    SCB->CPACR |= ((3UL << 10*2) | (3UL << 11*2));  /* CP10/CP11 full access */
    __DSB();
    __ISB();
    /* Invalidates before enabling: the I-cache holds random lines after reset, and setting
     * CCR.IC directly made the first fetches return garbage (IBUSERR on the bench board). */
    SCB_EnableICache();

    /* Init LED for status indication */
    LED_Init();
    LED_Blink(3, 100);  /* 3 quick blinks = bootloader running */

    /* Stay on HSI 64 MHz: the app's HAL SystemClock_Config refuses to touch a PLL that is
     * already the system clock with different dividers (-> Error_Handler before any UART). */

    log_init();
    log_str("\r\n[BOOT] start\r\n");

    /* Init QSPI W25Q64 (JEDEC ID 0xEF4017) */
    uint32_t jedec = QSPI_Init();
    log_str("[BOOT] QSPI JEDEC ");
    log_hex(jedec);
    /* JEDEC capacity byte = log2(bytes). Put it in DCR.FSIZE so the app can read the size
     * without leaving memory-mapped mode. 24-bit READ: 64 KB..16 MB only. */
    uint32_t cap = jedec & 0xFF;
    if (cap >= 0x10 && cap <= 0x18) {
        QUADSPI->DCR = (QUADSPI->DCR & ~QUADSPI_DCR_FSIZE) | ((cap - 1) << QUADSPI_DCR_FSIZE_Pos);
        log_str(" size ");
        log_hex(1UL << cap);
    }
    log_str("\r\n");

    /* Read OTA config from QSPI */
    ota_config_t config;
    uint32_t magic = QSPI_ReadConfig(&config);

    uint32_t app_addr;

    if (magic == OTA_CONFIG_MAGIC && config.active_bank == 1 && config.app_b_valid) {
        /* Boot from App B (OTA updated firmware) */
        app_addr = QSPI_BASE_ADDR + OTA_ADDR_APP_B;
        LED_Blink(2, 200);  /* 2 blinks = bank B */
    } else {
        /* Boot from App A (default firmware) */
        app_addr = QSPI_BASE_ADDR + OTA_ADDR_APP_A;
        LED_Blink(1, 200);  /* 1 blink = bank A */
    }

    /* No MPU here: the default memory map already allows XIP at 0x90000000, and the
     * app's MPU_Config sets its own regions. */

    /* Configure QSPI in memory-mapped mode */
    QSPI_MemoryMappedMode();

    /* Small delay for memory-mapped mode to settle */
    for (volatile int i = 0; i < 10000; i++) __asm__("nop");

    log_str("[BOOT] jump ");
    log_hex(app_addr);
    log_str(" SP ");
    log_hex(*(volatile uint32_t *)app_addr);
    log_str(" PC ");
    log_hex(*(volatile uint32_t *)(app_addr + 4));
    log_str("\r\n");
    while (!(USART1->ISR & USART_ISR_TC)) {}

    /* Jump to application */
    JumpToApp(app_addr);
    log_str("[BOOT] no valid app\r\n");

    /* If we reach here, boot failed - blink LED rapidly */
    while (1) {
        LED_Blink(10, 50);
    }

    return 0;
}
