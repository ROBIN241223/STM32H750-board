/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : FreeRTOS application tasks for ROS2 flight controller
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "cmsis_os2.h"
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "debug_uart.h"
#include "ros2_comm.h"
#include "ros2_sensor.h"
#include "ros2_motor.h"
#include "flight_controller.h"
#include "imu_icm42688.h"
#include "fdcan_comm.h"
#include "sd_logger.h"
#include "ota_update.h"
#include "rf_link.h"
/* USER CODE END Includes */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* Task stack sizes (in words, multiply by 4 for bytes) */
#define TASK_STACK_SENSOR        (512)   /* 256 left 11 words free on the bench board */
#define TASK_STACK_MOTOR         (256)
#define TASK_STACK_FDCAN         (256)
#define TASK_STACK_SDLOG         (512)
#define TASK_STACK_ROS2_COMM     (768)   /* 640-byte line buffer on the stack */
#define TASK_STACK_FLIGHT        (1024)

/* Task priorities */
#define TASK_PRIO_SENSOR         (osPriorityAboveNormal)
#define TASK_PRIO_MOTOR          (osPriorityHigh)
#define TASK_PRIO_ROS2_COMM      (osPriorityNormal)
#define TASK_PRIO_FDCAN          (osPriorityNormal)
#define TASK_PRIO_SDLOG          (osPriorityBelowNormal)

/* Heartbeat interval */
#define HEARTBEAT_INTERVAL_MS    1000

/* USER CODE END PD */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */

static osThreadId_t ros2CommTaskHandle;
static osThreadId_t sensorTaskHandle;
static osThreadId_t motorTaskHandle;
static osThreadId_t fdcanTaskHandle;
static osThreadId_t sdlogTaskHandle;
static osThreadId_t flightTaskHandle;
static imu_port_t imu0_port;
static imu_port_t imu1_port;

/* USER CODE END Variables */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
static void ROS2_Comm_Task(void *argument);
static void System_Heartbeat_Task(void *argument);
static void Health_Report(void);
/* USER CODE END FunctionPrototypes */

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/**
 * @brief ROS2 Communication main task
 *        Processes incoming UART messages and dispatches to modules
 */
static void ROS2_Comm_Task(void *argument)
{
    DEBUG_INFO("[ROS2] Communication task started");

    while (1) {
        ROS2_Comm_Process();
        vTaskDelay(pdMS_TO_TICKS(5));  /* ~200Hz processing rate */
    }
}

extern ADC_HandleTypeDef hadc3;
extern FDCAN_HandleTypeDef hfdcan2;
extern I2C_HandleTypeDef hi2c1;
extern QSPI_HandleTypeDef hqspi;
extern SD_HandleTypeDef hsd1;
extern SPI_HandleTypeDef hspi1, hspi2, hspi4;
extern TIM_HandleTypeDef htim2;
extern UART_HandleTypeDef huart1, huart2, huart3, huart4, huart7;

/**
 * @brief Print a board health report on the debug UART (any key on USART1 triggers it)
 */
static void Health_Report(void)
{
    static TaskStatus_t tasks[16];   /* static: keeps it off the heartbeat stack */
    static const char state_ch[] = "XRBSDI";  /* running, ready, blocked, suspended, deleted, invalid */
    uint32_t rsr = RCC->RSR;
    RCC->RSR |= RCC_RSR_RMVF;  /* clear, so the next report shows only the next reset's cause */

    DEBUG_INFO("===== HEALTH =====");
    DEBUG_INFO("uptime %lu ms, core %lu MHz, VTOR 0x%08lX",
               (unsigned long)osKernelGetTickCount(),
               (unsigned long)(SystemCoreClock / 1000000U), (unsigned long)SCB->VTOR);
    DEBUG_INFO("reset: %s%s%s%s%s%s%s(RSR 0x%08lX)",
               (rsr & RCC_RSR_PORRSTF)  ? "POR "  : "",
               (rsr & RCC_RSR_BORRSTF)  ? "BOR "  : "",
               (rsr & RCC_RSR_PINRSTF)  ? "PIN "  : "",
               (rsr & RCC_RSR_SFTRSTF)  ? "SOFT " : "",
               (rsr & RCC_RSR_IWDG1RSTF)? "IWDG " : "",
               (rsr & RCC_RSR_WWDG1RSTF)? "WWDG " : "",
               (rsr & RCC_RSR_LPWRRSTF) ? "LPWR " : "",
               (unsigned long)rsr);
    DEBUG_INFO("heap free %lu, min ever %lu bytes",
               (unsigned long)xPortGetFreeHeapSize(),
               (unsigned long)xPortGetMinimumEverFreeHeapSize());

    UBaseType_t n = uxTaskGetSystemState(tasks, 16, NULL);
    for (UBaseType_t i = 0; i < n; i++) {
        DEBUG_INFO("task %-10s %c prio %2lu stack free %4lu words%s",
                   tasks[i].pcTaskName,
                   state_ch[tasks[i].eCurrentState <= eInvalid ? tasks[i].eCurrentState : eInvalid],
                   (unsigned long)tasks[i].uxCurrentPriority,
                   (unsigned long)tasks[i].usStackHighWaterMark,
                   tasks[i].usStackHighWaterMark < 32 ? "  <-- LOW" : "");
    }

    /* HAL state 0 = RESET (never initialised); error code != 0 = peripheral reported a fault */
#define PERIPH(name, h, st) DEBUG_INFO("%-7s state 0x%02lX err 0x%08lX", name, \
                                       (unsigned long)(h).st, (unsigned long)(h).ErrorCode)
    PERIPH("USART1", huart1, gState);
    PERIPH("USART2", huart2, gState);
    PERIPH("USART3", huart3, gState);
    PERIPH("UART4",  huart4, gState);
    PERIPH("UART7",  huart7, gState);
    PERIPH("SPI1",   hspi1,  State);
    PERIPH("SPI2",   hspi2,  State);
    PERIPH("SPI4",   hspi4,  State);
    PERIPH("I2C1",   hi2c1,  State);
    PERIPH("ADC3",   hadc3,  State);
    PERIPH("FDCAN2", hfdcan2, State);
    PERIPH("SDMMC1", hsd1,   State);
    PERIPH("QSPI",   hqspi,  State);
#undef PERIPH
    DEBUG_INFO("TIM2    state 0x%02lX", (unsigned long)htim2.State);
    /* FSIZE set by the bootloader from the flash's JEDEC capacity byte; size = 2^(FSIZE+1) */
    uint32_t fsize = (QUADSPI->DCR & QUADSPI_DCR_FSIZE) >> QUADSPI_DCR_FSIZE_Pos;
    DEBUG_INFO("QSPI flash %lu KB (DCR FSIZE %lu)", (unsigned long)((1UL << (fsize + 1)) >> 10),
               (unsigned long)fsize);

    const fc_health_t *fc = FC_GetHealth();
    DEBUG_INFO("FC imu %d est %d dual_imu %d out %d faults 0x%08lX guard %lu",
               fc->imu_ready, fc->estimator_ready, fc->dual_imu_consistent,
               fc->output_valid, (unsigned long)fc->fault_flags, (unsigned long)fc->guard_mode);

    const motor_state_t *m = ROS2_Motor_GetState();
    DEBUG_INFO("motor armed %d failsafe %d pwm %u %u %u %u",
               m->armed, m->failsafe, m->pwm_us[0], m->pwm_us[1], m->pwm_us[2], m->pwm_us[3]);

    uint32_t sd_bytes, sd_recs, sd_errs;
    SD_Logger_Stats(&sd_bytes, &sd_recs, &sd_errs);
    DEBUG_INFO("SD active %d, %lu bytes, %lu records, %lu errors", SD_Logger_IsActive(),
               (unsigned long)sd_bytes, (unsigned long)sd_recs, (unsigned long)sd_errs);
    DEBUG_INFO("OTA state %d", (int)OTA_GetState());
    DEBUG_INFO("===== END =====");
}

/**
 * @brief System heartbeat task
 *        Sends periodic status to ROS2 and checks system health
 */
static void System_Heartbeat_Task(void *argument)
{
    DEBUG_INFO("[Heartbeat] Task started (interval: %dms)", HEARTBEAT_INTERVAL_MS);

    /* Wait a bit before first heartbeat */
    vTaskDelay(pdMS_TO_TICKS(1000));

    while (1) {
        uint32_t now = osKernelGetTickCount();
        uint32_t uptime = now;

        /* Get free heap */
        uint32_t free_heap = (uint32_t)xPortGetFreeHeapSize();

        /* Get active bank from OTA config */
        const ota_context_t *ota = OTA_GetContext();
        uint8_t bank = (ota && ota->initialized) ? ota->config.active_bank : 0;

        /* Send heartbeat to ROS2 */
        ROS2_SendStatus(uptime, free_heap, bank);

        /* Any byte received on the debug UART asks for a health report */
        if (Debug_Available() > 0) {
            uint8_t junk[32];
            while (Debug_Receive(junk, sizeof(junk)) > 0) {}
            Health_Report();
        }

        vTaskDelay(pdMS_TO_TICKS(HEARTBEAT_INTERVAL_MS));
    }
}

/* --- IMUs: ICM-42688 on SPI1 (IMU0) and SPI2 (IMU1), hardware chip select --- */
static imu_icm42688_t imu_dev[2];

static bool imu_xfer(void *ctx, const uint8_t *tx, uint8_t *rx, size_t n)
{
    return HAL_SPI_TransmitReceive((SPI_HandleTypeDef *)ctx, (uint8_t *)tx, rx, (uint16_t)n, 2U) == HAL_OK;
}

static void imu_cs(void *ctx, bool active)
{
    (void)ctx;
    (void)active;   /* hardware NSS: low for the whole transfer */
}

/* FC_Init runs before the scheduler, where FreeRTOS keeps SysTick masked: HAL_Delay would hang. */
static void imu_delay(void *ctx, uint32_t ms)
{
    (void)ctx;
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->LAR = 0xC5ACCE55U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    const uint32_t start = DWT->CYCCNT;
    while ((DWT->CYCCNT - start) < ms * (SystemCoreClock / 1000U)) {}
}

static uint64_t imu_time_us(void *ctx)
{
    (void)ctx;
    return (uint64_t)xTaskGetTickCount() * 1000U;
}

static void imu_setup(uint32_t i, SPI_HandleTypeDef *h, imu_port_t *port)
{
    const imu_spi_bus_t bus = { imu_xfer, imu_cs, imu_delay, imu_time_us, h };
    h->Init.NSSPMode = SPI_NSS_PULSE_DISABLE;                   /* CubeMX pulses CS between bytes */
    h->Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4;        /* 64 MHz / 4: the part takes 24 MHz at most */
    (void)HAL_SPI_Init(h);
    ICM42688_ConfigDefault(&imu_dev[i], &bus);
    ICM42688_AsPort(&imu_dev[i], port);
}

/* USER CODE END Application */

/* =========================================================================== */
/* CubeMX-generated code below - DO NOT MODIFY                                 */
/* =========================================================================== */

extern osThreadId_t defaultTaskHandle;
extern const osThreadAttr_t defaultTask_attributes;

extern void StartDefaultTask(void *argument);

void MX_FREERTOS_Init(void)
{
    /* USER CODE BEGIN Init */

    /* Initialize modules */
    ROS2_Comm_Init();
    ROS2_Sensor_Init();
    ROS2_Motor_Init();
    imu_setup(0U, &hspi1, &imu0_port);
    imu_setup(1U, &hspi2, &imu1_port);
    (void)FC_Init(&imu0_port, &imu1_port);
    FDCAN_Comm_Init();
    OTA_Init();
    SD_Logger_Init();

    /* USER CODE END Init */

    /* Create the thread(s) */
    defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

    /* USER CODE BEGIN RTOS_THREADS */

    /* Create application tasks */
    ros2CommTaskHandle = osThreadNew(
        ROS2_Comm_Task, NULL,
        &(const osThreadAttr_t){
            .name = "ros2Comm",
            .stack_size = TASK_STACK_ROS2_COMM * 4,
            .priority = TASK_PRIO_ROS2_COMM,
        });

    sensorTaskHandle = osThreadNew(
        ROS2_Sensor_Task, NULL,
        &(const osThreadAttr_t){
            .name = "sensor",
            .stack_size = TASK_STACK_SENSOR * 4,
            .priority = TASK_PRIO_SENSOR,
        });

    motorTaskHandle = osThreadNew(
        ROS2_Motor_Task, NULL,
        &(const osThreadAttr_t){
            .name = "motor",
            .stack_size = TASK_STACK_MOTOR * 4,
            .priority = TASK_PRIO_MOTOR,
        });

    flightTaskHandle = osThreadNew(
        FC_Task, NULL,
        &(const osThreadAttr_t){
            .name = "flight",
            .stack_size = TASK_STACK_FLIGHT * 4,
            .priority = TASK_PRIO_MOTOR,
        });

    fdcanTaskHandle = osThreadNew(
        FDCAN_Comm_Task, NULL,
        &(const osThreadAttr_t){
            .name = "fdcan",
            .stack_size = TASK_STACK_FDCAN * 4,
            .priority = TASK_PRIO_FDCAN,
        });

    sdlogTaskHandle = osThreadNew(
        SD_Logger_Task, NULL,
        &(const osThreadAttr_t){
            .name = "sdlog",
            .stack_size = TASK_STACK_SDLOG * 4,
            .priority = TASK_PRIO_SDLOG,
        });

    /* RF telemetry + PID tuning over USART3 (NRF24L01 bridge) */
    xTaskCreate(RF_Link_Task, "rflink", 1024, NULL, osPriorityBelowNormal, NULL);   /* printf + scan buffers */

    /* Start heartbeat as a bare FreeRTOS task (uses DEBUG UART) */
    xTaskCreate(System_Heartbeat_Task, "heartbeat", 256 * 4, NULL,
                 osPriorityBelowNormal, NULL);

    DEBUG_INFO("[RTOS] All tasks created");
    DEBUG_INFO("[RTOS] Tasks: ros2Comm, sensor, motor, flight, fdcan, sdlog, rflink, heartbeat, default");

    /* USER CODE END RTOS_THREADS */
}
