/*
 * Standalone Renode PWM test image. Reuse the generated clock/GPIO/TIM2 init
 * routines without modifying the CubeMX-generated source file.
 */
#define main renode_uart_application_main
#include "../Core/Src/main.c"
#undef main

#include "ros2_motor.h"

#define RENODE_TIM2_CLOCK_HZ 240000000UL
#define TEST_US_TO_TICKS(us) \
    ((uint32_t)(us) * 4000000UL / 1000000UL)

static void RenodePwmTestTask(void *argument)
{
    uint32_t period_ticks;
    uint32_t pwm_hz;

    (void)argument;
    ROS2_Motor_Init();
    ROS2_Motor_Arm();

    /* Distinct ESC pulse widths identify all four TIM2 channels at their pins. */
    ROS2_Motor_SetPWM(0U, 1000U);
    ROS2_Motor_SetPWM(1U, 1250U);
    ROS2_Motor_SetPWM(2U, 1500U);
    ROS2_Motor_SetPWM(3U, 2000U);

    period_ticks = (htim2.Instance->PSC + 1UL) * (htim2.Instance->ARR + 1UL);
    pwm_hz = RENODE_TIM2_CLOCK_HZ / period_ticks;
    DEBUG_INFO("[GPIO_PWM_TEST] TIM2 PSC=%lu ARR=%lu PWM=%luHz",
               (unsigned long)htim2.Instance->PSC,
               (unsigned long)htim2.Instance->ARR,
               (unsigned long)pwm_hz);
    DEBUG_INFO("[GPIO_PWM_TEST] PA0=1000us PA1=1250us PA2=1500us PB11=2000us");
    DEBUG_INFO("[GPIO_PWM_TEST] OUTPUTS_ACTIVE");

    for (;;) {
        osDelay(100U);
    }
}

int main(void)
{
    const osThreadAttr_t task_attributes = {
        .name = "renodePwmTest",
        .stack_size = 4096U,
        .priority = osPriorityNormal
    };

    MPU_Config();
    HAL_Init();
    SystemClock_Config();
    MX_GPIO_Init();
    MX_TIM2_Init();
    MX_USART1_UART_Init();

    osKernelInitialize();
    Debug_UART_Init();
    if (osThreadNew(RenodePwmTestTask, NULL, &task_attributes) == NULL) {
        Error_Handler();
    }
    osKernelStart();

    for (;;) {
    }
}
