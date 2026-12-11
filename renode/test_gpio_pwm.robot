*** Settings ***
Suite Setup     Setup
Suite Teardown  Teardown
Test Teardown   Test Teardown
Resource        ${RENODEKEYWORDS}

*** Variables ***
${PLATFORM}        ${CURDIR}/stm32h750_gpio_pwm.repl
${PWM_ELF}         ${CURDIR}/../build-renode-gpio/STM32H750_GPIO_PWM_TEST.elf
${TIM2_CLOCK_HZ}   240000000

*** Keywords ***
Create GPIO PWM Machine
    Execute Command             using sysbus
    Execute Command             mach create
    Execute Command             machine LoadPlatformDescription @${PLATFORM}
    Execute Command             machine LoadPlatformDescriptionFromString "pwm_pa0: PWMTester @ gpioPortA 0"
    Execute Command             machine LoadPlatformDescriptionFromString "gpioPortA: { 0 -> pwm_pa0@0 }"
    Execute Command             machine LoadPlatformDescriptionFromString "pwm_pa1: PWMTester @ gpioPortA 1"
    Execute Command             machine LoadPlatformDescriptionFromString "gpioPortA: { 1 -> pwm_pa1@0 }"
    Execute Command             machine LoadPlatformDescriptionFromString "pwm_pa2: PWMTester @ gpioPortA 2"
    Execute Command             machine LoadPlatformDescriptionFromString "gpioPortA: { 2 -> pwm_pa2@0 }"
    Execute Command             machine LoadPlatformDescriptionFromString "pwm_pb11: PWMTester @ gpioPortB 11"
    Execute Command             machine LoadPlatformDescriptionFromString "gpioPortB: { 11 -> pwm_pb11@0 }"
    Execute Command             machine LoadPlatformDescriptionFromString "pwm_t2ch1: PWMTester @ timer2 0"
    Execute Command             machine LoadPlatformDescriptionFromString "timer2: { 0 -> pwm_t2ch1@0 }"
    Execute Command             machine LoadPlatformDescriptionFromString "pwm_t2ch2: PWMTester @ timer2 1"
    Execute Command             machine LoadPlatformDescriptionFromString "timer2: { 1 -> pwm_t2ch2@0 }"
    Execute Command             machine LoadPlatformDescriptionFromString "pwm_t2ch3: PWMTester @ timer2 2"
    Execute Command             machine LoadPlatformDescriptionFromString "timer2: { 2 -> pwm_t2ch3@0 }"
    Execute Command             machine LoadPlatformDescriptionFromString "pwm_t2ch4: PWMTester @ timer2 3"
    Execute Command             machine LoadPlatformDescriptionFromString "timer2: { 3 -> pwm_t2ch4@0 }"
    Execute Command             sysbus LoadELF @${PWM_ELF}
    Execute Command             cpu VectorTableOffset 0x90004000
    Create Terminal Tester      sysbus.usart1

Reset PWM Testers
    Execute Command             gpioPortA.pwm_pa0 Reset
    Execute Command             gpioPortA.pwm_pa1 Reset
    Execute Command             gpioPortA.pwm_pa2 Reset
    Execute Command             gpioPortB.pwm_pb11 Reset
    Execute Command             timer2.pwm_t2ch1 Reset
    Execute Command             timer2.pwm_t2ch2 Reset
    Execute Command             timer2.pwm_t2ch3 Reset
    Execute Command             timer2.pwm_t2ch4 Reset

Log PWM Duty
    [Arguments]                 ${tester}
    ${actual}=                  Execute Command  ${tester} HighPercentage
    ${actual}=                  Convert To Number  ${actual}
    Log To Console              ${tester}: measured ${actual}%

Check PWM Duty
    [Arguments]                 ${tester}  ${expected}
    ${actual}=                  Execute Command  ${tester} HighPercentage
    ${actual}=                  Convert To Number  ${actual}
    Log To Console              ${tester}: measured ${actual}% (expected ${expected}%)
    ${error}=                   Evaluate  abs(${actual} - ${expected})
    Should Be True              ${error} <= 1.0

*** Test Cases ***
Four TIM2 channels reach their GPIO pins
    Create GPIO PWM Machine
    Start Emulation
    Wait For Line On Uart        [GPIO_PWM_TEST] OUTPUTS_ACTIVE

    Execute Command             pause
    # Renode's STM32_Timer lets RCC retune the counter without retuning cctimer channels.
    Execute Command             sysbus.timer2 Frequency 240000000
    Reset PWM Testers
    Execute Command             emulation RunFor "5"
    Start Emulation
    ${clock_info}=              Execute Command  machine GetClockSourceInfo
    Log To Console              ${clock_info}

    ${psc_raw}=                 Execute Command  sysbus ReadDoubleWord 0x40000028
    ${arr_raw}=                 Execute Command  sysbus ReadDoubleWord 0x4000002C
    ${ccr1_raw}=                Execute Command  sysbus ReadDoubleWord 0x40000034
    ${ccr2_raw}=                Execute Command  sysbus ReadDoubleWord 0x40000038
    ${ccr3_raw}=                Execute Command  sysbus ReadDoubleWord 0x4000003C
    ${ccr4_raw}=                Execute Command  sysbus ReadDoubleWord 0x40000040
    ${psc}=                     Convert To Integer  ${psc_raw}  base=0
    ${arr}=                     Convert To Integer  ${arr_raw}  base=0
    ${ccr1}=                    Convert To Integer  ${ccr1_raw}  base=0
    ${ccr2}=                    Convert To Integer  ${ccr2_raw}  base=0
    ${ccr3}=                    Convert To Integer  ${ccr3_raw}  base=0
    ${ccr4}=                    Convert To Integer  ${ccr4_raw}  base=0
    ${pwm_hz}=                  Evaluate  ${TIM2_CLOCK_HZ} // ((${psc} + 1) * (${arr} + 1))
    Log To Console              TIM2 PSC=${psc} ARR=${arr} CCR1=${ccr1} CCR2=${ccr2} CCR3=${ccr3} CCR4=${ccr4} PWM=${pwm_hz}Hz

    Log PWM Duty                timer2.pwm_t2ch1
    Log PWM Duty                timer2.pwm_t2ch2
    Log PWM Duty                timer2.pwm_t2ch3
    Log PWM Duty                timer2.pwm_t2ch4

    Run Keyword And Continue On Failure  Check PWM Duty  gpioPortA.pwm_pa0  20
    Run Keyword And Continue On Failure  Check PWM Duty  gpioPortA.pwm_pa1  25
    Run Keyword And Continue On Failure  Check PWM Duty  gpioPortA.pwm_pa2  30
    Run Keyword And Continue On Failure  Check PWM Duty  gpioPortB.pwm_pb11  40

    Should Be Equal As Integers  ${psc}  59
    Should Be Equal As Integers  ${arr}  19999
    Should Be Equal As Integers  ${pwm_hz}  200
    Log To Console              TIM2 PWM rate from PSC/ARR: ${pwm_hz} Hz; pin duties are measured above
