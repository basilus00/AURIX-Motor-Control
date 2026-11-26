
#include "Ifx_Types.h"
#include "IfxGtm.h"
#include "IfxGtm_Cmu.h"
#include "IfxGtm_Tom_Pwm.h"
#include "IfxGtm_Tom.h"   // or the header that defines the enums
#include "IfxGtm_PinMap.h"
#include "IfxCpu.h"          // if not already present

IfxCpu_syncEvent cpuSyncEvent = 0;   // global definition
/* =====================================================
   PWM CONFIGURATION
   ===================================================== */

#define PWM_FREQUENCY       20000U
#define PWM_CLOCK           100000000U

#define PWM_PERIOD          (PWM_CLOCK / PWM_FREQUENCY)

/* Simulated 12-bit potentiometer */
#define POT_MAX             4095U
#define POT_VALUE           2048U

/* =====================================================
   GLOBAL VARIABLES
   ===================================================== */

IfxGtm_Tom_Pwm_Config pwmConfig;
IfxGtm_Tom_Pwm_Driver pwmDriver;

uint32 dutyCyclePercent;
uint32 dutyCycleTicks;

/* =====================================================
   POTENTIOMETER SIMULATION
   ===================================================== */

uint32 readPotentiometer(void)
{
    /* Constant value simulating ADC output */
    return POT_VALUE;
}

/* =====================================================
   DUTY CYCLE CALCULATION
   ===================================================== */

void calculateDutyCycle(void)
{
    uint32 potValue;

    potValue = readPotentiometer();

    /* Convert ADC value to percentage */
    /*dutyCyclePercent =
        (potValue * 100U) / POT_MAX;*/

    /* Convert percentage to timer ticks */
    dutyCycleTicks =
        (PWM_PERIOD * 25.0) / 100U;
}

/* =====================================================
   GTM TOM PWM INITIALIZATION
   ===================================================== */

void initPWM(void)
{
    /* Enable GTM */
    IfxGtm_enable(&MODULE_GTM);

    /* Enable GTM fixed clocks */
    IfxGtm_Cmu_enableClocks(
        &MODULE_GTM,
        IFXGTM_CMU_CLKEN_FXCLK
    );

    /* Initialize PWM configuration */
    IfxGtm_Tom_Pwm_initConfig(
        &pwmConfig,
        &MODULE_GTM
    );

    pwmConfig.tom = IfxGtm_Tom_1;
    pwmConfig.tomChannel = IfxGtm_Tom_Ch_2;   // without underscore



    /* Configure PWM period */
    pwmConfig.period = PWM_PERIOD;

    /* Configure calculated duty cycle */
    pwmConfig.dutyCycle = (uint16)dutyCycleTicks;

    /* Output pin P00.5 */
    pwmConfig.pin.outputPin =
            &IfxGtm_TOM1_2_TOUT12_P00_3_OUT;

    /* Enable synchronous update */
    pwmConfig.synchronousUpdateEnabled = TRUE;

    /* Initialize PWM driver */
    IfxGtm_Tom_Pwm_init(
        &pwmDriver,
        &pwmConfig
    );

    /* Start PWM */
    IfxGtm_Tom_Pwm_start(
        &pwmDriver,
        TRUE
    );
}

/* =====================================================
   MAIN FUNCTION
   ===================================================== */

int core0_main(void)
{
    /* Initialize simulated potentiometer */
    calculateDutyCycle();

    /* Initialize PWM */
    initPWM();

    while(1)
    {
        /* PWM generated continuously by GTM hardware */
    }

    return 0;
}
