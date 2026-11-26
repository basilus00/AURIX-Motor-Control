
#include "Ifx_Types.h"
#include "IfxCpu.h"
#include "IfxGtm.h"
#include "IfxGtm_Cmu.h"
#include "IfxGtm_Tom_Pwm.h"
#include "IfxGtm_PinMap.h"
#include "IfxEvadc_Adc.h"

/* =====================================================
   CPU SYNCHRONIZATION
   ===================================================== */

IfxCpu_syncEvent cpuSyncEvent = 0;


/* =====================================================
   PWM CONFIGURATION
   ===================================================== */

/* Assumed TOM counter clock = 100 MHz */

#define PWM_FREQUENCY       20000U
#define PWM_CLOCK           100000000U
#define PWM_PERIOD          (PWM_CLOCK / PWM_FREQUENCY)

/* PWM output: TOM1 Channel 2, P00.3 */

#define PWM_PIN             IfxGtm_TOM1_2_TOUT12_P00_3_OUT


/* =====================================================
   POTENTIOMETER / EVADC CONFIGURATION
   ===================================================== */

/* 12-bit ADC */

#define POT_MAX             4095U

/* AN36 configuration:
   EVADC Group       : 8
   EVADC Channel     : 4
   Result Register   : 4
*/

#define ADC_GROUP           ((IfxEvadc_GroupId)8)
#define ADC_CHANNEL         ((IfxEvadc_ChannelId)4)


/* =====================================================
   GLOBAL VARIABLES
   ===================================================== */

/* PWM variables */

IfxGtm_Tom_Pwm_Config pwmConfig;
IfxGtm_Tom_Pwm_Driver pwmDriver;

uint32 dutyCyclePercent = 25U;
uint32 dutyCycleTicks = 0U;

/* EVADC variables */

IfxEvadc_Adc adc;
IfxEvadc_Adc_Group adcGroup;
IfxEvadc_Adc_Channel adcChannel;

Ifx_EVADC_G_RES adcResult;

uint32 potentiometerValue = 0U;
uint32 previousDutyTicks = 0xFFFFFFFFU;


/* =====================================================
   EVADC MODULE INITIALIZATION
   ===================================================== */

void initEVADC(void)
{
    IfxEvadc_Adc_Config adcConfig;

    IfxEvadc_Adc_initModuleConfig(
        &adcConfig,
        &MODULE_EVADC
    );

    IfxEvadc_Adc_initModule(
        &adc,
        &adcConfig
    );
}


/* =====================================================
   EVADC GROUP INITIALIZATION
   ===================================================== */

void initEVADCGroup(void)
{
    IfxEvadc_Adc_GroupConfig adcGroupConfig;

    IfxEvadc_Adc_initGroupConfig(
        &adcGroupConfig,
        &adc
    );

    /* Select EVADC Group 8 */

    adcGroupConfig.groupId = ADC_GROUP;

    /* Group 8 is its own master */

    adcGroupConfig.master = ADC_GROUP;

    /* Enable Queue 0 */

    adcGroupConfig.arbiter.requestSlotQueue0Enabled = TRUE;

    /* Allow conversions without external trigger */

    adcGroupConfig.queueRequest[0].triggerConfig.gatingMode =
        IfxEvadc_GatingMode_always;

    /* Initialize EVADC Group 8 */

    IfxEvadc_Adc_initGroup(
        &adcGroup,
        &adcGroupConfig
    );
}


/* =====================================================
   EVADC CHANNEL INITIALIZATION
   ===================================================== */

void initEVADCChannel(void)
{
    IfxEvadc_Adc_ChannelConfig adcChannelConfig;

    IfxEvadc_Adc_initChannelConfig(
        &adcChannelConfig,
        &adcGroup
    );

    /* Select Channel 4 */

    adcChannelConfig.channelId = ADC_CHANNEL;

    /* Select Result Register 4 */

    adcChannelConfig.resultRegister =
        IfxEvadc_ChannelResult_4;

    /* Initialize ADC channel */

    IfxEvadc_Adc_initChannel(
        &adcChannel,
        &adcChannelConfig
    );

    /* Add channel to Queue 0 with refill */

    IfxEvadc_Adc_addToQueue(
        &adcChannel,
        IfxEvadc_RequestSource_queue0,
        IFXEVADC_QUEUE_REFILL
    );

    /* Start Queue 0 */

    IfxEvadc_Adc_startQueue(
        &adcGroup,
        IfxEvadc_RequestSource_queue0
    );
}


/* =====================================================
   READ POTENTIOMETER
   ===================================================== */

uint32 readPotentiometer(void)
{
    /* Wait for a valid ADC conversion */

    do
    {
        adcResult = IfxEvadc_Adc_getResult(
            &adcChannel
        );

    } while (adcResult.B.VF == 0U);

    /* Return 12-bit ADC result */

    return (uint32)adcResult.B.RESULT;
}


/* =====================================================
   DUTY CYCLE CALCULATION
   ===================================================== */

void calculateDutyCycle(void)
{
    /* Read potentiometer value */

    potentiometerValue = readPotentiometer();

    /* Convert ADC value into percentage */

    dutyCyclePercent =
        (potentiometerValue * 100U) / POT_MAX;

    /* Convert percentage into PWM timer ticks */

    dutyCycleTicks =
        (PWM_PERIOD * dutyCyclePercent) / 100U;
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

    /* Select TOM and channel from pin mapping */

    pwmConfig.tom = PWM_PIN.tom;

    pwmConfig.tomChannel = PWM_PIN.channel;

    /* Configure PWM period */

    pwmConfig.period = PWM_PERIOD;

    /* Configure initial duty cycle */

    pwmConfig.dutyCycle = dutyCycleTicks;

    /* Configure PWM output P00.3 */

    pwmConfig.pin.outputPin = &PWM_PIN;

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

    previousDutyTicks = dutyCycleTicks;
}


/* =====================================================
   UPDATE PWM DUTY CYCLE
   ===================================================== */

void updatePWM(void)
{
    /* Update only when duty cycle changes */

    if (dutyCycleTicks != previousDutyTicks)
    {
        /* Change PWM duty cycle configuration */

        pwmConfig.dutyCycle = dutyCycleTicks;

        /* Reinitialize PWM with updated configuration */

        IfxGtm_Tom_Pwm_init(
            &pwmDriver,
            &pwmConfig
        );

        /* Save current duty cycle */

        previousDutyTicks = dutyCycleTicks;
    }
}


/* =====================================================
   MAIN FUNCTION
   ===================================================== */

int core0_main(void)
{
    /* Enable CPU interrupts */

    IfxCpu_enableInterrupts();

    /* Initialize EVADC module */

    initEVADC();

    /* Initialize EVADC Group 8 */

    initEVADCGroup();

    /* Initialize EVADC Channel 4 */

    initEVADCChannel();

    /* Read initial potentiometer value */

    calculateDutyCycle();

    /* Initialize PWM */

    initPWM();

    /* Infinite loop */

    while (1)
    {
        /* Read potentiometer */

        calculateDutyCycle();

        /* Update PWM duty cycle */

        updatePWM();
    }

    return 0;
}
