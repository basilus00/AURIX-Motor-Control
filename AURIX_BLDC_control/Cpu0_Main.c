/******************************************************************************
 * Cpu0_Main.c - FOC (Field Oriented Control) of a PMSM with incremental encoder
 * AURIX TC375 Lite Kit V2 (iLLD) - single file, same layout as the BLDC port.
 *
 * STATUS: NOT COMPILED, NOT RUN. Written from iLLD API knowledge, not from the
 *         Infineon motor-control kit sources. Every item marked [VERIFY] must
 *         be checked against the iLLD headers / TC37x user manual / your board.
 *
 * Architecture
 *   - GTM ATOM0 : timer (ch0) + 3 complementary pairs (ch1..ch6), centre-aligned,
 *                 dead-time inserted by iLLD IfxGtm_Atom_PwmHl.
 *   - GPT12 T3  : incremental encoder interface (A/B, 4x), iLLD IncrEnc driver.
 *   - EVADC     : phase currents Ia, Ib + DC-link voltage, queue source.
 *   - ISR @ PWM frequency (20 kHz): encoder -> ADC -> Clarke/Park -> PI Id/Iq
 *                 -> inverse Park -> SVPWM (min/max injection) -> duty update.
 *   - Speed loop at 1 kHz (sub-sampled inside the same ISR, deterministic).
 *   - State machine: CALIB -> IDLE -> ALIGN -> RUN, any fault -> FAULT (latched).
 *
 * Existing BLDC board (IR2101 + 74HC08), NO hardware change except sensing:
 *   HIN_x = PWM & EN_x. The common "PWM" header pin is held HIGH by a GPIO,
 *   and EN_A/EN_B/EN_C carry the three independent high-side PWM signals.
 *   Low sides come straight from C_GAL/C_GBL/C_GCL (LIN pins).
 *     P02.1 -> EN_A   (HS A)      P02.2 -> C_GAL (LS A)
 *     P02.3 -> EN_B   (HS B)      P02.4 -> C_GBL (LS B)
 *     P02.5 -> EN_C   (HS C)      P02.6 -> C_GCL (LS C)
 *     P00.0 -> J1.PWM (constant 1)
 *   The schematic has NO current sensing: you must add shunts + amplifier
 *   (mid-supply bias) and a DC-link divider, see ADC section.
 ******************************************************************************/
#include "Ifx_Types.h"
#include "IfxCpu.h"
#include "IfxCpu_Irq.h"
#include "IfxScuWdt.h"
#include "IfxPort.h"
#include "IfxStm.h"
#include "IfxSrc.h"
#include "IfxGtm.h"
#include "IfxGtm_Cmu.h"
#include "IfxGtm_PinMap.h"
#include "IfxGtm_Atom_Timer.h"
#include "IfxGtm_Atom_PwmHl.h"
#include "IfxGpt12.h"
#include "IfxGpt12_IncrEnc.h"
#include "IfxEvadc_Adc.h"
#include <math.h>

/* ========================================================================== */
/*                               CONFIGURATION                                */
/* ========================================================================== */

/* ---------- Development switches ---------- */
#define DEV_DISABLE_WATCHDOGS   1     /* 1 = bring-up only. Set 0 for any real use and keep
                                         the servicing in main(). A watchdog reset leaves
                                         the pins Hi-Z: external pull-downs on EN_x / C_xxL
                                         are mandatory.                                    */
#define FOC_MODE_SPEED          0     /* 0 = torque (Iq from g_cmdIqA) - use for commissioning
                                         1 = speed loop (g_cmdSpeedRpm)                    */
#define FOC_DECOUPLING          1     /* d/q cross-coupling + back-EMF feed-forward        */

/* ---------- Motor parameters (PLACEHOLDERS: measure / take from datasheet) ---------- */
#define POLE_PAIRS              4u
#define MOTOR_RS_OHM            0.50f     /* phase resistance                              */
#define MOTOR_LD_H              0.80e-3f
#define MOTOR_LQ_H              0.80e-3f
#define MOTOR_PSI_VS            0.010f    /* PM flux linkage, = Ke[V*s/rad elec]           */

/* ---------- Encoder ---------- */
#define ENC_LINES               1000u     /* lines per mechanical revolution               */
#define ENC_CPR                 (ENC_LINES * 4u)   /* counts/rev, 4x decoding             */
#define ENC_REVERSED            FALSE
/* [VERIFY] pin objects in IfxGpt12_PinMap.h. The default T3 pins are P02.6/P02.7,
 * which COLLIDE with the LS-C PWM on P02.6 below: use alternate T3 pins or move PWM. */
#define ENC_PIN_A               (&IfxGpt120_T3INA_P02_6_IN)
#define ENC_PIN_B               (&IfxGpt120_T3EUDA_P02_7_IN)

/* ---------- PWM / timing ---------- */
#define PWM_FREQ_HZ             20000u
#define TS_S                    (1.0f / (float32)PWM_FREQ_HZ)
/* Dead time: IRFB4310 has a large gate charge and the IR2101 output stage is weak.
 * Compute from datasheets (t_d(off)+t_f - t_d(on) + driver skew + margin) and
 * confirm on the scope (TC-02). 2.5 us is only a starting value.                  */
#define DEADTIME_S              2.5e-6f
#define MIN_PULSE_S             2.0e-6f
/* Modulation limit. Centre of low-side ON time = timer period event = ADC trigger.
 * Low-side window must stay >= 2 * (sample + settling): keep this <= ~0.85.       */
#define MOD_INDEX_MAX           0.85f
#define DUTY_MIN                0.05f
#define DUTY_MAX                0.95f
#define ISR_PRIORITY_FOC        20

/* Tick source: [VERIFY] GTM clock for CMU CLK0 is set from the module frequency   */

/* ---------- PWM pins (ATOM0 ch1..ch6) [VERIFY names in IfxGtm_PinMap.h] ---------- */
#define PWM_TIMER_ATOM          IfxGtm_Atom_0
#define PWM_TIMER_CHANNEL       IfxGtm_Atom_Ch_0
#define PIN_AH                  (&IfxGtm_ATOM0_1_TOUT1_P02_1_OUT)
#define PIN_AL                  (&IfxGtm_ATOM0_2_TOUT2_P02_2_OUT)
#define PIN_BH                  (&IfxGtm_ATOM0_3_TOUT3_P02_3_OUT)
#define PIN_BL                  (&IfxGtm_ATOM0_4_TOUT4_P02_4_OUT)
#define PIN_CH                  (&IfxGtm_ATOM0_5_TOUT5_P02_5_OUT)
#define PIN_CL                  (&IfxGtm_ATOM0_6_TOUT6_P02_6_OUT)

/* ---------- GPIO ---------- */
#define PWMCOMMON_PORT          (&MODULE_P00)   /* held HIGH: AND gate passes EN_x */
#define PWMCOMMON_PIN           0
#define ENABLE_PORT             (&MODULE_P00)   /* input, pull-up: 1 = run, 0 = stop */
#define ENABLE_PIN              4

/* ---------- ADC (EVADC, 12 bit) [VERIFY group/channel of the pins you wire] ---------- */
#define ADC_GROUP               IfxEvadc_GroupId_0
#define ADC_CH_IA               IfxEvadc_ChannelId_0
#define ADC_CH_IB               IfxEvadc_ChannelId_1
#define ADC_CH_VBUS             IfxEvadc_ChannelId_2
#define ADC_VREF_V              3.3f
#define ADC_FULLSCALE           4095.0f
#define ADC_LSB_V               (ADC_VREF_V / ADC_FULLSCALE)
#define SHUNT_OHM               0.010f
#define CSA_GAIN_VV             20.0f           /* current sense amplifier gain        */
#define CURRENT_SIGN            (1.0f)          /* +1 / -1: positive = into the motor  */
#define VBUS_DIV_RATIO          11.0f           /* Vbus = Vadc * ratio                 */
#define ADC_POLL_TIMEOUT        2000u           /* loop count, ~ tens of us worst case */
#define ADC_OFFSET_MIN          1500.0f         /* plausibility window of zero-current */
#define ADC_OFFSET_MAX          2600.0f
#define CALIB_SAMPLES           1024u

/* ---------- Limits / protection ---------- */
#define I_MAX_A                 12.0f           /* hard trip (software, any phase)      */
#define I_LIMIT_A               8.0f            /* control limit for Iq / Id references */
#define VBUS_MIN_V              8.0f
#define VBUS_MAX_V              16.0f

/* ---------- Control ---------- */
#define CURRENT_BW_HZ           (PWM_FREQ_HZ / 20u)   /* ~1 kHz: rule of thumb fs/20   */
#define SPEED_LOOP_HZ           1000u
#define SPEED_DIV               (PWM_FREQ_HZ / SPEED_LOOP_HZ)
#define SPEED_KP                0.005f          /* A per (rad/s mech)  - TUNE          */
#define SPEED_KI                0.05f           /* A per (rad/s mech) per second - TUNE */
#define SPEED_FILTER_ALPHA      0.05f           /* LPF on measured speed               */
#define SPEED_SLEW_RADS2        200.0f          /* speed reference ramp                */
#define ANGLE_DELAY_PERIODS     1.5f            /* ADC sample -> PWM effect delay      */

/* ---------- Alignment (finds encoder zero without index pulse) ---------- */
#define ALIGN_CURRENT_A         3.0f
#define ALIGN_RAMP_MS           500u
#define ALIGN_HOLD_MS           500u
#define ALIGN_TIMEOUT_MS        3000u
#define ALIGN_SETTLE_COUNTS     3               /* max encoder drift over 50 ms        */

/* ---------- Stall / encoder plausibility ---------- */
#define STALL_IQ_FRACTION       0.8f
#define STALL_SPEED_RPM         5.0f
#define STALL_TIME_MS           1000u

/* ========================================================================== */
/*                             TYPES / CONSTANTS                              */
/* ========================================================================== */
#define TWO_PI          6.28318530718f
#define INV_SQRT3       0.57735026919f
#define SQRT3_2         0.86602540378f
#define RPM_TO_RADS     (TWO_PI / 60.0f)
#define RADS_TO_RPM     (60.0f / TWO_PI)

typedef enum { ST_CALIB = 0, ST_IDLE, ST_ALIGN, ST_RUN, ST_FAULT } FocState;

#define FAULT_OVERCURRENT   0x0001u
#define FAULT_OVERVOLTAGE   0x0002u
#define FAULT_UNDERVOLTAGE  0x0004u
#define FAULT_ADC_TIMEOUT   0x0008u
#define FAULT_ADC_OFFSET    0x0010u
#define FAULT_ENC_STALL     0x0020u
#define FAULT_ALIGN         0x0040u
#define FAULT_ISR_OVERRUN   0x0080u

typedef struct
{
    float32 kp;
    float32 ki;       /* already multiplied by the sample time */
    float32 integ;
} Pi;

/* ========================================================================== */
/*                              VARIABLES                                     */
/* ========================================================================== */
static IfxGtm_Atom_Timer  g_timer;
static IfxGtm_Atom_PwmHl  g_pwmHl;
static IfxGpt12_IncrEnc   g_enc;

static IfxEvadc_Adc         g_evadc;
static IfxEvadc_Adc_Group   g_evadcGroup;
static IfxEvadc_Adc_Channel g_chIa, g_chIb, g_chVbus;

static Ifx_TimerValue g_periodTicks;
static uint32         g_isrBudgetTicks;

static Pi g_piId, g_piIq, g_piSpeed;

static float32 g_sinLut[257];             /* 256 + 1 for interpolation */

/* --- state shared with main / debugger (volatile) --- */
volatile FocState g_state       = ST_CALIB;
volatile uint16   g_faultMask   = 0u;
volatile boolean  g_enableReq   = FALSE;
volatile float32  g_cmdSpeedRpm = 0.0f;   /* speed mode                    */
volatile float32  g_cmdIqA      = 0.0f;   /* torque mode                   */
volatile float32  g_cmdIdA      = 0.0f;   /* SPMSM: keep 0                 */

/* --- observation variables (add to Expressions / scope) --- */
volatile float32 g_dIa, g_dIb, g_dId, g_dIq, g_dVd, g_dVq, g_dVbus;
volatile float32 g_dThetaE, g_dSpeedRpm;
volatile uint32  g_isrTicksLast, g_isrTicksMax;

/* --- internal --- */
static boolean  g_pwmOn       = FALSE;
static float32  g_offIa       = 2048.0f, g_offIb = 2048.0f;
static uint32   g_calibCnt    = 0u, g_calibSumIa = 0u, g_calibSumIb = 0u;
static sint32   g_encOffset   = 0;
static sint32   g_lastRaw     = 0;
static float32  g_speedRads   = 0.0f;     /* mechanical, filtered          */
static float32  g_speedRefRads= 0.0f;     /* ramped reference              */
static float32  g_iqRefSpeed  = 0.0f;     /* output of speed loop          */
static uint32   g_speedDiv    = 0u;
static uint32   g_alignCnt    = 0u;
static sint32   g_alignRawPrev= 0;
static uint32   g_stallCnt    = 0u;

/* ========================================================================== */
/*                              MATH HELPERS                                  */
/* ========================================================================== */
static float32 limitf(float32 x, float32 lo, float32 hi)
{
    if (x > hi) { return hi; }
    if (x < lo) { return lo; }
    return x;
}

static void pi_reset(Pi *p) { p->integ = 0.0f; }

/* PI with conditional-integration anti-windup, limits given per call */
static float32 pi_run(Pi *p, float32 err, float32 outMin, float32 outMax)
{
    float32 up    = p->kp * err;
    float32 ui    = p->ki * err;
    float32 unsat = up + p->integ + ui;
    float32 out;

    if (unsat > outMax)
    {
        out = outMax;
        if (err < 0.0f) { p->integ += ui; }       /* only integrate towards the limit exit */
    }
    else if (unsat < outMin)
    {
        out = outMin;
        if (err > 0.0f) { p->integ += ui; }
    }
    else
    {
        p->integ += ui;
        out = unsat;
    }
    return out;
}

static void lut_init(void)
{
    uint32 i;
    for (i = 0u; i <= 256u; i++)
    {
        g_sinLut[i] = sinf(TWO_PI * (float32)i / 256.0f);
    }
}

/* theta in [0, 2*pi) */
static void sincos_lut(float32 theta, float32 *s, float32 *c)
{
    float32 x  = theta * (256.0f / TWO_PI);
    uint32  i  = (uint32)x;
    float32 f  = x - (float32)i;
    uint32  i0 = i & 255u;
    uint32  j0 = (i + 64u) & 255u;                /* cos = sin shifted by 90 deg */
    *s = g_sinLut[i0] + f * (g_sinLut[i0 + 1u] - g_sinLut[i0]);
    *c = g_sinLut[j0] + f * (g_sinLut[j0 + 1u] - g_sinLut[j0]);
}

static float32 wrap_2pi(float32 th)
{
    if (th >= TWO_PI) { th -= TWO_PI; }
    if (th <  0.0f)   { th += TWO_PI; }
    return th;
}

/* Electrical angle from raw encoder counts (integer maths, no precision loss) */
static float32 enc_theta_elec(sint32 raw)
{
    sint32 d = (raw - g_encOffset) % (sint32)ENC_CPR;
    uint32 e;
    if (d < 0) { d += (sint32)ENC_CPR; }
    e = ((uint32)d * POLE_PAIRS) % ENC_CPR;
    return (float32)e * (TWO_PI / (float32)ENC_CPR);
}

/* Centre-aligned SVPWM with min/max common-mode injection */
static void svpwm(float32 valpha, float32 vbeta, float32 vbus, float32 duty[3])
{
    float32 va = valpha;
    float32 vb = -0.5f * valpha + SQRT3_2 * vbeta;
    float32 vc = -0.5f * valpha - SQRT3_2 * vbeta;
    float32 vmax = va, vmin = va, vcm;
    uint32  i;

    if (vb > vmax) { vmax = vb; }  if (vc > vmax) { vmax = vc; }
    if (vb < vmin) { vmin = vb; }  if (vc < vmin) { vmin = vc; }
    vcm = 0.5f * (vmax + vmin);

    duty[0] = 0.5f + (va - vcm) / vbus;
    duty[1] = 0.5f + (vb - vcm) / vbus;
    duty[2] = 0.5f + (vc - vcm) / vbus;
    for (i = 0u; i < 3u; i++) { duty[i] = limitf(duty[i], DUTY_MIN, DUTY_MAX); }
}

/* ========================================================================== */
/*                          PWM OUTPUT LAYER                                  */
/* ========================================================================== */
/* All updates go through the timer shadow mechanism: values apply at period end */
static void pwm_apply(Ifx_Pwm_Mode mode, const float32 duty[3])
{
    Ifx_TimerValue tOn[3];
    uint32 i;
    for (i = 0u; i < 3u; i++)
    {
        tOn[i] = (Ifx_TimerValue)(duty[i] * (float32)g_periodTicks);
    }
    IfxGtm_Atom_Timer_disableUpdate(&g_timer);
    IfxGtm_Atom_PwmHl_setMode(&g_pwmHl, mode);
    IfxGtm_Atom_PwmHl_setOnTime(&g_pwmHl, tOn);
    IfxGtm_Atom_Timer_applyUpdate(&g_timer);
}

/* SAFE STATE: both switches of every leg OFF (HIN = LIN = 0) */
static void pwm_off(void)
{
    static const float32 half[3] = { 0.5f, 0.5f, 0.5f };
    if (g_pwmOn)
    {
        pwm_apply(Ifx_Pwm_Mode_off, half);
        g_pwmOn = FALSE;
    }
}

static void pwm_start_zero_voltage(void)
{
    static const float32 half[3] = { 0.5f, 0.5f, 0.5f };
    pwm_apply(Ifx_Pwm_Mode_centerAligned, half);
    g_pwmOn = TRUE;
}

static void enter_fault(uint16 mask)
{
    g_faultMask |= mask;
    pwm_off();
    g_state = ST_FAULT;
}

/* ========================================================================== */
/*                          MEASUREMENT LAYER                                 */
/* ========================================================================== */
/* Software-started queue conversion, executed at the PWM period event, which is
 * the centre of the low-side ON time of all phases (all high sides OFF).
 * [VERIFY on a scope] For production, trigger EVADC from the GTM (see
 * IfxGtm_Trig_toEVadc) to remove ISR-latency jitter.                              */
static boolean adc_acquire(uint16 *ia, uint16 *ib, uint16 *vb)
{
    IfxEvadc_Adc_Channel *ch[3];
    uint16 out[3];
    uint32 i, to;
    Ifx_EVADC_G_RES res;

    ch[0] = &g_chIa; ch[1] = &g_chIb; ch[2] = &g_chVbus;

    for (i = 0u; i < 3u; i++)
    {
        IfxEvadc_Adc_addToQueue(ch[i], IfxEvadc_RequestSource_queue0, 0u);  /* no refill */
    }
    for (i = 0u; i < 3u; i++)
    {
        to = ADC_POLL_TIMEOUT;
        do { res = IfxEvadc_Adc_getResult(ch[i]); } while ((res.B.VF == 0u) && (--to > 0u));
        if (res.B.VF == 0u) { return FALSE; }
        out[i] = (uint16)res.B.RESULT;
    }
    *ia = out[0]; *ib = out[1]; *vb = out[2];
    return TRUE;
}

static float32 counts_to_amps(uint16 c, float32 offset)
{
    return ((float32)c - offset) * ADC_LSB_V / (CSA_GAIN_VV * SHUNT_OHM) * CURRENT_SIGN;
}

/* ========================================================================== */
/*                          CONTROL ROUTINES                                  */
/* ========================================================================== */
static void current_control(float32 idRef, float32 iqRef, float32 id, float32 iq,
                            float32 wE, float32 vbus, float32 *vd, float32 *vq)
{
    float32 vmax = MOD_INDEX_MAX * vbus * INV_SQRT3;
    float32 vdFf = 0.0f, vqFf = 0.0f, vqLim;

#if FOC_DECOUPLING == 1
    vdFf = -wE * MOTOR_LQ_H * iq;
    vqFf =  wE * (MOTOR_LD_H * id + MOTOR_PSI_VS);
#endif

    *vd = pi_run(&g_piId, idRef - id, -vmax - vdFf, vmax - vdFf) + vdFf;
    *vd = limitf(*vd, -vmax, vmax);

    vqLim = sqrtf(fmaxf(vmax * vmax - (*vd) * (*vd), 0.0f));     /* d-axis priority */
    *vq = pi_run(&g_piIq, iqRef - iq, -vqLim - vqFf, vqLim - vqFf) + vqFf;
    *vq = limitf(*vq, -vqLim, vqLim);
}

static void reset_controllers(void)
{
    pi_reset(&g_piId);
    pi_reset(&g_piIq);
    pi_reset(&g_piSpeed);
    g_iqRefSpeed = 0.0f;
    g_speedRefRads = g_speedRads;
    g_stallCnt = 0u;
}

/* 1 kHz: speed estimate (position difference, wrap-safe) + speed PI */
static void speed_loop(sint32 raw)
{
    sint32  delta = raw - g_lastRaw;
    float32 wMeas;
    g_lastRaw = raw;

    if (delta >  (sint32)(ENC_CPR / 2u)) { delta -= (sint32)ENC_CPR; }
    if (delta < -(sint32)(ENC_CPR / 2u)) { delta += (sint32)ENC_CPR; }

    wMeas = (float32)delta * (TWO_PI / (float32)ENC_CPR) * (float32)SPEED_LOOP_HZ;
    g_speedRads += SPEED_FILTER_ALPHA * (wMeas - g_speedRads);

#if FOC_MODE_SPEED == 1
    if (g_state == ST_RUN)
    {
        float32 ref  = g_cmdSpeedRpm * RPM_TO_RADS;
        float32 step = SPEED_SLEW_RADS2 / (float32)SPEED_LOOP_HZ;
        g_speedRefRads += limitf(ref - g_speedRefRads, -step, step);
        g_iqRefSpeed = pi_run(&g_piSpeed, g_speedRefRads - g_speedRads, -I_LIMIT_A, I_LIMIT_A);
    }
#endif
}

/* ========================================================================== */
/*                       MAIN CONTROL ISR (PWM period)                        */
/* ========================================================================== */
IFX_INTERRUPT(isr_foc, 0, ISR_PRIORITY_FOC)
{
    uint32  t0 = IfxStm_getLower(&MODULE_STM0);
    uint16  rIa = 0u, rIb = 0u, rVb = 0u;
    float32 ia, ib, ic, vbus, ialpha, ibeta, id, iq, s, c;
    float32 theta = 0.0f, wE, idRef = 0.0f, iqRef = 0.0f, vd = 0.0f, vq = 0.0f;
    float32 valpha, vbeta, duty[3];
    sint32  raw;
    boolean adcOk;

    IfxGtm_Atom_Timer_acknowledgeTimerIrq(&g_timer);

    /* ---- 1. Position ---- */
    IfxGpt12_IncrEnc_update(&g_enc);
    raw = IfxGpt12_IncrEnc_getRawPosition(&g_enc);
    raw %= (sint32)ENC_CPR; if (raw < 0) { raw += (sint32)ENC_CPR; }

    /* ---- 2. Measurements ---- */
    adcOk = adc_acquire(&rIa, &rIb, &rVb);
    if (!adcOk)
    {
        enter_fault(FAULT_ADC_TIMEOUT);
        goto isr_end;
    }
    vbus = (float32)rVb * ADC_LSB_V * VBUS_DIV_RATIO;
    g_dVbus = vbus;

    if (g_state == ST_CALIB)
    {
        g_calibSumIa += rIa;
        g_calibSumIb += rIb;
        if (++g_calibCnt >= CALIB_SAMPLES)
        {
            g_offIa = (float32)g_calibSumIa / (float32)CALIB_SAMPLES;
            g_offIb = (float32)g_calibSumIb / (float32)CALIB_SAMPLES;
            if ((g_offIa < ADC_OFFSET_MIN) || (g_offIa > ADC_OFFSET_MAX) ||
                (g_offIb < ADC_OFFSET_MIN) || (g_offIb > ADC_OFFSET_MAX))
            {
                enter_fault(FAULT_ADC_OFFSET);
            }
            else
            {
                g_lastRaw = raw;
                g_state = ST_IDLE;
            }
        }
        goto isr_end;                       /* outputs stay OFF during calibration */
    }

    ia = counts_to_amps(rIa, g_offIa);
    ib = counts_to_amps(rIb, g_offIb);
    ic = -ia - ib;
    g_dIa = ia; g_dIb = ib;

    /* ---- 3. Protection (every cycle, every state after calibration) ---- */
    if ((fabsf(ia) > I_MAX_A) || (fabsf(ib) > I_MAX_A) || (fabsf(ic) > I_MAX_A))
    {
        enter_fault(FAULT_OVERCURRENT);
    }
    if (vbus > VBUS_MAX_V) { enter_fault(FAULT_OVERVOLTAGE); }
    if (g_pwmOn && (vbus < VBUS_MIN_V)) { enter_fault(FAULT_UNDERVOLTAGE); }

    /* ---- 4. Speed estimate / speed loop (1 kHz) ---- */
    if (++g_speedDiv >= SPEED_DIV)
    {
        g_speedDiv = 0u;
        speed_loop(raw);
    }
    wE = g_speedRads * (float32)POLE_PAIRS;
    g_dSpeedRpm = g_speedRads * RADS_TO_RPM;

    /* ---- 5. State machine ---- */
    switch (g_state)
    {
    case ST_IDLE:
        pwm_off();
        if (g_enableReq)
        {
            reset_controllers();
            g_alignCnt = 0u;
            g_alignRawPrev = raw;
            g_encOffset = 0;
            pwm_start_zero_voltage();
            g_state = ST_ALIGN;
        }
        goto isr_end;

    case ST_FAULT:
        pwm_off();
        if (!g_enableReq) { g_faultMask = 0u; g_state = ST_IDLE; }   /* latched until enable toggled */
        goto isr_end;

    case ST_ALIGN:
    {
        /* d-axis forced to electrical angle 0, Id ramped, Iq = 0 */
        uint32 rampTicks = (ALIGN_RAMP_MS * PWM_FREQ_HZ) / 1000u;
        uint32 holdTicks = (ALIGN_HOLD_MS * PWM_FREQ_HZ) / 1000u;
        uint32 toTicks   = (ALIGN_TIMEOUT_MS * PWM_FREQ_HZ) / 1000u;
        uint32 chkTicks  = (50u * PWM_FREQ_HZ) / 1000u;

        if (!g_enableReq) { pwm_off(); g_state = ST_IDLE; goto isr_end; }
        g_alignCnt++;

        idRef = (g_alignCnt < rampTicks)
                ? ALIGN_CURRENT_A * ((float32)g_alignCnt / (float32)rampTicks)
                : ALIGN_CURRENT_A;
        iqRef = 0.0f;
        theta = 0.0f;

        if ((g_alignCnt >= (rampTicks + holdTicks)) && ((g_alignCnt % chkTicks) == 0u))
        {
            sint32 drift = raw - g_alignRawPrev;
            if (drift < 0) { drift = -drift; }
            if (drift <= ALIGN_SETTLE_COUNTS)
            {
                g_encOffset = raw;                    /* electrical zero = this position */
                reset_controllers();
                g_state = ST_RUN;
            }
            g_alignRawPrev = raw;
        }
        else if ((g_alignCnt % chkTicks) == 0u) { g_alignRawPrev = raw; }

        if (g_alignCnt > toTicks) { enter_fault(FAULT_ALIGN); goto isr_end; }
        break;
    }

    case ST_RUN:
        if (!g_enableReq) { pwm_off(); g_state = ST_IDLE; goto isr_end; }
        theta = enc_theta_elec(raw) + wE * (ANGLE_DELAY_PERIODS * TS_S);   /* delay compensation */
        theta = wrap_2pi(theta);
        idRef = limitf(g_cmdIdA, -I_LIMIT_A, I_LIMIT_A);
#if FOC_MODE_SPEED == 1
        iqRef = g_iqRefSpeed;
#else
        iqRef = limitf(g_cmdIqA, -I_LIMIT_A, I_LIMIT_A);
#endif
        break;

    default:
        enter_fault(FAULT_ALIGN);
        goto isr_end;
    }

    if (g_state == ST_FAULT) { goto isr_end; }     /* tripped during this cycle */

    /* ---- 6. Clarke / Park ---- */
    ialpha = ia;
    ibeta  = (ia + 2.0f * ib) * INV_SQRT3;
    sincos_lut(theta, &s, &c);
    id =  ialpha * c + ibeta * s;
    iq = -ialpha * s + ibeta * c;
    g_dId = id; g_dIq = iq; g_dThetaE = theta;

    /* ---- 7. Current loops ---- */
    current_control(idRef, iqRef, id, iq, wE, vbus, &vd, &vq);
    g_dVd = vd; g_dVq = vq;

    /* ---- 8. Inverse Park, SVPWM, update ---- */
    valpha = vd * c - vq * s;
    vbeta  = vd * s + vq * c;
    svpwm(valpha, vbeta, vbus, duty);
    pwm_apply(Ifx_Pwm_Mode_centerAligned, duty);

    /* ---- 9. Stall / encoder plausibility (RUN only) ---- */
    if (g_state == ST_RUN)
    {
        if ((fabsf(iq) > (STALL_IQ_FRACTION * I_LIMIT_A)) &&
            (fabsf(g_speedRads * RADS_TO_RPM) < STALL_SPEED_RPM))
        {
            if (++g_stallCnt > ((STALL_TIME_MS * PWM_FREQ_HZ) / 1000u)) { enter_fault(FAULT_ENC_STALL); }
        }
        else { g_stallCnt = 0u; }
    }

isr_end:
    g_isrTicksLast = IfxStm_getLower(&MODULE_STM0) - t0;
    if (g_isrTicksLast > g_isrTicksMax) { g_isrTicksMax = g_isrTicksLast; }
    if (g_isrTicksLast > g_isrBudgetTicks) { enter_fault(FAULT_ISR_OVERRUN); }
}

/* ========================================================================== */
/*                              INITIALISATION                                */
/* ========================================================================== */
static void init_gpio(void)
{
    IfxPort_setPinHigh(PWMCOMMON_PORT, PWMCOMMON_PIN);
    IfxPort_setPinModeOutput(PWMCOMMON_PORT, PWMCOMMON_PIN,
                             IfxPort_OutputMode_pushPull, IfxPort_OutputIdx_general);
    IfxPort_setPinModeInput(ENABLE_PORT, ENABLE_PIN, IfxPort_InputMode_pullUp);
}

static void init_adc(void)
{
    IfxEvadc_Adc_Config        modCfg;
    IfxEvadc_Adc_GroupConfig   grpCfg;
    IfxEvadc_Adc_ChannelConfig chCfg;

    IfxEvadc_Adc_initModuleConfig(&modCfg, &MODULE_EVADC);
    IfxEvadc_Adc_initModule(&g_evadc, &modCfg);

    IfxEvadc_Adc_initGroupConfig(&grpCfg, &g_evadc);
    grpCfg.groupId                                  = ADC_GROUP;
    grpCfg.master                                   = ADC_GROUP;
    grpCfg.arbiter.requestSlotQueue0Enabled         = TRUE;
    grpCfg.queueRequest[0].triggerConfig.gatingMode = IfxEvadc_GatingMode_always;
    IfxEvadc_Adc_initGroup(&g_evadcGroup, &grpCfg);

    /* One result register per channel. Sample time must suit the amplifier
     * output impedance; tune with the channel sample-time setting [VERIFY]. */
    IfxEvadc_Adc_initChannelConfig(&chCfg, &g_evadcGroup);
    chCfg.channelId = ADC_CH_IA;   chCfg.resultRegister = (IfxEvadc_ChannelResult)ADC_CH_IA;
    IfxEvadc_Adc_initChannel(&g_chIa, &chCfg);
    chCfg.channelId = ADC_CH_IB;   chCfg.resultRegister = (IfxEvadc_ChannelResult)ADC_CH_IB;
    IfxEvadc_Adc_initChannel(&g_chIb, &chCfg);
    chCfg.channelId = ADC_CH_VBUS; chCfg.resultRegister = (IfxEvadc_ChannelResult)ADC_CH_VBUS;
    IfxEvadc_Adc_initChannel(&g_chVbus, &chCfg);

    IfxEvadc_Adc_startQueue(&g_evadcGroup, IfxEvadc_RequestSource_queue0);
}

static void init_encoder(void)
{
    IfxGpt12_IncrEnc_Config cfg;

    IfxGpt12_enableModule(&MODULE_GPT120);
    IfxGpt12_setGpt1BlockPrescaler(&MODULE_GPT120, IfxGpt12_Gpt1BlockPrescaler_16);

    IfxGpt12_IncrEnc_initConfig(&cfg, &MODULE_GPT120);
    cfg.base.offset            = 0;
    cfg.base.reversed          = ENC_REVERSED;
    cfg.base.resolution        = ENC_LINES;
    cfg.base.periodPerRotation = 1;
    cfg.base.resolutionFactor  = IfxStdIf_Pos_ResolutionFactor_fourFold;
    cfg.base.updatePeriod      = TS_S;
    cfg.pinA                   = ENC_PIN_A;
    cfg.pinB                   = ENC_PIN_B;
    cfg.pinZ                   = NULL_PTR;          /* index not used: alignment instead */
    cfg.pinMode                = IfxPort_InputMode_noPullDevice;
    IfxGpt12_IncrEnc_init(&g_enc, &cfg);
}

static void init_pwm(void)
{
    IfxGtm_Atom_Timer_Config  tCfg;
    IfxGtm_Atom_PwmHl_Config  pCfg;
    float32 gtmFreq;
    static IfxGtm_Atom_ToutMapP ccx[3]   = { PIN_AH, PIN_BH, PIN_CH };
    static IfxGtm_Atom_ToutMapP coutx[3] = { PIN_AL, PIN_BL, PIN_CL };

    IfxGtm_enable(&MODULE_GTM);
    gtmFreq = IfxGtm_Cmu_getModuleFrequency(&MODULE_GTM);
    IfxGtm_Cmu_setGclkFrequency(&MODULE_GTM, gtmFreq);
    IfxGtm_Cmu_setClkFrequency(&MODULE_GTM, IfxGtm_Cmu_Clk_0, gtmFreq);
    IfxGtm_Cmu_enableClocks(&MODULE_GTM, IFXGTM_CMU_CLKEN_FXCLK | IFXGTM_CMU_CLKEN_CLK0);

    IfxGtm_Atom_Timer_initConfig(&tCfg, &MODULE_GTM);
    tCfg.base.frequency       = (float32)PWM_FREQ_HZ;
    tCfg.base.isrPriority     = ISR_PRIORITY_FOC;
    tCfg.base.isrProvider     = IfxSrc_Tos_cpu0;
    tCfg.base.minResolution   = (1.0f / tCfg.base.frequency) / 1000.0f;
    tCfg.base.trigger.enabled = FALSE;
    tCfg.atom                 = PWM_TIMER_ATOM;
    tCfg.timerChannel         = PWM_TIMER_CHANNEL;
    tCfg.clock                = IfxGtm_Cmu_Clk_0;
    IfxGtm_Atom_Timer_init(&g_timer, &tCfg);

    IfxGtm_Atom_PwmHl_initConfig(&pCfg);
    pCfg.atom                       = PWM_TIMER_ATOM;
    pCfg.timer                      = &g_timer;
    pCfg.ccx                        = ccx;
    pCfg.coutx                      = coutx;
    pCfg.base.deadtime              = DEADTIME_S;
    pCfg.base.minPulse              = MIN_PULSE_S;
    pCfg.base.channelCount          = 3;
    pCfg.base.emergencyEnabled      = FALSE;
    pCfg.base.outputMode            = IfxPort_OutputMode_pushPull;
    pCfg.base.outputDriver          = IfxPort_PadDriver_cmosAutomotiveSpeed1;
    pCfg.base.ccxActiveState        = Ifx_ActiveState_high;
    pCfg.base.coutxActiveState      = Ifx_ActiveState_high;
    IfxGtm_Atom_PwmHl_init(&g_pwmHl, &pCfg);

    g_periodTicks = IfxGtm_Atom_Timer_getPeriod(&g_timer);
    g_pwmOn = TRUE;                 /* force pwm_off() to really write the OFF mode */
    pwm_off();

    g_isrBudgetTicks = IfxStm_getTicksFromMicroseconds(&MODULE_STM0, 1000000u / PWM_FREQ_HZ);
}

static void init_controllers(void)
{
    float32 wbw = TWO_PI * (float32)CURRENT_BW_HZ;
    /* Pole-zero cancellation design: Kp = L*wbw, Ki = R*wbw */
    g_piId.kp = MOTOR_LD_H * wbw;  g_piId.ki = MOTOR_RS_OHM * wbw * TS_S;
    g_piIq.kp = MOTOR_LQ_H * wbw;  g_piIq.ki = MOTOR_RS_OHM * wbw * TS_S;
    g_piSpeed.kp = SPEED_KP;       g_piSpeed.ki = SPEED_KI / (float32)SPEED_LOOP_HZ;
    pi_reset(&g_piId); pi_reset(&g_piIq); pi_reset(&g_piSpeed);
}

static void foc_init(void)
{
    lut_init();
    init_controllers();
    init_gpio();
    init_adc();
    init_encoder();
    init_pwm();                                  /* creates the ISR source        */
    IfxGtm_Atom_Timer_run(&g_timer);             /* last: ISR starts running now  */
}

/* ========================================================================== */
/*                              MAIN (CPU0)                                   */
/* ========================================================================== */
IFX_ALIGN(4) IfxCpu_syncEvent cpuSyncEvent = 0;

void core0_main(void)
{
    IfxCpu_enableInterrupts();

#if DEV_DISABLE_WATCHDOGS == 1
    IfxScuWdt_disableCpuWatchdog(IfxScuWdt_getCpuWatchdogPassword());
    IfxScuWdt_disableSafetyWatchdog(IfxScuWdt_getSafetyWatchdogPassword());
#endif

    IfxCpu_emitEvent(&cpuSyncEvent);
    IfxCpu_waitEvent(&cpuSyncEvent, 1);

    foc_init();

    while (1)
    {
        g_enableReq = (IfxPort_getPinState(ENABLE_PORT, ENABLE_PIN) != 0u);

#if DEV_DISABLE_WATCHDOGS == 0
        IfxScuWdt_serviceCpuWatchdog(IfxScuWdt_getCpuWatchdogPassword());
        IfxScuWdt_serviceSafetyWatchdog(IfxScuWdt_getSafetyWatchdogPassword());
#endif
    }
}  