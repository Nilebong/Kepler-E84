#include "board_io.h"
#include "kepler_lights.h"
#include "cy_pdl.h"
#include "cybsp.h"
#include "FreeRTOS.h"
#include "task.h"

/* Flat TCPWM0 counter IDs: cntNum = grp * 256 + cnt */
#define BOARD_PWM_SERVO_CNT          (7UL)   /* Grp0 CNT7  -> P17_7_TCPWM0_LINE_COMPL7 (detached from P9_0/P9_2 first) */
#define BOARD_PWM_DEADTIME_DIS_CNT   (7UL)   /* Grp0 CNT7  -> BSP CYBSP_DEAD_TIME_PWM (must disable before P9 init) */
#define BOARD_PWM_LED_GREEN_CNT      (258UL) /* Grp1 CNT2  -> P17_2_TCPWM0_LINE_COMPL258 */
#define BOARD_PWM_LED_BLUE_CNT       (256UL) /* Grp1 CNT0  -> P17_0_TCPWM0_LINE_COMPL256 (J14 I2C_SCL_3V3) */
#define BOARD_PWM_LED_WHITE_CNT      (260UL) /* Grp1 CNT4  -> P17_4_TCPWM0_LINE_COMPL260 (D882P High-Power Flash) */
#define BOARD_PWM_LED_VIOLET_CNT     (279UL) /* Grp1 CNT23 -> P16_7_TCPWM0_LINE279 */

/* GPIO Pin Assignments (J5 6-pin header, 1.8 V active-low internal pull-ups) */
#define BOARD_BTN_PORT               GPIO_PRT9
#define BOARD_BTN_DOWN_PIN           (0U)    /* P9_0 J5.2  (1.8 V) - DOWN */
#define BOARD_BTN_UP_PIN             (1U)    /* P9_1 J5.3  (1.8 V) - UP */
#define BOARD_BTN_PB2_PIN            (2U)    /* P9_2 J5.4  (1.8 V) - SW2: Flashlight ON/OFF (hold: Sensor Menu) */
#define BOARD_BTN_PB1_PIN            (3U)    /* P9_3 J5.5  (1.8 V) - SW1: Select/Open/Ack (hold: Exit/Back) */

#define BOARD_LED_GREEN_PORT         GPIO_PRT17
#define BOARD_LED_GREEN_PIN          (2U)    /* P17_2 J14.15 (3.3 V, Green + White flask LEDs) */
#define BOARD_LED_BLUE_PORT          GPIO_PRT17
#define BOARD_LED_BLUE_PIN           (0U)    /* P17_0 J14 row 9 right (3.3 V, Blue LEDs; unused SCB5 cam I2C) */
#define BOARD_LED_WHITE_PORT         GPIO_PRT17
#define BOARD_LED_WHITE_PIN          (4U)    /* P17_4 J14.14 (3.3 V, D882P High-Power Flash LED) */
#define BOARD_LED_VIOLET_PORT        GPIO_PRT16
#define BOARD_LED_VIOLET_PIN         (7U)    /* P16_7 J14.11 (3.3 V) */

#define BOARD_SERVO_PORT             GPIO_PRT17
#define BOARD_SERVO_PIN              (7U)    /* P17_7 J14.4  (3.3 V, 50 Hz HW PWM via CNT7) */

/* PWM Parameters */
#define BOARD_LED_PWM_PERIOD_TICKS   (1000UL) /* 50 MHz / 1000 = 50.0 kHz flicker-free PWM */
#define BOARD_SERVO_PERIOD_US        (20000UL)/* 1.0 MHz / 20000 = 50.0 Hz */
#define BOARD_SERVO_MIN_US           (500UL)  /* 0 deg */
#define BOARD_SERVO_MAX_US           (2500UL) /* 180 deg */
#define BOARD_SERVO_IDLE_DEG         (30U)
#define BOARD_SERVO_MAX_SLEW_DEG     (6U)     /* <= 6 deg / 20 ms step */

/* Button Timing */
#define BOARD_BTN_DEBOUNCE_MS        (30UL)
#define BOARD_BTN_LONG_PRESS_MS      (800UL)

typedef struct {
    bool     raw_last;
    bool     debounced;
    bool     long_fired;
    uint32_t raw_change_ms;
    uint32_t press_start_ms;
} board_btn_state_t;

static const uint8_t s_btn_pins[BTN_COUNT] = {
    BOARD_BTN_UP_PIN,
    BOARD_BTN_DOWN_PIN,
    BOARD_BTN_PB1_PIN,
    BOARD_BTN_PB2_PIN
};

static board_btn_state_t s_btn_state[BTN_COUNT];
static bool              s_inited          = false;
static volatile bool     s_dark            = false;
static volatile uint32_t s_user_levels; /* atomic 5 x 4-bit brightness update */
static uint16_t s_wave_level;
static uint32_t s_alert_start;
static uint8_t s_last_sources, s_flask_mask;
static uint16_t s_spark;
static uint16_t s_voice_level;
static uint32_t          s_tick_20ms_cnt   = 0U;
static uint32_t          s_fallback_ms     = 0U;
static uint8_t           s_servo_deg       = BOARD_SERVO_IDLE_DEG;
static uint8_t           s_theme_id        = 0U;

/* Smooth 32-step triangle/cosine-shaped wave 0..1000 for ambient breathing */
static uint16_t board_wave_0_1000(uint32_t phase, uint32_t period_ticks)
{
    uint32_t p = phase % period_ticks;
    uint32_t half = period_ticks / 2U;
    uint32_t tri = (p < half) ? p : (period_ticks - p);
    uint32_t q10 = (half > 0U) ? ((tri * 1024U) / half) : 0U;
    /* Smoothstep: 3x^2 - 2x^3 in fixed-point */
    uint32_t x2 = (q10 * q10) >> 10;
    uint32_t s = (3U * x2) - ((2U * x2 * q10) >> 10);
    uint32_t res = (s * 1000U) >> 10;
    if (res > 1000U) res = 1000U;
    return (uint16_t)res;
}

static uint32_t board_servo_deg_to_us(uint8_t deg)
{
    if (deg > 180U) deg = 180U;
    return BOARD_SERVO_MIN_US +
           (((uint32_t)deg * (BOARD_SERVO_MAX_US - BOARD_SERVO_MIN_US) + 90UL) / 180UL);
}

static void board_set_led_pwm_duty(uint32_t cntNum, uint16_t duty_0_1000)
{
    uint32_t cmp = (uint32_t)duty_0_1000;
    if (cmp >= BOARD_LED_PWM_PERIOD_TICKS) {
        /* Setting compare == period0 + 1 prevents CC0 match in left-aligned mode -> true 100% DC */
        cmp = BOARD_LED_PWM_PERIOD_TICKS;
    }
    /* PSE84 MXTCPWM v2 does not auto-copy CC0_BUFF -> CC0 on TC without a swap trigger;
     * write CC0 directly (matching mtb_hal_pwm.c) only when the target duty changes. */
    if (Cy_TCPWM_PWM_GetCompare0Val(TCPWM0, cntNum) != cmp) {
        Cy_TCPWM_PWM_SetCompare0Val(TCPWM0, cntNum, cmp);
    }
}

static void board_init_pwm_channel(uint32_t cntNum, uint32_t period0,
                                   uint32_t init_cmp, bool invert_out_n)
{
    cy_stc_tcpwm_pwm_config_t cfg = {0};

    cfg.pwmMode                        = CY_TCPWM_PWM_MODE_PWM;
    cfg.clockPrescaler                 = CY_TCPWM_PWM_PRESCALER_DIVBY_1;
    cfg.pwmAlignment                   = CY_TCPWM_PWM_LEFT_ALIGN;
    cfg.deadTimeClocks                 = 0UL;
    cfg.runMode                        = CY_TCPWM_PWM_CONTINUOUS;
    cfg.period0                        = period0;
    cfg.period1                        = period0;
    cfg.enablePeriodSwap               = false;
    cfg.compare0                       = init_cmp;
    cfg.compare1                       = init_cmp;
    cfg.enableCompareSwap              = false;
    cfg.interruptSources               = CY_TCPWM_INT_NONE;
    cfg.invertPWMOut                   = CY_TCPWM_PWM_INVERT_DISABLE;
    cfg.invertPWMOutN                  = invert_out_n ? CY_TCPWM_PWM_INVERT_ENABLE : CY_TCPWM_PWM_INVERT_DISABLE;
    cfg.killMode                       = CY_TCPWM_PWM_ASYNC_KILL;
    cfg.swapInputMode                  = CY_TCPWM_INPUT_LEVEL;
    cfg.swapInput                      = CY_TCPWM_INPUT_0;
    cfg.reloadInputMode                = CY_TCPWM_INPUT_LEVEL;
    cfg.reloadInput                    = CY_TCPWM_INPUT_0;
    cfg.startInputMode                 = CY_TCPWM_INPUT_LEVEL;
    cfg.startInput                     = CY_TCPWM_INPUT_0;
    cfg.killInputMode                  = CY_TCPWM_INPUT_LEVEL;
    cfg.killInput                      = CY_TCPWM_INPUT_0;
    cfg.countInputMode                 = CY_TCPWM_INPUT_LEVEL;
    cfg.countInput                     = CY_TCPWM_INPUT_1;
    cfg.swapOverflowUnderflow          = false;
    cfg.immediateKill                  = false;
    cfg.tapsEnabled                    = 45UL;
    cfg.compare2                       = CY_TCPWM_GRP_CNT_CC0_DEFAULT;
    cfg.compare3                       = CY_TCPWM_GRP_CNT_CC0_BUFF_DEFAULT;
    cfg.enableCompare1Swap             = false;
    cfg.compare0MatchUp                = true;
    cfg.compare0MatchDown              = false;
    cfg.compare1MatchUp                = true;
    cfg.compare1MatchDown              = false;
    cfg.kill1InputMode                 = CY_TCPWM_INPUT_LEVEL;
    cfg.kill1Input                     = CY_TCPWM_INPUT_0;
    cfg.pwmOnDisable                   = CY_TCPWM_PWM_OUTPUT_LOW;
    cfg.trigger0Event                  = CY_TCPWM_CNT_TRIGGER_ON_DISABLED;
    cfg.trigger1Event                  = CY_TCPWM_CNT_TRIGGER_ON_DISABLED;
    cfg.reloadLineSelect               = false;
    cfg.line_out_sel                   = CY_TCPWM_OUTPUT_PWM_SIGNAL;
    cfg.linecompl_out_sel              = CY_TCPWM_OUTPUT_INVERTED_PWM_SIGNAL;
    cfg.line_out_sel_buff              = CY_TCPWM_OUTPUT_PWM_SIGNAL;
    cfg.linecompl_out_sel_buff         = CY_TCPWM_OUTPUT_INVERTED_PWM_SIGNAL;
    cfg.deadTimeClocks_linecompl_out   = 0U;
#if defined (CY_IP_MXS40TCPWM)
    cfg.buffer_swap_enable             = false;
    cfg.dithering_mode                 = CY_TCPWM_DITHERING_DISABLE;
    cfg.period_dithering_value         = 128U;
    cfg.duty_dithering_value           = 128U;
    cfg.limiter                        = CY_TCPWM_DITHERING_LIMITER_7;
    cfg.hrpwm_enable                   = false;
    cfg.hrpwm_input_freq               = CY_TCPWM_HRPWM_FREQ_80MHZ_OR_100MHZ;
    cfg.kill_line_polarity             = CY_TCPWM_LINEOUT_AND_LINECMPOUT_IS_LOW;
    cfg.deadTimeClocksBuff             = 0UL;
    cfg.deadTimeClocksBuff_linecompl_out = 0U;
    cfg.glitch_filter_enable           = false;
    cfg.gf_depth                       = CY_GLITCH_FILTER_DEPTH_SUPPORT_VALUE_0;
    cfg.pwm_tc_sync_kill_dt            = false;
    cfg.pwm_sync_kill_dt               = false;
#endif /* defined (CY_IP_MXS40TCPWM) */

    Cy_TCPWM_PWM_Disable(TCPWM0, cntNum);
    (void)Cy_TCPWM_PWM_Init(TCPWM0, cntNum, &cfg);
    Cy_TCPWM_PWM_Enable(TCPWM0, cntNum);
    Cy_TCPWM_TriggerStart_Single(TCPWM0, cntNum);
}

static uint32_t board_now_ms(void)
{
    if (xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
        return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    }
    return s_fallback_ms;
}

/* All five user LED channels on KIT_PSE84_AI are active high. LED4
 * (KitProg3) and LED5 (power) are outside the application GPIO domain. */
static void board_user_leds(bool green, bool blue, bool r, bool g, bool b)
{
    Cy_GPIO_Write(CYBSP_USER_LED1_PORT, CYBSP_USER_LED1_PIN, green);
    Cy_GPIO_Write(CYBSP_USER_LED2_PORT, CYBSP_USER_LED2_PIN, blue);
    Cy_GPIO_Write(CYBSP_LED_RGB_RED_PORT, CYBSP_LED_RGB_RED_PIN, r);
    Cy_GPIO_Write(CYBSP_LED_RGB_GREEN_PORT, CYBSP_LED_RGB_GREEN_PIN, g);
    Cy_GPIO_Write(CYBSP_LED_RGB_BLUE_PORT, CYBSP_LED_RGB_BLUE_PIN, b);
}

void board_io_spark(void)
{
    if (!s_dark) s_spark = 520U;
}

/* Light-only startup sweep, no servo or flashlight commands. */
void board_io_boot_light(uint8_t progress)
{
    if (s_dark || !s_inited) return;
    unsigned p = progress > 100U ? 100U : progress;
    unsigned n = p % 25U;
    unsigned up = (n * 8U + 12U) / 25U, down = 8U - up;
    uint32_t rgb = p < 25U ? kl_rgb(up/2U,0,8) :
                   p < 50U ? kl_rgb(down/2U,up,8) :
                   p < 75U ? kl_rgb(0,8,down) : kl_rgb(0,down/2U+2U,0);
    s_user_levels = rgb | (p < 35U ? 0x40U : p > 70U ? 0x04U : 0U);
}

/* The flask harness breathes. The onboard RGB runs on its own clock except
 * during real speech, when both follow the PCM envelope. */
static uint8_t s_tempo=100U, s_glow=100U, s_slew=BOARD_SERVO_MAX_SLEW_DEG;
void board_io_tune(uint8_t tempo, uint8_t level, uint8_t step)
{
    if (tempo>=50 && tempo<=125) s_tempo=tempo;
    if (level>=10 && level<=100) s_glow=level;
    if (step && step<=BOARD_SERVO_MAX_SLEW_DEG) s_slew=step;
}
static uint32_t board_dim_levels(uint32_t levels)
{
    if (s_glow==100U) return levels;
    uint32_t result=0;
    for (unsigned i=0;i<20;i+=4)
        result|=((((levels>>i)&15U)*s_glow+99U)/100U)<<i;
    return result;
}
void board_io_status(warn_level_t warn, bool fresh, bool listening,
                     bool speaking, bool scanning, bool power_save, uint8_t speech_level, uint8_t sources)
{
    if (!s_inited || s_dark) return;
    /* Scale animation time only. Keep PWM, servo and watchdog clocks real. */
    static uint32_t last, clock;
    uint32_t real = board_now_ms();
    if (s_tempo==100U) clock=real;
    else clock+=(uint32_t)((uint64_t)(real-last)*s_tempo/100U);
    last=real;
    uint32_t now=clock;
    uint32_t period = warn == WARN_CRITICAL ? 640U : warn == WARN_CAUTION ? 1100U :
                      listening ? 800U : scanning ? 1000U : speaking ? 1200U :
                      power_save ? 5200U : 3200U;
    uint32_t wave = board_wave_0_1000(now, period);
    uint32_t envelope = 90U + wave * 55U / 100U;
    if (speaking) {
        uint16_t energy = (uint16_t)speech_level * 3U;
        s_voice_level = energy > s_voice_level ? energy : (s_voice_level * 3U + energy) / 4U;
        envelope = 100U + wave / 6U + s_voice_level;
    } else s_voice_level = 0U;
    if (listening || scanning || warn != WARN_NOMINAL) envelope = 160U + wave * 78U / 100U;
    envelope += s_spark;
    s_spark = s_spark > 50U ? s_spark - 50U : 0U;
    if (envelope > 1000U) envelope = 1000U;
    if (power_save && warn == WARN_NOMINAL) envelope /= 4U;
    s_wave_level = (uint16_t)(envelope*s_glow/100U);
    if (warn != WARN_NOMINAL) {
        if (!sources) sources = warn == WARN_CRITICAL ? KL_RISK : KL_CLIMATE;
        if (sources != s_last_sources) s_alert_start = now;
        s_last_sources = sources;
        uint32_t elapsed = now - s_alert_start;
        uint8_t src = kl_source(sources, elapsed / 2400U);
        s_flask_mask = kl_flasks(src);
        s_user_levels = board_dim_levels(kl_warning(src, elapsed));
        return;
    }
    s_last_sources = 0U;
    uint32_t level = speaking ? (envelope * 8U + 999U) / 1000U :
                      power_save ? 1U : 2U + board_wave_0_1000(now + 1700U, 5700U) * 3U / 1000U;
    if (listening && !speaking) level = 6U;
    bool pulse = (now % (power_save ? 5200U : 2400U)) < 100U;
    uint32_t heartbeat = fresh && s_theme_id == 0U && pulse ? 3U : 0U;
    uint32_t command = listening ? 6U : scanning && now % 900U < 180U ? 4U : 0U;
    s_user_levels = board_dim_levels(heartbeat | (command << 4) | kl_idle(s_theme_id, level));
}

static void board_route_lights(bool dark)
{
    /* Hold GPIO low even if a PWM remains active internally. */
    Cy_GPIO_Pin_FastInit(BOARD_LED_GREEN_PORT, BOARD_LED_GREEN_PIN,
                         CY_GPIO_DM_STRONG_IN_OFF, 0U, dark ? HSIOM_SEL_GPIO : P17_2_TCPWM0_LINE_COMPL258);
    Cy_GPIO_Pin_FastInit(BOARD_LED_BLUE_PORT, BOARD_LED_BLUE_PIN,
                         CY_GPIO_DM_STRONG_IN_OFF, 0U, dark ? HSIOM_SEL_GPIO : P17_0_TCPWM0_LINE_COMPL256);
    Cy_GPIO_Pin_FastInit(BOARD_LED_WHITE_PORT, BOARD_LED_WHITE_PIN,
                         CY_GPIO_DM_STRONG_IN_OFF, 0U, dark ? HSIOM_SEL_GPIO : P17_4_TCPWM0_LINE_COMPL260);
    Cy_GPIO_Pin_FastInit(BOARD_LED_VIOLET_PORT, BOARD_LED_VIOLET_PIN,
                         CY_GPIO_DM_STRONG_IN_OFF, 0U, dark ? HSIOM_SEL_GPIO : P16_7_TCPWM0_LINE279);
}

void board_io_set_dark(bool dark)
{
    if (!s_inited || dark == s_dark) return;
    s_dark = dark;
    s_user_levels = 0U;
    s_spark = s_voice_level = s_wave_level = 0U;
    s_last_sources = s_flask_mask = 0U;
    board_user_leds(false, false, false, false, false);
    if (dark) {
        board_route_lights(true);
        board_set_led_pwm_duty(BOARD_PWM_LED_GREEN_CNT, 0U);
        board_set_led_pwm_duty(BOARD_PWM_LED_BLUE_CNT, 0U);
        board_set_led_pwm_duty(BOARD_PWM_LED_WHITE_CNT, 0U);
        board_set_led_pwm_duty(BOARD_PWM_LED_VIOLET_CNT, 0U);
    } else {
        board_route_lights(false);
    }
    /* Stop servo command pulses while the microphone is on silent watch. */
    Cy_GPIO_Pin_FastInit(BOARD_SERVO_PORT, BOARD_SERVO_PIN,
                         CY_GPIO_DM_STRONG_IN_OFF, 0U, dark ? HSIOM_SEL_GPIO : P17_7_TCPWM0_LINE_COMPL7);
}

void board_io_init(void)
{
    /* 1. Immediately disable BSP dead-time PWM CNT7 driving P9_0/P9_2 */
    Cy_TCPWM_PWM_Disable(TCPWM0, BOARD_PWM_DEADTIME_DIS_CNT);

    /* 2. Clear P17_2 falling-edge camera VSYNC IRQ mask & pending interrupt before driving LED */
    Cy_GPIO_SetInterruptMask(BOARD_LED_GREEN_PORT, BOARD_LED_GREEN_PIN, 0UL);
    Cy_GPIO_SetInterruptEdge(BOARD_LED_GREEN_PORT, BOARD_LED_GREEN_PIN, CY_GPIO_INTR_DISABLE);
    Cy_GPIO_ClearInterrupt(BOARD_LED_GREEN_PORT, BOARD_LED_GREEN_PIN);

    /* 3. Reconfigure P9_0..P9_3 as 1.8 V active-low internal pull-up button inputs */
    for (uint32_t i = 0U; i < BTN_COUNT; i++) {
        uint32_t pin = (uint32_t)s_btn_pins[i];
        Cy_GPIO_SetInterruptMask(BOARD_BTN_PORT, pin, 0UL);
        Cy_GPIO_SetInterruptEdge(BOARD_BTN_PORT, pin, CY_GPIO_INTR_DISABLE);
        Cy_GPIO_ClearInterrupt(BOARD_BTN_PORT, pin);
        Cy_GPIO_Pin_FastInit(BOARD_BTN_PORT, pin, CY_GPIO_DM_PULLUP, 1U, HSIOM_SEL_GPIO);

        s_btn_state[i].raw_last       = false;
        s_btn_state[i].debounced      = false;
        s_btn_state[i].long_fired     = false;
        s_btn_state[i].raw_change_ms  = 0U;
        s_btn_state[i].press_start_ms = 0U;
    }

    /* 4. Reconfigure PERI0_GROUP1 div_16_5[1] (100 MHz / 100 = 1.0 MHz) for Servo CNT7 (P17_7).
     *    P9_0/P9_2 were already detached to HSIOM_SEL_GPIO in step 3 above. */
    Cy_TCPWM_PWM_Disable(TCPWM0, BOARD_PWM_SERVO_CNT);
    Cy_SysClk_PeriPclkDisableDivider((en_clk_dst_t)CYBSP_PWM_DVP_CAM_CTRL_CLK_DIV_GRP_NUM,
                                     CY_SYSCLK_DIV_16_5_BIT,
                                     CYBSP_PWM_DVP_CAM_CTRL_CLK_DIV_NUM);
    Cy_SysClk_PeriPclkSetFracDivider((en_clk_dst_t)CYBSP_PWM_DVP_CAM_CTRL_CLK_DIV_GRP_NUM,
                                     CY_SYSCLK_DIV_16_5_BIT,
                                     CYBSP_PWM_DVP_CAM_CTRL_CLK_DIV_NUM,
                                     99U, 0U);
    Cy_SysClk_PeriPclkEnableDivider((en_clk_dst_t)CYBSP_PWM_DVP_CAM_CTRL_CLK_DIV_GRP_NUM,
                                    CY_SYSCLK_DIV_16_5_BIT,
                                    CYBSP_PWM_DVP_CAM_CTRL_CLK_DIV_NUM);
    Cy_SysClk_PeriPclkAssignDivider(PCLK_TCPWM0_CLOCK_COUNTER_EN7,
                                    CY_SYSCLK_DIV_16_5_BIT,
                                    CYBSP_PWM_DVP_CAM_CTRL_CLK_DIV_NUM);

    s_servo_deg = BOARD_SERVO_IDLE_DEG;
    board_init_pwm_channel(BOARD_PWM_SERVO_CNT,
                           BOARD_SERVO_PERIOD_US - 1UL,
                           board_servo_deg_to_us(s_servo_deg),
                           true /* LINE_COMPL7 */);
    Cy_GPIO_Pin_FastInit(BOARD_SERVO_PORT, BOARD_SERVO_PIN,
                         CY_GPIO_DM_STRONG_IN_OFF, 0U, P17_7_TCPWM0_LINE_COMPL7);

    /* 5. Repurpose PERI0_GROUP1 div_8[3] (100 MHz / 2 = 50.0 MHz) for 4-Ch LEDs/Flash @ 50 kHz */
    Cy_TCPWM_PWM_Disable(TCPWM0, BOARD_PWM_LED_GREEN_CNT);
    Cy_TCPWM_PWM_Disable(TCPWM0, BOARD_PWM_LED_BLUE_CNT);
    Cy_TCPWM_PWM_Disable(TCPWM0, BOARD_PWM_LED_WHITE_CNT);
    Cy_TCPWM_PWM_Disable(TCPWM0, BOARD_PWM_LED_VIOLET_CNT);

    Cy_SysClk_PeriPclkDisableDivider((en_clk_dst_t)CYBSP_PWM_DT_CLK_DIV_GRP_NUM,
                                     CY_SYSCLK_DIV_8_BIT,
                                     CYBSP_PWM_DT_CLK_DIV_NUM);
    Cy_SysClk_PeriPclkSetDivider((en_clk_dst_t)CYBSP_PWM_DT_CLK_DIV_GRP_NUM,
                                 CY_SYSCLK_DIV_8_BIT,
                                 CYBSP_PWM_DT_CLK_DIV_NUM,
                                 1U);
    Cy_SysClk_PeriPclkEnableDivider((en_clk_dst_t)CYBSP_PWM_DT_CLK_DIV_GRP_NUM,
                                    CY_SYSCLK_DIV_8_BIT,
                                    CYBSP_PWM_DT_CLK_DIV_NUM);

    Cy_SysClk_PeriPclkAssignDivider(PCLK_TCPWM0_CLOCK_COUNTER_EN258,
                                    CY_SYSCLK_DIV_8_BIT, CYBSP_PWM_DT_CLK_DIV_NUM);
    Cy_SysClk_PeriPclkAssignDivider(PCLK_TCPWM0_CLOCK_COUNTER_EN256,
                                    CY_SYSCLK_DIV_8_BIT, CYBSP_PWM_DT_CLK_DIV_NUM);
    Cy_SysClk_PeriPclkAssignDivider(PCLK_TCPWM0_CLOCK_COUNTER_EN260,
                                    CY_SYSCLK_DIV_8_BIT, CYBSP_PWM_DT_CLK_DIV_NUM);
    Cy_SysClk_PeriPclkAssignDivider(PCLK_TCPWM0_CLOCK_COUNTER_EN279,
                                    CY_SYSCLK_DIV_8_BIT, CYBSP_PWM_DT_CLK_DIV_NUM);

    /* Boot in default Theme 0 (Cyber Matrix Green): Green+White at 25%, others 0% until alert/theme change. */
    board_init_pwm_channel(BOARD_PWM_LED_GREEN_CNT,  BOARD_LED_PWM_PERIOD_TICKS - 1UL, 250UL, true  /* LINE_COMPL258 */);
    board_init_pwm_channel(BOARD_PWM_LED_BLUE_CNT,   BOARD_LED_PWM_PERIOD_TICKS - 1UL, 0UL,   true  /* LINE_COMPL256 */);
    board_init_pwm_channel(BOARD_PWM_LED_WHITE_CNT,  BOARD_LED_PWM_PERIOD_TICKS - 1UL, 0UL,   true  /* LINE_COMPL260 */);
    board_init_pwm_channel(BOARD_PWM_LED_VIOLET_CNT, BOARD_LED_PWM_PERIOD_TICKS - 1UL, 0UL,   false /* LINE279 */);

    board_user_leds(false, false, false, false, false);
    board_route_lights(false);

    s_tick_20ms_cnt = 0U;
    s_fallback_ms   = 0U;
    s_inited        = true;
}

board_btn_events_t board_io_poll_buttons(void)
{
    board_btn_events_t ev = { 0U, 0U, 0U };
    if (!s_inited) {
        return ev;
    }

    uint32_t now_ms = board_now_ms();
    if (xTaskGetSchedulerState() != taskSCHEDULER_RUNNING) {
        s_fallback_ms += 20UL;
    }

    for (uint32_t i = 0U; i < BTN_COUNT; i++) {
        bool raw = (Cy_GPIO_Read(BOARD_BTN_PORT, (uint32_t)s_btn_pins[i]) == 0U);
        board_btn_state_t *st = &s_btn_state[i];

        if (raw != st->raw_last) {
            st->raw_last      = raw;
            st->raw_change_ms = now_ms;
        } else if ((raw != st->debounced) && ((now_ms - st->raw_change_ms) >= BOARD_BTN_DEBOUNCE_MS)) {
            st->debounced = raw;
            if (raw) {
                st->press_start_ms = now_ms;
                st->long_fired     = false;
            } else {
                if (!st->long_fired) {
                    ev.short_press_mask |= (uint8_t)(1U << i);
                }
            }
        }

        if (st->debounced) {
            ev.raw_pressed_mask |= (uint8_t)(1U << i);
            if (!st->long_fired && ((now_ms - st->press_start_ms) >= BOARD_BTN_LONG_PRESS_MS)) {
                st->long_fired      = true;
                ev.long_press_mask |= (uint8_t)(1U << i);
            }
        }
    }

    return ev;
}

void board_io_set_theme(uint8_t theme_id)
{
    s_theme_id = (uint8_t)(theme_id % 3U);
}

void board_io_tick_20ms(warn_level_t warn, uint8_t containment_load_pct,
                        bool scan_active, bool power_save, flashlight_mode_t fl_mode,
                        int16_t home_servo_deg_override)
{
    if (!s_inited || s_dark) {
        return;
    }
    if (containment_load_pct > 100U) {
        containment_load_pct = 100U;
    }

    s_tick_20ms_cnt++;

    /* 1. Front Flashlight High-Power LED (P17_4 / CNT260 via D882P) */
    uint16_t white_duty = 0U;
    switch (fl_mode) {
        case FL_LOW:
            white_duty = 250U;
            break;
        case FL_MED:
            white_duty = 600U;
            break;
        case FL_HIGH:
            white_duty = 1000U;
            break;
        case FL_STROBE:
            /* 10 Hz strobe @ 20 ms tick (5 ticks = 100 ms period, 40% duty) */
            white_duty = ((s_tick_20ms_cnt % 5U) < 2U) ? 1000U : 0U;
            break;
        case FL_OFF:
        default:
            white_duty = 0U;
            break;
    }

    /* 2. 4-Channel Containment Matrix LEDs */
    uint16_t green_duty  = 0U;
    uint16_t blue_duty   = 0U;
    uint16_t violet_duty = 0U;

    if (warn != WARN_NOMINAL) {
        /* Indicate the source only during an alert. No rapid flash train. */
        uint8_t mask = s_flask_mask;
        if (mask & BOARD_ALERT_LED_VIOLET) violet_duty = s_wave_level;
        if (mask & BOARD_ALERT_LED_BLUE) blue_duty = s_wave_level;
        if (mask & BOARD_ALERT_LED_GREEN) green_duty = s_wave_level;
    } else if (s_theme_id == 0U) {
        green_duty = s_wave_level;
    } else if (s_theme_id == 1U) {
        violet_duty = s_wave_level;
    } else {
        /* Amber exists only on the onboard RGB. Keep cool colors out of
         * the idle palette; allow a short marker during an active scan. */
        if (scan_active) violet_duty = s_wave_level;
    }
    (void)power_save; /* included in the common envelope in board_io_status */

    board_set_led_pwm_duty(BOARD_PWM_LED_GREEN_CNT,  green_duty);
    board_set_led_pwm_duty(BOARD_PWM_LED_BLUE_CNT,   blue_duty);
    board_set_led_pwm_duty(BOARD_PWM_LED_WHITE_CNT,  white_duty);
    board_set_led_pwm_duty(BOARD_PWM_LED_VIOLET_CNT, violet_duty);

    /* 3. Servo PWM (P17_7 / CNT7, slew-limited <= 6 deg / 20 ms) */
    uint8_t target_deg = BOARD_SERVO_IDLE_DEG;
    if (warn == WARN_CRITICAL) {
        /* Sweep 135..165 deg containment vent open until acknowledged/recovered */
        uint16_t w = board_wave_0_1000(s_tick_20ms_cnt, 60U);
        target_deg = (uint8_t)(135U + ((w * 30U + 500U) / 1000U));
    } else if (warn == WARN_CAUTION) {
        target_deg = 125U;
    } else if (home_servo_deg_override >= 0) {
        int16_t clamped = home_servo_deg_override;
        if (clamped > 180) clamped = 180;
        target_deg = (uint8_t)clamped;
    } else {
        /* Nominal proportional containment load: 30 deg idle -> 110 deg high load */
        target_deg = (uint8_t)(30U + (((uint32_t)containment_load_pct * 80U + 50U) / 100U));
    }

    if (s_servo_deg < target_deg) {
        uint8_t diff = (uint8_t)(target_deg - s_servo_deg);
        s_servo_deg = (diff > s_slew) ? (uint8_t)(s_servo_deg + s_slew) : target_deg;
    } else if (s_servo_deg > target_deg) {
        uint8_t diff = (uint8_t)(s_servo_deg - target_deg);
        s_servo_deg = (diff > s_slew) ? (uint8_t)(s_servo_deg - s_slew) : target_deg;
    }

    uint32_t servo_us = board_servo_deg_to_us(s_servo_deg);
    uint32_t cur_us   = Cy_TCPWM_PWM_GetCompare0Val(TCPWM0, BOARD_PWM_SERVO_CNT);
    if (cur_us != servo_us) {
        /* Avoid missing CC0 match when lowering CC0 on the active 50 Hz cycle */
        uint32_t cnt_now = Cy_TCPWM_PWM_GetCounter(TCPWM0, BOARD_PWM_SERVO_CNT);
        if (!(servo_us < cur_us && cnt_now >= servo_us && cnt_now <= cur_us)) {
            Cy_TCPWM_PWM_SetCompare0Val(TCPWM0, BOARD_PWM_SERVO_CNT, servo_us);
        }
    }
}

void board_io_tick_hook_1ms_pwm(void)
{
    static uint8_t phase;
    if (s_dark || !s_inited) return;
    const uint32_t levels = s_user_levels;
    phase = (phase + 1U) & 7U;
    board_user_leds((levels & 15U) > phase, ((levels >> 4) & 15U) > phase,
                    ((levels >> 8) & 15U) > phase, ((levels >> 12) & 15U) > phase,
                    ((levels >> 16) & 15U) > phase);
}

uint8_t board_io_get_servo_deg(void)
{
    return s_servo_deg;
}
