#include "cy_pdl.h"
#include "cybsp.h"
#include "mtb_hal.h"
#include "retarget_io_init.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "queue.h"
#include "bmi270.h"
#include "cy_wcm.h"
#include "wiced_bt_stack.h"
#include "wiced_bt_dev.h"
#include "wiced_bt_ble.h"
#include "wiced_bt_cfg.h"
#include "xensiv_bgt60trxx_mtb.h"
#include "dev_bgt60trxx_settings.h"
#include "radar_dsp.h"
#include "kepler_radar_zone.h"
#include "mtb_serial_memory.h"
#include "aegis_tts_ipc.h"
#include "app_Kepler_assitant.h"
#include "board_io.h"
#include "kepler_lights.h"
#include "cyber_hud.h"
#include "kepler_home.h"
#include "kepler_mag_cal.h"
#include "kepler_ext_log.h"
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>

#define RDR_SAMPLES     (P2_XENSIV_BGT60TRXX_CONF_NUM_SAMPLES_PER_CHIRP * P2_XENSIV_BGT60TRXX_CONF_NUM_CHIRPS_PER_FRAME * P2_XENSIV_BGT60TRXX_CONF_NUM_RX_ANTENNAS)

#if defined(COMPONENT_BMM350_I3C)
#include "mtb_bmm350.h"
static cy_stc_i3c_context_t i3c_ctx;
static cy_stc_i3c_device_t bmm350_i3c_dev = { .staticAddress = MTB_BMM350_ADDRESS_SEC };
static mtb_bmm350_t bmm350_dev;
static void aegis_i3c_isr(void) { Cy_I3C_Interrupt(CYBSP_I3C_CONTROLLER_HW, &i3c_ctx); }
#endif

static cy_stc_scb_i2c_context_t i2c0_ctx;
static cy_stc_scb_spi_context_t spi3_ctx;
static struct bmi2_dev bmi_dev;
static uint8_t bmi_addr = 0x68U;
static bool s_step_supported = false;
static uint32_t s_bmi_step_count = 0U;
static bool s_bmi_step_ok = false;
static const float s_acc_lsb_per_g = 8192.0f, s_gyro_lsb_per_dps = 16.4f;
static uint32_t s_bmm_err_streak = 0U;
static SemaphoreHandle_t g_hud_mtx = NULL;
static SemaphoreHandle_t g_audio_mtx = NULL;
static QueueHandle_t g_tts_queue = NULL;
static TaskHandle_t  s_hud_task  = NULL;

/* P2 raw FIFO is 4 KiB.  Its work area follows in the reserved shared tail and
 * ends before HUD_FB_DESC_ADDR (0x2633C000); no CM33 static RAM is consumed. */
static xensiv_bgt60trxx_mtb_t bgt60_obj;
static uint16_t * const rdr_fifo_buf = (uint16_t *)0x26338000UL;
#define RDR_FIFO_BYTES       (RDR_SAMPLES * 2UL)
#define RDR_WORK_ADDR        (0x26338000UL + RDR_FIFO_BYTES)
#define RDR_WORK_CAPACITY    (HUD_FB_DESC_ADDR - RDR_WORK_ADDR)
static rdr_dsp_work_t * const rdr_work = (rdr_dsp_work_t *)RDR_WORK_ADDR;
_Static_assert(sizeof(rdr_dsp_work_t) <= RDR_WORK_CAPACITY,
               "Radar DSP work area exceeds the shared-memory tail");

/* Wi-Fi SDIO / WCM Objects */
static mtb_hal_sdio_t sdio_instance;
static cy_stc_sd_host_context_t sdhc_host_context;
static cy_wcm_config_t wcm_config;
static volatile bool wifi_boot_done = false;

typedef struct { int32_t c0, c1, c00, c10, c01, c11, c20, c21, c30; bool ready; } baro_cal_t;
static baro_cal_t baro_cal;
static hud_state_t g_st;
static hud_state_t g_snap;

static void i2c0_stop(cy_en_scb_i2c_status_t st)
{
    if (st != CY_SCB_I2C_MASTER_MANUAL_BUS_ERR && st != CY_SCB_I2C_MASTER_MANUAL_ARB_LOST) {
        (void)Cy_SCB_I2C_MasterSendStop(CYBSP_I2C_CONTROLLER_HW, 100UL, &i2c0_ctx);
    }
}

static void i2c0_bus_recover(void)
{
    Cy_GPIO_Pin_FastInit(CYBSP_I2C_SCL_PORT, CYBSP_I2C_SCL_PIN, CY_GPIO_DM_OD_DRIVESLOW, 1U, HSIOM_SEL_GPIO);
    Cy_GPIO_Pin_FastInit(CYBSP_I2C_SDA_PORT, CYBSP_I2C_SDA_PIN, CY_GPIO_DM_OD_DRIVESLOW, 1U, HSIOM_SEL_GPIO);
    Cy_SysLib_DelayUs(10U);
    uint32_t pre_scl = Cy_GPIO_Read(CYBSP_I2C_SCL_PORT, CYBSP_I2C_SCL_PIN);
    uint32_t pre_sda = Cy_GPIO_Read(CYBSP_I2C_SDA_PORT, CYBSP_I2C_SDA_PIN);
    uint32_t clks = 0U;
    while (Cy_GPIO_Read(CYBSP_I2C_SDA_PORT, CYBSP_I2C_SDA_PIN) == 0U && clks < 16U) {
        Cy_GPIO_Write(CYBSP_I2C_SCL_PORT, CYBSP_I2C_SCL_PIN, 0U);
        Cy_SysLib_DelayUs(6U);
        Cy_GPIO_Write(CYBSP_I2C_SCL_PORT, CYBSP_I2C_SCL_PIN, 1U);
        Cy_SysLib_DelayUs(6U);
        clks++;
    }
    /* Generate clean STOP condition */
    Cy_GPIO_Write(CYBSP_I2C_SDA_PORT, CYBSP_I2C_SDA_PIN, 0U);
    Cy_SysLib_DelayUs(6U);
    Cy_GPIO_Write(CYBSP_I2C_SCL_PORT, CYBSP_I2C_SCL_PIN, 1U);
    Cy_SysLib_DelayUs(6U);
    Cy_GPIO_Write(CYBSP_I2C_SDA_PORT, CYBSP_I2C_SDA_PIN, 1U);
    Cy_SysLib_DelayUs(10U);
    uint32_t post_scl = Cy_GPIO_Read(CYBSP_I2C_SCL_PORT, CYBSP_I2C_SCL_PIN);
    uint32_t post_sda = Cy_GPIO_Read(CYBSP_I2C_SDA_PORT, CYBSP_I2C_SDA_PIN);
    Cy_GPIO_Pin_FastInit(CYBSP_I2C_SCL_PORT, CYBSP_I2C_SCL_PIN, CYBSP_I2C_SCL_DRIVEMODE, 1U, CYBSP_I2C_SCL_HSIOM);
    Cy_GPIO_Pin_FastInit(CYBSP_I2C_SDA_PORT, CYBSP_I2C_SDA_PIN, CYBSP_I2C_SDA_DRIVEMODE, 1U, CYBSP_I2C_SDA_HSIOM);
    printf("I2C0 RECOVER: pre=(%lu,%lu) post=(%lu,%lu) clks=%lu\r\n",
           (unsigned long)pre_scl, (unsigned long)pre_sda,
           (unsigned long)post_scl, (unsigned long)post_sda, (unsigned long)clks);
}

static void i2c0_reset_scb(void)
{
    Cy_SCB_I2C_Disable(CYBSP_I2C_CONTROLLER_HW, &i2c0_ctx);
    i2c0_bus_recover();
    Cy_SysLib_Delay(5U);
    (void)Cy_SCB_I2C_Init(CYBSP_I2C_CONTROLLER_HW, &CYBSP_I2C_CONTROLLER_config, &i2c0_ctx);
    Cy_SCB_I2C_Enable(CYBSP_I2C_CONTROLLER_HW);
    Cy_SysLib_Delay(10U);
}

static void i2c0_diag_probe(void)
{
    static const uint8_t devs[5] = { 0x18U, 0x44U, 0x68U, 0x69U, 0x77U };
    printf("I2C0 PROBE:");
    for (uint32_t i = 0U; i < 5U; i++) {
        cy_en_scb_i2c_status_t st = Cy_SCB_I2C_MasterSendStart(
            CYBSP_I2C_CONTROLLER_HW, devs[i], CY_SCB_I2C_WRITE_XFER, 100UL, &i2c0_ctx);
        i2c0_stop(st);
        printf(" 0x%02X=0x%lX", (unsigned)devs[i], (unsigned long)st);
    }
    printf("\r\n");
}

static bool i2c0_write(uint8_t addr, const uint8_t *buf, uint32_t len)
{
    cy_en_scb_i2c_status_t st = Cy_SCB_I2C_MasterSendStart(CYBSP_I2C_CONTROLLER_HW, addr, CY_SCB_I2C_WRITE_XFER, 100UL, &i2c0_ctx);
    for (uint32_t i = 0U; (i < len) && (st == CY_SCB_I2C_SUCCESS); i++) {
        st = Cy_SCB_I2C_MasterWriteByte(CYBSP_I2C_CONTROLLER_HW, buf[i], 100UL, &i2c0_ctx);
    }
    i2c0_stop(st);
    return (st == CY_SCB_I2C_SUCCESS);
}

static bool i2c0_read_reg(uint8_t addr, uint8_t reg, uint8_t *buf, uint32_t len)
{
    cy_en_scb_i2c_status_t st = Cy_SCB_I2C_MasterSendStart(CYBSP_I2C_CONTROLLER_HW, addr, CY_SCB_I2C_WRITE_XFER, 100UL, &i2c0_ctx);
    if (st == CY_SCB_I2C_SUCCESS) st = Cy_SCB_I2C_MasterWriteByte(CYBSP_I2C_CONTROLLER_HW, reg, 100UL, &i2c0_ctx);
    if (st == CY_SCB_I2C_SUCCESS) st = Cy_SCB_I2C_MasterSendReStart(CYBSP_I2C_CONTROLLER_HW, addr, CY_SCB_I2C_READ_XFER, 100UL, &i2c0_ctx);
    for (uint32_t i = 0U; (i < len) && (st == CY_SCB_I2C_SUCCESS); i++) {
        st = Cy_SCB_I2C_MasterReadByte(CYBSP_I2C_CONTROLLER_HW, (i + 1U < len) ? CY_SCB_I2C_ACK : CY_SCB_I2C_NAK, &buf[i], 100UL, &i2c0_ctx);
    }
    i2c0_stop(st);
    return (st == CY_SCB_I2C_SUCCESS);
}

static bool i2c0_read_raw(uint8_t addr, uint8_t *buf, uint32_t len)
{
    cy_en_scb_i2c_status_t st = Cy_SCB_I2C_MasterSendStart(CYBSP_I2C_CONTROLLER_HW, addr, CY_SCB_I2C_READ_XFER, 100UL, &i2c0_ctx);
    for (uint32_t i = 0U; (i < len) && (st == CY_SCB_I2C_SUCCESS); i++) {
        st = Cy_SCB_I2C_MasterReadByte(CYBSP_I2C_CONTROLLER_HW, (i + 1U < len) ? CY_SCB_I2C_ACK : CY_SCB_I2C_NAK, &buf[i], 100UL, &i2c0_ctx);
    }
    i2c0_stop(st);
    return (st == CY_SCB_I2C_SUCCESS);
}

/* =========================================================================
 * LOUDER AUDIO AMP & TACTILE FEEDBACK
 * ========================================================================= */
static void amp_reg(uint8_t reg, uint8_t val) { uint8_t p[2] = { reg, val }; (void)i2c0_write(0x18U, p, 2U); }

static void amp_set_volume(uint8_t vol_pct)
{
    if (vol_pct < 10U) vol_pct = 10U;
    if (vol_pct > 100U) vol_pct = 100U;
    /* Class-D stage: +12 dB (0x0D) for <=70% (cleanest), +18 dB (0x15) for 80-90%, +24 dB (0x1D) for 100% */
    uint8_t drv = (vol_pct >= 100U) ? 0x1DU : ((vol_pct >= 80U) ? 0x15U : 0x0DU);
    /* Page 1 Reg 0x26 SPK analog atten: 0x80 (0 dB) .. 0xA4 (-18 dB) */
    uint8_t att = (uint8_t)(0x80U + ((100U - vol_pct) * 36U) / 90U);
    amp_reg(0x00U, 0x01U);
    amp_reg(0x2AU, drv);
    amp_reg(0x26U, att);
    amp_reg(0x00U, 0x00U);
}

static bool audio_init(void)
{
    if (Cy_AudioTDM_Init(CYBSP_TDM_CONTROLLER_0_HW, &CYBSP_TDM_CONTROLLER_0_config) != CY_TDM_SUCCESS) return false;
    Cy_AudioTDM_EnableTx(CYBSP_TDM_CONTROLLER_0_TX_HW);
    for (int i = 0; i < 32; i++) Cy_AudioTDM_WriteTxData(CYBSP_TDM_CONTROLLER_0_TX_HW, 0UL);
    Cy_AudioTDM_ActivateTx(CYBSP_TDM_CONTROLLER_0_TX_HW);

    amp_reg(0x00U, 0x00U); amp_reg(0x01U, 0x01U); Cy_SysLib_Delay(15U);
    amp_reg(0x04U, 0x00U); amp_reg(0x0BU, 0x81U); amp_reg(0x0CU, 0x82U);
    amp_reg(0x0DU, 0x00U); amp_reg(0x0EU, 0x40U); amp_reg(0x1BU, 0x00U);
    amp_reg(0x3CU, 0x01U); amp_reg(0x74U, 0x00U);

    amp_reg(0x00U, 0x01U); amp_reg(0x1FU, 0x04U); amp_reg(0x21U, 0x4EU);
    amp_reg(0x23U, 0x44U); amp_reg(0x2AU, 0x0DU); amp_reg(0x20U, 0x86U);
    amp_reg(0x26U, 0x8CU);

    amp_reg(0x00U, 0x00U); amp_reg(0x3FU, 0xD4U); amp_reg(0x41U, 0x00U);
    amp_reg(0x42U, 0x00U); amp_reg(0x40U, 0x00U);
    return true;
}

static void synth_sine_glide(hud_state_t *st, float f0_hz, float f1_hz, uint32_t frames)
{
    if (st->muted) return;
    float phase = 0.0f;
    for (uint32_t f = 0U; f < frames; f++) {
        float t = (float)f / (float)frames;
        phase += (6.283185f * (f0_hz + (f1_hz - f0_hz) * t)) / 48000.0f;
        if (phase > 6.283185f) phase -= 6.283185f;
        float env = (t < 0.06f) ? (t / 0.06f) : (1.0f - (t - 0.06f) / 0.94f);
        float out = (sinf(phase) + 0.40f * sinf(phase * 2.0f)) * env * 21000.0f;
        if (out > 31500.0f) out = 31500.0f;
        if (out < -31500.0f) out = -31500.0f;
        uint32_t w = (uint32_t)(uint16_t)(int16_t)out;
        uint32_t guard = 50000UL;
        while (Cy_AudioTDM_GetNumInTxFifo(CYBSP_TDM_CONTROLLER_0_TX_HW) >= 120U && --guard) {}
        if (!guard) break;
        Cy_AudioTDM_WriteTxData(CYBSP_TDM_CONTROLLER_0_TX_HW, w);
        Cy_AudioTDM_WriteTxData(CYBSP_TDM_CONTROLLER_0_TX_HW, w);
    }
    for (int z = 0; z < 24; z++) {
        uint32_t guard = 50000UL;
        while (Cy_AudioTDM_GetNumInTxFifo(CYBSP_TDM_CONTROLLER_0_TX_HW) >= 124U && --guard) {}
        if (!guard) break;
        Cy_AudioTDM_WriteTxData(CYBSP_TDM_CONTROLLER_0_TX_HW, 0UL);
        Cy_AudioTDM_WriteTxData(CYBSP_TDM_CONTROLLER_0_TX_HW, 0UL);
    }
}

typedef enum {
    TAC_TAP = 0, TAC_BACK = 1, TAC_SCAN = 2, TAC_ALERT = 3, TAC_WAKE = 4,
    TAC_CMD = 5, TAC_BRIEF = 6, TAC_CAUTION = 7, TAC_CRITICAL = 8,
    TAC_ACK = 9, TAC_FLASHLIGHT = 10
} tac_type_t;

static void tactile_feedback_wait(hud_state_t *st, tac_type_t kind, uint32_t wait_ms)
{
    bool is_warn = (kind == TAC_ALERT || kind == TAC_CAUTION || kind == TAC_CRITICAL);
    if (st->muted || !st->amp_ok) return;
    if (is_warn && st->warn_ack_active) return;
    if (!is_warn && kind != TAC_ACK && kind != TAC_FLASHLIGHT && !st->tactile_en) return;
    if (!g_audio_mtx || xSemaphoreTake(g_audio_mtx, pdMS_TO_TICKS(wait_ms)) == pdTRUE) {
        if (kind == TAC_TAP) {
            synth_sine_glide(st, 150.0f, 95.0f, 480U);
            synth_sine_glide(st, 1350.0f, 2100.0f, 420U);
        } else if (kind == TAC_BACK) {
            synth_sine_glide(st, 1200.0f, 620.0f, 700U);
        } else if (kind == TAC_SCAN) {
            synth_sine_glide(st, 420.0f, 1650.0f, 1500U);
        } else if (kind == TAC_WAKE) {
            synth_sine_glide(st, 880.0f, 1320.0f, 750U);
            synth_sine_glide(st, 1320.0f, 1760.0f, 650U);
        } else if (kind == TAC_CMD) {
            synth_sine_glide(st, 1046.0f, 1568.0f, 700U);
        } else if (kind == TAC_BRIEF) {
            synth_sine_glide(st, 660.0f, 990.0f, 550U);
            synth_sine_glide(st, 990.0f, 1320.0f, 550U);
        } else if (kind == TAC_CAUTION) {
            /* 2-tone ping for CAUTION alert */
            synth_sine_glide(st, 880.0f, 1175.0f, 700U);
            synth_sine_glide(st, 1175.0f, 880.0f, 700U);
        } else if (kind == TAC_CRITICAL) {
            /* 3-tone alert beep for WARNING */
            synth_sine_glide(st, 980.0f, 1760.0f, 800U);
            synth_sine_glide(st, 1760.0f, 980.0f, 800U);
            synth_sine_glide(st, 980.0f, 1760.0f, 800U);
        } else if (kind == TAC_ACK) {
            synth_sine_glide(st, 1046.0f, 1568.0f, 420U);
            synth_sine_glide(st, 1568.0f, 2093.0f, 360U);
        } else if (kind == TAC_FLASHLIGHT) {
            synth_sine_glide(st, 1600.0f, 2400.0f, 320U);
        } else {
            synth_sine_glide(st, 980.0f, 1480.0f, 900U);
            synth_sine_glide(st, 980.0f, 1480.0f, 900U);
        }
        if (g_audio_mtx) xSemaphoreGive(g_audio_mtx);
    }
}

static void tactile_feedback(hud_state_t *st, tac_type_t kind)
{
    tactile_feedback_wait(st, kind, 0U);
}

static mtb_serial_memory_t psram_mem_obj;
static cy_stc_smif_mem_context_t psram_smif_ctx;
static cy_stc_smif_mem_info_t psram_mem_info;

static bool hyperram_init(void)
{
    Cy_SMIF_Disable(CYBSP_SMIF_CORE_1_PSRAM_HW);
    cy_rslt_t r = Cy_SMIF_Init(CYBSP_SMIF_CORE_1_PSRAM_hal_config.base,
                               CYBSP_SMIF_CORE_1_PSRAM_hal_config.config,
                               1000U, &psram_smif_ctx.smif_context);
    if (r != CY_RSLT_SUCCESS) {
        printf("HYPERRAM: Cy_SMIF_Init err=0x%08lX\r\n", (unsigned long)r);
        return false;
    }
    Cy_SMIF_SetDataSelect(CYBSP_SMIF_CORE_1_PSRAM_hal_config.base,
                          smif1BlockConfig.memConfig[0]->slaveSelect,
                          smif1BlockConfig.memConfig[0]->dataSelect);
    Cy_SMIF_Enable(CYBSP_SMIF_CORE_1_PSRAM_HW, &psram_smif_ctx.smif_context);
    r = mtb_serial_memory_setup(&psram_mem_obj, MTB_SERIAL_MEMORY_CHIP_SELECT_2,
                                CYBSP_SMIF_CORE_1_PSRAM_hal_config.base,
                                CYBSP_SMIF_CORE_1_PSRAM_hal_config.clock,
                                &psram_smif_ctx, &psram_mem_info, &smif1BlockConfig);
    if (r != CY_RSLT_SUCCESS) {
        printf("HYPERRAM: setup err=0x%08lX\r\n", (unsigned long)r);
        return false;
    }
    r = mtb_serial_memory_enable_xip(&psram_mem_obj, true);
    if (r != CY_RSLT_SUCCESS) return false;
    r = mtb_serial_memory_set_write_enable(&psram_mem_obj, true);
    if (r != CY_RSLT_SUCCESS) return false;

    volatile uint32_t *probe = (volatile uint32_t *)0x64000000UL;
    *probe = 0xAE615E84UL;
    __DSB();
    bool ok = (*probe == 0xAE615E84UL);
    printf("HYPERRAM S70KS1283 16MB @ 0x64000000: %s (0x%08lX)\r\n", ok ? "OK" : "FAIL", (unsigned long)*probe);
    return ok;
}

#include "kepler_reply.h"
_Static_assert(sizeof(AEGIS_TTS_IPC->cmd_text) == KR_CAP, "Speech IPC capacity");
static char s_last_tts_msg[KR_CAP];
static volatile bool s_espeak_playing;
static volatile uint8_t s_voice_level;

/* The player alone owns rd_idx. Stop both queued and in-flight speech,
 * including audio that CM55 already finished rendering ahead of playback. */
static bool interrupt_speech(void)
{
    aegis_tts_ipc_t *ipc = AEGIS_TTS_IPC;
    bool busy = s_espeak_playing || (g_tts_queue && uxQueueMessagesWaiting(g_tts_queue));
    if (g_tts_queue) xQueueReset(g_tts_queue);
    if (ipc->magic == AEGIS_TTS_MAGIC &&
        (ipc->cmd_seq != ipc->ack_seq || ipc->rd_idx != ipc->wr_idx)) {
        ipc->cancel_seq = ipc->cmd_seq;
        __DSB();
        busy = true;
    }
    return busy;
}

static bool tts_speak(const char *text)
{
    if (!g_tts_queue || !text || !*text || g_st.muted || !g_st.amp_ok) return false;
    /* Repeat may pass the previous response as input. Never format in place. */
    char msg[156]={0};
    snprintf(msg,sizeof(msg),"%.155s",text);
    if (xQueueSend(g_tts_queue,msg,0)!=pdTRUE) {
        printf("KEPLER: speech queue full\r\n");
        return false;
    }
    memcpy(s_last_tts_msg,msg,sizeof(msg));
    return true;
}

static kepler_brief_t brief;
static bool env_valid, pressure_valid, mag_valid, imu_valid;
static volatile uint32_t ble_seen;
static volatile int ble_signal;
static volatile bool ble_recent;

/* Flashlight, multi-sensor warning, hysteresis, and ACK cooldown state */
static flashlight_mode_t s_last_nonoff_fl = FL_HIGH;
static TickType_t        s_warn_ack_until_tick = 0U;
static TickType_t        s_warn_below_exit_since = 0U;
static uint8_t s_popup_flags, s_ack_flags;
static volatile uint32_t s_zone_entry;
static uint32_t s_zone_sent;
static volatile bool s_zone_occupied;
static uint32_t          s_scan_active_ticks = 0U;
static bool              s_power_save = false;
/* Separate from the display sleep and power-save controls. */
static bool s_silent_watch;
static struct { bool mute, tactile, mic, va, monitor; } s_before_watch;
static TickType_t s_home_tick;
static uint32_t          s_prev_home_seq = 0U;
static float             s_base_temp_c = 25.0f;
static float             s_base_press_hpa = 1013.25f;
static float             s_base_mag_ut = 45.0f;
static bool              s_env_base_init = false;
static bool              s_mag_base_init = false;

static volatile uint32_t s_rdr_frames;
static volatile TickType_t s_rdr_valid_tick;
static uint32_t reply_voice_frames;
static TickType_t reply_voice_tick;
static bool reply_voice_seen;
static kr_memory_t reply_memory;
static kr_source_t reply_source;

/* Snapshot live data once per utterance. Never speak a BLE device name or
 * raw log text. No queue changes or model retraining are needed. */
static void speak_reply(kr_request_t request)
{
    const aegis_tts_ipc_t *ipc=AEGIS_TTS_IPC;
    bool ready=ipc->magic==AEGIS_TTS_MAGIC && ipc->m55_ready;
    TickType_t radar_tick=s_rdr_valid_tick;
    TickType_t now=xTaskGetTickCount();
    kr_state_t state={
        .memory=&reply_memory, .source=reply_source,
        .now=g_st.uptime_sec,
        .fresh=ready && brief.fresh_sample && g_st.uptime_sec-brief.last_update<2U,
        .monitoring=g_st.anom_en, .acknowledged=g_st.warn_ack_active,
        .pending=g_st.screen==SCR_WARNING,
        .warning=g_st.warn_level, .risk=g_st.containment_risk_pct,
        .storage=ready && ipc->storage_ok, .logging=g_st.en_log,
        .radar=g_st.en_radar && g_st.radar_stream_ok && s_rdr_frames &&
               now-radar_tick<=pdMS_TO_TICKS(500U),
        .targets=g_st.radar_tgt_count, .range_m=g_st.radar_range_m,
        .audio=ready && ipc->audio_enabled && g_st.en_mic && g_st.va_en &&
               reply_voice_seen && now-reply_voice_tick<pdMS_TO_TICKS(1500U),
        .audio_class=g_st.ml_class, .confidence=g_st.ml_conf_pct,
        .imu=g_st.en_imu && imu_valid, .compass=g_st.en_mag && mag_valid,
        .climate=g_st.en_env && env_valid, .pressure=g_st.en_env && pressure_valid,
        .temp_c=g_st.temp_c, .humidity=g_st.hum_pct, .pressure_hpa=g_st.press_hpa,
        .wifi=g_st.en_wifi && g_st.wifi_init_ok,
        .bluetooth=g_st.en_ble && g_st.ble_init_ok,
        .beacon_recent=ble_recent && g_st.uptime_sec-ble_seen<=10U,
        .signal_dbm=ble_signal
    };
    char text[KR_CAP];
    kr_render(request,&state,&brief,text);
    if (request==KR_STATUS) hud_show_toast(&g_st,kr_condition(&state));
    if (request==KR_LAST) {
        const kepler_event_t *last=kepler_recent(&brief,0U);
        hud_show_toast(&g_st,last ? kepler_tag(last->flags) : "LOG EMPTY");
    }
    printf("KEPLER REPLY %u: %s\r\n",(unsigned)request,text);
    if (tts_speak(text)) kr_commit(&reply_memory,request,&state,&brief);
}

static void set_flashlight_mode(flashlight_mode_t mode, bool announce)
{
    if (mode >= FL_COUNT) mode = FL_OFF;
    g_st.flashlight_mode = (uint8_t)mode;
    if (mode != FL_OFF) {
        s_last_nonoff_fl = mode;
    }
    if (AEGIS_TTS_IPC->magic == AEGIS_TTS_MAGIC) {
        AEGIS_TTS_IPC->flashlight_mode = (uint8_t)mode;
        __DSB();
    }
    static const char * const fl_toast[FL_COUNT] = {
        "FLASHLIGHT: OFF", "FLASHLIGHT: LOW 25%", "FLASHLIGHT: MED 60%",
        "FLASHLIGHT: HIGH 100%", "FLASHLIGHT: STROBE"
    };
    hud_show_toast(&g_st, fl_toast[mode]);
    tactile_feedback(&g_st, TAC_FLASHLIGHT);
    if (announce) {
        static const char * const fl_say[FL_COUNT] = {
            "Field light powered down.", "Field light at twenty five percent.", "Field light at sixty percent.",
            "Field light at full power.", "Field light in strobe mode."
        };
        tts_speak(fl_say[mode]);
    }
}

static void acknowledge_warning(void)
{
    interrupt_speech();
    board_io_spark();
    if (g_st.warn_level == WARN_NOMINAL && g_st.screen != SCR_WARNING) {
        hud_show_toast(&g_st, "ALL SYSTEMS NOMINAL");
        tts_speak("Acknowledged.");
        return;
    }
    s_ack_flags = s_popup_flags;
    s_popup_flags = 0U;
    TickType_t now = xTaskGetTickCount();
    g_st.warn_ack_active = true;
    s_warn_ack_until_tick = now + pdMS_TO_TICKS(15000U);
    if (g_st.screen == SCR_WARNING) {
        g_st.screen = SCR_MAIN;
        hud_draw_chrome(&g_st);
    }
    if (AEGIS_TTS_IPC->magic == AEGIS_TTS_MAGIC) {
        AEGIS_TTS_IPC->alert_ack_seq++;
        AEGIS_TTS_IPC->warn_ack_active = 1U;
        __DSB();
    }
    hud_show_toast(&g_st, "ACK // 15S COOLDOWN");
    tts_speak("Acknowledged.");
}

static void speak_brief(bool history)
{
    speak_reply(history ? KR_LAST : KR_STATUS);
}

static void speak_sensor_status(hud_sensor_id_t id)
{
    char msg[156];
    switch (id) {
    case SENS_RADAR: speak_reply(KR_RADAR); return;
    case SENS_IMU:
        tts_speak(g_st.en_imu && imu_valid ? "I M U online." : "I M U unavailable."); return;
    case SENS_ENV: speak_reply(KR_ENVIRONMENT); return;
    case SENS_MAG:
        if (!g_st.en_mag || !mag_valid) { tts_speak("Magnetometer unavailable."); return; }
        snprintf(msg, sizeof(msg), "Magnetic field %u micro tesla, heading %u degrees.",
                 (unsigned)g_st.mag_tot, (unsigned)(g_st.home_pose_valid ? g_st.path_yaw_deg : g_st.heading_deg));
        break;
    case SENS_MIC:
        speak_reply(KR_AUDIO); return;
    case SENS_WIFI:
        if (!g_st.en_wifi || !g_st.wifi_init_ok) { tts_speak("Wi-Fi radio offline."); return; }
        snprintf(msg, sizeof(msg), "Wi-Fi scan active, %u access points.", (unsigned)g_st.wifi_ap_count); break;
    case SENS_BLE: speak_reply(KR_BEACON); return;
    default: return;
    }
    tts_speak(msg);
}

static volatile int16_t s_pdm_latest[64];
static volatile uint32_t s_pdm_latest_r = 0U;
static volatile uint32_t s_pdm_samples_total = 0U;
static volatile uint32_t s_pdm_ovf_cnt = 0U;
static volatile uint32_t s_espeak_tail_ms = 0U;
static uint32_t s_ab_ww = 0U, s_ab_ww_espeak = 0U, s_ab_cmd = 0U, s_ab_to = 0U, s_ab_rearm = 0U;
static uint32_t s_ab_base_ww = 0U, s_ab_base_cmd = 0U, s_ab_base_to = 0U, s_ab_base_sod = 0U, s_ab_base_ovf = 0U;
static volatile bool s_va_listening = false;

static void pdm_ch2_isr(void)
{
    aegis_tts_ipc_t *ipc = AEGIS_TTS_IPC;
    uint32_t vwr = ipc->va_wr_idx;
    uint32_t sum_r = 0U, cnt_r = 0U;
    static uint8_t l_idx = 0U;
    bool gate_echo = (s_espeak_playing || s_espeak_tail_ms > 0U ||
                      (ipc->cmd_seq != ipc->ack_seq) || (ipc->wr_idx != ipc->rd_idx));
    ipc->va_mute = gate_echo ? 1U : 0U;

    uint32_t st2 = Cy_PDM_PCM_Channel_GetInterruptStatus(CYBSP_PDM_HW, 2U);
    if ((st2 & CY_PDM_PCM_INTR_RX_OVERFLOW) != 0U) {
        s_pdm_ovf_cnt++;
    }
    Cy_PDM_PCM_Channel_ClearInterrupt(CYBSP_PDM_HW, 2U,
                                      CY_PDM_PCM_INTR_RX_TRIGGER | CY_PDM_PCM_INTR_RX_OVERFLOW);

    while (Cy_PDM_PCM_Channel_GetNumInFifo(CYBSP_PDM_HW, 2U) > 0U) {
        int16_t v = (int16_t)Cy_PDM_PCM_Channel_ReadFifo(CYBSP_PDM_HW, 2U);
        ipc->va_pcm[vwr & (AEGIS_VA_RING_LEN - 1U)] = gate_echo ? 0 : v;
        vwr++;
        s_pdm_samples_total++;
        s_pdm_latest[l_idx & 63U] = v;
        l_idx++;
    }
    while (Cy_PDM_PCM_Channel_GetNumInFifo(CYBSP_PDM_HW, 3U) > 0U) {
        int16_t v = (int16_t)Cy_PDM_PCM_Channel_ReadFifo(CYBSP_PDM_HW, 3U);
        sum_r += (uint32_t)((v < 0) ? -v : v);
        cnt_r++;
    }
    __DSB();
    ipc->va_wr_idx = vwr;
    if (cnt_r > 0U) s_pdm_latest_r = sum_r / cnt_r;
}

static void task_tts_player(void *arg)
{
    (void)arg;
    aegis_tts_ipc_t *ipc = AEGIS_TTS_IPC;
    bool announced = false;
    uint32_t fast_va_seq = 0U;
    char msg[156];

    for (;;) {
        if (s_espeak_tail_ms >= 5U) s_espeak_tail_ms -= 5U;
        else s_espeak_tail_ms = 0U;
        if (ipc->magic == AEGIS_TTS_MAGIC && ipc->va_cmd_seq != fast_va_seq) {
            fast_va_seq = ipc->va_cmd_seq;
            if (s_hud_task != NULL) xTaskNotifyGive(s_hud_task);
        }
        if (!announced && ipc->magic == AEGIS_TTS_MAGIC && ipc->m55_ready) {
            announced = true;
            printf("CM55 ESPEAK READY: sr=%lu voice=%ld va_npu=%lu va_err=0x%lX\r\n",
                   (unsigned long)ipc->m55_sr, (long)ipc->m55_voice_ok,
                   (unsigned long)ipc->va_ready, (unsigned long)ipc->va_intent);
        }

        /* Dispatch next queued phrase when CM55 is idle */
        if (ipc->magic == AEGIS_TTS_MAGIC && ipc->m55_ready && !s_va_listening && (ipc->cmd_seq == ipc->ack_seq) && (ipc->wr_idx == ipc->rd_idx)) {
            if (xQueueReceive(g_tts_queue, msg, 0) == pdTRUE) {
                if (!g_st.muted && g_st.amp_ok) {
                    snprintf(ipc->cmd_text, sizeof(ipc->cmd_text), "%s", msg);
                    __DSB();
                    ipc->cancel_seq = ipc->cmd_seq; /* new command differs, including wrap */
                    __DSB();
                    ipc->cmd_seq++;
                    printf("TTS_TX: \"%s\"\r\n", msg);
                }
            }
        }

        /* Stream 16 kHz CM55-resampled PCM non-blockingly so display & touch never stall */
        if (ipc->magic == AEGIS_TTS_MAGIC && (ipc->wr_idx != ipc->rd_idx)) {
            if (ipc->cancel_seq == ipc->cmd_seq) {
                ipc->rd_idx = ipc->wr_idx;
            } else if (!g_st.muted && g_st.amp_ok && xSemaphoreTake(g_audio_mtx, pdMS_TO_TICKS(10)) == pdTRUE) {
                uint32_t played = 0U;
                s_espeak_playing = true;
                printf("TTS_RX START: wr=%lu rd=%lu\r\n", (unsigned long)ipc->wr_idx, (unsigned long)ipc->rd_idx);
                while (((ipc->wr_idx != ipc->rd_idx) || (ipc->cmd_seq != ipc->ack_seq)) &&
                       !g_st.muted && ipc->cancel_seq != ipc->cmd_seq) {
                    uint32_t avail = ipc->wr_idx - ipc->rd_idx;
                    if (avail > 0U) {
                        uint32_t fifo_used = Cy_AudioTDM_GetNumInTxFifo(CYBSP_TDM_CONTROLLER_0_TX_HW);
                        uint32_t room = (fifo_used < 116U) ? ((116U - fifo_used) / 2U) : 0U;
                        uint32_t n = (avail < room) ? avail : room;
                        if (n > 48U) n = 48U;
                        uint32_t peak = 0U;
                        for (uint32_t i = 0U; i < n; i++) {
                            int32_t sample = ipc->pcm[(ipc->rd_idx + i) & (AEGIS_PCM_RING_LEN - 1U)];
                            uint32_t amplitude = (uint32_t)(sample < 0 ? -sample : sample);
                            if (amplitude > peak) peak = amplitude;
                            uint32_t w = (uint32_t)(uint16_t)sample;
                            Cy_AudioTDM_WriteTxData(CYBSP_TDM_CONTROLLER_0_TX_HW, w);
                            Cy_AudioTDM_WriteTxData(CYBSP_TDM_CONTROLLER_0_TX_HW, w);
                        }
                        __DSB();
                        s_voice_level = (uint8_t)(peak >= 16320U ? 255U : peak >> 6);
                        ipc->rd_idx += n;
                        played += n;
                    }
                    vTaskDelay(pdMS_TO_TICKS(2));
                }
                if (ipc->cancel_seq == ipc->cmd_seq) ipc->rd_idx = ipc->wr_idx;
                for (int z = 0; z < 16; z++) {
                    if (Cy_AudioTDM_GetNumInTxFifo(CYBSP_TDM_CONTROLLER_0_TX_HW) < 124U) {
                        Cy_AudioTDM_WriteTxData(CYBSP_TDM_CONTROLLER_0_TX_HW, 0UL);
                        Cy_AudioTDM_WriteTxData(CYBSP_TDM_CONTROLLER_0_TX_HW, 0UL);
                    }
                }
                xSemaphoreGive(g_audio_mtx);
                s_espeak_tail_ms = 250U;
                s_voice_level = 0U;
                s_espeak_playing = false;
                printf("TTS_RX DONE: played=%lu cm55_samples=%lu peak=%ld\r\n",
                       (unsigned long)played, (unsigned long)ipc->last_samples, (long)ipc->last_peak);
            } else if (g_st.muted) {
                ipc->rd_idx = ipc->wr_idx;
            }
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

/* =========================================================================
 * 60 GHZ RADAR (XENSIV BGT60TR13C + SCB3 INTERRUPT + PRESET P2)
 * ========================================================================= */
static void radar_spi_isr(void) { Cy_SCB_SPI_Interrupt(CYBSP_SPI_CONTROLLER_HW, &spi3_ctx); }

static bool radar_init_live(hud_state_t *st)
{
    cy_stc_sysint_t spi_intr_cfg = { .intrSrc = CYBSP_SPI_CONTROLLER_IRQ, .intrPriority = 1UL };
    (void)Cy_SysInt_Init(&spi_intr_cfg, &radar_spi_isr);
    NVIC_EnableIRQ(CYBSP_SPI_CONTROLLER_IRQ);

    Cy_SCB_SPI_Disable(CYBSP_SPI_CONTROLLER_HW, &spi3_ctx);
    if (Cy_SCB_SPI_Init(CYBSP_SPI_CONTROLLER_HW, &CYBSP_SPI_CONTROLLER_config, &spi3_ctx) != CY_SCB_SPI_SUCCESS) {
        return false;
    }
    Cy_SCB_SPI_Enable(CYBSP_SPI_CONTROLLER_HW);

    bgt60_obj.iface.scb_inst = CYBSP_SPI_CONTROLLER_HW;
    bgt60_obj.iface.spi      = &spi3_ctx;
    bgt60_obj.iface.sel_port = CYBSP_RSPI_CS_PORT;
    bgt60_obj.iface.sel_pin  = CYBSP_RSPI_CS_PIN;
    bgt60_obj.iface.rst_port = CYBSP_RADAR_RESET_PORT;
    bgt60_obj.iface.rst_pin  = CYBSP_RADAR_RESET_PIN;
    bgt60_obj.iface.irq_port = CYBSP_RADAR_INT_PORT;
    bgt60_obj.iface.irq_pin  = CYBSP_RADAR_INT_PIN;
    bgt60_obj.iface.irq_num  = CYBSP_RADAR_INT_IRQ;

    /* Match DEEPCRAFT Data Collection EMI drive settings on RSPI */
    Cy_GPIO_SetSlewRate(CYBSP_RSPI_MOSI_PORT, CYBSP_RSPI_MOSI_PIN, CY_GPIO_SLEW_FAST);
    Cy_GPIO_SetDriveSel(CYBSP_RSPI_MOSI_PORT, CYBSP_RSPI_MOSI_PIN, CY_GPIO_DRIVE_1_8);
    Cy_GPIO_SetSlewRate(CYBSP_RSPI_CLK_PORT, CYBSP_RSPI_CLK_PIN, CY_GPIO_SLEW_FAST);
    Cy_GPIO_SetDriveSel(CYBSP_RSPI_CLK_PORT, CYBSP_RSPI_CLK_PIN, CY_GPIO_DRIVE_1_8);

    cy_rslt_t r = xensiv_bgt60trxx_mtb_init(&bgt60_obj, register_list_p2, P2_XENSIV_BGT60TRXX_CONF_NUM_REGS);
    if (r != CY_RSLT_SUCCESS) {
        printf("RADAR INIT ERR: 0x%08lX\r\n", (unsigned long)r);
        st->radar_id = (uint32_t)r;
        return false;
    }

    (void)xensiv_bgt60trxx_get_reg(&bgt60_obj.dev, XENSIV_BGT60TRXX_REG_CHIP_ID, &st->radar_id);
    (void)xensiv_bgt60trxx_mtb_interrupt_init(&bgt60_obj, RDR_SAMPLES);
    (void)xensiv_bgt60trxx_soft_reset(&bgt60_obj.dev, XENSIV_BGT60TRXX_RESET_FIFO);
    printf("RADAR LIVE! CHIP_ID=0x%06lX\r\n", (unsigned long)st->radar_id);
    return true;
}

static void push_f(float *arr, float val)
{
    for (int i = 0; i < HIST_LEN - 1; i++) arr[i] = arr[i + 1];
    arr[HIST_LEN - 1] = val;
}

static volatile TickType_t s_rdr_last_tick = 0U;

static void task_radar(void *arg)
{
    (void)arg;
    uint32_t err_cnt = 0U;
    uint32_t no_int_ticks = 0U;
    kepler_zone_t zone = {0};
    const int N = P2_XENSIV_BGT60TRXX_CONF_NUM_SAMPLES_PER_CHIRP; /* 128 */
    rdr_dsp_init(rdr_work);
    s_rdr_last_tick = xTaskGetTickCount();
    (void)xensiv_bgt60trxx_soft_reset(&bgt60_obj.dev, XENSIV_BGT60TRXX_RESET_FIFO);
    (void)xensiv_bgt60trxx_start_frame(&bgt60_obj.dev, true);

    for (;;) {
        if (!g_st.en_radar) {
            no_int_ticks = 0U;
            zone = (kepler_zone_t){0};
            s_zone_occupied = false;
            rdr_dsp_reset(rdr_work);
            s_rdr_last_tick = xTaskGetTickCount();
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        if (g_st.radar_stream_ok && Cy_GPIO_Read(CYBSP_RADAR_INT_PORT, CYBSP_RADAR_INT_PIN) != 0U) {
            no_int_ticks = 0U;
            int32_t res = xensiv_bgt60trxx_get_fifo_data(&bgt60_obj.dev, rdr_fifo_buf, RDR_SAMPLES);
            if (res != XENSIV_BGT60TRXX_STATUS_OK) {
                err_cnt++;
                if ((err_cnt % 20U) == 1U) printf("RADAR FIFO ERR: %ld\r\n", (long)res);
                /* Fast FIFO reset (<1ms, zero M33 CPU spike) */
                (void)xensiv_bgt60trxx_soft_reset(&bgt60_obj.dev, XENSIV_BGT60TRXX_RESET_FIFO);
                (void)xensiv_bgt60trxx_start_frame(&bgt60_obj.dev, true);
                rdr_dsp_reset(rdr_work);
                vTaskDelay(pdMS_TO_TICKS(25));
                continue;
            }
            s_rdr_last_tick = xTaskGetTickCount();

            /* 1. Raw IF Peak-to-Peak across Chirp 0 (128 samples); discard saturated/corrupt frames */
            uint16_t mn = 4095U, mx = 0U;
            for (int s = 0; s < N; s++) {
                uint16_t v = rdr_fifo_buf[s] & 0x0FFFU;
                if (v < mn) mn = v;
                if (v > mx) mx = v;
            }
            float raw_pp = (float)(mx - mn);
            if (raw_pp >= 3800.0f || raw_pp == 0.0f) {
                rdr_dsp_reset(rdr_work);
                (void)xensiv_bgt60trxx_soft_reset(&bgt60_obj.dev, XENSIV_BGT60TRXX_RESET_FIFO);
                (void)xensiv_bgt60trxx_start_frame(&bgt60_obj.dev, true);
                vTaskDelay(pdMS_TO_TICKS(30));
                continue;
            }

            /* Bounded per-chirp range DFT + inter-chirp phase Doppler. */
            rdr_dsp_result_t rdr;
            rdr_dsp_process(rdr_fifo_buf, rdr_work, &rdr);

            if (xSemaphoreTake(g_hud_mtx, pdMS_TO_TICKS(10)) == pdTRUE) {
                ++s_rdr_frames;
                s_rdr_valid_tick = xTaskGetTickCount();
                uint8_t limits[5];
                taskENTER_CRITICAL();
                memcpy(limits,&g_st.tuning.v[KT_NEAR],5);
                taskEXIT_CRITICAL();
                static uint8_t old_limits[5];
                if (memcmp(limits,old_limits,5)) {
                    zone.hits=zone.misses=0;
                    memcpy(old_limits,limits,5);
                }
                if (kepler_zone_tuned(&zone,s_rdr_valid_tick*portTICK_PERIOD_MS,
                        rdr.count,rdr.range_m,rdr.snr_db,limits[0]/10.0f,limits[1]/10.0f,
                        limits[2],limits[3],1000U*limits[4]) && g_st.anom_en)
                    ++s_zone_entry;
                s_zone_occupied = zone.latched;
                g_st.radar_snr_db = rdr.active ? rdr.snr_db[0] : 0.0f;
                g_st.radar_motion = rdr.snr_ratio; /* legacy IPC: linear SNR ratio */
                g_st.radar_target_active = rdr.active;
                g_st.radar_peak_bin = rdr.active ? rdr.bins[0] : 0U;
                g_st.radar_range_m = rdr.active ? rdr.range_m[0] : 0.0f;
                g_st.radar_speed_mps = rdr.active ? rdr.speed_mps[0] : 0.0f;
                g_st.radar_tgt_count = rdr.count;
                for (uint8_t ti = 0U; ti < 4U; ti++) {
                    g_st.radar_tgt_bin[ti] = (ti < rdr.count) ? rdr.bins[ti] : 0U;
                }
                for (int b = 0; b < 16; b++) {
                    int v = (int)(25.0f + rdr.spectrum_db[b] * 2.5f);
                    if (v < 0) v = 0;
                    if (v > 100) v = 100;
                    g_st.radar_bins[b] = (uint8_t)v;
                    g_st.radar_hist[g_st.radar_hist_head][b] = (uint8_t)v;
                }
                g_st.radar_hist_head = (uint8_t)((g_st.radar_hist_head + 1U) % 24U);
                push_f(g_st.f_rdr_raw, raw_pp);
                push_f(g_st.f_rdr, g_st.radar_snr_db);
                xSemaphoreGive(g_hud_mtx);
            }
            vTaskDelay(pdMS_TO_TICKS(20));
            continue;
        } else if (g_st.radar_stream_ok) {
            if (++no_int_ticks > 100U) {
                no_int_ticks = 0U;
                printf("RADAR WATCHDOG: RE-INIT\r\n");
                g_st.radar_stream_ok = radar_init_live(&g_st);
                if (g_st.radar_stream_ok) {
                    (void)xensiv_bgt60trxx_soft_reset(&bgt60_obj.dev, XENSIV_BGT60TRXX_RESET_FIFO);
                    (void)xensiv_bgt60trxx_start_frame(&bgt60_obj.dev, true);
                    rdr_dsp_reset(rdr_work);
                }
                s_rdr_last_tick = xTaskGetTickCount();
            }
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
}

/* =========================================================================
 * OTHER ONBOARD SENSORS (SHT40, DPS368, BMI270, BMM350, PDM0)
 * ========================================================================= */
static int32_t sign_ext(uint32_t v, uint8_t b) { return (v & (1UL << (b - 1U))) ? (int32_t)(v - (1UL << b)) : (int32_t)v; }
static void sht40_trigger(void) { uint8_t c = 0xFDU; (void)i2c0_write(0x44U, &c, 1U); }
static void sht40_collect(float *tc, float *rh)
{
    uint8_t rx[6] = {0};
    env_valid=i2c0_read_raw(0x44U, rx, 6U);
    if (!env_valid) return;
    *tc = -45.0f + 175.0f * (float)(((uint16_t)rx[0] << 8) | rx[1]) / 65535.0f;
    *rh = -6.0f + 125.0f * (float)(((uint16_t)rx[3] << 8) | rx[4]) / 65535.0f;
    if (*rh < 0.0f) *rh = 0.0f;
    if (*rh > 100.0f) *rh = 100.0f;
}

static void dps368_setup(void)
{
    uint8_t c[18] = {0};
    if (!i2c0_read_reg(0x77U, 0x10U, c, 18U)) return;
    baro_cal.c0  = sign_ext(((uint32_t)c[0] << 4) | (c[1] >> 4), 12);
    baro_cal.c1  = sign_ext((((uint32_t)c[1] & 0x0FU) << 8) | c[2], 12);
    baro_cal.c00 = sign_ext(((uint32_t)c[3] << 12) | ((uint32_t)c[4] << 4) | (c[5] >> 4), 20);
    baro_cal.c10 = sign_ext((((uint32_t)c[5] & 0x0FU) << 16) | ((uint32_t)c[6] << 8) | c[7], 20);
    baro_cal.c01 = sign_ext(((uint32_t)c[8] << 8) | c[9], 16);
    baro_cal.c11 = sign_ext(((uint32_t)c[10] << 8) | c[11], 16);
    baro_cal.c20 = sign_ext(((uint32_t)c[12] << 8) | c[13], 16);
    baro_cal.c21 = sign_ext(((uint32_t)c[14] << 8) | c[15], 16);
    baro_cal.c30 = sign_ext(((uint32_t)c[16] << 8) | c[17], 16);
    uint8_t p[2]={0x06U,0x01U}, t[2]={0x07U,0x80U}, m[2]={0x08U,0x07U};
    (void)i2c0_write(0x77U,p,2U); (void)i2c0_write(0x77U,t,2U); (void)i2c0_write(0x77U,m,2U);
    baro_cal.ready = true;
}

static void read_dps368(float *hpa, float *alt_m)
{
    uint8_t d[6] = {0};
    pressure_valid=baro_cal.ready && i2c0_read_reg(0x77U, 0x00U, d, 6U);
    if (!pressure_valid) return;
    int32_t pr = sign_ext(((uint32_t)d[0] << 16) | ((uint32_t)d[1] << 8) | d[2], 24);
    int32_t tr = sign_ext(((uint32_t)d[3] << 16) | ((uint32_t)d[4] << 8) | d[5], 24);
    float ps = (float)pr / 1572864.0f, ts = (float)tr / 524288.0f;
    float pa = (float)baro_cal.c00 + ps * ((float)baro_cal.c10 + ps * ((float)baro_cal.c20 + ps * (float)baro_cal.c30))
             + ts * (float)baro_cal.c01 + ts * ps * ((float)baro_cal.c11 + ps * (float)baro_cal.c21);
    *hpa = pa / 100.0f;
    *alt_m = 44330.0f * (1.0f - powf(*hpa / 1013.25f, 0.1903f));
}

static BMI2_INTF_RETURN_TYPE bmi_r(uint8_t r, uint8_t *d, uint32_t l, void *p) { return i2c0_read_reg(*(uint8_t *)p, r, d, l) ? BMI2_INTF_RET_SUCCESS : BMI2_E_COM_FAIL; }
static BMI2_INTF_RETURN_TYPE bmi_w(uint8_t r, const uint8_t *d, uint32_t l, void *p) {
    uint8_t b[64]; if (l + 1U > sizeof(b)) return BMI2_E_COM_FAIL; b[0] = r;
    for (uint32_t i = 0U; i < l; i++) b[i + 1U] = d[i];
    return i2c0_write(*(uint8_t *)p, b, l + 1U) ? BMI2_INTF_RET_SUCCESS : BMI2_E_COM_FAIL;
}
static void bmi_d(uint32_t us, void *p) { (void)p; while (us > 1000U) { Cy_SysLib_Delay(1U); us -= 1000U; } if (us) Cy_SysLib_DelayUs((uint16_t)us); }

static int8_t bmi270_step_setup(void)
{
    uint8_t selection = BMI2_STEP_COUNTER;
    int8_t r = bmi270_sensor_enable(&selection, 1U, &bmi_dev);
    if (r != BMI2_OK) return r;

    struct bmi2_sens_config step_cfg;
    memset(&step_cfg, 0, sizeof(step_cfg));
    step_cfg.type = BMI2_STEP_COUNTER;
    r = bmi270_get_sensor_config(&step_cfg, 1U, &bmi_dev);
    if (r == BMI2_OK) {
        /* Polling the output does not require an interrupt pin mapping. */
        step_cfg.cfg.step_counter.watermark_level = 1U;
        step_cfg.cfg.step_counter.reset_counter = 0U;
        r = bmi270_set_sensor_config(&step_cfg, 1U, &bmi_dev);
    }
    return r;
}

static bool bmi270_setup(void)
{
    s_step_supported = false;
    s_bmi_step_ok = false;
    s_bmi_step_count = 0U;
    static const uint8_t addrs[2] = { 0x68U, 0x69U };
    for (uint32_t attempt = 0U; attempt < 3U; attempt++) {
        if (attempt > 0U) {
            i2c0_reset_scb();
            Cy_SysLib_Delay(40U);
        }
        bmi_addr = addrs[attempt == 2U ? 1U : 0U];
        memset(&bmi_dev, 0, sizeof(bmi_dev));
        bmi_dev.intf = BMI2_I2C_INTF;
        bmi_dev.read = bmi_r;
        bmi_dev.write = bmi_w;
        bmi_dev.delay_us = bmi_d;
        bmi_dev.intf_ptr = &bmi_addr;
        bmi_dev.read_write_len = 32U;
        bmi_dev.config_file_ptr = NULL;

        int8_t r = bmi270_init(&bmi_dev);
        if (r != BMI2_OK) {
            printf("BMI270 init attempt %lu (0x%02X) err=%d\r\n",
                   (unsigned long)(attempt + 1U), (unsigned)bmi_addr, (int)r);
            continue;
        }

        /* Explicitly configure ODR, range, bandwidth, and performance mode (matches hardware scaling) */
        struct bmi2_sens_config cfg[2];
        memset(cfg, 0, sizeof(cfg));
        cfg[0].type = BMI2_ACCEL;
        cfg[1].type = BMI2_GYRO;
        r = bmi2_get_sensor_config(cfg, 2U, &bmi_dev);
        if (r == BMI2_OK) {
            cfg[0].cfg.acc.odr = BMI2_ACC_ODR_100HZ;
            cfg[0].cfg.acc.range = BMI2_ACC_RANGE_4G;
            cfg[0].cfg.acc.bwp = BMI2_ACC_OSR4_AVG1;
            cfg[0].cfg.acc.filter_perf = BMI2_PERF_OPT_MODE;
            cfg[1].cfg.gyr.odr = BMI2_GYR_ODR_100HZ;
            cfg[1].cfg.gyr.range = BMI2_GYR_RANGE_2000;
            cfg[1].cfg.gyr.bwp = BMI2_GYR_NORMAL_MODE;
            cfg[1].cfg.gyr.noise_perf = BMI2_POWER_OPT_MODE;
            cfg[1].cfg.gyr.filter_perf = BMI2_PERF_OPT_MODE;
            r = bmi2_set_sensor_config(cfg, 2U, &bmi_dev);
        }
        if (r != BMI2_OK) {
            printf("BMI270 cfg attempt %lu err=%d\r\n", (unsigned long)(attempt + 1U), (int)r);
            continue;
        }
        uint8_t sl[2] = { BMI2_ACCEL, BMI2_GYRO };
        r = bmi2_sensor_enable(sl, 2U, &bmi_dev);
        if (r != BMI2_OK) {
            printf("BMI270 enable attempt %lu err=%d\r\n", (unsigned long)(attempt + 1U), (int)r);
            continue;
        }
        Cy_SysLib_Delay(20U);

        /* Both unit conversions require a confirmed register configuration. */
        if (bmi2_get_sensor_config(cfg, 2U, &bmi_dev) != BMI2_OK ||
            cfg[0].cfg.acc.range != BMI2_ACC_RANGE_4G ||
            cfg[1].cfg.gyr.range != BMI2_GYR_RANGE_2000 ||
            cfg[0].cfg.acc.odr != BMI2_ACC_ODR_100HZ ||
            cfg[1].cfg.gyr.odr != BMI2_GYR_ODR_100HZ) {
            printf("BMI270 range or ODR readback failed\r\n");
            continue;
        }
        {
            int8_t step_r = bmi270_step_setup();
            s_step_supported = (step_r == BMI2_OK);
            if (!s_step_supported) {
                printf("BMI270 step counter unavailable err=%d; IMU continues\r\n", (int)step_r);
            }
        }
        printf("BMI270 LIVE! addr=0x%02X chip=0x%02X lsb_g=%.0f\r\n",
               (unsigned)bmi_addr, (unsigned)bmi_dev.chip_id, (double)s_acc_lsb_per_g);
        return true;
    }
    i2c0_diag_probe();
    return false;
}

static bool bmm350_setup(void)
{
#if defined(COMPONENT_BMM350_I3C)
    static const uint32_t settle_ms[5] = { 15U, 25U, 40U, 60U, 80U };
    cy_stc_sysint_t irq_cfg = { .intrSrc = CYBSP_I3C_CONTROLLER_IRQ, .intrPriority = 3UL };
    (void)Cy_SysInt_Init(&irq_cfg, &aegis_i3c_isr);
    NVIC_EnableIRQ((IRQn_Type)irq_cfg.intrSrc);

    for (uint32_t attempt = 0U; attempt < 5U; attempt++) {
        if (attempt > 0U) {
            Cy_I3C_Disable(CYBSP_I3C_CONTROLLER_HW, &i3c_ctx);
            Cy_I3C_DeInit(CYBSP_I3C_CONTROLLER_HW, &i3c_ctx);
            Cy_SysLib_Delay(settle_ms[attempt]);
        }
        memset(&i3c_ctx, 0, sizeof(i3c_ctx));
        memset(&bmm350_dev, 0, sizeof(bmm350_dev));
        bmm350_i3c_dev = (cy_stc_i3c_device_t){
            .staticAddress = (attempt == 4U) ? MTB_BMM350_ADDRESS_DEFAULT : MTB_BMM350_ADDRESS_SEC
        };

        /* Use slower open-drain SCL on retries to prevent BROADCAST_ADDR_NACK (0x01D6000A) */
        cy_stc_i3c_config_t icfg = CYBSP_I3C_CONTROLLER_config;
        if (attempt >= 1U) icfg.openDrainSclRate = 1000000U;
        if (attempt >= 2U) icfg.i3cSclRate = 4000000U;

        if (Cy_I3C_Init(CYBSP_I3C_CONTROLLER_HW, &icfg, &i3c_ctx) != CY_I3C_SUCCESS) {
            printf("BMM350 I3C_Init fail attempt=%lu\r\n", (unsigned long)(attempt + 1U));
            continue;
        }
        Cy_I3C_Enable(CYBSP_I3C_CONTROLLER_HW, &i3c_ctx);
        Cy_SysLib_Delay(settle_ms[attempt]);

        cy_rslt_t r = mtb_bmm350_init_i3c(&bmm350_dev, CYBSP_I3C_CONTROLLER_HW, &i3c_ctx, &bmm350_i3c_dev);
        if (r == CY_RSLT_SUCCESS) {
            s_bmm_err_streak = 0U;
            printf("BMM350 LIVE! attempt=%lu dyn=0x%02X\r\n",
                   (unsigned long)(attempt + 1U), (unsigned)bmm350_i3c_dev.dynamicAddress);
            return true;
        }
        printf("BMM350 init_i3c attempt=%lu failed: 0x%08lX\r\n",
               (unsigned long)(attempt + 1U), (unsigned long)r);
    }
    return false;
#else
    return false;
#endif
}

static bool s_path_reset_req;
static k_magcal_t s_magcal = {.sx=1, .sy=1};

static void bmm350_poll(hud_state_t *st, float dt)
{
#if defined(COMPONENT_BMM350_I3C)
    if (!st->mag_ok) return;
    mtb_bmm350_data_t d;
    if (mtb_bmm350_read(&bmm350_dev, &d) == CY_RSLT_SUCCESS) {
        static float ref;
        float raw_x = d.sensor_data.x;
        float raw_y = d.sensor_data.y;
        float raw_z = d.sensor_data.z;
        if (s_magcal.active) {
            int status=km_feed(&s_magcal,raw_x,raw_y,raw_z,st->gz,dt,
                 imu_valid && st->az>0.93f && hypotf(st->ax,st->ay)<0.20f);
            if (status) {
                if (status>0) {
                    ref=0;
                    s_mag_base_init=false;
                    s_path_reset_req=true;
                }
                hud_show_toast(st,status>0 ? "CAL OK / ORIGIN SET" : "CAL REJECTED");
                printf("MAGCAL result=%d turn=%.1f bx=%.2f by=%.2f sx=%.3f sy=%.3f\r\n",
                       status,(double)s_magcal.turn,(double)s_magcal.bx,(double)s_magcal.by,
                       (double)s_magcal.sx,(double)s_magcal.sy);
            }
        }
        float x=(raw_x-s_magcal.bx)*s_magcal.sx;
        float y=(raw_y-s_magcal.by)*s_magcal.sy;
        float total=sqrtf(x*x+y*y+raw_z*raw_z);
        if (isfinite(total)) {
            st->mag_x=x; st->mag_y=y; st->mag_z=raw_z;
            st->mag_tot=total;
            mag_valid=!s_magcal.active && total>=18 && total<=90 &&
                      (!ref || fabsf(total-ref)<=9.0f);
            if (mag_valid) {
                ref=ref ? ref+0.01f*(total-ref) : total;
                /* North seen along -X when facing east. CM55 supplies
                 * tilt compensation. This is only the level fallback. */
                float heading=atan2f(-x,y)*57.2957795f;
                st->heading_deg=heading<0 ? heading+360.0f : heading;
            }
            push_f(st->f_mag[0],x); push_f(st->f_mag[1],y); push_f(st->f_mag[2],raw_z);
            push_f(st->f_mag_tot,total);
        }
        s_bmm_err_streak = 0U;
    } else {
        if (++s_bmm_err_streak >= 10U) {
            st->mag_ok = false;
            mag_valid = false;
            s_bmm_err_streak = 0U;
        }
    }
#else
    (void)st; (void)dt;
#endif
}


static void bmi270_step_poll(uint32_t tick)
{
    if (!g_st.en_imu || !g_st.imu_ok || !s_step_supported) {
        s_bmi_step_ok = false;
        return;
    }
    /* Five reads per second are sufficient for odometry and reduce I2C load. */
    if ((tick % 10U) != 0U) return;

    struct bmi2_feat_sensor_data step_data;
    memset(&step_data, 0, sizeof(step_data));
    step_data.type = BMI2_STEP_COUNTER;
    int8_t r = bmi270_get_feature_data(&step_data, 1U, &bmi_dev);
    if (r == BMI2_OK) {
        s_bmi_step_count = step_data.sens_data.step_counter_output;
        s_bmi_step_ok = true;
    } else {
        s_bmi_step_ok = false;
    }
}

static uint32_t s_prev_path_seq  = 0U;
static uint32_t s_prev_anom_seq  = 0U;


static bool stream_sensors_to_cm55(const hud_state_t *st, float dt_s, bool reset_path)
{
    aegis_tts_ipc_t *ipc = AEGIS_TTS_IPC;
    if (ipc->magic != AEGIS_TTS_MAGIC) return false;
    uint32_t wr = ipc->sens_wr_idx;
    if ((wr - ipc->sens_rd_idx) >= AEGIS_SENS_RING_LEN) return false;
    uint32_t slot = wr & (AEGIS_SENS_RING_LEN - 1U);
    aegis_sens_sample_t *dst = &ipc->sens_ring[slot];
    dst->ax = st->ax; dst->ay = st->ay; dst->az = st->az;
    dst->gx = st->gx; dst->gy = st->gy; dst->gz = st->gz;
    dst->mag_x = st->mag_x; dst->mag_y = st->mag_y; dst->mag_z = st->mag_z;
    dst->heading_deg = st->heading_deg;
    dst->temp_c = st->temp_c; dst->hum_pct = st->hum_pct; dst->press_hpa = st->press_hpa;
    dst->radar_motion = st->radar_motion;
    bool acoustic=st->en_mic && !ipc->va_mute;
    dst->mic_l=acoustic ? st->mic_l : 0;
    dst->mic_r=acoustic ? st->mic_r : 0;
    dst->dt_s = dt_s;
    dst->imu_ok = st->en_imu && imu_valid ? 1U : 0U;
    dst->mag_ok = st->en_mag && mag_valid ? 1U : 0U;
    /* Transfer a confirmed edge only once, even if this frame is sampled
     * repeatedly. A full IPC ring above leaves the edge pending. */
    uint32_t entry = s_zone_entry;
    dst->radar_event = entry != s_zone_sent && st->anom_en && st->en_radar &&
        st->radar_stream_ok && xTaskGetTickCount() - s_rdr_valid_tick <= pdMS_TO_TICKS(500U);
    s_zone_sent = entry;
    dst->reset_path = reset_path ? 1U : 0U;
    ipc->step_ring[slot].count = s_bmi_step_count;
    ipc->step_ring[slot].valid = (st->en_imu && s_bmi_step_ok) ? 1U : 0U;
    klog_dcache_clean(&ipc->step_ring[slot], sizeof(ipc->step_ring[slot]));
    __DSB();
    ipc->sens_wr_idx = wr + 1U;
    __DSB();
    return true;
}

static void pdm_mics_init(void)
{
    Cy_PDM_PCM_Init(CYBSP_PDM_HW, &CYBSP_PDM_config);
    Cy_PDM_PCM_Channel_Init(CYBSP_PDM_HW, &channel_2_config, 2U);
    Cy_PDM_PCM_Channel_Init(CYBSP_PDM_HW, &channel_3_config, 3U);
    Cy_PDM_PCM_Channel_ClearInterrupt(CYBSP_PDM_HW, 2U, CY_PDM_PCM_INTR_RX_TRIGGER | CY_PDM_PCM_INTR_RX_OVERFLOW);
    Cy_PDM_PCM_Channel_SetInterruptMask(CYBSP_PDM_HW, 2U, CY_PDM_PCM_INTR_RX_TRIGGER | CY_PDM_PCM_INTR_RX_OVERFLOW);
    {
        cy_stc_sysint_t pdm_intr_cfg = { .intrSrc = CYBSP_PDM_CHANNEL_2_IRQ, .intrPriority = 2UL };
        (void)Cy_SysInt_Init(&pdm_intr_cfg, &pdm_ch2_isr);
        NVIC_EnableIRQ(CYBSP_PDM_CHANNEL_2_IRQ);
    }
    Cy_PDM_PCM_Channel_Enable(CYBSP_PDM_HW, 2U); Cy_PDM_PCM_Channel_Enable(CYBSP_PDM_HW, 3U);
    Cy_PDM_PCM_Activate_Channel(CYBSP_PDM_HW, 2U); Cy_PDM_PCM_Activate_Channel(CYBSP_PDM_HW, 3U);
}

static const int16_t k_dft_cos_q15[11][64] = {
    {32767,31163,26509,19260,10126,0,-10126,-19260,-26509,-31163,-32767,-31163,-26509,-19260,-10126,0,10126,19260,26509,31163,32767,31163,26509,19260,10126,0,-10126,-19260,-26509,-31163,-32767,-31163,-26509,-19260,-10126,0,10126,19260,26509,31163,32767,31163,26509,19260,10126,0,-10126,-19260,-26509,-31163,-32767,-31163,-26509,-19260,-10126,0,10126,19260,26509,31163,32767,31163,26509,19260},
    {32767,28269,16011,-643,-17121,-28898,-32742,-27597,-14876,1929,18204,29482,32666,26882,13718,-3212,-19260,-30021,-32540,-26126,-12539,4489,20286,30513,32364,25329,11341,-5760,-21280,-30958,-32137,-24494,-10126,7022,22242,31356,31862,23620,8894,-8273,-23170,-31705,-31537,-22710,-7649,9512,24062,32006,31163,21766,6393,-10735,-24916,-32257,-30742,-20787,-5126,11943,25732,32458,30273,19777,3851,-13131},
    {32767,24062,2571,-20286,-32364,-27245,-7649,16011,31163,29757,12539,-11341,-29196,-31537,-17121,6393,26509,32540,21280,-1286,-23170,-32742,-24916,-3851,19260,32137,27938,8894,-14876,-30742,-30273,-13718,10126,28589,31862,18204,-5126,-25732,-32666,-22242,0,22242,32666,25732,5126,-18204,-31862,-28589,-10126,13718,30273,30742,14876,-8894,-27938,-32137,-19260,3851,24916,32742,23170,1286,-21280,-32540},
    {32767,18736,-11341,-31705,-24916,3212,28589,29482,5126,-23620,-32137,-13131,17121,32710,20286,-9512,-31163,-26126,1286,27597,30273,7022,-22242,-32458,-14876,15446,32540,21766,-7649,-30513,-27245,-643,26509,30958,8894,-20787,-32666,-16569,13718,32257,23170,-5760,-29757,-28269,-2571,25329,31537,10735,-19260,-32761,-18204,11943,31862,24494,-3851,-28898,-29196,-4489,24062,32006,12539,-17666,-32742,-19777},
    {32767,12539,-23170,-30273,0,30273,23170,-12539,-32767,-12539,23170,30273,0,-30273,-23170,12539,32767,12539,-23170,-30273,0,30273,23170,-12539,-32767,-12539,23170,30273,0,-30273,-23170,12539,32767,12539,-23170,-30273,0,30273,23170,-12539,-32767,-12539,23170,30273,0,-30273,-23170,12539,32767,12539,-23170,-30273,0,30273,23170,-12539,-32767,-12539,23170,30273,0,-30273,-23170,12539},
    {32767,5760,-30742,-16569,24916,25329,-16011,-30958,5126,32761,6393,-30513,-17121,24494,25732,-15446,-31163,4489,32742,7022,-30273,-17666,24062,26126,-14876,-31356,3851,32710,7649,-30021,-18204,23620,26509,-14300,-31537,3212,32666,8273,-29757,-18736,23170,26882,-13718,-31705,2571,32609,8894,-29482,-19260,22710,27245,-13131,-31862,1929,32540,9512,-29196,-19777,22242,27597,-12539,-32006,1286,32458},
    {32767,-1286,-32666,3851,32364,-6393,-31862,8894,31163,-11341,-30273,13718,29196,-16011,-27938,18204,26509,-20286,-24916,22242,23170,-24062,-21280,25732,19260,-27245,-17121,28589,14876,-29757,-12539,30742,10126,-31537,-7649,32137,5126,-32540,-2571,32742,0,-32742,2571,32540,-5126,-32137,7649,31537,-10126,-30742,12539,29757,-14876,-28589,17121,27245,-19260,-25732,21280,24062,-23170,-22242,24916,20286},
    {32767,-8273,-28589,22710,17121,-31356,-1286,32006,-14876,-24494,27245,10735,-32666,5760,29757,-20787,-19260,30513,3851,-32458,12539,26126,-25732,-13131,32364,-3212,-30742,18736,21280,-29482,-6393,32710,-10126,-27597,24062,15446,-31862,643,31537,-16569,-23170,28269,8894,-32761,7649,28898,-22242,-17666,31163,1929,-32137,14300,24916,-26882,-11341,32609,-5126,-30021,20286,19777,-30273,-4489,32540,-11943},
    {32767,-14876,-19260,32364,-10126,-23170,31163,-5126,-26509,29196,0,-29196,26509,5126,-31163,23170,10126,-32364,19260,14876,-32767,14876,19260,-32364,10126,23170,-31163,5126,26509,-29196,0,29196,-26509,-5126,31163,-23170,-10126,32364,-19260,-14876,32767,-14876,-19260,32364,-10126,-23170,31163,-5126,-26509,29196,0,-29196,26509,5126,-31163,23170,10126,-32364,19260,14876,-32767,14876,19260,-32364},
    {32767,-20787,-6393,28898,-30273,9512,18204,-32609,23170,3212,-27245,31356,-12539,-15446,32137,-25329,0,25329,-32137,15446,12539,-31356,27245,-3212,-23170,32609,-18204,-9512,30273,-28898,6393,20787,-32767,20787,6393,-28898,30273,-9512,-18204,32609,-23170,-3212,27245,-31356,12539,15446,-32137,25329,0,-25329,32137,-15446,-12539,31356,-27245,3212,23170,-32609,18204,9512,-30273,28898,-6393,-20787},
    {32767,-25732,7649,13718,-29196,32137,-21280,1286,19260,-31537,30273,-16011,-5126,24062,-32666,27245,-10126,-11341,27938,-32540,23170,-3851,-17121,30742,-31163,18204,2571,-22242,32364,-28589,12539,8894,-26509,32742,-24916,6393,14876,-29757,31862,-20286,0,20286,-31862,29757,-14876,-6393,24916,-32742,26509,-8894,-12539,28589,-32364,22242,-2571,-18204,31163,-30742,17121,3851,-23170,32540,-27938,11341}
};

static const int16_t k_dft_sin_q15[11][64] = {
    {0,10126,19260,26509,31163,32767,31163,26509,19260,10126,0,-10126,-19260,-26509,-31163,-32767,-31163,-26509,-19260,-10126,0,10126,19260,26509,31163,32767,31163,26509,19260,10126,0,-10126,-19260,-26509,-31163,-32767,-31163,-26509,-19260,-10126,0,10126,19260,26509,31163,32767,31163,26509,19260,10126,0,-10126,-19260,-26509,-31163,-32767,-31163,-26509,-19260,-10126,0,10126,19260,26509},
    {0,16569,28589,32761,27938,15446,-1286,-17666,-29196,-32710,-27245,-14300,2571,18736,29757,32609,26509,13131,-3851,-19777,-30273,-32458,-25732,-11943,5126,20787,30742,32257,24916,10735,-6393,-21766,-31163,-32006,-24062,-9512,7649,22710,31537,31705,23170,8273,-8894,-23620,-31862,-31356,-22242,-7022,10126,24494,32137,30958,21280,5760,-11341,-25329,-32364,-30513,-20286,-4489,12539,26126,32540,30021},
    {0,22242,32666,25732,5126,-18204,-31862,-28589,-10126,13718,30273,30742,14876,-8894,-27938,-32137,-19260,3851,24916,32742,23170,1286,-21280,-32540,-26509,-6393,17121,31537,29196,11341,-12539,-29757,-31163,-16011,7649,27245,32364,20286,-2571,-24062,-32767,-24062,-2571,20286,32364,27245,7649,-16011,-31163,-29757,-12539,11341,29196,31537,17121,-6393,-26509,-32540,-21280,1286,23170,32742,24916,3851},
    {0,26882,30742,8273,-21280,-32609,-16011,14300,32364,22710,-6393,-30021,-27938,-1929,25732,31356,10126,-19777,-32742,-17666,12539,32006,24062,-4489,-29196,-28898,-3851,24494,31862,11943,-18204,-32761,-19260,10735,31537,25329,-2571,-28269,-29757,-5760,23170,32257,13718,-16569,-32666,-20787,8894,30958,26509,-643,-27245,-30513,-7649,21766,32540,15446,-14876,-32458,-22242,7022,30273,27597,1286,-26126},
    {0,30273,23170,-12539,-32767,-12539,23170,30273,0,-30273,-23170,12539,32767,12539,-23170,-30273,0,30273,23170,-12539,-32767,-12539,23170,30273,0,-30273,-23170,12539,32767,12539,-23170,-30273,0,30273,23170,-12539,-32767,-12539,23170,30273,0,-30273,-23170,12539,32767,12539,-23170,-30273,0,30273,23170,-12539,-32767,-12539,23170,30273,0,-30273,-23170,12539,32767,12539,-23170,-30273},
    {0,32257,11341,-28269,-21280,20787,28589,-10735,-32364,-643,32137,11943,-27938,-21766,20286,28898,-10126,-32458,-1286,32006,12539,-27597,-22242,19777,29196,-9512,-32540,-1929,31862,13131,-27245,-22710,19260,29482,-8894,-32609,-2571,31705,13718,-26882,-23170,18736,29757,-8273,-32666,-3212,31537,14300,-26509,-23620,18204,30021,-7649,-32710,-3851,31356,14876,-26126,-24062,17666,30273,-7022,-32742,-4489},
    {0,32742,-2571,-32540,5126,32137,-7649,-31537,10126,30742,-12539,-29757,14876,28589,-17121,-27245,19260,25732,-21280,-24062,23170,22242,-24916,-20286,26509,18204,-27938,-16011,29196,13718,-30273,-11341,31163,8894,-31862,-6393,32364,3851,-32666,-1286,32767,-1286,-32666,3851,32364,-6393,-31862,8894,31163,-11341,-30273,13718,29196,-16011,-27938,18204,26509,-20286,-24916,22242,23170,-24062,-21280,25732},
    {0,31705,-16011,-23620,27938,9512,-32742,7022,29196,-21766,-18204,30958,2571,-32257,13718,25329,-26509,-11943,32540,-4489,-30273,19777,20286,-30021,-5126,32609,-11341,-26882,24916,14300,-32137,1929,31163,-17666,-22242,28898,7649,-32761,8894,28269,-23170,-16569,31537,643,-31862,15446,24062,-27597,-10126,32710,-6393,-29482,21280,18736,-30742,-3212,32364,-13131,-25732,26126,12539,-32458,3851,30513},
    {0,29196,-26509,-5126,31163,-23170,-10126,32364,-19260,-14876,32767,-14876,-19260,32364,-10126,-23170,31163,-5126,-26509,29196,0,-29196,26509,5126,-31163,23170,10126,-32364,19260,14876,-32767,14876,19260,-32364,10126,23170,-31163,5126,26509,-29196,0,29196,-26509,-5126,31163,-23170,-10126,32364,-19260,-14876,32767,-14876,-19260,32364,-10126,-23170,31163,-5126,-26509,29196,0,-29196,26509,5126},
    {0,25329,-32137,15446,12539,-31356,27245,-3212,-23170,32609,-18204,-9512,30273,-28898,6393,20787,-32767,20787,6393,-28898,30273,-9512,-18204,32609,-23170,-3212,27245,-31356,12539,15446,-32137,25329,0,-25329,32137,-15446,-12539,31356,-27245,3212,23170,-32609,18204,9512,-30273,28898,-6393,-20787,32767,-20787,-6393,28898,-30273,9512,18204,-32609,23170,3212,-27245,31356,-12539,-15446,32137,-25329},
    {0,20286,-31862,29757,-14876,-6393,24916,-32742,26509,-8894,-12539,28589,-32364,22242,-2571,-18204,31163,-30742,17121,3851,-23170,32540,-27938,11341,10126,-27245,32666,-24062,5126,16011,-30273,31537,-19260,-1286,21280,-32137,29196,-13718,-7649,25732,-32767,25732,-7649,-13718,29196,-32137,21280,-1286,-19260,31537,-30273,16011,5126,-24062,32666,-27245,10126,11341,-27938,32540,-23170,3851,17121,-30742}
};

static inline uint32_t isqrt64(uint64_t x)
{
    uint64_t res = 0ULL;
    uint64_t bit = 1ULL << 62;
    while (bit > x) bit >>= 2;
    while (bit != 0ULL) {
        if (x >= res + bit) {
            x -= res + bit;
            res = (res >> 1) + bit;
        } else {
            res >>= 1;
        }
        bit >>= 2;
    }
    return (uint32_t)res;
}

static void update_audio_spectrum(hud_state_t *st)
{
    int32_t pcm[64] = {0}, mean = 0;
    const int n = 64;
    for (int i = 0; i < 64; i++) {
        pcm[i] = (int32_t)s_pdm_latest[i];
        mean += pcm[i];
    }
    mean /= 64;

    uint32_t ac_l = 0U;
    for (int i = 0; i < n; i++) {
        pcm[i] -= mean;
        uint32_t av = (uint32_t)((pcm[i] < 0) ? -pcm[i] : pcm[i]);
        if (av > ac_l) ac_l = av;
    }
    st->mic_l = ac_l; st->mic_r = s_pdm_latest_r;
    uint32_t ac_eff = (ac_l > 80U) ? (ac_l - 80U) : 0U;
    uint8_t p = (uint8_t)(ac_eff / 140U);
    st->audio_pulse = (p > 10U) ? 10U : p;
    push_f(st->f_mic[0], (float)st->mic_l);
    push_f(st->f_mic[1], (float)st->mic_r);

    for (int z = 0; z < 7; z++)
        for (int x = 0; x < 13; x++) st->audio_mesh[x][z] = st->audio_mesh[x][z + 1];

    st->audio_mesh[0][7] = 0U; st->audio_mesh[12][7] = 0U;
    for (int b = 0; b < 11; b++) {
        int32_t re_s = 0, im_s = 0;
        const int16_t *ck = k_dft_cos_q15[b];
        const int16_t *sk = k_dft_sin_q15[b];
        for (int i = 0; i < n; i++) {
            int32_t s = pcm[i];
            re_s += (s * (int32_t)ck[i]) >> 7;
            im_s -= (s * (int32_t)sk[i]) >> 7;
        }
        uint64_t mag_sq = (uint64_t)((int64_t)re_s * re_s) + (uint64_t)((int64_t)im_s * im_s);
        uint32_t mag = isqrt64(mag_sq);
        uint32_t h = (mag > 120000U) ? ((mag - 120000U) / 260000U) : 0U;
        if (h > 13U) h = 13U;
        st->audio_mesh[b + 1][7] = (uint8_t)h;
    }
}

/* =========================================================================
 * SDIO + WI-FI INIT & SCANNER TASK
 * ========================================================================= */
static void sdio_interrupt_handler(void)      { mtb_hal_sdio_process_interrupt(&sdio_instance); }
static void host_wake_interrupt_handler(void) { mtb_hal_gpio_process_interrupt(&wcm_config.wifi_host_wake_pin); }

static cy_rslt_t app_sdio_init(void)
{
    mtb_hal_sdio_cfg_t sdio_hal_cfg;
    cy_stc_sysint_t sdio_intr_cfg      = { .intrSrc = CYBSP_WIFI_SDIO_IRQ,      .intrPriority = 3UL };
    cy_stc_sysint_t host_wake_intr_cfg = { .intrSrc = CYBSP_WIFI_HOST_WAKE_IRQ, .intrPriority = 4UL };

    if (Cy_SysInt_Init(&sdio_intr_cfg, sdio_interrupt_handler) != CY_SYSINT_SUCCESS) return CY_RSLT_TYPE_ERROR;
    NVIC_EnableIRQ(CYBSP_WIFI_SDIO_IRQ);

    cy_rslt_t res = mtb_hal_sdio_setup(&sdio_instance, &CYBSP_WIFI_SDIO_sdio_hal_config, NULL, &sdhc_host_context);
    if (res != CY_RSLT_SUCCESS) return res;

    Cy_SD_Host_Enable(CYBSP_WIFI_SDIO_HW);
    Cy_SD_Host_Init(CYBSP_WIFI_SDIO_HW, CYBSP_WIFI_SDIO_sdio_hal_config.host_config, &sdhc_host_context);
    Cy_SD_Host_SetHostBusWidth(CYBSP_WIFI_SDIO_HW, CY_SD_HOST_BUS_WIDTH_4_BIT);
    sdio_hal_cfg.frequencyhal_hz = 25000000UL;
    sdio_hal_cfg.block_size      = 64U;
    mtb_hal_sdio_configure(&sdio_instance, &sdio_hal_cfg);

    mtb_hal_gpio_setup(&wcm_config.wifi_wl_pin,        CYBSP_WIFI_WL_REG_ON_PORT_NUM,  CYBSP_WIFI_WL_REG_ON_PIN);
    mtb_hal_gpio_setup(&wcm_config.wifi_host_wake_pin, CYBSP_WIFI_HOST_WAKE_PORT_NUM, CYBSP_WIFI_HOST_WAKE_PIN);

    if (Cy_SysInt_Init(&host_wake_intr_cfg, host_wake_interrupt_handler) != CY_SYSINT_SUCCESS) return CY_RSLT_TYPE_ERROR;
    NVIC_EnableIRQ(CYBSP_WIFI_HOST_WAKE_IRQ);
    return CY_RSLT_SUCCESS;
}

#include "kepler_survey.h"
static volatile bool wifi_scan_done = false;
static int16_t s_best_rssi = -100;
static uint8_t s_ap_cnt = 0U;
static wifi_ap_info_t s_aps[3];

static void wifi_scan_cb(cy_wcm_scan_result_t *res, void *user, cy_wcm_scan_status_t status)
{
    (void)user;
    if (status == CY_WCM_SCAN_COMPLETE || res == NULL) { wifi_scan_done = true; return; }
    if (res->signal_strength>=0 || res->signal_strength<=-100) return;
    if (memcmp(res->BSSID,kh_scanning,6)==0 && res->signal_strength>kh_best)
        kh_best=res->signal_strength;
    if (res->SSID[0]=='\0') return;
    if (res->signal_strength>s_best_rssi) s_best_rssi=res->signal_strength;
    unsigned i=0;
    while (i<s_ap_cnt && memcmp(s_aps[i].mac,res->BSSID,6)) ++i;
    if (i==3) {
        if (res->signal_strength<=s_aps[2].rssi) return;
        i=2;
    } else if (i==s_ap_cnt) ++s_ap_cnt;
    else if (res->signal_strength<=s_aps[i].rssi) return;
    while (i && res->signal_strength>s_aps[i-1].rssi) {
        s_aps[i]=s_aps[i-1]; --i;
    }
    memcpy(s_aps[i].mac,res->BSSID,6);
    snprintf(s_aps[i].ssid,20U,"%.19s",(const char *)res->SSID);
    s_aps[i].rssi=res->signal_strength;
}

static void task_wifi(void *arg)
{
    (void)arg;
    cy_rslt_t res = app_sdio_init();
    if (res == CY_RSLT_SUCCESS) {
        wcm_config.interface = CY_WCM_INTERFACE_TYPE_STA;
        wcm_config.wifi_interface_instance = &sdio_instance;
        res = cy_wcm_init(&wcm_config);
        printf("WIFI WCM_INIT: 0x%08lX\r\n", (unsigned long)res);
    }
    if (res != CY_RSLT_SUCCESS) {
        printf("WIFI INIT FAILED: 0x%08lX\r\n", (unsigned long)res);
        if (xSemaphoreTake(g_hud_mtx, pdMS_TO_TICKS(50)) == pdTRUE) {
            g_st.wifi_init_ok = false;
            snprintf(g_st.wifi_status, sizeof(g_st.wifi_status), "COULD NOT INITIALIZE");
            xSemaphoreGive(g_hud_mtx);
        }
        wifi_boot_done = true;
        vTaskDelete(NULL);
        return;
    }

    if (xSemaphoreTake(g_hud_mtx, pdMS_TO_TICKS(50)) == pdTRUE) {
        g_st.wifi_init_ok = true;
        snprintf(g_st.wifi_status, sizeof(g_st.wifi_status), "WIFI INIT OK / SCAN");
        xSemaphoreGive(g_hud_mtx);
    }
    wifi_boot_done = true;

    for (;;) {
        if (!g_st.en_wifi) { vTaskDelay(pdMS_TO_TICKS(1000)); continue; }
        (void)kh_new_scan();
        s_best_rssi = -100; s_ap_cnt = 0U; wifi_scan_done = false;
        if (cy_wcm_start_scan(wifi_scan_cb, NULL, NULL) == CY_RSLT_SUCCESS) {
            for (int t = 0; t < 40 && !wifi_scan_done; t++) vTaskDelay(pdMS_TO_TICKS(100));
            if (!wifi_scan_done) {
                (void)cy_wcm_stop_scan();
                vTaskDelay(pdMS_TO_TICKS(1000));
                continue;
            }
            kh_publish();
            if (xSemaphoreTake(g_hud_mtx, pdMS_TO_TICKS(50)) == pdTRUE) {
                g_st.wifi_best_rssi = s_best_rssi;
                g_st.wifi_ap_count = s_ap_cnt;
                memcpy(g_st.wifi_aps, s_aps, sizeof(s_aps));
                push_f(g_st.f_wifi, (float)s_best_rssi);
                xSemaphoreGive(g_hud_mtx);
            }
        }
        for (unsigned t=0;t<60;++t) {
            vTaskDelay(pdMS_TO_TICKS(100));
            if (kh_fast && t>=3) break;
        }
    }
}

/* =========================================================================
 * BLE PROXIMITY SCANNER (CYW55513 + WICED_BLE BTSTACK)
 * ========================================================================= */
static volatile bool ble_boot_done = false;
static uint8_t ble_dev_name_cfg[] = "KEPLER-E84";

static const wiced_bt_cfg_ble_scan_settings_t aegis_ble_scan_cfg = {
    .scan_mode = BTM_BLE_SCAN_MODE_PASSIVE,
    .high_duty_scan_interval = WICED_BT_CFG_DEFAULT_HIGH_DUTY_SCAN_INTERVAL,
    .high_duty_scan_window = WICED_BT_CFG_DEFAULT_HIGH_DUTY_SCAN_WINDOW,
    .high_duty_scan_duration = 0,
    .low_duty_scan_interval = WICED_BT_CFG_DEFAULT_LOW_DUTY_SCAN_INTERVAL,
    .low_duty_scan_window = WICED_BT_CFG_DEFAULT_LOW_DUTY_SCAN_WINDOW,
    .low_duty_scan_duration = 0,
    .high_duty_conn_scan_interval = WICED_BT_CFG_DEFAULT_HIGH_DUTY_CONN_SCAN_INTERVAL,
    .high_duty_conn_scan_window = WICED_BT_CFG_DEFAULT_HIGH_DUTY_CONN_SCAN_WINDOW,
    .high_duty_conn_duration = 30,
    .low_duty_conn_scan_interval = WICED_BT_CFG_DEFAULT_LOW_DUTY_CONN_SCAN_INTERVAL,
    .low_duty_conn_scan_window = WICED_BT_CFG_DEFAULT_LOW_DUTY_CONN_SCAN_WINDOW,
    .low_duty_conn_duration = 30,
    .conn_min_interval = WICED_BT_CFG_DEFAULT_CONN_MIN_INTERVAL,
    .conn_max_interval = WICED_BT_CFG_DEFAULT_CONN_MAX_INTERVAL,
    .conn_latency = WICED_BT_CFG_DEFAULT_CONN_LATENCY,
    .conn_supervision_timeout = WICED_BT_CFG_DEFAULT_CONN_SUPERVISION_TIMEOUT
};

static const wiced_bt_cfg_ble_advert_settings_t aegis_ble_adv_cfg = {
    .channel_map = BTM_BLE_ADVERT_CHNL_37 | BTM_BLE_ADVERT_CHNL_38 | BTM_BLE_ADVERT_CHNL_39,
    .high_duty_min_interval = WICED_BT_CFG_DEFAULT_HIGH_DUTY_ADV_MIN_INTERVAL,
    .high_duty_max_interval = WICED_BT_CFG_DEFAULT_HIGH_DUTY_ADV_MAX_INTERVAL,
    .high_duty_duration = 30,
    .low_duty_min_interval = WICED_BT_CFG_DEFAULT_LOW_DUTY_ADV_MIN_INTERVAL,
    .low_duty_max_interval = WICED_BT_CFG_DEFAULT_LOW_DUTY_ADV_MAX_INTERVAL,
    .low_duty_duration = 60,
    .high_duty_directed_min_interval = WICED_BT_CFG_DEFAULT_HIGH_DUTY_DIRECTED_ADV_MIN_INTERVAL,
    .high_duty_directed_max_interval = WICED_BT_CFG_DEFAULT_HIGH_DUTY_DIRECTED_ADV_MAX_INTERVAL,
    .low_duty_directed_min_interval = WICED_BT_CFG_DEFAULT_LOW_DUTY_DIRECTED_ADV_MIN_INTERVAL,
    .low_duty_directed_max_interval = WICED_BT_CFG_DEFAULT_LOW_DUTY_DIRECTED_ADV_MAX_INTERVAL,
    .low_duty_directed_duration = 30,
    .high_duty_nonconn_min_interval = WICED_BT_CFG_DEFAULT_HIGH_DUTY_NONCONN_ADV_MIN_INTERVAL,
    .high_duty_nonconn_max_interval = WICED_BT_CFG_DEFAULT_HIGH_DUTY_NONCONN_ADV_MAX_INTERVAL,
    .high_duty_nonconn_duration = 30,
    .low_duty_nonconn_min_interval = WICED_BT_CFG_DEFAULT_LOW_DUTY_NONCONN_ADV_MIN_INTERVAL,
    .low_duty_nonconn_max_interval = WICED_BT_CFG_DEFAULT_LOW_DUTY_NONCONN_ADV_MAX_INTERVAL,
    .low_duty_nonconn_duration = 0
};

static const wiced_bt_cfg_ble_t aegis_ble_cfg = {
    .ble_max_simultaneous_links = 1,
    .ble_max_rx_pdu_size = 512,
    .appearance = 0,
    .rpa_refresh_timeout = 900,
    .host_addr_resolution_db_size = 8,
    .p_ble_scan_cfg = &aegis_ble_scan_cfg,
    .p_ble_advert_cfg = &aegis_ble_adv_cfg,
    .default_ble_power_level = 0
};

static const wiced_bt_cfg_gatt_t aegis_gatt_cfg = {
    .max_db_service_modules = 1,
    .max_eatt_bearers = 0
};

static const wiced_bt_cfg_l2cap_application_t aegis_l2cap_cfg = {
    .max_app_l2cap_psms = 0,
    .max_app_l2cap_channels = 0,
    .max_app_l2cap_le_fixed_channels = 0,
    .max_app_l2cap_br_edr_ertm_chnls = 0,
    .max_app_l2cap_br_edr_ertm_tx_win = 0
};

static const wiced_bt_cfg_settings_t aegis_bt_cfg_settings = {
    .device_name = ble_dev_name_cfg,
    .security_required = BTM_SEC_BEST_EFFORT,
    .p_br_cfg = NULL,
    .p_ble_cfg = &aegis_ble_cfg,
    .p_gatt_cfg = &aegis_gatt_cfg,
    .p_isoc_cfg = NULL,
    .p_l2cap_app_cfg = &aegis_l2cap_cfg
};

static float ble_rssi_to_dist(int16_t rssi)
{
    float d = powf(10.0f, (-59.0f - (float)rssi) / 22.0f);
    if (d < 0.1f) d = 0.1f;
    if (d > 99.9f) d = 99.9f;
    return d;
}

static void aegis_ble_scan_cback(wiced_bt_ble_scan_results_t *p_res, uint8_t *p_adv_data)
{
    if (!p_res) return;
    char dname[20];
    snprintf(dname, sizeof(dname), "%02X:%02X:%02X:%02X:%02X:%02X",
             p_res->remote_bd_addr[0], p_res->remote_bd_addr[1], p_res->remote_bd_addr[2],
             p_res->remote_bd_addr[3], p_res->remote_bd_addr[4], p_res->remote_bd_addr[5]);

    if (p_adv_data) {
        uint8_t idx = 0U;
        while (idx < 31U && p_adv_data[idx] != 0U) {
            uint8_t len = p_adv_data[idx];
            if (len < 2U || (idx + 1U + len) > 31U) break;
            uint8_t ad_type = p_adv_data[idx + 1U];
            if (ad_type == 0x09U || ad_type == 0x08U) {
                uint8_t nlen = len - 1U;
                if (nlen > 19U) nlen = 19U;
                memcpy(dname, &p_adv_data[idx + 2U], nlen);
                dname[nlen] = '\0';
                break;
            }
            idx = (uint8_t)(idx + 1U + len);
        }
    }

    int16_t rssi = (int16_t)p_res->rssi;
    if (rssi > 0 || rssi < -110) return;
    if (g_st.en_ble) { ble_signal=rssi; ble_seen=g_st.uptime_sec; ble_recent=true; }

    if (xSemaphoreTake(g_hud_mtx, pdMS_TO_TICKS(5)) == pdTRUE) {
        if (rssi > g_st.ble_best_rssi) {
            g_st.ble_best_rssi = rssi;
        }
        bool updated = false;
        for (uint8_t i = 0U; i < g_st.ble_dev_count && i < 3U; i++) {
            if (strncmp(g_st.ble_devs[i].name, dname, 19U) == 0) {
                g_st.ble_devs[i].rssi = rssi;
                updated = true;
                break;
            }
        }
        if (!updated) {
            if (g_st.ble_dev_count < 3U) {
                uint8_t slot = g_st.ble_dev_count++;
                snprintf(g_st.ble_devs[slot].name, 20U, "%.19s", dname);
                g_st.ble_devs[slot].rssi = rssi;
            } else {
                uint8_t weakest = 0U;
                for (uint8_t i = 1U; i < 3U; i++) {
                    if (g_st.ble_devs[i].rssi < g_st.ble_devs[weakest].rssi) weakest = i;
                }
                if (rssi > g_st.ble_devs[weakest].rssi) {
                    snprintf(g_st.ble_devs[weakest].name, 20U, "%.19s", dname);
                    g_st.ble_devs[weakest].rssi = rssi;
                }
            }
        }
        xSemaphoreGive(g_hud_mtx);
    }
}

static wiced_result_t aegis_bt_mgmt_cback(wiced_bt_management_evt_t event, wiced_bt_management_evt_data_t *p_event_data)
{
    (void)p_event_data;
    if (event == BTM_ENABLED_EVT) {
        wiced_result_t sr = wiced_bt_ble_scan(BTM_BLE_SCAN_TYPE_LOW_DUTY, WICED_TRUE, aegis_ble_scan_cback);
        if (xSemaphoreTake(g_hud_mtx, pdMS_TO_TICKS(50)) == pdTRUE) {
            g_st.ble_init_ok = (sr == WICED_BT_SUCCESS || sr == WICED_BT_PENDING);
            snprintf(g_st.ble_status, sizeof(g_st.ble_status),
                     g_st.ble_init_ok ? "BLE SCAN ACTIVE" : "BLE SCAN ERR");
            xSemaphoreGive(g_hud_mtx);
        }
        printf("BLE STACK ENABLED (scan=0x%X)\r\n", (unsigned)sr);
        ble_boot_done = true;
    }
    return WICED_BT_SUCCESS;
}

static void ble_init_live(void)
{
    wiced_result_t r = wiced_bt_stack_init(aegis_bt_mgmt_cback, &aegis_bt_cfg_settings);
    if (r != WICED_BT_SUCCESS) {
        printf("BLE STACK INIT ERR: 0x%X\r\n", (unsigned)r);
        g_st.ble_init_ok = false;
        snprintf(g_st.ble_status, sizeof(g_st.ble_status), "BLE ERR 0x%X", (unsigned)r);
        ble_boot_done = true;
    }
}

/* =========================================================================
 * MAIN HUD & SENSOR PROCESSING TASK
 * ========================================================================= */
void vApplicationTickHook(void)
{
    static uint8_t bl_phase = 0U;
    board_io_tick_hook_1ms_pwm();
    if (g_st.screen_off || g_st.bl_pct == 0U) {
        Cy_GPIO_Write(HUD_TFT_BL_PORT, HUD_TFT_BL_PIN, 0U);
    } else if (g_st.bl_pct >= 100U) {
        Cy_GPIO_Write(HUD_TFT_BL_PORT, HUD_TFT_BL_PIN, 1U);
    } else {
        uint8_t duty = (uint8_t)(g_st.bl_pct / 20U);
        if (duty < 1U) duty = 1U;
        if (duty > 4U) duty = 4U;
        Cy_GPIO_Write(HUD_TFT_BL_PORT, HUD_TFT_BL_PIN, (bl_phase < duty) ? 1U : 0U);
    }
    bl_phase = (uint8_t)((bl_phase + 1U) % 5U);
}

static bool radar_task_started;
static bool ensure_radar_stream(void)
{
    if (!g_st.radar_stream_ok) g_st.radar_stream_ok = radar_init_live(&g_st);
    if (g_st.radar_stream_ok && !radar_task_started)
        radar_task_started = (xTaskCreate(task_radar, "RADAR", 1024U, NULL, 2, NULL) == pdPASS);
    return g_st.radar_stream_ok && radar_task_started;
}

static char s_log_tags[5][18];

static void refresh_log_view(hud_state_t *st)
{
    klog_dcache_inval((volatile void *)KLOG_HDR, sizeof(klog_hdr_t));
    if (KLOG_HDR->magic != KLOG_MAGIC) {
        st->incident_count = 0U;
        st->incident_total = 0U;
        st->log_used_s = st->log_used_w = st->log_used_v = st->log_used_y = 0U;
        return;
    }
    uint32_t sc = KLOG_HDR->sens_count,  sh = KLOG_HDR->sens_head;
    uint32_t wc = KLOG_HDR->warn_count,  wh = KLOG_HDR->warn_head;
    uint32_t vc = KLOG_HDR->voice_count, vh = KLOG_HDR->voice_head;
    uint32_t yc = KLOG_HDR->sys_count,   yh = KLOG_HDR->sys_head;
    st->log_used_s = (uint8_t)(((uint64_t)sc * 100ULL) / KLOG_SENS_MAX_RECS);
    st->log_used_w = (uint8_t)(((uint64_t)wc * 100ULL) / KLOG_WARN_MAX_RECS);
    st->log_used_v = (uint8_t)(((uint64_t)vc * 100ULL) / KLOG_VOICE_MAX_RECS);
    st->log_used_y = (uint8_t)(((uint64_t)yc * 100ULL) / KLOG_SYS_MAX_RECS);

    uint8_t tab = (uint8_t)(st->log_tab & 3U);
    uint32_t cnt = (tab == KLOG_SET_WARN) ? wc :
                   (tab == KLOG_SET_VOICE) ? vc :
                   (tab == KLOG_SET_SYS) ? yc : sc;
    uint32_t head = (tab == KLOG_SET_WARN) ? wh :
                    (tab == KLOG_SET_VOICE) ? vh :
                    (tab == KLOG_SET_SYS) ? yh : sh;
    uint32_t cap = (tab == KLOG_SET_WARN) ? KLOG_WARN_MAX_RECS :
                   (tab == KLOG_SET_VOICE) ? KLOG_VOICE_MAX_RECS :
                   (tab == KLOG_SET_SYS) ? KLOG_SYS_MAX_RECS : KLOG_SENS_MAX_RECS;

    st->incident_total = cnt;
    uint32_t vis = (cnt > 250U) ? 250U : cnt;
    st->incident_count = (uint8_t)vis;
    uint8_t max_pg = (vis > 0U) ? (uint8_t)((vis - 1U) / 5U) : 0U;
    if (st->log_page > max_pg) st->log_page = max_pg;

    for (uint32_t i = 0U; i < 5U; i++) {
        uint32_t off = (uint32_t)st->log_page * 5U + i;
        if (off >= vis) {
            s_log_tags[i][0] = '\0';
            st->log_rows[i].tag = s_log_tags[i];
            st->log_rows[i].time = 0U;
            st->log_rows[i].hits = 0U;
            st->log_rows[i].peak = 0U;
            continue;
        }
        uint32_t idx = (head + cap - 1U - off) % cap;
        if (tab == KLOG_SET_SENS) {
            volatile klog_sens_rec_t *r = &KLOG_SENS[idx];
            klog_dcache_inval((volatile void *)r, sizeof(klog_sens_rec_t));
            snprintf(s_log_tags[i], sizeof(s_log_tags[i]), "T%.0f A%.2f R%.0f",
                     (double)r->temp_c, (double)sqrtf(r->ax * r->ax + r->ay * r->ay + r->az * r->az),
                     (double)r->radar_motion);
            st->log_rows[i].tag = s_log_tags[i];
            st->log_rows[i].time = r->seq;
            st->log_rows[i].hits = r->ml_conf_pct;
            st->log_rows[i].peak = r->anom_score;
        } else {
            volatile klog_evt_rec_t *e = (tab == KLOG_SET_WARN) ? &KLOG_WARN[idx] :
                                         (tab == KLOG_SET_VOICE) ? &KLOG_VOICE[idx] : &KLOG_SYS[idx];
            klog_dcache_inval((volatile void *)e, sizeof(klog_evt_rec_t));
            memcpy(s_log_tags[i], (const void *)e->text, 17U);
            s_log_tags[i][17] = '\0';
            st->log_rows[i].tag = s_log_tags[i];
            st->log_rows[i].time = e->uptime_ms / 1000U;
            st->log_rows[i].hits = e->hits;
            st->log_rows[i].peak = e->score;
        }
    }
    st->log_revision++;
}

static void dump_ext_log_summary(void)
{
    klog_dcache_inval((volatile void *)KLOG_HDR, sizeof(klog_hdr_t));
    if (KLOG_HDR->magic != KLOG_MAGIC) {
        printf("EXT_LOG: NOT INITIALIZED (magic=0x%08lX)\r\n", (unsigned long)KLOG_HDR->magic);
        return;
    }
    uint32_t sc = KLOG_HDR->sens_count,  wc = KLOG_HDR->warn_count;
    uint32_t vc = KLOG_HDR->voice_count, yc = KLOG_HDR->sys_count;
    uint32_t sp = (uint32_t)(((uint64_t)sc * 100ULL) / KLOG_SENS_MAX_RECS);
    uint32_t wp = (uint32_t)(((uint64_t)wc * 100ULL) / KLOG_WARN_MAX_RECS);
    uint32_t vp = (uint32_t)(((uint64_t)vc * 100ULL) / KLOG_VOICE_MAX_RECS);
    uint32_t yp = (uint32_t)(((uint64_t)yc * 100ULL) / KLOG_SYS_MAX_RECS);
    printf("EXT_LOG [S70KS 8MB STAGE -> S25HS512T 48MB MAP 60/40]:\r\n");
    printf("  SENS (60%%)=%lu/%lu (%lu%%, seq=%lu, prn=%lu) | WARN (20%%)=%lu/%lu (%lu%%, seq=%lu, prn=%lu)\r\n",
           (unsigned long)sc, (unsigned long)KLOG_SENS_MAX_RECS, (unsigned long)sp,
           (unsigned long)KLOG_HDR->sens_seq, (unsigned long)KLOG_HDR->sens_prunes,
           (unsigned long)wc, (unsigned long)KLOG_WARN_MAX_RECS, (unsigned long)wp,
           (unsigned long)KLOG_HDR->warn_seq, (unsigned long)KLOG_HDR->warn_prunes);
    printf("  VOICE(12%%)=%lu/%lu (%lu%%, seq=%lu, prn=%lu) | SYS   (8%%)=%lu/%lu (%lu%%, seq=%lu)\r\n",
           (unsigned long)vc, (unsigned long)KLOG_VOICE_MAX_RECS, (unsigned long)vp,
           (unsigned long)KLOG_HDR->voice_seq, (unsigned long)KLOG_HDR->voice_prunes,
           (unsigned long)yc, (unsigned long)KLOG_SYS_MAX_RECS, (unsigned long)yp,
           (unsigned long)KLOG_HDR->sys_seq);
}

static void dump_ext_sensor_history(uint32_t limit)
{
    static const char * const ml_n[4] = { "UNL", "DRONE", "SAFE", "WATER" };
    klog_dcache_inval((volatile void *)KLOG_HDR, sizeof(klog_hdr_t));
    if (KLOG_HDR->magic != KLOG_MAGIC) {
        printf("EXT_SENS: NOT INITIALIZED\r\n");
        return;
    }
    uint32_t cnt = KLOG_HDR->sens_count;
    uint32_t head = KLOG_HDR->sens_head;
    if (cnt == 0U) { printf("EXT_SENS: EMPTY (0/%lu)\r\n", (unsigned long)KLOG_SENS_MAX_RECS); return; }
    uint32_t n = (cnt < limit) ? cnt : limit;
    printf("EXT_SENS (latest %lu of %lu, cap=%lu [60%%]): seq,ax,ay,az,gx,gy,gz,mx,my,mz,T,P,RDR_SNR,micL,micR,ml,conf,score,flags\r\n",
           (unsigned long)n, (unsigned long)cnt, (unsigned long)KLOG_SENS_MAX_RECS);
    for (uint32_t i = 0U; i < n; i++) {
        uint32_t idx = (head + KLOG_SENS_MAX_RECS - 1U - i) % KLOG_SENS_MAX_RECS;
        volatile klog_sens_rec_t *r = &KLOG_SENS[idx];
        klog_dcache_inval((volatile void *)r, sizeof(klog_sens_rec_t));
        printf("%lu,%.2f,%.2f,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f,%.2f,%.1f,%.0f,%.0f,%s,%u,%u,0x%02X\r\n",
               (unsigned long)r->seq,
               (double)r->ax, (double)r->ay, (double)r->az,
               (double)r->gx, (double)r->gy, (double)r->gz,
               (double)r->mag_x, (double)r->mag_y, (double)r->mag_z,
               (double)r->temp_c, (double)r->press_hpa, (double)r->radar_motion,
               (double)r->mic_l, (double)r->mic_r,
               ml_n[r->ml_class & 3U], (unsigned)r->ml_conf_pct,
               (unsigned)r->anom_score, (unsigned)r->anom_flags);
    }
}

static void dump_ext_evt_history(uint8_t set_id, uint32_t limit)
{
    static const char * const s_n[3] = { "WARN", "VOICE", "SYS" };
    static const char * const t_n[6] = { "NONE", "ANOM", "VA_WW", "VA_CMD", "BOOT", "SYS" };
    static const char * const ml_n[4] = { "UNL", "DRONE", "SAFE", "WATER" };
    if (set_id > KLOG_SET_SYS) return;
    klog_dcache_inval((volatile void *)KLOG_HDR, sizeof(klog_hdr_t));
    if (KLOG_HDR->magic != KLOG_MAGIC) {
        printf("EXT_%s: NOT INITIALIZED\r\n", s_n[set_id]);
        return;
    }
    uint32_t cnt = (set_id == KLOG_SET_WARN) ? KLOG_HDR->warn_count :
                   (set_id == KLOG_SET_VOICE) ? KLOG_HDR->voice_count : KLOG_HDR->sys_count;
    uint32_t head = (set_id == KLOG_SET_WARN) ? KLOG_HDR->warn_head :
                    (set_id == KLOG_SET_VOICE) ? KLOG_HDR->voice_head : KLOG_HDR->sys_head;
    uint32_t cap = (set_id == KLOG_SET_WARN) ? KLOG_WARN_MAX_RECS :
                   (set_id == KLOG_SET_VOICE) ? KLOG_VOICE_MAX_RECS : KLOG_SYS_MAX_RECS;
    volatile klog_evt_rec_t *base = (set_id == KLOG_SET_WARN) ? KLOG_WARN :
                                    (set_id == KLOG_SET_VOICE) ? KLOG_VOICE : KLOG_SYS;
    if (cnt == 0U) { printf("EXT_%s: EMPTY (0/%lu)\r\n", s_n[set_id], (unsigned long)cap); return; }
    uint32_t n = (cnt < limit) ? cnt : limit;
    printf("EXT_%s (latest %lu of %lu, cap=%lu): seq,t_s,type,flags,label,score,hits,ml,conf,v0,v1\r\n",
           s_n[set_id], (unsigned long)n, (unsigned long)cnt, (unsigned long)cap);
    for (uint32_t i = 0U; i < n; i++) {
        uint32_t idx = (head + cap - 1U - i) % cap;
        volatile klog_evt_rec_t *w = &base[idx];
        klog_dcache_inval((volatile void *)w, sizeof(klog_evt_rec_t));
        uint8_t tp = (w->type < 6U) ? w->type : 0U;
        char txt[41];
        memcpy(txt, (const void *)w->text, 40U);
        txt[40] = '\0';
        printf("%lu,%lu,%s,0x%02X,\"%s\",%u,%u,%s,%u,%ld,%ld\r\n",
               (unsigned long)w->seq, (unsigned long)(w->uptime_ms / 1000U), t_n[tp],
               (unsigned)w->flags, txt, (unsigned)w->score, (unsigned)w->hits,
               ml_n[w->ml_class & 3U], (unsigned)w->ml_conf_pct,
               (long)w->val0, (long)w->val1);
    }
}

static void format_va_toast(int32_t intent, uint32_t nvar, int32_t value, char *out, size_t cap)
{
    static const char * const s_tgt[8] = { "RADAR", "AUDIO", "IMU", "ACCEL", "GYRO", "WIFI", "ENV", "BLE" };
    switch (intent) {
        case KEPLER_ASSITANT_INTENT_SystemStatus:      snprintf(out, cap, "CMD: SYSTEM STATUS"); break;
        case KEPLER_ASSITANT_INTENT_target_screen: {
            const char *sn = "SENSOR";
            if (nvar >= 1U) {
                switch (value) {
                    case KEPLER_ASSITANT_VARIABLE_target_radar:        sn = s_tgt[0]; break;
                    case KEPLER_ASSITANT_VARIABLE_target_audio:        sn = s_tgt[1]; break;
                    case KEPLER_ASSITANT_VARIABLE_target_IMU:          sn = s_tgt[2]; break;
                    case KEPLER_ASSITANT_VARIABLE_target_acclerometer: sn = s_tgt[3]; break;
                    case KEPLER_ASSITANT_VARIABLE_target_gyroscope:    sn = s_tgt[4]; break;
                    case KEPLER_ASSITANT_VARIABLE_target_wifi:         sn = s_tgt[5]; break;
                    case KEPLER_ASSITANT_VARIABLE_target_environment:  sn = s_tgt[6]; break;
                    case KEPLER_ASSITANT_VARIABLE_target_bluetooth:    sn = s_tgt[7]; break;
                    case KEPLER_ASSITANT_VARIABLE_target_magnetometer: sn = "MAG/MAP"; break;
                    default: sn = "UNKNOWN"; break;
                }
            }
            snprintf(out, cap, "CMD: OPEN %s", sn);
            break;
        }
        case KEPLER_ASSITANT_INTENT_LastEvent:         snprintf(out, cap, "CMD: LAST ALERT"); break;
        case KEPLER_ASSITANT_INTENT_ThreatReport:      snprintf(out, cap, "CMD: SENSOR REPORT"); break;
        case KEPLER_ASSITANT_INTENT_EventHistory:      snprintf(out, cap, "CMD: OPEN DATA LOG"); break;
        case KEPLER_ASSITANT_INTENT_Environment:       snprintf(out, cap, "CMD: ENVIRONMENT"); break;
        case KEPLER_ASSITANT_INTENT_SensorHealth:      snprintf(out, cap, "CMD: SENSOR HEALTH"); break;
        case KEPLER_ASSITANT_INTENT_FindHome:          snprintf(out, cap, "CMD: FIND HOME"); break;
        case KEPLER_ASSITANT_INTENT_ShowMap:           snprintf(out, cap, "CMD: PATH MAP"); break;
        case KEPLER_ASSITANT_INTENT_DistanceTravelled: snprintf(out, cap, "CMD: DISTANCE %.1fM", (double)g_st.path_dist_m); break;
        case KEPLER_ASSITANT_INTENT_Heading:           snprintf(out, cap, "CMD: HEADING %d", (int)(g_st.home_pose_valid ? g_st.path_yaw_deg : g_st.heading_deg)); break;
        case KEPLER_ASSITANT_INTENT_StealthMode:       snprintf(out, cap, "CMD: SILENT WATCH"); break;
        case KEPLER_ASSITANT_INTENT_GuardianMode:      snprintf(out, cap, "CMD: GUARDIAN 45%%"); break;
        case KEPLER_ASSITANT_INTENT_PowerSave:         snprintf(out, cap, "CMD: POWER SAVE"); break;
        case KEPLER_ASSITANT_INTENT_NormalMode:        snprintf(out, cap, "CMD: NORMAL MODE"); break;
        case KEPLER_ASSITANT_INTENT_lights_on_or_off:
            snprintf(out, cap, "CMD: LIGHTS %s",
                     (nvar >= 1U) ? ((value == KEPLER_ASSITANT_VARIABLE_onoroff_on || value == 0) ? "ON" : "OFF") : "TOGGLE");
            break;
        case KEPLER_ASSITANT_INTENT_volume_percent: {
            int32_t vp = (nvar >= 1U) ? value : (int32_t)g_st.vol_pct;
            if (vp < 10) vp = 10;
            if (vp > 100) vp = 100;
            snprintf(out, cap, "CMD: VOL -> %ld%%", (long)vp);
            break;
        }
        case KEPLER_ASSITANT_INTENT_DisplayOff:        snprintf(out, cap, "CMD: SCREEN OFF"); break;
        case KEPLER_ASSITANT_INTENT_DisplayOn:         snprintf(out, cap, "CMD: SCREEN ON"); break;
        case KEPLER_ASSITANT_INTENT_MainScreen:        snprintf(out, cap, "CMD: HOME SCREEN"); break;
        case KEPLER_ASSITANT_INTENT_Acknowledge:       snprintf(out, cap, "CMD: ACK ALERT"); break;
        case KEPLER_ASSITANT_INTENT_Identity:          snprintf(out, cap, "CMD: IDENTITY"); break;
        case KEPLER_ASSITANT_INTENT_Capabilities:      snprintf(out, cap, "CMD: CAPABILITIES"); break;
        case KEPLER_ASSITANT_INTENT_MissionReport:     snprintf(out, cap, "CMD: FULL REPORT"); break;
        case KEPLER_ASSITANT_INTENT_Repeat:            snprintf(out, cap, "CMD: REPEAT"); break;
        case KEPLER_ASSITANT_INTENT_FindBeacon:        snprintf(out, cap, "CMD: FIND BEACON"); break;
        case KEPLER_ASSITANT_INTENT_SetHome:           snprintf(out, cap, "CMD: HOME SET"); break;
        case KEPLER_ASSITANT_INTENT_ActiveScan:        snprintf(out, cap, "CMD: ACTIVE SCAN"); break;
        default:                                       snprintf(out, cap, "CMD: UNKNOWN"); break;
    }
}

static void set_silent_watch(bool active)
{
    if (s_silent_watch == active) return;
    s_silent_watch = active;
    if (active) {
        s_before_watch.mute = g_st.muted;
        s_before_watch.tactile = g_st.tactile_en;
        s_before_watch.mic = g_st.en_mic;
        s_before_watch.va = g_st.va_en;
        s_before_watch.monitor = g_st.anom_en;
        g_st.muted = true;
        g_st.tactile_en = false;
        g_st.en_mic = g_st.va_en = g_st.anom_en = true;
        s_scan_active_ticks = 0U;
        board_io_set_dark(true);
        interrupt_speech();
        set_flashlight_mode(FL_OFF, false);
        if (!g_st.screen_off) {
            g_st.screen_off = true;
            hud_tft_sleep(true);
        }
        g_st.toast_ticks = 0U;
    } else {
        g_st.muted = s_before_watch.mute;
        g_st.tactile_en = s_before_watch.tactile;
        g_st.en_mic = s_before_watch.mic;
        g_st.va_en = s_before_watch.va;
        g_st.anom_en = s_before_watch.monitor;
        board_io_set_dark(false);
        hud_tft_sleep(false);
        g_st.screen_off = false;
        hud_draw_chrome(&g_st);
        hud_show_toast(&g_st, "SILENT WATCH OFF");
    }
    printf("SILENT WATCH: %s\r\n", active ? "ON" : "OFF");
}

static void handle_va_command(int32_t intent, uint32_t nvar, int32_t value)
{
    /* A false wake, lamp command or voice reply must never light the unit. */
    if (s_silent_watch) {
        if (intent != KEPLER_ASSITANT_INTENT_NormalMode) return;
        set_silent_watch(false);
    }
    interrupt_speech();
    char say[156] = {0};
    switch (intent) {
        case KEPLER_ASSITANT_INTENT_SystemStatus:
            speak_brief(false);
            break;
        case KEPLER_ASSITANT_INTENT_target_screen:
            if (nvar >= 1U) {
                bool matched = true;
                switch (value) {
                    case KEPLER_ASSITANT_VARIABLE_target_radar:        g_st.detail_id = SENS_RADAR; break;
                    case KEPLER_ASSITANT_VARIABLE_target_audio:        g_st.detail_id = SENS_MIC; break;
                    case KEPLER_ASSITANT_VARIABLE_target_IMU:
                    case KEPLER_ASSITANT_VARIABLE_target_acclerometer:
                    case KEPLER_ASSITANT_VARIABLE_target_gyroscope:    g_st.detail_id = SENS_IMU; break;
                    case KEPLER_ASSITANT_VARIABLE_target_wifi:         g_st.detail_id = SENS_WIFI; break;
                    case KEPLER_ASSITANT_VARIABLE_target_environment:  g_st.detail_id = SENS_ENV; break;
                    case KEPLER_ASSITANT_VARIABLE_target_bluetooth:    g_st.detail_id = SENS_BLE; break;
                    case KEPLER_ASSITANT_VARIABLE_target_magnetometer: g_st.detail_id = SENS_MAG; break;
                    default: matched = false; break;
                }
                if (!matched) {
                    hud_show_toast(&g_st, "UNKNOWN SENSOR");
                    tts_speak("I did not recognize that sensor name.");
                    break;
                }
                g_st.screen = SCR_DETAIL;
                hud_draw_chrome(&g_st);
                speak_sensor_status(g_st.detail_id);
            } else {
                g_st.screen = SCR_SENSORS;
                hud_draw_chrome(&g_st);
                tts_speak("Showing all sensors.");
            }
            break;
        case KEPLER_ASSITANT_INTENT_LastEvent:
            speak_brief(true);
            break;
        case KEPLER_ASSITANT_INTENT_ThreatReport:
            tactile_feedback(&g_st, TAC_BRIEF);
            speak_reply(KR_SCAN);
            break;
        case KEPLER_ASSITANT_INTENT_EventHistory:
            g_st.log_tab = KLOG_SET_WARN;
            g_st.log_page = 0U;
            g_st.log_selected = 0U;
            g_st.screen = SCR_LOG;
            refresh_log_view(&g_st);
            hud_draw_chrome(&g_st);
            speak_reply(KR_HISTORY);
            break;
        case KEPLER_ASSITANT_INTENT_Environment:
            g_st.detail_id = SENS_ENV;
            g_st.screen = SCR_DETAIL;
            hud_draw_chrome(&g_st);
            speak_reply(KR_ENVIRONMENT);
            break;
        case KEPLER_ASSITANT_INTENT_SensorHealth:
            speak_reply(KR_HEALTH);
            break;
        case KEPLER_ASSITANT_INTENT_FindHome: {
            if (g_st.radio.selected) { kh_open(); kh_tell(); break; }
            g_st.detail_id = SENS_MAG;
            g_st.path_map_mode = 0U;
            g_st.screen = SCR_DETAIL;
            hud_draw_chrome(&g_st);
            home_result_t cue = kepler_pointer(g_st.home_dist_m, g_st.home_bearing_deg,
                                                g_st.path_yaw_deg, g_st.home_pose_valid);
            if (cue.state == HOME_INVALID)
                tts_speak("Navigation lock unavailable. Check the compass and motion sensor.");
            else if (cue.state == HOME_NEAR)
                tts_speak("Within thirty centimeters of the estimated origin.");
            else {
                if (fabsf(cue.relative_deg) < 3.0f)
                    snprintf(say, sizeof(say), "Origin straight ahead. Estimated range %.1f meters.", (double)g_st.home_dist_m);
                else
                    snprintf(say, sizeof(say), "Turn %s %d degrees to face the origin. Estimated range %.1f meters.",
                             cue.relative_deg < 0 ? "left" : "right", (int)(fabsf(cue.relative_deg)+0.5f),
                             (double)g_st.home_dist_m);
                tts_speak(say);
            }
            break;
        }
        case KEPLER_ASSITANT_INTENT_ShowMap:
            g_st.detail_id = SENS_MAG;
            g_st.path_map_mode = 0U;
            g_st.screen = SCR_DETAIL;
            hud_draw_chrome(&g_st);
            if (g_st.home_pose_valid && g_st.home_dist_m >= 0.25f) {
                snprintf(say, sizeof(say), "Showing path map. Distance %.1f meters, heading %d degrees, home bearing %d degrees.",
                         (double)g_st.path_dist_m, (int)g_st.path_yaw_deg, (int)g_st.home_bearing_deg);
            } else {
                snprintf(say, sizeof(say), "Showing path map. Distance %.1f meters, heading %d degrees.",
                         (double)g_st.path_dist_m, (int)(g_st.mag_ok ? g_st.heading_deg : g_st.path_yaw_deg));
            }
            tts_speak(say);
            break;
        case KEPLER_ASSITANT_INTENT_DistanceTravelled:
            snprintf(say, sizeof(say), "Distance travelled is %.1f meters.", (double)g_st.path_dist_m);
            tts_speak(say);
            break;
        case KEPLER_ASSITANT_INTENT_Heading:
            if (!g_st.home_pose_valid) { tts_speak("Waiting for a stable magnetic heading."); break; }
            snprintf(say, sizeof(say), "Magnetic heading %d degrees.",
                     (int)(g_st.home_pose_valid ? g_st.path_yaw_deg : (g_st.mag_ok ? g_st.heading_deg : g_st.path_yaw_deg)));
            tts_speak(say);
            break;
        case KEPLER_ASSITANT_INTENT_StealthMode:
            set_silent_watch(true);
            break;
        case KEPLER_ASSITANT_INTENT_GuardianMode:
            s_power_save = false;
            g_st.anom_en = true;
            g_st.anom_thresh = 45U;
            g_st.en_radar = true;
            g_st.en_mic = true;
            g_st.en_log = true;
            g_st.muted = false;
            g_st.warn_ack_active = false;
            s_warn_ack_until_tick = 0U;
            g_st.radar_stream_ok = ensure_radar_stream();
            hud_show_toast(&g_st, "GUARDIAN // 45%");
            tts_speak(g_st.radar_stream_ok ? "Guardian mode active. Alert threshold set to forty five percent." : "Guardian mode active with limited coverage. Radar offline.");
            break;
        case KEPLER_ASSITANT_INTENT_PowerSave:
            s_power_save = true;
            g_st.bl_pct = 20U;
            g_st.en_wifi = false;
            g_st.en_ble = false;
            if (g_st.ble_init_ok) {
                (void)wiced_bt_ble_scan(BTM_BLE_SCAN_TYPE_NONE, WICED_TRUE, aegis_ble_scan_cback);
            }
            hud_show_toast(&g_st, "POWER SAVE MODE");
            tts_speak("Power save active. Backlight dimmed and wireless scanning paused.");
            break;
        case KEPLER_ASSITANT_INTENT_NormalMode:
            s_power_save = false;
            g_st.bl_pct = 80U;
            g_st.muted = false;
            g_st.tactile_en = true;
            g_st.anom_thresh = 60U;
            g_st.en_wifi = true;
            if (!g_st.en_ble && g_st.ble_init_ok) {
                (void)wiced_bt_ble_scan(BTM_BLE_SCAN_TYPE_LOW_DUTY, WICED_TRUE, aegis_ble_scan_cback);
            }
            g_st.en_ble = true;
            hud_show_toast(&g_st, "NORMAL MODE");
            tts_speak("Normal monitoring mode restored.");
            break;
        case KEPLER_ASSITANT_INTENT_lights_on_or_off: {
            bool on = (nvar >= 1U) ? (value == KEPLER_ASSITANT_VARIABLE_onoroff_on || value == 0)
                                   : (g_st.flashlight_mode == FL_OFF);
            set_flashlight_mode(on ? ((s_last_nonoff_fl != FL_OFF) ? s_last_nonoff_fl : FL_HIGH) : FL_OFF, true);
            if (!on && g_st.screen == SCR_LAMP) {
                g_st.screen = SCR_MAIN;
                hud_draw_chrome(&g_st);
            }
            break;
        }
        case KEPLER_ASSITANT_INTENT_volume_percent:
            if (nvar >= 1U) {
                int32_t vp = value;
                if (vp < 10) vp = 10;
                if (vp > 100) vp = 100;
                g_st.vol_pct = (uint8_t)vp;
                amp_set_volume(g_st.vol_pct);
                snprintf(say, sizeof(say), "Volume set to %u percent.", (unsigned)g_st.vol_pct);
                hud_show_toast(&g_st, say);
                tts_speak(say);
            } else tts_speak("Specify a volume from ten to one hundred percent.");
            break;
        case KEPLER_ASSITANT_INTENT_DisplayOff:
            g_st.screen_off = true;
            hud_tft_sleep(true);
            tts_speak("Display asleep. Voice control remains available.");
            break;
        case KEPLER_ASSITANT_INTENT_DisplayOn:
            g_st.screen_off = false;
            hud_tft_sleep(false);
            hud_draw_chrome(&g_st);
            tts_speak("Display online. Restoring the last view.");
            break;
        case KEPLER_ASSITANT_INTENT_MainScreen:
            g_st.screen = SCR_MAIN;
            hud_draw_chrome(&g_st);
            tts_speak("Returning to the field dashboard.");
            break;
        case KEPLER_ASSITANT_INTENT_Acknowledge:
            acknowledge_warning();
            break;
        case KEPLER_ASSITANT_INTENT_Identity:
            tactile_feedback(&g_st, TAC_BRIEF);
            speak_reply(KR_IDENTITY);
            break;
        case KEPLER_ASSITANT_INTENT_Capabilities:
            tactile_feedback(&g_st, TAC_BRIEF);
            speak_reply(KR_HELP);
            break;
        case KEPLER_ASSITANT_INTENT_MissionReport:
            tactile_feedback(&g_st, TAC_BRIEF);
            speak_reply(KR_MISSION);
            break;
        case KEPLER_ASSITANT_INTENT_Repeat:
            if (s_last_tts_msg[0] != '\0') tts_speak(s_last_tts_msg);
            else tts_speak("Nothing to repeat yet.");
            break;
        case KEPLER_ASSITANT_INTENT_FindBeacon:
            kh_open(); kh_tell();
            break;
        case KEPLER_ASSITANT_INTENT_SetHome:
            s_path_reset_req = true;
            g_st.path_dist_m = 0.0f;
            g_st.home_dist_m = 0.0f;
            g_st.home_pose_valid = false;
            g_st.path_count = 0U;
            g_st.path_head = 0U;
            hud_show_toast(&g_st, "HOME ORIGIN SET");
            tts_speak("Home origin reset to current position.");
            break;
        case KEPLER_ASSITANT_INTENT_ActiveScan:
            g_st.en_radar = true;
            g_st.en_wifi = true;
            g_st.en_ble = true;
            s_scan_active_ticks = 150U;
            g_st.radar_stream_ok = ensure_radar_stream();
            g_st.detail_id = SENS_RADAR;
            g_st.screen = SCR_DETAIL;
            hud_draw_chrome(&g_st);
            tts_speak(g_st.radar_stream_ok ? "Scan initiated. Tracking motion and local radio signals." : "Radar unavailable. Wireless scan requested.");
            break;
        default:
            hud_show_toast(&g_st, "UNKNOWN COMMAND");
            tts_speak("Command unclear. Say, what can you do.");
            break;
    }
}

static void receive_alerts(void)
{
    aegis_tts_ipc_t *ipc = AEGIS_TTS_IPC;
    uint32_t last = ipc->anom_seq;
    __DMB();
    uint32_t pending = last - s_prev_anom_seq;
    if (pending == 0U) return;
    if (pending > 8U) {
        brief.lost += pending - 8U;
        s_prev_anom_seq = last - 8U;
    }
    bool announce=false;
    while (s_prev_anom_seq != last) {
        uint32_t seq = s_prev_anom_seq + 1U;
        uint32_t word = ipc->alert_ring[(seq - 1U) & 7U];
        if ((word >> 16) != (seq & 65535U)) break;
        s_prev_anom_seq = seq;
        uint8_t flags = (uint8_t)(word & 0xFFU);
        uint8_t score = (uint8_t)((word >> 8) & 0xFFU);
        bool new_incident=kepler_record(&brief, g_st.uptime_sec, flags, score);
        if (s_silent_watch || !g_st.anom_en) continue;
        if (g_st.warn_ack_active && (flags & ~s_ack_flags) == 0U) {
            /* Repeated samples of an acknowledged incident stay in history. */
            s_warn_ack_until_tick = xTaskGetTickCount() + pdMS_TO_TICKS(15000U);
            continue;
        }
        if (g_st.warn_ack_active) {
            g_st.warn_ack_active = false; /* independent new incident */
            s_ack_flags = 0U;
        }
        if (new_incident || (flags & ~s_popup_flags) != 0U) {
            s_popup_flags |= flags;
            const char *lbl = (flags & 32U) ? "WATER AUDIO" :
                              (flags & 16U) ? "DRONE AUDIO" :
                              (flags & 4U)  ? "RADAR MOTION" :
                              (flags & 2U)  ? "MAGNETIC SPIKE" :
                              (flags & 1U)  ? "SUDDEN MOTION" : "ACOUSTIC ANOMALY";
            snprintf(g_st.warn_title, sizeof(g_st.warn_title), "%s", lbl);
            g_st.warn_score_val = score;
            g_st.warn_hits_3s = (ipc->anom_hits > 0U) ? ipc->anom_hits : 1U;
            if (g_st.screen != SCR_WARNING) {
                interrupt_speech();
                g_st.screen = SCR_WARNING;
                hud_draw_chrome(&g_st);
            }
            if (new_incident) {
                tactile_feedback_wait(&g_st, TAC_CRITICAL, 60U);
                announce = true;
            }
        }
    }
    /* One spoken summary per batch. Repeats still update the HUD and log. */
    if (announce) speak_reply(KR_ALERT);
}

static void update_containment_and_io(TickType_t now_tick)
{
    aegis_tts_ipc_t *ipc = AEGIS_TTS_IPC;
    if (ipc->magic == AEGIS_TTS_MAGIC) {
        klog_dcache_inval((volatile void *)&ipc->home_seq, 32U);
        uint32_t hseq = ipc->home_seq;
        if (hseq != s_prev_home_seq) {
            s_prev_home_seq = hseq;
            s_home_tick = now_tick;
            g_st.path_yaw_deg = ipc->home_yaw_deg;
            __DSB();
            g_st.home_dist_m = ipc->home_dist_m;
            g_st.home_bearing_deg = ipc->home_bearing_deg;
            g_st.home_pose_valid = (ipc->home_pose_valid != 0U);
        }
        receive_alerts();
        if (s_popup_flags == 4U && (!s_zone_occupied || !g_st.en_radar ||
            !g_st.radar_stream_ok || xTaskGetTickCount() - s_rdr_valid_tick > pdMS_TO_TICKS(500U))) {
            s_popup_flags = 0U;
            if (g_st.screen == SCR_WARNING) {
                g_st.screen = SCR_MAIN;
                if (!g_st.screen_off) hud_draw_chrome(&g_st);
            }
        }
    }

    if (g_st.home_pose_valid) g_st.heading_deg=g_st.path_yaw_deg;
    if (s_magcal.active || !imu_valid || !g_st.en_mag || !g_st.en_imu || s_path_reset_req ||
        ipc->magic != AEGIS_TTS_MAGIC || now_tick - s_home_tick > pdMS_TO_TICKS(400U))
        g_st.home_pose_valid = false;

    if (env_valid && pressure_valid) {
        if (!s_env_base_init) {
            s_base_temp_c = g_st.temp_c;
            s_base_press_hpa = g_st.press_hpa;
            s_env_base_init = true;
        } else {
            s_base_temp_c += 0.004f * (g_st.temp_c - s_base_temp_c);
            s_base_press_hpa += 0.004f * (g_st.press_hpa - s_base_press_hpa);
        }
    }
    if (mag_valid && isfinite(g_st.mag_tot) && g_st.mag_tot > 0.0f) {
        if (!s_mag_base_init) {
            s_base_mag_ut = g_st.mag_tot;
            s_mag_base_init = true;
        } else {
            s_base_mag_ut += 0.005f * (g_st.mag_tot - s_base_mag_ut);
        }
    }

    const uint8_t *v=g_st.tuning.v;
    float risk_radar = 0.0f;
    float risk_audio = 0.0f;
    float risk_imu   = 0.0f;
    float risk_env   = 0.0f;
    float risk_mag   = 0.0f;

    if (g_st.anom_en) {
        /* Display all tracks, but only the confirmed zone incident contributes
         * to the warning score. Strong adjacent motion cannot re-trigger it. */
        if (g_st.screen == SCR_WARNING && (s_popup_flags & 4U) && s_zone_occupied)
            risk_radar = 32.0f;
        if (g_st.en_mic && ipc->magic == AEGIS_TTS_MAGIC) {
            uint8_t mlc = ipc->ml_class & 3U;
            if ((mlc == 1U || mlc == 3U) && ipc->ml_conf_pct >= (mlc==1U?v[KT_DRONE]:v[KT_WATER])) {
                float ra = (float)(ipc->ml_conf_pct - 50U) * 0.7f;
                if (ra > 35.0f) ra = 35.0f;
                risk_audio = ra;
            }
        }
        if (g_st.en_imu && imu_valid) {
            float dg = fabsf(g_st.accel_g - 1.0f);
            float gm = fabsf(g_st.gx) + fabsf(g_st.gy) + fabsf(g_st.gz);
            float a=v[KT_ACCEL]*(0.18f/65.0f), g=v[KT_GYRO]*(90.0f/26.0f);
            float ri = ((dg>a)?(dg-a)*45.0f:0.0f)+((gm>g)?(gm-g)*0.12f:0.0f);
            if (ri > 35.0f) ri = 35.0f;
            risk_imu = ri;
        }
        if (g_st.en_env && env_valid) {
            float dt = fabsf(g_st.temp_c - s_base_temp_c);
            float dp = pressure_valid ? fabsf(g_st.press_hpa - s_base_press_hpa) : 0.0f;
            float t=v[KT_TEMP]/10.0f, p=v[KT_PRESS]/10.0f;
            float re=((dt>t)?(dt-t)*7.0f:0.0f)+((dp>p)?(dp-p)*8.0f:0.0f);
            if (re > 35.0f) re = 35.0f;
            risk_env = re;
        }
        if (g_st.en_mag && mag_valid) {
            float dm = fabsf(g_st.mag_tot - s_base_mag_ut);
            float jump=v[KT_JUMP]*(25.0f/60.0f);
            float rm=(dm>jump)?(dm-jump)*0.65f:0.0f;
            if (rm > 35.0f) rm = 35.0f;
            risk_mag = rm;
        }
    }

    /* Explain the existing score without changing warning thresholds. */
    reply_source = kr_source(risk_radar,risk_audio,risk_imu,risk_env,risk_mag,
                             (float)g_st.anom_score * 0.85f);
    float comp_f = risk_radar + risk_audio + risk_imu + risk_env + risk_mag;
    if (g_st.anom_en && (float)g_st.anom_score * 0.85f > comp_f) {
        comp_f = (float)g_st.anom_score * 0.85f;
    }
    if (!g_st.anom_en) comp_f = 0.0f;
    if (comp_f > 100.0f) comp_f = 100.0f;
    uint8_t risk_pct = (uint8_t)(comp_f + 0.5f);
    g_st.containment_risk_pct = risk_pct;

    /* Hysteresis below the selected entry levels. */
    warn_level_t prev_warn = (warn_level_t)g_st.warn_level;
    warn_level_t new_warn  = prev_warn;
    if (!g_st.anom_en) {
        new_warn = WARN_NOMINAL;
        s_warn_below_exit_since = 0U;
    } else if (prev_warn == WARN_NOMINAL) {
        if (risk_pct >= v[KT_CRITICAL]) new_warn = WARN_CRITICAL;
        else if (risk_pct >= v[KT_CAUTION]) new_warn = WARN_CAUTION;
        s_warn_below_exit_since = 0U;
    } else if (prev_warn == WARN_CAUTION) {
        if (risk_pct >= v[KT_CRITICAL]) {
            new_warn = WARN_CRITICAL;
            s_warn_below_exit_since = 0U;
        } else if (risk_pct < v[KT_CAUTION]-10U) {
            if (s_warn_below_exit_since == 0U) s_warn_below_exit_since = now_tick;
            else if ((now_tick - s_warn_below_exit_since) >= pdMS_TO_TICKS(1000U*v[KT_HOLD])) {
                new_warn = WARN_NOMINAL;
                s_warn_below_exit_since = 0U;
            }
        } else {
            s_warn_below_exit_since = 0U;
        }
    } else {
        if (risk_pct < v[KT_CRITICAL]-15U) {
            if (s_warn_below_exit_since == 0U) s_warn_below_exit_since = now_tick;
            else if ((now_tick - s_warn_below_exit_since) >= pdMS_TO_TICKS(1000U*v[KT_HOLD])) {
                new_warn = (risk_pct >= v[KT_CAUTION]) ? WARN_CAUTION : WARN_NOMINAL;
                s_warn_below_exit_since = 0U;
            }
        } else {
            s_warn_below_exit_since = 0U;
        }
    }
    g_st.warn_level = (uint8_t)new_warn;

    /* Per-cell containment indicators */
    float c1 = risk_env + risk_mag;
    float c2 = risk_radar + risk_audio;
    g_st.cell_status[0] = (c1 >= 28.0f) ? 2U : ((c1 >= 14.0f) ? 1U : 0U);
    g_st.cell_status[1] = (c2 >= 32.0f) ? 2U : ((c2 >= 16.0f) ? 1U : 0U);
    g_st.cell_status[2] = (risk_imu >= 26.0f || new_warn == WARN_CRITICAL) ? 2U :
                          ((risk_imu >= 12.0f || new_warn == WARN_CAUTION) ? 1U : 0U);

    /* Nominal frames must not undo an acknowledgement. A separate incident
     * can override it in receive_alerts. Announce severity transitions once. */
    if (g_st.warn_ack_active && (int32_t)(now_tick - s_warn_ack_until_tick) >= 0) {
        g_st.warn_ack_active = false;
        s_ack_flags = 0U;
    }
    if (!s_silent_watch && !g_st.warn_ack_active && new_warn > prev_warn &&
        g_st.screen != SCR_WARNING) {
        tactile_feedback_wait(&g_st, new_warn == WARN_CRITICAL ? TAC_CRITICAL : TAC_CAUTION, 40U);
        speak_reply(KR_WARNING);
    }

    if (s_scan_active_ticks > 0U) s_scan_active_ticks--;

    warn_level_t warn_for_io = g_st.warn_ack_active ? WARN_NOMINAL :
                               ((g_st.screen == SCR_WARNING) ? WARN_CRITICAL : new_warn);
    uint8_t sources = (g_st.screen == SCR_WARNING) ? s_popup_flags : 0U;
    if (warn_for_io != WARN_NOMINAL && !sources) {
        switch (reply_source) {
        case KR_RADAR_SOURCE: sources=KL_RADAR; break;
        case KR_CLIMATE_SOURCE: sources=KL_CLIMATE; break;
        case KR_FIELD_SOURCE: sources=KL_FIELD; break;
        case KR_MOTION_SOURCE: sources=KL_IMU; break;
        case KR_AUDIO_SOURCE:
            sources = g_st.ml_class == 1U ? KL_DRONE : g_st.ml_class == 3U ? KL_WATER : KL_SOUND;
            break;
        default: sources=KL_RISK; break;
        }
    }
    home_result_t cue = kepler_pointer(g_st.home_dist_m, g_st.home_bearing_deg,
                                        g_st.path_yaw_deg, g_st.home_pose_valid);
    kh_update(now_tick*portTICK_PERIOD_MS);
    if (g_st.radio.selected) {
        bool good=g_st.radio.stage==KH_GUIDE && g_st.radio.seen && g_st.radio_heading;
        /* Gradient is angle-only. Never use it as a distance estimate. */
        cue=kepler_pointer(1.0f,g_st.radio.bearing,g_st.path_yaw_deg,good);
        if (cue.state==HOME_TURN)
            cue.servo_deg=KEPLER_CENTRE_DEG+(cue.relative_deg<0?-KEPLER_TRAVEL_DEG:KEPLER_TRAVEL_DEG);
    }
    if (v[KT_REVERSE]) cue.servo_deg=2.0f*KEPLER_CENTRE_DEG-cue.servo_deg;
    int16_t home_servo_override = (int16_t)(cue.servo_deg + 0.5f);
    int delta = home_servo_override - (int)g_st.servo_deg;
    if (cue.state == HOME_POINT && home_servo_override != KEPLER_CENTRE_DEG &&
        delta > -2 && delta < 2) home_servo_override = g_st.servo_deg;

    board_io_tune(v[KT_BLINK],v[KT_GLOW],v[KT_SLEW]);
    board_io_set_theme(g_st.theme_id);
    board_io_status(warn_for_io,
                    g_st.anom_en && brief.fresh_sample && g_st.uptime_sec - brief.last_update < 2U,
                    s_va_listening, s_espeak_playing, s_scan_active_ticks > 0U, s_power_save, s_voice_level, sources);
    board_io_tick_20ms(warn_for_io, g_st.containment_risk_pct,
                       (s_scan_active_ticks > 0U), s_power_save,
                       (flashlight_mode_t)g_st.flashlight_mode, home_servo_override);
    g_st.servo_deg = board_io_get_servo_deg();

    if (ipc->magic == AEGIS_TTS_MAGIC) {
        static kt_shared_t sent;
        g_st.tuning.v[KT_SCORE]=g_st.anom_thresh;
        kt_shared_t limits=kt_export(&g_st.tuning);
        if (!ipc->tune_version || memcmp(&sent,&limits,sizeof(sent))) {
            uint8_t rev=(uint8_t)((ipc->tune_version+2U)&0xfeU);
            if (!rev) rev=2;
            ipc->tune_version=rev-1U;
            __DMB();
            ipc->tune=limits;
            __DMB();
            ipc->tune_version=rev;
            klog_dcache_clean(&ipc->alert_ack_seq,32U);
            sent=limits;
        }
        ipc->flashlight_mode      = g_st.flashlight_mode;
        ipc->warn_level           = g_st.warn_level;
        ipc->containment_risk_pct = g_st.containment_risk_pct;
        ipc->servo_deg            = g_st.servo_deg;
        ipc->warn_ack_active      = g_st.warn_ack_active ? 1U : 0U;
        ipc->orb_warn_level       = g_st.warn_level;
        __DSB();
    }
}

/* Bring up the panel and audio first. Each title is tied to a distinct
 * utterance, with a bounded wait if the speech engine is unavailable. */
static void kepler_intro(void)
{
    static const char * const lines[] = {
        "Kepler.", "I remember what you miss.",
        "Powered by Infineon. P sock Edge A I. E eighty four."
    };
    static const uint16_t dwell_ms[] = {820U, 1440U, 1650U};
    for (unsigned stage=0U; stage<3U; ++stage) {
        hud_spi_sync();
        kepler_intro_frame(hud_work_fb,stage);
        if (!stage) hud_blit_rect_blocking(hud_work_fb,0U,0U,HUD_W,HUD_H);
        else hud_blit_rect_blocking(hud_work_fb,12U,114U,296U,110U);
        bool voiced=tts_speak(lines[stage]);
        TickType_t start=xTaskGetTickCount();
        for (;;) {
            uint32_t elapsed=(xTaskGetTickCount()-start)*portTICK_PERIOD_MS;
            unsigned ramp=elapsed*25U/dwell_ms[stage];
            board_io_boot_light((uint8_t)(stage*25U+(ramp<25U ? ramp : 25U)));
            board_btn_events_t keys=board_io_poll_buttons();
            if ((keys.raw_pressed_mask & (1U<<BTN_PB1)) ||
                !Cy_GPIO_Read(CYBSP_SW1_PORT,CYBSP_SW1_PIN)) {
                interrupt_speech();
                printf("INTRO: skipped by operator\r\n");
                return;
            }
            const aegis_tts_ipc_t *ipc=AEGIS_TTS_IPC;
            bool busy=voiced && (uxQueueMessagesWaiting(g_tts_queue) || s_espeak_playing ||
                      ipc->cmd_seq!=ipc->ack_seq || ipc->wr_idx!=ipc->rd_idx);
            if (elapsed>=dwell_ms[stage] && (!busy || elapsed>=dwell_ms[stage]+2100U)) break;
            vTaskDelay(pdMS_TO_TICKS(30));
        }
    }
}

static void task_hud(void *arg)
{
    (void)arg;
    hud_display_init();

    board_io_boot_light(0U);
    i2c0_bus_recover();
    (void)Cy_SCB_I2C_Init(CYBSP_I2C_CONTROLLER_HW, &CYBSP_I2C_CONTROLLER_config, &i2c0_ctx);
    Cy_SCB_I2C_Enable(CYBSP_I2C_CONTROLLER_HW);
    vTaskDelay(pdMS_TO_TICKS(120));

    g_st.amp_ok = audio_init();
    xTaskCreate(task_tts_player, "TTS_RX", 768U, NULL, 3, NULL);
    kepler_intro();
    hud_boot_begin();
    hud_boot_log_line(0, "> SCB0 I2C & Q15 LUT... OK", 12, true);
    hud_boot_log_line(1, g_st.amp_ok ? "> TLV320 AMP +6DB... OK" : "> AMP FAIL", 26, g_st.amp_ok);
    pdm_mics_init();
    hud_boot_log_line(2, "> PDM0 STEREO MICS... OK", 40, true);
    g_st.imu_ok = bmi270_setup();
    hud_boot_log_line(3, g_st.imu_ok ? "> BMI270 6-AXIS IMU... OK" : "> BMI270 FAIL", 55, g_st.imu_ok);
    dps368_setup();
    hud_boot_log_line(4, "> SHT40 + DPS368 ENV... OK", 68, true);

    g_st.radar_stream_ok = radar_init_live(&g_st);
    hud_boot_log_line(5, g_st.radar_stream_ok ? "> BGT60TR13C 60G RADAR... OK" : "> RADAR: COULD NOT CONNECT", 80, g_st.radar_stream_ok);
    g_st.mag_ok = bmm350_setup();
    hud_boot_log_line(6, g_st.mag_ok ? "> BMM350 I3C MAG... OK" : "> BMM350: COULD NOT CONNECT", 90, g_st.mag_ok);

    xTaskCreate(task_wifi, "WIFI", 1536U, NULL, 3, NULL);
    hud_boot_log_line(7, "> WIFI + BLE: INITIALIZING...", 92, true);
    for (int w = 0; w < 40 && !wifi_boot_done; w++) vTaskDelay(pdMS_TO_TICKS(150));
    ble_init_live();
    for (int b = 0; b < 50 && !ble_boot_done; b++) vTaskDelay(pdMS_TO_TICKS(100));
    hud_boot_log_line(7, (g_st.wifi_init_ok || g_st.ble_init_ok) ? "> WIFI + BLE CYW55513... OK" : "> WIFI/BLE: INIT FAILED", 100, (g_st.wifi_init_ok || g_st.ble_init_ok));
    if (g_st.radar_stream_ok) g_st.radar_stream_ok = ensure_radar_stream();
    if (!s_espeak_playing) synth_sine_glide(&g_st, 660.0f, 1320.0f, 1800U);
    vTaskDelay(pdMS_TO_TICKS(250));

    g_st.screen = SCR_MAIN;
    hud_show_toast(&g_st, "KEPLER-E84 ONLINE");
    printf("INTRO: complete, dashboard active\r\n");
    hud_draw_chrome(&g_st);

    bool prev_touch = false, prev_sw1 = false, sw1_interrupted = false;
    uint8_t held_buttons = 0U;
    bool ok_interrupted = false;
    uint32_t sw1_hold = 0U, tick = 0U, prev_va_seq = 0U;
    TickType_t uptime_start = xTaskGetTickCount();

    for (;;) {
        bool ui_dirty = false;
        TickType_t now_tick = xTaskGetTickCount();

        /* 50 Hz (20 ms) physical button polling: P9_0..P9_3 */
        board_btn_events_t bev = board_io_poll_buttons();
        uint8_t pressed = bev.raw_pressed_mask & ~held_buttons;
        held_buttons = bev.raw_pressed_mask;
        if (pressed && !s_silent_watch) {
            board_io_spark();
            bool stopped = interrupt_speech();
            if (pressed & (1U << BTN_PB1)) ok_interrupted = stopped;
        }
        if (bev.short_press_mask & (1U << BTN_PB1)) {
            /* Acknowledge an alert first. Otherwise OK consumes a speaking
             * turn without unexpectedly starting a scan or opening a page. */
            if (ok_interrupted && g_st.screen != SCR_WARNING &&
                (g_st.warn_level == WARN_NOMINAL || g_st.warn_ack_active))
                bev.short_press_mask &= ~(1U << BTN_PB1);
            ok_interrupted = false;
        }
        if (bev.short_press_mask != 0U || bev.long_press_mask != 0U) {
            if (s_silent_watch) {
                if ((bev.long_press_mask & (1U << BTN_PB1)) != 0U) {
                    set_silent_watch(false);
                    ui_dirty = true;
                }
            } else if (g_st.screen_off) {
                g_st.screen_off = false;
                hud_tft_sleep(false);
                hud_draw_chrome(&g_st);
                tactile_feedback(&g_st, TAC_TAP);
                ui_dirty = true;
            } else {
                if ((bev.short_press_mask & (1U << BTN_UP)) != 0U) {
                    if (g_st.screen == SCR_SENSORS) {
                        g_st.sensor_menu_sel = (uint8_t)((g_st.sensor_menu_sel + 6U) % 7U);
                        tactile_feedback(&g_st, TAC_TAP);
                    } else if (g_st.screen == SCR_DETAIL) {
                        g_st.detail_id = (hud_sensor_id_t)(((int)g_st.detail_id + 6) % 7);
                        g_st.sensor_menu_sel = (uint8_t)g_st.detail_id;
                        hud_draw_chrome(&g_st);
                        tactile_feedback(&g_st, TAC_TAP);
                        speak_sensor_status(g_st.detail_id);
                    } else {
                        static const hud_screen_t nav_screens[5] = {
                            SCR_MAIN, SCR_SENSORS, SCR_SETTINGS, SCR_FLASHLIGHT, SCR_LOG
                        };
                        int cur = 0;
                        for (int ni = 0; ni < 5; ni++) {
                            if (nav_screens[ni] == g_st.screen) { cur = ni; break; }
                        }
                        g_st.screen = nav_screens[(cur + 4) % 5];
                        hud_draw_chrome(&g_st);
                        tactile_feedback(&g_st, TAC_TAP);
                    }
                    ui_dirty = true;
                }
                if ((bev.short_press_mask & (1U << BTN_DOWN)) != 0U) {
                    if (g_st.screen == SCR_SENSORS) {
                        g_st.sensor_menu_sel = (uint8_t)((g_st.sensor_menu_sel + 1U) % 7U);
                        tactile_feedback(&g_st, TAC_TAP);
                    } else if (g_st.screen == SCR_DETAIL) {
                        g_st.detail_id = (hud_sensor_id_t)(((int)g_st.detail_id + 1) % 7);
                        g_st.sensor_menu_sel = (uint8_t)g_st.detail_id;
                        hud_draw_chrome(&g_st);
                        tactile_feedback(&g_st, TAC_TAP);
                        speak_sensor_status(g_st.detail_id);
                    } else {
                        static const hud_screen_t nav_screens[5] = {
                            SCR_MAIN, SCR_SENSORS, SCR_SETTINGS, SCR_FLASHLIGHT, SCR_LOG
                        };
                        int cur = 0;
                        for (int ni = 0; ni < 5; ni++) {
                            if (nav_screens[ni] == g_st.screen) { cur = ni; break; }
                        }
                        g_st.screen = nav_screens[(cur + 1) % 5];
                        hud_draw_chrome(&g_st);
                        tactile_feedback(&g_st, TAC_TAP);
                    }
                    ui_dirty = true;
                }
                if ((bev.long_press_mask & (1U << BTN_PB1)) != 0U) {
                    /* P9_3 (SW1) hold: Exit / Back */
                    if (g_st.screen == SCR_WARNING || (g_st.warn_level > WARN_NOMINAL && !g_st.warn_ack_active)) {
                        acknowledge_warning();
                    } else if (g_st.screen == SCR_DETAIL) {
                        g_st.screen = SCR_SENSORS;
                        hud_draw_chrome(&g_st);
                        tactile_feedback(&g_st, TAC_BACK);
                    } else if (g_st.screen != SCR_MAIN) {
                        g_st.screen = SCR_MAIN;
                        hud_draw_chrome(&g_st);
                        tactile_feedback(&g_st, TAC_BACK);
                    } else {
                        hud_show_toast(&g_st, "HOME SCREEN");
                        tactile_feedback(&g_st, TAC_TAP);
                    }
                    ui_dirty = true;
                } else if ((bev.short_press_mask & (1U << BTN_PB1)) != 0U) {
                    /* P9_3 (SW1) tap: Dismiss alert, else Select/Open in Sensor Menu, else Active Scan */
                    if (g_st.screen == SCR_WARNING || (g_st.warn_level > WARN_NOMINAL && !g_st.warn_ack_active)) {
                        acknowledge_warning();
                    } else if (g_st.screen == SCR_SENSORS) {
                        uint8_t sel = (g_st.sensor_menu_sel < 7U) ? g_st.sensor_menu_sel : 0U;
                        g_st.detail_id = (hud_sensor_id_t)sel;
                        g_st.screen = SCR_DETAIL;
                        hud_draw_chrome(&g_st);
                        tactile_feedback(&g_st, TAC_TAP);
                        speak_sensor_status(g_st.detail_id);
                    } else {
                        g_st.en_radar = true;
                        s_scan_active_ticks = 150U;
                        g_st.radar_stream_ok = ensure_radar_stream();
                        hud_show_toast(&g_st, "ACTIVE SCAN");
                        tactile_feedback(&g_st, TAC_SCAN);
                        tts_speak("Radar and radio scan active.");
                    }
                    ui_dirty = true;
                }
                if ((bev.long_press_mask & (1U << BTN_PB2)) != 0U) {
                    /* P9_2 (SW2) hold: Open Sensor Menu */
                    g_st.screen = SCR_SENSORS;
                    hud_show_toast(&g_st, "SENSOR MENU");
                    hud_draw_chrome(&g_st);
                    tactile_feedback(&g_st, TAC_TAP);
                    ui_dirty = true;
                } else if ((bev.short_press_mask & (1U << BTN_PB2)) != 0U) {
                    /* P9_2 (SW2) tap: Flashlight ON/OFF toggle only */
                    flashlight_mode_t next_fl = (g_st.flashlight_mode == (uint8_t)FL_OFF) ? FL_HIGH : FL_OFF;
                    set_flashlight_mode(next_fl, false);
                    ui_dirty = true;
                }
            }
        }

        if ((tick % 2U) == 0U) {
            uint16_t tx = 0U, ty = 0U;
            bool touched = hud_read_touch(&g_st, &tx, &ty);
            if (!s_silent_watch && touched && !prev_touch) {
                board_io_spark();
                interrupt_speech();
                ui_dirty = true;
                if (g_st.screen_off) {
                    g_st.screen_off = false;
                    hud_tft_sleep(false);
                    hud_draw_chrome(&g_st);
                    tactile_feedback(&g_st, TAC_TAP);
                    prev_touch = true;
                    continue;
                }
                if (g_st.screen==SCR_TUNE) {
                    kt_settings_t *settings=&g_st.tuning;
                    unsigned base=settings->page*5U;
                    if ((ty<=26 && tx<=68) || (ty>=190 && ty<=220 && tx>=228)) {
                        g_st.screen=SCR_SETTINGS;
                        hud_draw_chrome(&g_st);
                    } else if (ty<=26 && tx>=240) kh_open();
                    else if (ty<=26 && (tx<112 || tx>=198))
                        settings->page=(uint8_t)((settings->page+(tx<112?4:1))%5U);
                    else if (ty>=30 && ty<190 && (tx>=263 || (tx>=107 && tx<=163))) {
                        unsigned i=base+(ty-30)/32U;
                        if (!kt_change(settings,i,tx>=263?1:-1))
                            hud_show_toast(&g_st,"LIMIT / CHECK PAIRED VALUE");
                    } else if (ty>=190 && ty<=220 && tx>=130 && tx<228) {
                        taskENTER_CRITICAL();
                        for (unsigned i=base;i<base+5U;++i) settings->v[i]=kt_items[i].initial;
                        taskEXIT_CRITICAL();
                        hud_show_toast(&g_st,"PAGE DEFAULTS RESTORED");
                    }
                    g_st.anom_thresh=settings->v[KT_SCORE];
                    ++g_st.panel_revision;
                    tactile_feedback(&g_st,TAC_TAP);
                } else if (g_st.screen==SCR_RADIO) {
                    kh_touch(tx,ty);
                    tactile_feedback(&g_st,TAC_TAP);
                } else if (g_st.screen == SCR_MAIN) {
                    if (g_st.warn_level > WARN_NOMINAL && !g_st.warn_ack_active && ty >= 220U) {
                        acknowledge_warning();
                    } else if (tx >= 92U && tx <= 208U && ty <= 24U) {
                        g_st.screen = SCR_LOG;
                        refresh_log_view(&g_st);
                        hud_draw_chrome(&g_st);
                        tactile_feedback(&g_st, TAC_TAP);
                    } else if (tx >= 210U && tx < 248U && ty <= 24U) {
                        g_st.screen = SCR_SETTINGS;
                        hud_draw_chrome(&g_st);
                        tactile_feedback(&g_st, TAC_TAP);
                    } else if (tx >= 248U && ty <= 24U) {
                        g_st.theme_id = (uint8_t)((g_st.theme_id + 1U) % 3U);
                        hud_show_toast(&g_st, hud_theme_name(g_st.theme_id));
                        printf("HUD: CHROME...\r\n");
                        hud_draw_chrome(&g_st);
                        tactile_feedback(&g_st, TAC_TAP);
                    } else if (tx >= 4U && tx <= 112U && ty >= 114U && ty <= 140U) {
                        g_st.screen = SCR_SENSORS;
                        printf("HUD: CHROME...\r\n");
                        hud_draw_chrome(&g_st);
                        tactile_feedback(&g_st, TAC_TAP);
                    } else if (tx >= 4U && tx <= 56U && ty >= 142U && ty <= 161U) {
                        set_flashlight_mode((flashlight_mode_t)((g_st.flashlight_mode + 1U) % FL_COUNT), false);
                    } else if (tx >= 60U && tx <= 112U && ty >= 142U && ty <= 161U) {
                        g_st.muted = !g_st.muted;
                        hud_show_toast(&g_st, g_st.muted ? "SPEAKER MUTED" : "SPEAKER LIVE");
                        tactile_feedback(&g_st, TAC_TAP);
                    } else if (tx >= 4U && tx <= 56U && ty >= 166U && ty <= 215U) {
                        hud_show_toast(&g_st, "ACTIVE SCAN...");
                        s_scan_active_ticks = 150U;
                        g_st.radar_stream_ok = ensure_radar_stream();
                        tactile_feedback(&g_st, TAC_SCAN);
                        tts_speak("Radar and radio scan active.");
                    } else if (tx >= 60U && tx <= 112U && ty >= 166U && ty <= 215U) {
                        g_st.detail_id = SENS_MAG;
                        g_st.path_map_mode = 0U;
                        g_st.screen = SCR_DETAIL;
                        hud_draw_chrome(&g_st);
                        tactile_feedback(&g_st, TAC_TAP);
                    } else if (tx >= 216U && ty >= 25U && ty <= 98U) {
                        g_st.wave_src = (uint8_t)(((tx >= 266U) ? 1U : 0U) + ((ty >= 60U) ? 2U : 0U));
                        tactile_feedback(&g_st, TAC_TAP);
                    } else if (tx>=216U && ty>=100U && ty<=150U) {
                        kh_open();
                        tactile_feedback(&g_st,TAC_TAP);
                    } else if (tx >= 216U && ty >= 162U && ty <= 218U) {
                        g_st.screen = SCR_CPU;
                        hud_draw_chrome(&g_st);
                        tactile_feedback(&g_st, TAC_TAP);
                    } else {
                        tactile_feedback(&g_st, TAC_TAP);
                    }
                } else if (g_st.screen == SCR_FLASHLIGHT) {
                    if (tx <= 68U && ty <= 26U) {
                        g_st.screen = SCR_MAIN;
                        hud_draw_chrome(&g_st);
                        tactile_feedback(&g_st, TAC_BACK);
                    } else if (tx >= 8U && tx <= 104U && ty >= 30U && ty <= 86U) {
                        set_flashlight_mode(FL_OFF, false);
                    } else if (tx >= 112U && tx <= 208U && ty >= 30U && ty <= 86U) {
                        set_flashlight_mode(FL_LOW, false);
                    } else if (tx >= 216U && tx <= 312U && ty >= 30U && ty <= 86U) {
                        set_flashlight_mode(FL_MED, false);
                    } else if (tx >= 8U && tx <= 156U && ty >= 94U && ty <= 150U) {
                        set_flashlight_mode(FL_HIGH, false);
                    } else if (tx >= 164U && tx <= 312U && ty >= 94U && ty <= 150U) {
                        set_flashlight_mode(FL_STROBE, false);
                    }
                } else if (g_st.screen == SCR_SENSORS) {
                    if (tx <= 75U && ty <= 26U) {
                        g_st.screen = SCR_MAIN;
                        printf("HUD: CHROME...\r\n");
                        hud_draw_chrome(&g_st);
                        tactile_feedback(&g_st, TAC_BACK);
                    } else if (tx >= 262U && ty <= 26U) {
                        g_st.screen = SCR_SETTINGS;
                        hud_draw_chrome(&g_st);
                        tactile_feedback(&g_st, TAC_TAP);
                    } else if (tx >= 164U && tx <= 206U && ty >= 174U && ty <= 216U) {
                        if (g_st.vol_pct > 10U) g_st.vol_pct = (g_st.vol_pct < 20U) ? 10U : (uint8_t)(g_st.vol_pct - 10U);
                        amp_set_volume(g_st.vol_pct);
                        { char vb[20]; snprintf(vb, sizeof(vb), "VOL: %u%%", (unsigned)g_st.vol_pct); hud_show_toast(&g_st, vb); }
                        hud_draw_chrome(&g_st);
                        tactile_feedback(&g_st, TAC_TAP);
                    } else if (tx >= 270U && tx <= 312U && ty >= 174U && ty <= 216U) {
                        if (g_st.vol_pct < 100U) g_st.vol_pct = (g_st.vol_pct > 90U) ? 100U : (uint8_t)(g_st.vol_pct + 10U);
                        amp_set_volume(g_st.vol_pct);
                        { char vb[20]; snprintf(vb, sizeof(vb), "VOL: %u%%", (unsigned)g_st.vol_pct); hud_show_toast(&g_st, vb); }
                        hud_draw_chrome(&g_st);
                        tactile_feedback(&g_st, TAC_TAP);
                    } else if (ty >= 30U && ty <= 220U) {
                        int idx = ((tx >= 160U) ? 4 : 0) + ((int)ty - 30) / 48;
                        if (idx >= 0 && idx < 7) {
                            g_st.detail_id = (hud_sensor_id_t)idx;
                            g_st.screen = SCR_DETAIL;
                            hud_draw_chrome(&g_st);
                            tactile_feedback(&g_st, TAC_TAP);
                            speak_sensor_status(g_st.detail_id);
                        }
                    }
                } else if (g_st.screen == SCR_DETAIL) {
                    if (tx <= 60U && ty <= 26U) {
                        g_st.screen = SCR_SENSORS;
                        hud_draw_chrome(&g_st);
                        tactile_feedback(&g_st, TAC_BACK);
                    } else if (tx >= 62U && tx <= 110U && ty <= 26U) {
                        g_st.detail_id = (hud_sensor_id_t)(((int)g_st.detail_id + 6) % 7);
                        hud_draw_chrome(&g_st);
                        tactile_feedback(&g_st, TAC_TAP);
                        speak_sensor_status(g_st.detail_id);
                    } else if (tx >= 268U && ty <= 26U) {
                        g_st.detail_id = (hud_sensor_id_t)(((int)g_st.detail_id + 1) % 7);
                        hud_draw_chrome(&g_st);
                        tactile_feedback(&g_st, TAC_TAP);
                        speak_sensor_status(g_st.detail_id);
                    } else if (g_st.detail_id == SENS_MAG && ty >= 126U && ty <= 220U) {
                        g_st.path_map_mode ^= 1U;
                        hud_show_toast(&g_st, g_st.path_map_mode ? "VIEW: 3-AXIS MAG" : "VIEW: 2D PATH MAP");
                        tactile_feedback(&g_st, TAC_TAP);
                    }
                } else if (g_st.screen == SCR_SETTINGS) {
                    if (tx <= 68U && ty <= 26U) {
                        g_st.screen = SCR_MAIN;
                        hud_draw_chrome(&g_st);
                        tactile_feedback(&g_st, TAC_BACK);
                    } else if (tx>=69U && tx<174U && ty<=26U) {
                        g_st.screen=SCR_TUNE;
                        hud_draw_chrome(&g_st);
                        tactile_feedback(&g_st,TAC_TAP);
                    } else if (tx >= 174U && tx <= 243U && ty <= 26U) {
                        g_st.settings_tab = 0U;
                        tactile_feedback(&g_st, TAC_TAP);
                    } else if (tx >= 244U && ty <= 26U) {
                        g_st.settings_tab = 1U;
                        tactile_feedback(&g_st, TAC_TAP);
                    } else if (g_st.settings_tab == 0U && ty >= 28U && ty <= 216U) {
                        int idx = (int)(((ty - 28U) / 47U) * 2U + ((tx >= 160U) ? 1U : 0U));
                        if (idx == 0) {
                            if (tx >= 84U) {
                                g_st.anom_thresh = (g_st.anom_thresh < 60U) ? 60U :
                                                   (g_st.anom_thresh < 75U) ? 75U :
                                                   (g_st.anom_thresh < 90U) ? 90U : 45U;
                            } else {
                                g_st.anom_en = !g_st.anom_en;
                            }
                        } else if (idx == 1) g_st.va_en = !g_st.va_en;
                        else if (idx == 2) g_st.muted = !g_st.muted;
                        else if (idx == 3) g_st.tactile_en = !g_st.tactile_en;
                        else if (idx == 4) {
                            if (tx < 86U && g_st.vol_pct > 10U) g_st.vol_pct = (g_st.vol_pct < 20U) ? 10U : (uint8_t)(g_st.vol_pct - 10U);
                            else if (tx > 118U && g_st.vol_pct < 100U) g_st.vol_pct = (g_st.vol_pct > 90U) ? 100U : (uint8_t)(g_st.vol_pct + 10U);
                            amp_set_volume(g_st.vol_pct);
                        } else if (idx == 5) {
                            if (tx < 246U && g_st.bl_pct > 20U) g_st.bl_pct -= 20U;
                            else if (tx > 278U && g_st.bl_pct < 100U) g_st.bl_pct += 20U;
                        } else if (idx == 6) {
                            g_st.layout_id = (uint8_t)((g_st.layout_id + 1U) % 3U);
                        } else if (idx == 7) {
                            g_st.screen_off = true;
                            tactile_feedback(&g_st, TAC_BACK);
                            hud_tft_sleep(true);
                        }
                        if (!g_st.screen_off) tactile_feedback(&g_st, TAC_TAP);
                    } else if (g_st.settings_tab == 1U && ty >= 28U && ty <= 216U) {
                        int idx = (int)(((ty - 28U) / 47U) * 2U + ((tx >= 160U) ? 1U : 0U));
                        if (idx == 0) g_st.en_radar = !g_st.en_radar;
                        else if (idx == 1) g_st.en_imu = !g_st.en_imu;
                        else if (idx == 2) g_st.en_env = !g_st.en_env;
                        else if (idx == 3) g_st.en_mag = !g_st.en_mag;
                        else if (idx == 4) g_st.en_mic = !g_st.en_mic;
                        else if (idx == 5) g_st.en_wifi = !g_st.en_wifi;
                        else if (idx == 6) {
                            g_st.en_ble = !g_st.en_ble;
                            if (g_st.ble_init_ok) {
                                (void)wiced_bt_ble_scan(g_st.en_ble ? BTM_BLE_SCAN_TYPE_LOW_DUTY : BTM_BLE_SCAN_TYPE_NONE,
                                                        WICED_TRUE, aegis_ble_scan_cback);
                            }
                        } else if (idx == 7) g_st.en_log = !g_st.en_log;
                        tactile_feedback(&g_st, TAC_TAP);
                    }
                } else if (g_st.screen == SCR_WARNING) {
                    if (tx >= 45U && tx <= 275U && ty >= 165U && ty <= 215U) {
                        acknowledge_warning();
                    }
                } else if (g_st.screen == SCR_LOG) {
                    if (tx <= 68U && ty <= 25U) {
                        g_st.screen = SCR_MAIN;
                        hud_draw_chrome(&g_st);
                        tactile_feedback(&g_st, TAC_BACK);
                    } else if (ty >= 25U && ty <= 46U) {
                        uint8_t nt = (tx < 80U) ? KLOG_SET_WARN :
                                     (tx < 158U) ? KLOG_SET_VOICE :
                                     (tx < 236U) ? KLOG_SET_SYS : KLOG_SET_SENS;
                        if (nt != g_st.log_tab) {
                            g_st.log_tab = nt;
                            g_st.log_page = 0U;
                            g_st.log_selected = 0U;
                        }
                        refresh_log_view(&g_st);
                        tactile_feedback(&g_st, TAC_TAP);
                    } else if (ty >= 48U && ty <= 193U) {
                        uint8_t row = (uint8_t)((ty - 48U) / 29U);
                        if (row < 5U && ((uint32_t)g_st.log_page * 5U + row) < g_st.incident_count) {
                            g_st.log_selected = (uint8_t)(row + 1U);
                            char info[32];
                            snprintf(info, sizeof(info), "%.13s H%u S%u",
                                     g_st.log_rows[row].tag ? g_st.log_rows[row].tag : "--",
                                     (unsigned)g_st.log_rows[row].hits,
                                     (unsigned)g_st.log_rows[row].peak);
                            hud_show_toast(&g_st, info);
                            printf("LOG_SEL: tab=%u row=%u t=%lu \"%s\" hits=%u score=%u\r\n",
                                   (unsigned)g_st.log_tab, (unsigned)row,
                                   (unsigned long)g_st.log_rows[row].time,
                                   g_st.log_rows[row].tag ? g_st.log_rows[row].tag : "",
                                   (unsigned)g_st.log_rows[row].hits,
                                   (unsigned)g_st.log_rows[row].peak);
                            tactile_feedback(&g_st, TAC_TAP);
                        }
                    } else if (ty >= 196U && ty <= 221U) {
                        uint8_t max_pg = (g_st.incident_count > 0U) ? (uint8_t)((g_st.incident_count - 1U) / 5U) : 0U;
                        if (tx <= 84U && g_st.log_page > 0U) {
                            g_st.log_page--;
                            refresh_log_view(&g_st);
                            tactile_feedback(&g_st, TAC_TAP);
                        } else if (tx >= 236U && g_st.log_page < max_pg) {
                            g_st.log_page++;
                            refresh_log_view(&g_st);
                            tactile_feedback(&g_st, TAC_TAP);
                        }
                    }
                } else if (g_st.screen == SCR_CPU) {
                    if (tx <= 68U && ty <= 26U) {
                        g_st.screen = SCR_MAIN;
                        hud_draw_chrome(&g_st);
                        tactile_feedback(&g_st, TAC_BACK);
                    }
                }
            }
            prev_touch = touched;
        }

        while (Cy_SCB_UART_GetNumInRxFifo(CYBSP_DEBUG_UART_HW) > 0U) {
            uint32_t ch = Cy_SCB_UART_Get(CYBSP_DEBUG_UART_HW);
            ui_dirty = true;
            if (ch == 'D' || ch == 'N') {
                set_silent_watch(ch == 'D');
                continue;
            }
            if (s_silent_watch && ch != 'j' && ch != 'L' && ch != 'H' &&
                ch != 'W' && ch != 'V' && ch != 'Y') continue;
            if (ch && strchr("msfg0123456o", (int)ch)) interrupt_speech();
            if (ch == '?') speak_brief(false);
            else if (ch == 'h') speak_brief(true);
            else if (ch == 'j') {
                printf("KEPLER LOG: %lu entries, uptime seconds and flags\r\n", (unsigned long)brief.count);
                for (unsigned i = 0; i < brief.count; ++i) {
                    const kepler_event_t *e = kepler_recent(&brief, i);
                    if (e) printf("%lu,0x%02x,%s\r\n", (unsigned long)e->when, (unsigned)e->flags, kepler_label(e->flags));
                }
                dump_ext_log_summary();
                printf("SERIAL LOG CMDS: L=all sets  H=40 sensors (60%%)  W=40 warn (20%%)  V=40 voice (12%%)  Y=40 sys (8%%)\r\n");
            } else if (ch == 'L') {
                dump_ext_log_summary();
                dump_ext_evt_history(KLOG_SET_WARN, 10U);
                dump_ext_evt_history(KLOG_SET_VOICE, 10U);
                dump_ext_evt_history(KLOG_SET_SYS, 10U);
                dump_ext_sensor_history(10U);
            } else if (ch == 'H') {
                dump_ext_sensor_history(40U);
            } else if (ch == 'W') {
                dump_ext_evt_history(KLOG_SET_WARN, 40U);
            } else if (ch == 'V') {
                dump_ext_evt_history(KLOG_SET_VOICE, 40U);
            } else if (ch == 'Y') {
                dump_ext_evt_history(KLOG_SET_SYS, 40U);
            } else if (ch=='9' && g_st.screen!=SCR_WARNING) {
                g_st.tuning.page=g_st.screen==SCR_TUNE?(g_st.tuning.page+1U)%5U:0U;
                g_st.screen=SCR_TUNE;
                hud_draw_chrome(&g_st);
            } else if (ch=='8' && g_st.screen!=SCR_WARNING) {
                kh_open();
            } else if (ch == 'm') { g_st.screen = SCR_MAIN; hud_draw_chrome(&g_st); }
            else if (ch == 's') { g_st.screen = SCR_SENSORS; hud_draw_chrome(&g_st); }
            else if (ch == 'f') { g_st.screen = SCR_FLASHLIGHT; hud_draw_chrome(&g_st); }
            else if (ch == 'F') { set_flashlight_mode((flashlight_mode_t)((g_st.flashlight_mode + 1U) % FL_COUNT), false); }
            else if (ch >= '0' && ch <= '6') {
                g_st.detail_id = (hud_sensor_id_t)(ch - '0');
                g_st.screen = SCR_DETAIL;
                hud_draw_chrome(&g_st);
            } else if (ch == 't') {
                g_st.theme_id = (uint8_t)((g_st.theme_id + 1U) % 3U);
                hud_draw_chrome(&g_st);
            } else if (ch == 'w') {
                g_st.wave_src = (uint8_t)((g_st.wave_src + 1U) % 4U);
            } else if (ch == 'p') {
                g_st.path_map_mode ^= 1U;
            } else if (ch == 'C' && imu_valid && g_st.en_mag && g_st.mag_ok) {
                if (s_magcal.active) {
                    s_magcal.active=false;
                    hud_show_toast(&g_st,"CAL CANCELLED");
                } else {
                    km_start(&s_magcal);
                    hud_show_toast(&g_st,"LEVEL TURN 360 / STOP");
                }
            } else if (ch == 'z') {
                s_path_reset_req = true;
                hud_show_toast(&g_st, "PATH TRACER RESET");
            } else if (ch == 'g') {
                g_st.screen = SCR_SETTINGS;
                hud_draw_chrome(&g_st);
            } else if (ch == 'l') {
                g_st.layout_id = (uint8_t)((g_st.layout_id + 1U) % 3U);
                hud_show_toast(&g_st, (g_st.layout_id == 0U) ? "LAYOUT: CYBER" :
                                      (g_st.layout_id == 1U) ? "LAYOUT: COMPACT" : "LAYOUT: TACTICAL");
            } else if (ch == 'b') {
                if (g_st.bl_pct > 20U) g_st.bl_pct -= 20U;
            } else if (ch == 'B') {
                if (g_st.bl_pct < 100U) g_st.bl_pct += 20U;
            } else if (ch == 'o') {
                g_st.screen_off = !g_st.screen_off;
                hud_tft_sleep(g_st.screen_off);
                if (!g_st.screen_off) hud_draw_chrome(&g_st);
            } else if (ch == 'R') {
                s_ab_ww = 0U; s_ab_ww_espeak = 0U; s_ab_cmd = 0U; s_ab_to = 0U; s_ab_rearm = 0U;
                s_ab_base_ww  = AEGIS_TTS_IPC->va_diag_ww_det;
                s_ab_base_cmd = AEGIS_TTS_IPC->va_diag_cmd_det;
                s_ab_base_to  = AEGIS_TTS_IPC->va_diag_cmd_to;
                s_ab_base_sod = AEGIS_TTS_IPC->va_diag_sod;
                s_ab_base_ovf = s_pdm_ovf_cnt;
                printf("VA_AB_RESET: OK\r\n");
            } else if (ch == 'A') {
                printf("VA_AB_SUMMARY: cm33_ww=%lu (espeak=%lu) cm33_cmd=%lu cm33_to=%lu rearm=%lu | cm55_ww=%lu cm55_cmd=%lu cm55_to=%lu sod=%lu ovf=%lu rms=%lu pk=%lu\r\n",
                       (unsigned long)s_ab_ww, (unsigned long)s_ab_ww_espeak,
                       (unsigned long)s_ab_cmd, (unsigned long)s_ab_to, (unsigned long)s_ab_rearm,
                       (unsigned long)(AEGIS_TTS_IPC->va_diag_ww_det - s_ab_base_ww),
                       (unsigned long)(AEGIS_TTS_IPC->va_diag_cmd_det - s_ab_base_cmd),
                       (unsigned long)(AEGIS_TTS_IPC->va_diag_cmd_to - s_ab_base_to),
                       (unsigned long)(AEGIS_TTS_IPC->va_diag_sod - s_ab_base_sod),
                       (unsigned long)(s_pdm_ovf_cnt - s_ab_base_ovf),
                       (unsigned long)AEGIS_TTS_IPC->va_diag_rms,
                       (unsigned long)AEGIS_TTS_IPC->va_diag_peak);
            } else if (ch == 'E') {
                printf("VA_AB_ESPEAK_TEST: queuing self-trigger phrase\r\n");
                speak_reply(KR_HELP);
            }
        }

        bool sw1 = (Cy_GPIO_Read(CYBSP_SW1_PORT, CYBSP_SW1_PIN) == 0U);
        if (sw1 && !prev_sw1) sw1_interrupted = !s_silent_watch && interrupt_speech();
        if (sw1) sw1_hold++;
        else if (prev_sw1) {
            ui_dirty = true;
            if (s_silent_watch) {
                if (sw1_hold > 40U) set_silent_watch(false);
            } else if (sw1_interrupted && sw1_hold <= 40U) {
                if (g_st.screen == SCR_WARNING || (g_st.warn_level && !g_st.warn_ack_active))
                    acknowledge_warning();
            } else if (g_st.screen_off) {
                g_st.screen_off = false;
                hud_tft_sleep(false);
                hud_show_toast(&g_st, "DISPLAY AWAKE");
                hud_draw_chrome(&g_st);
                tactile_feedback(&g_st, TAC_TAP);
            } else if (sw1_hold > 40U) {
                g_st.theme_id = (uint8_t)((g_st.theme_id + 1U) % 3U);
                hud_show_toast(&g_st, hud_theme_name(g_st.theme_id));
                printf("HUD: CHROME...\r\n");
                hud_draw_chrome(&g_st);
                tactile_feedback(&g_st, TAC_TAP);
            } else {
                if (g_st.screen == SCR_MAIN) g_st.screen = SCR_SENSORS;
                else if (g_st.screen == SCR_SENSORS) { g_st.detail_id = SENS_RADAR; g_st.screen = SCR_DETAIL; speak_sensor_status(g_st.detail_id); }
                else if (g_st.screen == SCR_FLASHLIGHT) g_st.screen = SCR_MAIN;
                else if (g_st.detail_id < SENS_BLE) { g_st.detail_id = (hud_sensor_id_t)(g_st.detail_id + 1); speak_sensor_status(g_st.detail_id); }
                else g_st.screen = SCR_MAIN;
                hud_draw_chrome(&g_st);
                tactile_feedback(&g_st, TAC_TAP);
            }
            sw1_hold = 0U;
        }
        prev_sw1 = sw1;

        if (g_st.en_mic && (!g_st.screen_off && (tick % 3U) == 0U)) update_audio_spectrum(&g_st);

        if ((tick % 2U) == 0U) {
            struct bmi2_sens_data sd;
            memset(&sd, 0, sizeof(sd));
            imu_valid = g_st.en_imu && g_st.imu_ok && (bmi2_get_sensor_data(&sd, &bmi_dev) == BMI2_OK);
            bmi270_step_poll(tick);
            TickType_t sample_tick = xTaskGetTickCount();
            if (imu_valid) {
                g_st.ax = (float)sd.acc.x / s_acc_lsb_per_g;
                g_st.ay = (float)sd.acc.y / s_acc_lsb_per_g;
                g_st.az = (float)sd.acc.z / s_acc_lsb_per_g;
                g_st.gx = (float)sd.gyr.x / s_gyro_lsb_per_dps;
                g_st.gy = (float)sd.gyr.y / s_gyro_lsb_per_dps;
                g_st.gz = (float)sd.gyr.z / s_gyro_lsb_per_dps;
                g_st.accel_g = sqrtf(g_st.ax * g_st.ax + g_st.ay * g_st.ay + g_st.az * g_st.az);
                if ((tick % 6U) == 0U) {
                    push_f(g_st.f_acc[0], g_st.ax); push_f(g_st.f_acc[1], g_st.ay); push_f(g_st.f_acc[2], g_st.az);
                    push_f(g_st.f_gyr[0], g_st.gx); push_f(g_st.f_gyr[1], g_st.gy); push_f(g_st.f_gyr[2], g_st.gz);
                }
            }
            if (!g_st.en_env) env_valid = pressure_valid = false;
            if (g_st.en_env && (tick % 6U) == 0U) {
                read_dps368(&g_st.press_hpa, &g_st.alt_m);
                push_f(g_st.f_prs, g_st.press_hpa);
            }
            static TickType_t previous_sample = 0U;
            float dt = previous_sample ? (float)(sample_tick - previous_sample) / (float)configTICK_RATE_HZ : 0.04f;
            previous_sample = sample_tick;
            mag_valid = false;
            if (g_st.en_mag) bmm350_poll(&g_st, dt);
            /* Periodic self-recovery if BMI270 or BMM350 failed boot init */
            static uint8_t s_sens_retry_cnt = 0U;
            if ((tick % 250U) == 124U && s_sens_retry_cnt < 5U &&
                ((g_st.en_imu && !g_st.imu_ok) || (g_st.en_mag && !g_st.mag_ok))) {
                s_sens_retry_cnt++;
                if (g_st.en_imu && !g_st.imu_ok) g_st.imu_ok = bmi270_setup();
                if (g_st.en_env && !baro_cal.ready) dps368_setup();
                if (g_st.en_mag && !g_st.mag_ok) g_st.mag_ok = bmm350_setup();
            }
            if (g_st.en_radar && g_st.radar_stream_ok &&
                (now_tick - s_rdr_last_tick) > pdMS_TO_TICKS(1500U)) {
                Cy_SCB_SPI_AbortTransfer(CYBSP_SPI_CONTROLLER_HW, &spi3_ctx);
                s_rdr_last_tick = now_tick;
            }
            /* A watchdog retry is not a new observation. Expire stale tracks
             * before sending motion to the logger or anomaly detector. */
            TickType_t radar_now = xTaskGetTickCount();
            if (!g_st.en_radar || !g_st.radar_stream_ok ||
                radar_now - s_rdr_valid_tick > pdMS_TO_TICKS(500U)) {
                g_st.radar_target_active = false;
                g_st.radar_tgt_count = g_st.radar_peak_bin = 0U;
                g_st.radar_range_m = g_st.radar_speed_mps = 0.0f;
                g_st.radar_snr_db = g_st.radar_motion = 0.0f;
                memset(g_st.radar_bins, 0, sizeof(g_st.radar_bins));
            }
            if (dt > 0.25f) dt = 0.25f;
            if (stream_sensors_to_cm55(&g_st, dt, s_path_reset_req) && imu_valid) s_path_reset_req = false;
        }
        if (g_st.screen == SCR_LOG && (tick % 10U) == 0U) {
            refresh_log_view(&g_st);
        }
        if ((tick % 14U) == 0U && g_st.en_env) sht40_trigger();
        if ((tick % 14U) == 2U && g_st.en_env) {
            sht40_collect(&g_st.temp_c, &g_st.hum_pct);
            push_f(g_st.f_env1[0], g_st.temp_c);
            push_f(g_st.f_env1[1], g_st.hum_pct);
        }
        if ((tick % 30U) == 0U) {
            if (g_st.ble_init_ok) {
                g_st.ble_best_dist_m = ble_rssi_to_dist(g_st.ble_best_rssi);
                for (uint8_t b = 0U; b < g_st.ble_dev_count && b < 3U; b++) {
                    g_st.ble_devs[b].dist_m = ble_rssi_to_dist(g_st.ble_devs[b].rssi);
                }
                push_f(g_st.f_ble, (float)g_st.ble_best_rssi);
            }
            static const char * const ml_names[4] = { "UNL", "DRONE", "SAFE", "WATER" };
            uint8_t mlc = AEGIS_TTS_IPC->ml_class & 3U;
            klog_dcache_inval((volatile void *)KLOG_HDR, sizeof(klog_hdr_t));
            bool klog_ok = (KLOG_HDR->magic == KLOG_MAGIC);
            printf("NAV2 path=%.3f home=%.3f yaw=%.1f fix=%u cal=%u turn=%.0f radar_m=%.3f bin=%u frames=%lu\r\n",
                   (double)g_st.path_dist_m,(double)g_st.home_dist_m,(double)g_st.path_yaw_deg,
                   (unsigned)g_st.home_pose_valid,s_magcal.active ? 2U : (unsigned)s_magcal.calibrated,
                   (double)s_magcal.turn,(double)g_st.radar_range_m,(unsigned)g_st.radar_peak_bin,
                   (unsigned long)s_rdr_frames);
            printf("T=%.2fC P=%.2fhPa ACC=%.2fg MAG=%.1fuT RDR_SNR=%.1fDB RDR_SPD=%.2fM/S M33=%u%% M55=%u%% AI_AUD=%s:%u%% LOG=%u%%(S=%lu/W=%lu/V=%lu/Y=%lu,P=%lu) STG=%u BLE=%s(%u)\r\n",
                   (double)g_st.temp_c, (double)g_st.press_hpa, (double)g_st.accel_g,
                   (double)g_st.mag_tot, (double)g_st.radar_snr_db, (double)g_st.radar_speed_mps,
                   (unsigned)g_st.m33_load_pct, (unsigned)g_st.m55_load_pct,
                   ml_names[mlc], (unsigned)AEGIS_TTS_IPC->ml_conf_pct,
                   (unsigned)AEGIS_TTS_IPC->log_used_pct,
                   (unsigned long)(klog_ok ? KLOG_HDR->sens_count : 0UL),
                   (unsigned long)(klog_ok ? KLOG_HDR->warn_count : 0UL),
                   (unsigned long)(klog_ok ? KLOG_HDR->voice_count : 0UL),
                   (unsigned long)(klog_ok ? KLOG_HDR->sys_count : 0UL),
                   (unsigned long)AEGIS_TTS_IPC->log_prunes, (unsigned)AEGIS_TTS_IPC->storage_ok,
                   g_st.ble_status[0] ? g_st.ble_status : "WAIT", (unsigned)g_st.ble_dev_count);
            {
                static uint32_t s_prev_sps = 0U, s_prev_frm = 0U;
                uint32_t cur_sps = s_pdm_samples_total;
                uint32_t cur_frm = AEGIS_TTS_IPC->va_diag_frames;
                printf("VA_DIAG: sps=%lu ovf=%lu frm/s=%lu tot_frm=%lu dt_max_us=%lu rms=%lu pk=%lu clip=%lu sod=%lu ww=%lu ww_no=%lu cmd=%lu to=%lu\r\n",
                       (unsigned long)(cur_sps - s_prev_sps),
                       (unsigned long)s_pdm_ovf_cnt,
                       (unsigned long)(cur_frm - s_prev_frm),
                       (unsigned long)cur_frm,
                       (unsigned long)AEGIS_TTS_IPC->va_diag_dt_max_us,
                       (unsigned long)AEGIS_TTS_IPC->va_diag_rms,
                       (unsigned long)AEGIS_TTS_IPC->va_diag_peak,
                       (unsigned long)AEGIS_TTS_IPC->va_diag_clip,
                       (unsigned long)AEGIS_TTS_IPC->va_diag_sod,
                       (unsigned long)AEGIS_TTS_IPC->va_diag_ww_det,
                       (unsigned long)AEGIS_TTS_IPC->va_diag_ww_not,
                       (unsigned long)AEGIS_TTS_IPC->va_diag_cmd_det,
                       (unsigned long)AEGIS_TTS_IPC->va_diag_cmd_to);
                {
                    klog_dcache_inval((volatile void *)&AEGIS_TTS_IPC->home_seq, 32U);
                    printf("AC_DIAG: p=[U%u,D%u,S%u,W%u] td=%u.%02u fs=%u.%02u mn=%.1f rl=%.1f wh=%u/%u dh=%u/%u\r\n",
                           (unsigned)AEGIS_TTS_IPC->ac_p[0], (unsigned)AEGIS_TTS_IPC->ac_p[1],
                           (unsigned)AEGIS_TTS_IPC->ac_p[2], (unsigned)AEGIS_TTS_IPC->ac_p[3],
                           (unsigned)(AEGIS_TTS_IPC->ac_tdiff_x100 / 100U), (unsigned)(AEGIS_TTS_IPC->ac_tdiff_x100 % 100U),
                           (unsigned)(AEGIS_TTS_IPC->ac_fstd_x100 / 100U), (unsigned)(AEGIS_TTS_IPC->ac_fstd_x100 % 100U),
                           (double)AEGIS_TTS_IPC->ac_mel_mn_x10 * 0.1,
                           (double)AEGIS_TTS_IPC->ac_mel_rl_x10 * 0.1,
                           (unsigned)AEGIS_TTS_IPC->ac_whits_3s, (unsigned)AEGIS_TTS_IPC->ac_wbkts_3s,
                           (unsigned)AEGIS_TTS_IPC->ac_dhits_3s, (unsigned)AEGIS_TTS_IPC->ac_dbkts_3s);
                }
                s_prev_sps = cur_sps;
                s_prev_frm = cur_frm;
            }
        }
        g_st.uptime_sec = (uint32_t)((now_tick - uptime_start) / pdMS_TO_TICKS(1000U));
        if (g_st.toast_ticks > 0U) g_st.toast_ticks--;

        int stab = 100 - (int)(fabsf(g_st.accel_g - 1.0f) * 120.0f);
        g_st.imu_pct = (uint8_t)((stab < 10) ? 10 : (stab > 100 ? 100 : stab));
        int env = 100 - (int)(fabsf(g_st.temp_c - 25.0f) * 2.0f);
        g_st.env_pct = (uint8_t)((env < 20) ? 20 : (env > 100 ? 100 : env));
        g_st.core_pct = (uint8_t)((g_st.imu_pct + g_st.env_pct) / 2U);
        g_st.climate_valid = env_valid;
        g_st.pressure_valid = pressure_valid;

        if (AEGIS_TTS_IPC->magic == AEGIS_TTS_MAGIC) {
            g_st.m55_load_pct = (uint8_t)AEGIS_TTS_IPC->m55_load_pct;
            g_st.orb_ack_seq  = AEGIS_TTS_IPC->orb_ack_seq;
            g_st.anom_score   = AEGIS_TTS_IPC->anom_score;
            uint32_t frames=AEGIS_TTS_IPC->va_diag_frames;
            if (frames != reply_voice_frames) {
                reply_voice_frames=frames;
                reply_voice_tick=now_tick;
                reply_voice_seen=true;
            }
            kepler_observe(&brief, AEGIS_TTS_IPC->sens_rd_idx, g_st.uptime_sec, g_st.anom_en);
            g_st.log_used_pct = AEGIS_TTS_IPC->log_used_pct;
            AEGIS_TTS_IPC->cfg_anom_en     = g_st.anom_en ? 1U : 0U;
            AEGIS_TTS_IPC->cfg_va_en       = g_st.va_en ? 1U : 0U;
            AEGIS_TTS_IPC->cfg_log_en      = g_st.en_log ? 1U : 0U;
            AEGIS_TTS_IPC->cfg_mic_en      = g_st.en_mic ? 1U : 0U;
            AEGIS_TTS_IPC->cfg_anom_thresh = g_st.anom_thresh;
            if ((tick % 4U) == 0U) {
                klog_dcache_inval((volatile void *)&AEGIS_TTS_IPC->home_seq, 32U);
                g_st.ml_class    = AEGIS_TTS_IPC->ml_class;
                g_st.ml_conf_pct = AEGIS_TTS_IPC->ml_conf_pct;
                for (int aci = 0; aci < 4; aci++) g_st.ac_p[aci] = AEGIS_TTS_IPC->ac_p[aci];
                g_st.ac_whits_3s = AEGIS_TTS_IPC->ac_whits_3s;
                g_st.ac_dhits_3s = AEGIS_TTS_IPC->ac_dhits_3s;
            }
            if (!g_st.screen_off && g_st.screen == SCR_MAIN && (tick % 2U) == 0U &&
                AEGIS_TTS_IPC->orb_req_seq == AEGIS_TTS_IPC->orb_ack_seq) {
                AEGIS_TTS_IPC->orb_ax_q8 = (int16_t)(g_st.ax * 256.0f);
                AEGIS_TTS_IPC->orb_ay_q8 = (int16_t)(g_st.ay * 256.0f);
                AEGIS_TTS_IPC->orb_pulse = g_st.audio_pulse;
                AEGIS_TTS_IPC->orb_theme = g_st.theme_id;
                AEGIS_TTS_IPC->orb_anim  = (uint16_t)g_st.anim_phase;
                for (int b = 0; b < 11; b++) AEGIS_TTS_IPC->orb_bands[b] = g_st.audio_mesh[1 + b][7];
                __DSB();
                AEGIS_TTS_IPC->orb_req_seq++;
            }
            uint32_t vseq = AEGIS_TTS_IPC->va_cmd_seq;
            if (vseq != prev_va_seq) {
                prev_va_seq = vseq;
                __DSB();
                uint32_t ev = AEGIS_TTS_IPC->va_event;
                int32_t intent = AEGIS_TTS_IPC->va_intent;
                uint32_t nvar = AEGIS_TTS_IPC->va_num_var;
                if (nvar > 4U) nvar = 4U;
                int32_t value = nvar ? AEGIS_TTS_IPC->va_var_val[0] : -1;
                __DMB();
                if (vseq != AEGIS_TTS_IPC->va_cmd_seq) continue;

                if (ev == 1U) {
                    s_ab_ww++;
                    board_io_spark();
                    s_va_listening = true;
                    g_st.voice_listening = true;
                    if (s_espeak_playing) s_ab_ww_espeak++;
                    printf("VA_NPU: WAKE_WORD detected [t=%lus espeak=%u ww_cnt=%lu]\r\n",
                           (unsigned long)g_st.uptime_sec, (unsigned)(s_espeak_playing ? 1U : 0U),
                           (unsigned long)s_ab_ww);
                    hud_show_toast(&g_st, "KEPLER: LISTENING...");
                    g_st.toast_ticks = 250U;
                    tactile_feedback(&g_st, TAC_WAKE);
                    ui_dirty = true;
                } else if (ev == 4U || ev == 5U) {
                    s_ab_to++;
                    s_ab_rearm++;
                    s_va_listening = false;
                    g_st.voice_listening = false;
                    g_st.toast_ticks = 0U;
                    ui_dirty = true;
                    printf("VA_NPU: %s -> REARM WWD [t=%lus to_cnt=%lu rearm=%lu]\r\n",
                           (ev == 4U) ? "CMD_TIMEOUT" : "CMD_SILENCE_TO",
                           (unsigned long)g_st.uptime_sec, (unsigned long)s_ab_to, (unsigned long)s_ab_rearm);
                } else if (ev == 3U) {
                    s_ab_cmd++;
                    s_ab_rearm++;
                    s_va_listening = false;
                    g_st.voice_listening = false;
                    ui_dirty = true;
                    const char *iname = "UNKNOWN";
                    switch (intent) {
                        case KEPLER_ASSITANT_INTENT_SystemStatus:      iname = "SystemStatus"; break;
                        case KEPLER_ASSITANT_INTENT_target_screen:     iname = "target_screen"; break;
                        case KEPLER_ASSITANT_INTENT_LastEvent:         iname = "LastEvent"; break;
                        case KEPLER_ASSITANT_INTENT_ThreatReport:      iname = "StatusReport"; break;
                        case KEPLER_ASSITANT_INTENT_EventHistory:      iname = "EventHistory"; break;
                        case KEPLER_ASSITANT_INTENT_Environment:       iname = "Environment"; break;
                        case KEPLER_ASSITANT_INTENT_SensorHealth:      iname = "SensorHealth"; break;
                        case KEPLER_ASSITANT_INTENT_FindHome:          iname = "FindHome"; break;
                        case KEPLER_ASSITANT_INTENT_ShowMap:           iname = "ShowMap"; break;
                        case KEPLER_ASSITANT_INTENT_DistanceTravelled: iname = "DistanceTravelled"; break;
                        case KEPLER_ASSITANT_INTENT_Heading:           iname = "Heading"; break;
                        case KEPLER_ASSITANT_INTENT_StealthMode:       iname = "StealthMode"; break;
                        case KEPLER_ASSITANT_INTENT_GuardianMode:      iname = "GuardianMode"; break;
                        case KEPLER_ASSITANT_INTENT_PowerSave:         iname = "PowerSave"; break;
                        case KEPLER_ASSITANT_INTENT_NormalMode:        iname = "NormalMode"; break;
                        case KEPLER_ASSITANT_INTENT_lights_on_or_off:  iname = "lights_on_or_off"; break;
                        case KEPLER_ASSITANT_INTENT_volume_percent:    iname = "volume_percent"; break;
                        case KEPLER_ASSITANT_INTENT_DisplayOff:        iname = "DisplayOff"; break;
                        case KEPLER_ASSITANT_INTENT_DisplayOn:         iname = "DisplayOn"; break;
                        case KEPLER_ASSITANT_INTENT_MainScreen:        iname = "MainScreen"; break;
                        case KEPLER_ASSITANT_INTENT_Acknowledge:       iname = "Acknowledge"; break;
                        case KEPLER_ASSITANT_INTENT_Identity:          iname = "Identity"; break;
                        case KEPLER_ASSITANT_INTENT_Capabilities:      iname = "Capabilities"; break;
                        case KEPLER_ASSITANT_INTENT_MissionReport:     iname = "MissionReport"; break;
                        case KEPLER_ASSITANT_INTENT_Repeat:            iname = "Repeat"; break;
                        case KEPLER_ASSITANT_INTENT_FindBeacon:        iname = "FindBeacon"; break;
                        case KEPLER_ASSITANT_INTENT_SetHome:           iname = "SetHome"; break;
                        case KEPLER_ASSITANT_INTENT_ActiveScan:        iname = "ActiveScan"; break;
                        default: break;
                    }
                    printf("VA_NPU: intent=%s (id=%ld / 0x%02lX) nvar=%lu cmd=\"%s\"",
                           iname, (long)intent, (unsigned long)intent,
                           (unsigned long)nvar, AEGIS_TTS_IPC->va_cmd_text);
                    for (uint32_t vi = 0U; vi < nvar; vi++) {
                        int32_t vval  = AEGIS_TTS_IPC->va_var_val[vi];
                        int32_t vunit = AEGIS_TTS_IPC->va_var_unit[vi];
                        printf(" var[%lu]=(val=%ld,unit=%ld)", (unsigned long)vi, (long)vval, (long)vunit);
                    }
                    printf("\r\n");

                    {
                        char cmd_toast[32];
                        format_va_toast(intent, nvar, value, cmd_toast, sizeof(cmd_toast));
                        hud_show_toast(&g_st, cmd_toast);
                        printf("VA_EXEC: %s\r\n", cmd_toast);
                    }
                    handle_va_command(intent, nvar, value);
                }
            }
            uint32_t pseq = AEGIS_TTS_IPC->path_seq;
            if (pseq != s_prev_path_seq) {
                s_prev_path_seq = pseq;
                __DSB();
                g_st.path_count   = AEGIS_TTS_IPC->path_count;
                g_st.path_head    = AEGIS_TTS_IPC->path_head;
                g_st.path_dist_m  = AEGIS_TTS_IPC->path_dist_m;

                memcpy(g_st.path_x, AEGIS_TTS_IPC->path_x, sizeof(g_st.path_x));
                memcpy(g_st.path_y, AEGIS_TTS_IPC->path_y, sizeof(g_st.path_y));
            }
        }

        /* Composite containment fusion, ACK hysteresis, 4-ch LEDs & servo @ 50 Hz */
        update_containment_and_io(now_tick);

        /* Throttle SPI HUD refresh to ~12.5 Hz (immediate on UI event) to keep CM33 <= 30% */
        if (!g_st.screen_off && (ui_dirty || (tick % 4U) == 0U)) {
            if (xSemaphoreTake(g_hud_mtx, pdMS_TO_TICKS(5)) == pdTRUE) {
                g_snap = g_st;
                xSemaphoreGive(g_hud_mtx);
            } else {
                g_snap = g_st;
            }
            hud_draw_dynamic(&g_snap);
        }

        g_st.anim_phase++;
        tick++;
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(20));
    }
}

static volatile uint32_t s_idle_cyc = 0U;
static volatile uint32_t s_idle_prev = 0U;
static uint32_t s_win_start = 0U;

void vApplicationIdleHook(void)
{
    uint32_t now = DWT->CYCCNT;
    uint32_t dt = now - s_idle_prev;
    if (dt < 40000U) s_idle_cyc += dt;
    s_idle_prev = now;

    uint32_t el = now - s_win_start;
    if (el >= 100000000U) {
        uint32_t idle_pct = (uint32_t)(((uint64_t)s_idle_cyc * 100ULL) / (uint64_t)el);
        if (idle_pct > 100U) idle_pct = 100U;
        g_st.m33_load_pct = (uint8_t)(100U - idle_pct);
        s_idle_cyc = 0U;
        s_win_start = now;
    }
}

void HardFault_Handler(void)
{
    printf("\r\n!!! HARDFAULT !!!\r\n");
    for (;;) {}
}

void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
    (void)xTask;
    printf("\r\n!!! STACK OVERFLOW: %s !!!\r\n", pcTaskName ? pcTaskName : "?");
    for (;;) {}
}

void vApplicationMallocFailedHook(void)
{
    printf("\r\n!!! MALLOC FAILED !!!\r\n");
    for (;;) {}
}

int main(void)
{
    if (CY_RSLT_SUCCESS != cybsp_init()) CY_ASSERT(0);
    board_io_init();
    __enable_irq();
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    s_win_start = DWT->CYCCNT;
    memset((void *)HUD_FB_DESC_ADDR, 0, sizeof(hud_fb_desc_t));
    memset((void *)HUD_STATIC_FB_ADDR, 0, HUD_FB_BYTES);
    memset((void *)HUD_WORK_FB_ADDR, 0, HUD_FB_BYTES);
    init_retarget_io();
    printf("\r\n=== KEPLER-E84 FREERTOS LAUNCH ===\r\n");

    (void)hyperram_init();
    {
        volatile uint32_t ext_flash_val = *(volatile uint32_t *)0x61000000UL;
        printf("EXT_FLASH S25HS512T 48MB @ 0x61000000: OK (0x%08lX)\r\n", (unsigned long)ext_flash_val);
    }
    memset(AEGIS_TTS_IPC, 0, sizeof(aegis_tts_ipc_t));
    __DSB();
    Cy_SysEnableCM55(MXCM55, CYMEM_CM33_0_m55_nvm_START + CYBSP_MCUBOOT_HEADER_SIZE, 10U);
    printf("CM55 BOOTED @ 0x%08lX\r\n", (unsigned long)(CYMEM_CM33_0_m55_nvm_START + CYBSP_MCUBOOT_HEADER_SIZE));

    g_hud_mtx = xSemaphoreCreateMutex();
    g_audio_mtx = xSemaphoreCreateMutex();
    g_tts_queue = xQueueCreate(4U, 156U);
    g_st.temp_c = 25.0f; g_st.hum_pct = 50.0f; g_st.press_hpa = 1013.0f;
    g_st.accel_g = 1.0f; g_st.az = 1.0f; g_st.wifi_best_rssi = -100;
    g_st.ble_best_rssi = -100; g_st.ble_best_dist_m = 99.9f; g_st.vol_pct = 70U; g_st.bl_pct = 80U;
    kt_reset(&g_st.tuning);
    g_st.anom_en = true; g_st.anom_thresh = 60U; g_st.va_en = true; g_st.tactile_en = true;
    g_st.en_radar = true; g_st.en_imu = true; g_st.en_env = true; g_st.en_mag = true;
    g_st.en_mic = true; g_st.en_wifi = true; g_st.en_ble = true; g_st.en_log = true;
    g_st.flashlight_mode = (uint8_t)FL_OFF;
    g_st.warn_level = (uint8_t)WARN_NOMINAL;
    g_st.servo_deg = board_io_get_servo_deg();
    for (int i = 0; i < HIST_LEN; i++) {
        g_st.f_acc[2][i] = 1.0f; g_st.f_env1[0][i] = 25.0f;
        g_st.f_prs[i] = 1013.0f; g_st.f_wifi[i] = -95.0f; g_st.f_ble[i] = -95.0f;
    }

    xTaskCreate(task_hud, "HUD", 2048U, NULL, 2, &s_hud_task);
    vTaskStartScheduler();
    for (;;) {}
}
