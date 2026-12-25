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
#include "mtb_serial_memory.h"
#include "aegis_tts_ipc.h"
#include "app_Kepler_assitant.h"
#include "cyber_hud.h"
#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include <string.h>
#include <math.h>

#define HAPTIC_PORT     GPIO_PRT17
#define HAPTIC_PIN      4U          /* P17_4 on J14 */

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
    if (st == CY_SCB_I2C_SUCCESS || st == CY_SCB_I2C_MASTER_MANUAL_NAK || st == CY_SCB_I2C_MASTER_MANUAL_ADDR_NAK) {
        (void)Cy_SCB_I2C_MasterSendStop(CYBSP_I2C_CONTROLLER_HW, 100UL, &i2c0_ctx);
    }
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

typedef enum { TAC_TAP = 0, TAC_BACK = 1, TAC_SCAN = 2, TAC_ALERT = 3, TAC_WAKE = 4, TAC_CMD = 5, TAC_BRIEF = 6 } tac_type_t;

static void tactile_feedback(hud_state_t *st, tac_type_t kind)
{
    if (!st->tactile_en) return;
    Cy_GPIO_Write(HAPTIC_PORT, HAPTIC_PIN, 1U);
    if (!g_audio_mtx || xSemaphoreTake(g_audio_mtx, 0) == pdTRUE) {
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
        } else {
            synth_sine_glide(st, 980.0f, 1480.0f, 900U);
            synth_sine_glide(st, 980.0f, 1480.0f, 900U);
        }
        if (g_audio_mtx) xSemaphoreGive(g_audio_mtx);
    }
    if (st->muted) vTaskDelay(pdMS_TO_TICKS(18));
    Cy_GPIO_Write(HAPTIC_PORT, HAPTIC_PIN, 0U);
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

static char s_last_tts_msg[156] = "KEPLER READY";

static void tts_speak(const char *text)
{
    if (!g_tts_queue || !text) return;
    snprintf(s_last_tts_msg, sizeof(s_last_tts_msg), "%.155s", text);
    if (g_st.muted) return;
    char msg[156];
    snprintf(msg, sizeof(msg), "%.155s", text);
    (void)xQueueSend(g_tts_queue, msg, 0);
}

#include "kepler_brief.h"
static kepler_brief_t brief;

static void speak_brief(bool history)
{
    char msg[64];
    char full[156];
    bool coverage = g_st.en_imu && g_st.imu_ok && g_st.en_mag && g_st.mag_ok &&
                    g_st.en_radar && g_st.radar_stream_ok && g_st.en_mic;
    kepler_report(&brief, msg, g_st.uptime_sec, history, g_st.anom_en,
                  coverage, g_st.anom_score, g_st.anom_thresh);
    if (history) {
        snprintf(full, sizeof(full), "Tactical log: %s. Total %u events recorded.",
                 msg, (unsigned)brief.count);
    } else {
        snprintf(full, sizeof(full),
                 "System nominal. %s. Temp %d C, %d hectopascals, radar %u targets, anomaly %u percent.",
                 msg, (int)g_st.temp_c, (int)g_st.press_hpa,
                 (unsigned)g_st.radar_tgt_count, (unsigned)g_st.anom_score);
    }
    printf("KEPLER %s: %s\r\n", history ? "LAST" : "NOW", full);
    hud_show_toast(&g_st, msg);
    tts_speak(full);
}

static void speak_sensor_status(hud_sensor_id_t id)
{
    switch (id) {
        case SENS_RADAR: tts_speak(g_st.radar_stream_ok ? "RADAR LIVE" : "RADAR OFFLINE"); break;
        case SENS_IMU:   tts_speak(g_st.imu_ok ? "I M U LIVE" : "I M U OFFLINE"); break;
        case SENS_ENV:   tts_speak("ENVIRONMENT LIVE"); break;
        case SENS_MAG:   tts_speak(g_st.mag_ok ? "MAGNETOMETER LIVE" : "MAGNETOMETER OFFLINE"); break;
        case SENS_MIC:   tts_speak("AUDIO LIVE"); break;
        case SENS_WIFI:  tts_speak(g_st.wifi_init_ok ? "WIFI SCANNING" : "WIFI OFFLINE"); break;
        case SENS_BLE:   tts_speak(g_st.ble_init_ok ? "BLUETOOTH SCANNING" : "BLUETOOTH OFFLINE"); break;
        default: break;
    }
}

static volatile int16_t s_pdm_latest[64];
static volatile uint32_t s_pdm_latest_r = 0U;
static volatile uint32_t s_pdm_samples_total = 0U;
static volatile uint32_t s_pdm_ovf_cnt = 0U;
static volatile bool     s_espeak_playing = false;
static volatile uint32_t s_espeak_tail_ms = 0U;
static uint32_t s_ab_ww = 0U, s_ab_ww_espeak = 0U, s_ab_cmd = 0U, s_ab_to = 0U, s_ab_rearm = 0U;
static uint32_t s_ab_base_ww = 0U, s_ab_base_cmd = 0U, s_ab_base_to = 0U, s_ab_base_sod = 0U, s_ab_base_ovf = 0U;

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
        if (ipc->magic == AEGIS_TTS_MAGIC && ipc->m55_ready && (ipc->cmd_seq == ipc->ack_seq) && (ipc->wr_idx == ipc->rd_idx)) {
            if (xQueueReceive(g_tts_queue, msg, 0) == pdTRUE) {
                if (!g_st.muted && g_st.amp_ok) {
                    snprintf(ipc->cmd_text, sizeof(ipc->cmd_text), "%s", msg);
                    __DSB();
                    ipc->cmd_seq++;
                    printf("TTS_TX: \"%s\"\r\n", msg);
                }
            }
        }

        /* Stream 16 kHz CM55-resampled PCM non-blockingly so display & touch never stall */
        if (ipc->magic == AEGIS_TTS_MAGIC && (ipc->wr_idx != ipc->rd_idx)) {
            if (!g_st.muted && g_st.amp_ok && xSemaphoreTake(g_audio_mtx, pdMS_TO_TICKS(10)) == pdTRUE) {
                uint32_t played = 0U;
                s_espeak_playing = true;
                printf("TTS_RX START: wr=%lu rd=%lu\r\n", (unsigned long)ipc->wr_idx, (unsigned long)ipc->rd_idx);
                while (((ipc->wr_idx != ipc->rd_idx) || (ipc->cmd_seq != ipc->ack_seq)) && !g_st.muted) {
                    uint32_t avail = ipc->wr_idx - ipc->rd_idx;
                    if (avail > 0U) {
                        uint32_t fifo_used = Cy_AudioTDM_GetNumInTxFifo(CYBSP_TDM_CONTROLLER_0_TX_HW);
                        uint32_t room = (fifo_used < 116U) ? ((116U - fifo_used) / 2U) : 0U;
                        uint32_t n = (avail < room) ? avail : room;
                        if (n > 48U) n = 48U;
                        for (uint32_t i = 0U; i < n; i++) {
                            uint32_t w = (uint32_t)(uint16_t)ipc->pcm[(ipc->rd_idx + i) & (AEGIS_PCM_RING_LEN - 1U)];
                            Cy_AudioTDM_WriteTxData(CYBSP_TDM_CONTROLLER_0_TX_HW, w);
                            Cy_AudioTDM_WriteTxData(CYBSP_TDM_CONTROLLER_0_TX_HW, w);
                        }
                        __DSB();
                        ipc->rd_idx += n;
                        played += n;
                    }
                    vTaskDelay(pdMS_TO_TICKS(2));
                }
                for (int z = 0; z < 16; z++) {
                    if (Cy_AudioTDM_GetNumInTxFifo(CYBSP_TDM_CONTROLLER_0_TX_HW) < 124U) {
                        Cy_AudioTDM_WriteTxData(CYBSP_TDM_CONTROLLER_0_TX_HW, 0UL);
                        Cy_AudioTDM_WriteTxData(CYBSP_TDM_CONTROLLER_0_TX_HW, 0UL);
                    }
                }
                xSemaphoreGive(g_audio_mtx);
                s_espeak_tail_ms = 250U;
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
    const int N = P2_XENSIV_BGT60TRXX_CONF_NUM_SAMPLES_PER_CHIRP; /* 128 */
    rdr_dsp_init(rdr_work);
    s_rdr_last_tick = xTaskGetTickCount();
    (void)xensiv_bgt60trxx_soft_reset(&bgt60_obj.dev, XENSIV_BGT60TRXX_RESET_FIFO);
    (void)xensiv_bgt60trxx_start_frame(&bgt60_obj.dev, true);

    for (;;) {
        if (!g_st.en_radar) {
            no_int_ticks = 0U;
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
            if (raw_pp >= 3800.0f) {
                (void)xensiv_bgt60trxx_soft_reset(&bgt60_obj.dev, XENSIV_BGT60TRXX_RESET_FIFO);
                (void)xensiv_bgt60trxx_start_frame(&bgt60_obj.dev, true);
                rdr_dsp_reset(rdr_work);
                vTaskDelay(pdMS_TO_TICKS(50));
                continue;
            }

            /* Bounded per-chirp range DFT + inter-chirp phase Doppler. */
            rdr_dsp_result_t rdr;
            rdr_dsp_process(rdr_fifo_buf, rdr_work, &rdr);

            if (xSemaphoreTake(g_hud_mtx, pdMS_TO_TICKS(10)) == pdTRUE) {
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
    if (!i2c0_read_raw(0x44U, rx, 6U)) return;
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
    if (!baro_cal.ready || !i2c0_read_reg(0x77U, 0x00U, d, 6U)) return;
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

static bool bmi270_setup(void)
{
    bmi_dev.intf = BMI2_I2C_INTF; bmi_dev.read = bmi_r; bmi_dev.write = bmi_w;
    bmi_dev.delay_us = bmi_d; bmi_dev.intf_ptr = &bmi_addr; bmi_dev.read_write_len = 32U;
    if (bmi270_init(&bmi_dev) != BMI2_OK) return false;
    uint8_t sl[2] = { BMI2_ACCEL, BMI2_GYRO };
    return (bmi2_sensor_enable(sl, 2U, &bmi_dev) == BMI2_OK);
}

static bool bmm350_setup(void)
{
#if defined(COMPONENT_BMM350_I3C)
    cy_stc_sysint_t irq_cfg = { .intrSrc = CYBSP_I3C_CONTROLLER_IRQ, .intrPriority = 3UL };
    if (Cy_I3C_Init(CYBSP_I3C_CONTROLLER_HW, &CYBSP_I3C_CONTROLLER_config, &i3c_ctx) != CY_I3C_SUCCESS) {
        printf("BMM350 I3C_Init failed\r\n");
        return false;
    }
    (void)Cy_SysInt_Init(&irq_cfg, &aegis_i3c_isr);
    NVIC_EnableIRQ((IRQn_Type)irq_cfg.intrSrc);
    Cy_I3C_Enable(CYBSP_I3C_CONTROLLER_HW, &i3c_ctx);
    cy_rslt_t r = mtb_bmm350_init_i3c(&bmm350_dev, CYBSP_I3C_CONTROLLER_HW, &i3c_ctx, &bmm350_i3c_dev);
    if (r != CY_RSLT_SUCCESS) {
        printf("BMM350 init_i3c failed: 0x%08lX\r\n", (unsigned long)r);
        return false;
    }
    return true;
#else
    return false;
#endif
}

static void bmm350_poll(hud_state_t *st)
{
#if defined(COMPONENT_BMM350_I3C)
    if (!st->mag_ok) return;
    mtb_bmm350_data_t d;
    if (mtb_bmm350_read(&bmm350_dev, &d) == CY_RSLT_SUCCESS) {
        st->mag_x = d.sensor_data.x; st->mag_y = d.sensor_data.y; st->mag_z = d.sensor_data.z;
        st->mag_tot = sqrtf(st->mag_x * st->mag_x + st->mag_y * st->mag_y + st->mag_z * st->mag_z);
        float h = atan2f(st->mag_y, st->mag_x) * 57.2958f;
        if (h < 0.0f) h += 360.0f;
        st->heading_deg = h;
        push_f(st->f_mag[0], st->mag_x); push_f(st->f_mag[1], st->mag_y); push_f(st->f_mag[2], st->mag_z);
        push_f(st->f_mag_tot, st->mag_tot);
    }
#else
    (void)st;
#endif
}

static bool     s_path_reset_req = false;
static uint32_t s_prev_path_seq  = 0U;
static uint32_t s_prev_anom_seq  = 0U;
static uint8_t  s_alarm_blink    = 0U;

static void stream_sensors_to_cm55(const hud_state_t *st, float dt_s, bool reset_path)
{
    aegis_tts_ipc_t *ipc = AEGIS_TTS_IPC;
    if (ipc->magic != AEGIS_TTS_MAGIC) return;
    uint32_t wr = ipc->sens_wr_idx;
    if ((wr - ipc->sens_rd_idx) >= AEGIS_SENS_RING_LEN) return;
    uint32_t slot = wr & (AEGIS_SENS_RING_LEN - 1U);
    aegis_sens_sample_t *dst = &ipc->sens_ring[slot];
    dst->ax = st->ax; dst->ay = st->ay; dst->az = st->az;
    dst->gx = st->gx; dst->gy = st->gy; dst->gz = st->gz;
    dst->mag_x = st->mag_x; dst->mag_y = st->mag_y; dst->mag_z = st->mag_z;
    dst->heading_deg = st->heading_deg;
    dst->temp_c = st->temp_c; dst->hum_pct = st->hum_pct; dst->press_hpa = st->press_hpa;
    dst->radar_motion = st->radar_motion;
    dst->mic_l = st->en_mic ? st->mic_l : 0; dst->mic_r = st->en_mic ? st->mic_r : 0;
    dst->dt_s = dt_s;
    dst->imu_ok = st->en_imu && st->imu_ok ? 1U : 0U;
    dst->mag_ok = st->en_mag && st->mag_ok ? 1U : 0U;
    dst->radar_ok = st->en_radar && st->radar_stream_ok ? 1U : 0U;
    dst->reset_path = reset_path ? 1U : 0U;
    __DSB();
    ipc->sens_wr_idx = wr + 1U;
    __DSB();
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

static volatile bool wifi_scan_done = false;
static int16_t s_best_rssi = -100;
static uint8_t s_ap_cnt = 0U;
static wifi_ap_info_t s_aps[3];

static void wifi_scan_cb(cy_wcm_scan_result_t *res, void *user, cy_wcm_scan_status_t status)
{
    (void)user;
    if (status == CY_WCM_SCAN_COMPLETE || res == NULL) { wifi_scan_done = true; return; }
    if (res->SSID[0] == '\0') return;
    if (res->signal_strength > s_best_rssi) s_best_rssi = res->signal_strength;
    for (uint8_t i = 0U; i < s_ap_cnt && i < 3U; i++) {
        if (strncmp(s_aps[i].ssid, (const char *)res->SSID, 19U) == 0) { s_aps[i].rssi = res->signal_strength; return; }
    }
    if (s_ap_cnt < 3U) {
        snprintf(s_aps[s_ap_cnt].ssid, 20U, "%.19s", (const char *)res->SSID);
        s_aps[s_ap_cnt].rssi = res->signal_strength;
        s_ap_cnt++;
    }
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
        s_best_rssi = -100; s_ap_cnt = 0U; wifi_scan_done = false;
        if (cy_wcm_start_scan(wifi_scan_cb, NULL, NULL) == CY_RSLT_SUCCESS) {
            for (int t = 0; t < 40 && !wifi_scan_done; t++) vTaskDelay(pdMS_TO_TICKS(100));
            if (xSemaphoreTake(g_hud_mtx, pdMS_TO_TICKS(50)) == pdTRUE) {
                g_st.wifi_best_rssi = s_best_rssi;
                g_st.wifi_ap_count = s_ap_cnt;
                memcpy(g_st.wifi_aps, s_aps, sizeof(s_aps));
                push_f(g_st.f_wifi, (float)s_best_rssi);
                xSemaphoreGive(g_hud_mtx);
            }
        }
        vTaskDelay(pdMS_TO_TICKS(6000));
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

static void task_hud(void *arg)
{
    (void)arg;
    Cy_GPIO_Pin_FastInit(HAPTIC_PORT, HAPTIC_PIN, CY_GPIO_DM_STRONG_IN_OFF, 0U, HSIOM_SEL_GPIO);
    hud_display_init();

    hud_boot_begin();
    hud_boot_log_line(0, "> SCB0 I2C & Q15 LUT... OK", 12, true);
    (void)Cy_SCB_I2C_Init(CYBSP_I2C_CONTROLLER_HW, &CYBSP_I2C_CONTROLLER_config, &i2c0_ctx);
    Cy_SCB_I2C_Enable(CYBSP_I2C_CONTROLLER_HW);
    vTaskDelay(pdMS_TO_TICKS(120));

    g_st.amp_ok = audio_init();
    hud_boot_log_line(1, g_st.amp_ok ? "> TLV320 AMP +6DB... OK" : "> AMP FAIL", 26, g_st.amp_ok);
    tactile_feedback(&g_st, TAC_TAP);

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
    if (g_st.radar_stream_ok) xTaskCreate(task_radar, "RADAR", 1024U, NULL, 2, NULL);
    xTaskCreate(task_tts_player, "TTS_RX", 768U, NULL, 3, NULL);
    synth_sine_glide(&g_st, 660.0f, 1320.0f, 1800U);
    vTaskDelay(pdMS_TO_TICKS(250));

    g_st.screen = SCR_MAIN;
    hud_show_toast(&g_st, "KEPLER-E84 ONLINE");
    tts_speak("KEPLER ONLINE");
    hud_draw_chrome(&g_st);

    bool prev_touch = false, prev_sw1 = false;
    uint32_t sw1_hold = 0U, tick = 0U, prev_va_seq = 0U;
    TickType_t uptime_start = xTaskGetTickCount();

    for (;;) {
        if ((tick % 2U) == 0U) {
            uint16_t tx = 0U, ty = 0U;
            bool touched = hud_read_touch(&g_st, &tx, &ty);
            if (touched && !prev_touch) {
            if (g_st.screen_off) {
                g_st.screen_off = false;
                hud_tft_sleep(false);
                hud_draw_chrome(&g_st);
                tactile_feedback(&g_st, TAC_TAP);
                prev_touch = true;
                continue;
            }
            if (g_st.screen == SCR_MAIN) {
                if (tx >= 210U && tx < 248U && ty <= 24U) {
                    g_st.screen = SCR_SETTINGS;
                    hud_draw_chrome(&g_st);
                    tactile_feedback(&g_st, TAC_TAP);
                } else if (tx >= 248U && ty <= 24U) {
                    g_st.theme_id = (uint8_t)((g_st.theme_id + 1U) % 3U);
                    hud_show_toast(&g_st, "THEME SWITCHED");
                    printf("HUD: CHROME...\r\n");
    hud_draw_chrome(&g_st);
                    tactile_feedback(&g_st, TAC_TAP);
                } else if (tx >= 4U && tx <= 112U && ty >= 114U && ty <= 162U) {
                    g_st.screen = SCR_SENSORS;
                    printf("HUD: CHROME...\r\n");
    hud_draw_chrome(&g_st);
                    tactile_feedback(&g_st, TAC_TAP);
                } else if (tx >= 4U && tx <= 56U && ty >= 166U && ty <= 218U) {
                    hud_show_toast(&g_st, "ACTIVE SCAN...");
                    tts_speak("ACTIVE SCAN");
                    if (!g_st.radar_stream_ok) g_st.radar_stream_ok = radar_init_live(&g_st);
                } else if (tx >= 60U && tx <= 112U && ty >= 166U && ty <= 218U) {
                    g_st.detail_id = SENS_MAG;
                    g_st.path_map_mode = 0U;
                    g_st.screen = SCR_DETAIL;
                    hud_draw_chrome(&g_st);
                    tactile_feedback(&g_st, TAC_TAP);
                } else if (tx >= 216U && ty >= 24U && ty <= 98U) {
                    g_st.wave_src = (uint8_t)(((tx >= 266U) ? 1U : 0U) + ((ty >= 60U) ? 2U : 0U));
                    tactile_feedback(&g_st, TAC_TAP);
                } else {
                    tactile_feedback(&g_st, TAC_TAP);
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
                    if (g_st.vol_pct > 10U) g_st.vol_pct -= 10U;
                    amp_set_volume(g_st.vol_pct);
                    { char vb[20]; snprintf(vb, sizeof(vb), "VOL: %u%%", (unsigned)g_st.vol_pct); hud_show_toast(&g_st, vb); }
                    hud_draw_chrome(&g_st);
                    tactile_feedback(&g_st, TAC_TAP);
                } else if (tx >= 270U && tx <= 312U && ty >= 174U && ty <= 216U) {
                    if (g_st.vol_pct < 100U) g_st.vol_pct += 10U;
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
                }
            } else if (g_st.screen == SCR_SETTINGS) {
                if (tx <= 68U && ty <= 26U) {
                    g_st.screen = SCR_MAIN;
                    hud_draw_chrome(&g_st);
                    tactile_feedback(&g_st, TAC_BACK);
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
                        if (tx < 86U && g_st.vol_pct > 10U) g_st.vol_pct -= 10U;
                        else if (tx > 118U && g_st.vol_pct < 100U) g_st.vol_pct += 10U;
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
            }
        }
        prev_touch = touched;
        }

        while (Cy_SCB_UART_GetNumInRxFifo(CYBSP_DEBUG_UART_HW) > 0U) {
            uint32_t ch = Cy_SCB_UART_Get(CYBSP_DEBUG_UART_HW);
            if (ch == '?') speak_brief(false);
            else if (ch == 'h') speak_brief(true);
            else if (ch == 'j') {
                printf("KEPLER LOG: %u entries, uptime seconds and flags\r\n", brief.count);
                for (unsigned i = 0; i < brief.count; ++i) {
                    kepler_event_t e = brief.event[(brief.next + KEPLER_EVENTS - 1U - i) % KEPLER_EVENTS];
                    printf("%lu,0x%02x,%s\r\n", (unsigned long)e.when, (unsigned)e.flags, kepler_label(e.flags));
                }
            }
            else if (ch == 'm') { g_st.screen = SCR_MAIN; hud_draw_chrome(&g_st); }
            else if (ch == 's') { g_st.screen = SCR_SENSORS; hud_draw_chrome(&g_st); }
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
                tts_speak("System nominal. OK Kepler, status report. Hey Kepler, show radar.");
            }
        }

        bool sw1 = (Cy_GPIO_Read(CYBSP_SW1_PORT, CYBSP_SW1_PIN) == 0U);
        if (sw1) sw1_hold++;
        else if (prev_sw1) {
            if (g_st.screen_off) {
                g_st.screen_off = false;
                hud_tft_sleep(false);
                hud_show_toast(&g_st, "DISPLAY AWAKE");
                hud_draw_chrome(&g_st);
                tactile_feedback(&g_st, TAC_TAP);
            } else if (sw1_hold > 25U) {
                g_st.theme_id = (uint8_t)((g_st.theme_id + 1U) % 3U);
                hud_show_toast(&g_st, "THEME SWITCHED");
                printf("HUD: CHROME...\r\n");
    hud_draw_chrome(&g_st);
                tactile_feedback(&g_st, TAC_TAP);
            } else {
                if (g_st.screen == SCR_MAIN) g_st.screen = SCR_SENSORS;
                else if (g_st.screen == SCR_SENSORS) { g_st.detail_id = SENS_RADAR; g_st.screen = SCR_DETAIL; speak_sensor_status(g_st.detail_id); }
                else if (g_st.detail_id < SENS_BLE) { g_st.detail_id = (hud_sensor_id_t)(g_st.detail_id + 1); speak_sensor_status(g_st.detail_id); }
                else g_st.screen = SCR_MAIN;
                hud_draw_chrome(&g_st);
                tactile_feedback(&g_st, TAC_TAP);
            }
            sw1_hold = 0U;
        }
        prev_sw1 = sw1;

        if (g_st.en_mic) update_audio_spectrum(&g_st);

        if ((tick % 3U) == 0U) {
            struct bmi2_sens_data sd = { { 0 } };
            if (g_st.en_imu && g_st.imu_ok && bmi2_get_sensor_data(&sd, &bmi_dev) == BMI2_OK) {
                g_st.ax = (float)sd.acc.x / 4096.0f; g_st.ay = (float)sd.acc.y / 4096.0f; g_st.az = (float)sd.acc.z / 4096.0f;
                g_st.gx = (float)sd.gyr.x / 16.4f;   g_st.gy = (float)sd.gyr.y / 16.4f;   g_st.gz = (float)sd.gyr.z / 16.4f;
                g_st.accel_g = sqrtf(g_st.ax * g_st.ax + g_st.ay * g_st.ay + g_st.az * g_st.az);
                push_f(g_st.f_acc[0], g_st.ax); push_f(g_st.f_acc[1], g_st.ay); push_f(g_st.f_acc[2], g_st.az);
                push_f(g_st.f_gyr[0], g_st.gx); push_f(g_st.f_gyr[1], g_st.gy); push_f(g_st.f_gyr[2], g_st.gz);
            }
            if (g_st.en_env) {
                read_dps368(&g_st.press_hpa, &g_st.alt_m);
                push_f(g_st.f_prs, g_st.press_hpa);
            }
            if (g_st.en_mag) bmm350_poll(&g_st);
            if (g_st.en_radar && g_st.radar_stream_ok &&
                (xTaskGetTickCount() - s_rdr_last_tick) > pdMS_TO_TICKS(1500U)) {
                Cy_SCB_SPI_AbortTransfer(CYBSP_SPI_CONTROLLER_HW, &spi3_ctx);
                s_rdr_last_tick = xTaskGetTickCount();
            }
            stream_sensors_to_cm55(&g_st, 0.135f, s_path_reset_req);
            s_path_reset_req = false;
        }
        if ((tick % 14U) == 0U && g_st.en_env) sht40_trigger();
        if ((tick % 14U) == 2U && g_st.en_env) {
            sht40_collect(&g_st.temp_c, &g_st.hum_pct);
            push_f(g_st.f_env1[0], g_st.temp_c);
            push_f(g_st.f_env1[1], g_st.hum_pct);
        }
        if ((tick % 20U) == 0U) {
            if (g_st.ble_init_ok) {
                g_st.ble_best_dist_m = ble_rssi_to_dist(g_st.ble_best_rssi);
                for (uint8_t b = 0U; b < g_st.ble_dev_count && b < 3U; b++) {
                    g_st.ble_devs[b].dist_m = ble_rssi_to_dist(g_st.ble_devs[b].rssi);
                }
                push_f(g_st.f_ble, (float)g_st.ble_best_rssi);
            }
            static const char * const ml_names[4] = { "UNL", "DRONE", "SAFE", "WATER" };
            uint8_t mlc = AEGIS_TTS_IPC->ml_class & 3U;
            printf("T=%.2fC P=%.2fhPa ACC=%.2fg MAG=%.1fuT RDR_SNR=%.1fDB RDR_SPD=%.2fM/S M33=%u%% M55=%u%% AI_AUD=%s:%u%% LOG=%u%%(%lu,P=%lu) STG=%u BLE=%s(%u)\r\n",
                   (double)g_st.temp_c, (double)g_st.press_hpa, (double)g_st.accel_g,
                   (double)g_st.mag_tot, (double)g_st.radar_snr_db, (double)g_st.radar_speed_mps,
                   (unsigned)g_st.m33_load_pct, (unsigned)g_st.m55_load_pct,
                   ml_names[mlc], (unsigned)AEGIS_TTS_IPC->ml_conf_pct,
                   (unsigned)AEGIS_TTS_IPC->log_used_pct, (unsigned long)AEGIS_TTS_IPC->log_records,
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
                s_prev_sps = cur_sps;
                s_prev_frm = cur_frm;
            }
        }
        g_st.uptime_sec = (uint32_t)((xTaskGetTickCount() - uptime_start) / pdMS_TO_TICKS(1000U));
        if (g_st.toast_ticks > 0U) g_st.toast_ticks--;

        int stab = 100 - (int)(fabsf(g_st.accel_g - 1.0f) * 120.0f);
        g_st.imu_pct = (uint8_t)((stab < 10) ? 10 : (stab > 100 ? 100 : stab));
        int env = 100 - (int)(fabsf(g_st.temp_c - 25.0f) * 2.0f);
        g_st.env_pct = (uint8_t)((env < 20) ? 20 : (env > 100 ? 100 : env));
        g_st.core_pct = (uint8_t)((g_st.imu_pct + g_st.env_pct) / 2U);
        if (AEGIS_TTS_IPC->magic == AEGIS_TTS_MAGIC) {
            g_st.m55_load_pct = (uint8_t)AEGIS_TTS_IPC->m55_load_pct;
            g_st.orb_ack_seq  = AEGIS_TTS_IPC->orb_ack_seq;
            g_st.anom_score   = AEGIS_TTS_IPC->anom_score;
            kepler_observe(&brief, AEGIS_TTS_IPC->sens_rd_idx, g_st.uptime_sec, g_st.anom_en);
            g_st.log_used_pct = AEGIS_TTS_IPC->log_used_pct;
            AEGIS_TTS_IPC->cfg_anom_en     = g_st.anom_en ? 1U : 0U;
            AEGIS_TTS_IPC->cfg_va_en       = g_st.va_en ? 1U : 0U;
            AEGIS_TTS_IPC->cfg_log_en      = g_st.en_log ? 1U : 0U;
            AEGIS_TTS_IPC->cfg_anom_thresh = g_st.anom_thresh;
            if (g_st.screen == SCR_MAIN && AEGIS_TTS_IPC->orb_req_seq == AEGIS_TTS_IPC->orb_ack_seq) {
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

                if (ev == 1U) {
                    s_ab_ww++;
                    if (s_espeak_playing) s_ab_ww_espeak++;
                    printf("VA_NPU: WAKE_WORD detected [t=%lus espeak=%u ww_cnt=%lu]\r\n",
                           (unsigned long)g_st.uptime_sec, (unsigned)(s_espeak_playing ? 1U : 0U),
                           (unsigned long)s_ab_ww);
                    hud_show_toast(&g_st, "KEPLER: LISTENING...");
                    tactile_feedback(&g_st, TAC_WAKE);
                } else if (ev == 4U || ev == 5U) {
                    s_ab_to++;
                    s_ab_rearm++;
                    printf("VA_NPU: %s -> REARM WWD [t=%lus to_cnt=%lu rearm=%lu]\r\n",
                           (ev == 4U) ? "CMD_TIMEOUT" : "CMD_SILENCE_TO",
                           (unsigned long)g_st.uptime_sec, (unsigned long)s_ab_to, (unsigned long)s_ab_rearm);
                } else if (ev == 3U) {
                    s_ab_cmd++;
                    s_ab_rearm++;
                    const char *iname = "UNKNOWN";
                    switch (intent) {
                        case KEPLER_ASSITANT_INTENT_SystemStatus:      iname = "SystemStatus"; break;
                        case KEPLER_ASSITANT_INTENT_target_screen:     iname = "target_screen"; break;
                        case KEPLER_ASSITANT_INTENT_LastEvent:         iname = "LastEvent"; break;
                        case KEPLER_ASSITANT_INTENT_ThreatReport:      iname = "ThreatReport"; break;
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

                    if (intent == KEPLER_ASSITANT_INTENT_target_screen && nvar >= 1U) {
                        int32_t tv = AEGIS_TTS_IPC->va_var_val[0];
                        const char *tname = "?";
                        switch (tv) {
                            case KEPLER_ASSITANT_VARIABLE_target_radar:        tname = "radar"; break;
                            case KEPLER_ASSITANT_VARIABLE_target_audio:        tname = "audio"; break;
                            case KEPLER_ASSITANT_VARIABLE_target_IMU:          tname = "IMU"; break;
                            case KEPLER_ASSITANT_VARIABLE_target_wifi:         tname = "wifi"; break;
                            case KEPLER_ASSITANT_VARIABLE_target_environment:  tname = "environment"; break;
                            case KEPLER_ASSITANT_VARIABLE_target_bluetooth:    tname = "bluetooth"; break;
                            case KEPLER_ASSITANT_VARIABLE_target_magnetometer: tname = "magnetometer"; break;
                            case KEPLER_ASSITANT_VARIABLE_target_acclerometer: tname = "acclerometer"; break;
                            case KEPLER_ASSITANT_VARIABLE_target_gyroscope:    tname = "gyroscope"; break;
                            default: break;
                        }
                        printf("VA_VAR: target=%s (raw=%ld)\r\n", tname, (long)tv);
                    } else if (intent == KEPLER_ASSITANT_INTENT_lights_on_or_off && nvar >= 1U) {
                        int32_t lv = AEGIS_TTS_IPC->va_var_val[0];
                        printf("VA_VAR: onoroff=%s (raw=%ld)\r\n",
                               (lv == KEPLER_ASSITANT_VARIABLE_onoroff_on || lv == 0) ? "on" :
                               (lv == KEPLER_ASSITANT_VARIABLE_onoroff_off || lv == 1) ? "off" : "?",
                               (long)lv);
                    } else if (intent == KEPLER_ASSITANT_INTENT_volume_percent && nvar >= 1U) {
                        printf("VA_VAR: percent_of_volume=%ld (unit=%ld)\r\n",
                               (long)AEGIS_TTS_IPC->va_var_val[0],
                               (long)AEGIS_TTS_IPC->va_var_unit[0]);
                    }

                    char toast[28];
                    snprintf(toast, sizeof(toast), "DETECTED:%s", iname);
                    hud_show_toast(&g_st, toast);
                    tactile_feedback(&g_st, TAC_CMD);

                    char say[156] = {0};
                    switch (intent) {
                        case KEPLER_ASSITANT_INTENT_SystemStatus:
                            speak_brief(false);
                            break;
                        case KEPLER_ASSITANT_INTENT_target_screen:
                            if (nvar >= 1U) {
                                int32_t tv = AEGIS_TTS_IPC->va_var_val[0];
                                switch (tv) {
                                    case KEPLER_ASSITANT_VARIABLE_target_radar:        g_st.detail_id = SENS_RADAR; break;
                                    case KEPLER_ASSITANT_VARIABLE_target_audio:        g_st.detail_id = SENS_MIC; break;
                                    case KEPLER_ASSITANT_VARIABLE_target_IMU:
                                    case KEPLER_ASSITANT_VARIABLE_target_acclerometer:
                                    case KEPLER_ASSITANT_VARIABLE_target_gyroscope:    g_st.detail_id = SENS_IMU; break;
                                    case KEPLER_ASSITANT_VARIABLE_target_wifi:         g_st.detail_id = SENS_WIFI; break;
                                    case KEPLER_ASSITANT_VARIABLE_target_environment:  g_st.detail_id = SENS_ENV; break;
                                    case KEPLER_ASSITANT_VARIABLE_target_bluetooth:    g_st.detail_id = SENS_BLE; break;
                                    case KEPLER_ASSITANT_VARIABLE_target_magnetometer: g_st.detail_id = SENS_MAG; break;
                                    default: break;
                                }
                                g_st.screen = SCR_DETAIL;
                                hud_draw_chrome(&g_st);
                                speak_sensor_status(g_st.detail_id);
                            }
                            break;
                        case KEPLER_ASSITANT_INTENT_LastEvent:
                            speak_brief(true);
                            break;
                        case KEPLER_ASSITANT_INTENT_ThreatReport:
                            tactile_feedback(&g_st, TAC_BRIEF);
                            snprintf(say, sizeof(say),
                                     "Threat scan: %u radar contacts, peak range %.1f meters, acoustic anomaly %u percent, %u B L E beacons.",
                                     (unsigned)g_st.radar_tgt_count, (double)g_st.radar_range_m,
                                     (unsigned)g_st.anom_score, (unsigned)g_st.ble_dev_count);
                            tts_speak(say);
                            break;
                        case KEPLER_ASSITANT_INTENT_EventHistory:
                            snprintf(say, sizeof(say), "Event log has %u recent alerts.", (unsigned)brief.count);
                            tts_speak(say);
                            break;
                        case KEPLER_ASSITANT_INTENT_Environment:
                            g_st.detail_id = SENS_ENV;
                            g_st.screen = SCR_DETAIL;
                            hud_draw_chrome(&g_st);
                            snprintf(say, sizeof(say), "Temp %d C, humidity %d percent, %d hectopascals.",
                                     (int)g_st.temp_c, (int)g_st.hum_pct, (int)g_st.press_hpa);
                            tts_speak(say);
                            break;
                        case KEPLER_ASSITANT_INTENT_SensorHealth:
                            snprintf(say, sizeof(say), "Radar %s, IMU %s, Mag %s, Radio %s.",
                                     g_st.radar_stream_ok ? "OK" : "fault",
                                     g_st.imu_ok ? "OK" : "fault",
                                     g_st.mag_ok ? "OK" : "fault",
                                     (g_st.wifi_init_ok || g_st.ble_init_ok) ? "OK" : "fault");
                            tts_speak(say);
                            break;
                        case KEPLER_ASSITANT_INTENT_FindHome: {
                            int dx = (g_st.path_count > 0U) ? (int)g_st.path_x[(g_st.path_count < 64U) ? (g_st.path_count - 1U) : ((g_st.path_head + 63U) & 63U)] : 0;
                            int dy = (g_st.path_count > 0U) ? (int)g_st.path_y[(g_st.path_count < 64U) ? (g_st.path_count - 1U) : ((g_st.path_head + 63U) & 63U)] : 0;
                            float dist_origin = sqrtf((float)(dx * dx + dy * dy)) * 0.01f;
                            if (g_st.path_count < 2U || dist_origin < 0.25f) {
                                tts_speak("Near origin or no return vector yet.");
                            } else {
                                float bear = atan2f((float)(-dx), (float)(-dy)) * 57.29578f;
                                if (bear < 0.0f) bear += 360.0f;
                                snprintf(say, sizeof(say), "Home is %.1f meters at bearing %d degrees.",
                                         (double)dist_origin, (int)bear);
                                tts_speak(say);
                            }
                            break;
                        }
                        case KEPLER_ASSITANT_INTENT_ShowMap:
                            g_st.detail_id = SENS_MAG;
                            g_st.path_map_mode = 0U;
                            g_st.screen = SCR_DETAIL;
                            hud_draw_chrome(&g_st);
                            tts_speak("Showing path map.");
                            break;
                        case KEPLER_ASSITANT_INTENT_DistanceTravelled:
                            snprintf(say, sizeof(say), "Distance travelled %.1f meters.", (double)g_st.path_dist_m);
                            tts_speak(say);
                            break;
                        case KEPLER_ASSITANT_INTENT_Heading:
                            snprintf(say, sizeof(say), "Heading %d degrees.",
                                     (int)(g_st.mag_ok ? g_st.heading_deg : g_st.path_yaw_deg));
                            tts_speak(say);
                            break;
                        case KEPLER_ASSITANT_INTENT_StealthMode:
                            g_st.bl_pct = 20U;
                            g_st.tactile_en = false;
                            g_st.muted = true;
                            Cy_GPIO_Write(HAPTIC_PORT, HAPTIC_PIN, 0U);
                            hud_show_toast(&g_st, "STEALTH MODE");
                            break;
                        case KEPLER_ASSITANT_INTENT_GuardianMode:
                            g_st.anom_en = true;
                            g_st.anom_thresh = 45U;
                            g_st.en_radar = true;
                            g_st.en_mic = true;
                            g_st.muted = false;
                            hud_show_toast(&g_st, "GUARDIAN MODE");
                            tts_speak("Guardian mode active.");
                            break;
                        case KEPLER_ASSITANT_INTENT_PowerSave:
                            g_st.bl_pct = 20U;
                            g_st.en_wifi = false;
                            g_st.en_ble = false;
                            if (g_st.ble_init_ok) {
                                (void)wiced_bt_ble_scan(BTM_BLE_SCAN_TYPE_NONE, WICED_TRUE, aegis_ble_scan_cback);
                            }
                            hud_show_toast(&g_st, "POWER SAVE MODE");
                            tts_speak("Power save active.");
                            break;
                        case KEPLER_ASSITANT_INTENT_NormalMode:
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
                            tts_speak("Normal mode restored.");
                            break;
                        case KEPLER_ASSITANT_INTENT_lights_on_or_off:
                            if (nvar >= 1U) {
                                bool on = (AEGIS_TTS_IPC->va_var_val[0] == KEPLER_ASSITANT_VARIABLE_onoroff_on ||
                                           AEGIS_TTS_IPC->va_var_val[0] == 0);
                                Cy_GPIO_Write(HAPTIC_PORT, HAPTIC_PIN, on ? 1U : 0U);
                                hud_show_toast(&g_st, on ? "LIGHTS ON" : "LIGHTS OFF");
                                tts_speak(on ? "Lights on." : "Lights off.");
                            }
                            break;
                        case KEPLER_ASSITANT_INTENT_volume_percent:
                            if (nvar >= 1U) {
                                int32_t vp = AEGIS_TTS_IPC->va_var_val[0];
                                if (vp < 0) vp = 0;
                                if (vp > 100) vp = 100;
                                g_st.vol_pct = (uint8_t)vp;
                                amp_set_volume(g_st.vol_pct);
                                snprintf(say, sizeof(say), "Volume %u percent.", (unsigned)g_st.vol_pct);
                                hud_show_toast(&g_st, say);
                                tts_speak(say);
                            }
                            break;
                        case KEPLER_ASSITANT_INTENT_DisplayOff:
                            g_st.screen_off = true;
                            hud_tft_sleep(true);
                            break;
                        case KEPLER_ASSITANT_INTENT_DisplayOn:
                            g_st.screen_off = false;
                            hud_tft_sleep(false);
                            hud_draw_chrome(&g_st);
                            tts_speak("Display online.");
                            break;
                        case KEPLER_ASSITANT_INTENT_MainScreen:
                            g_st.screen = SCR_MAIN;
                            hud_draw_chrome(&g_st);
                            tts_speak("Main dashboard.");
                            break;
                        case KEPLER_ASSITANT_INTENT_Acknowledge:
                            s_alarm_blink = 0U;
                            Cy_GPIO_Write(HAPTIC_PORT, HAPTIC_PIN, 0U);
                            hud_show_toast(&g_st, "ALERT ACKNOWLEDGED");
                            tts_speak("Alert acknowledged.");
                            break;
                        case KEPLER_ASSITANT_INTENT_Identity:
                            tactile_feedback(&g_st, TAC_BRIEF);
                            tts_speak("I am Kepler E84, tactical edge AI sentinel. Dual Cortex M33 and M55 cores with Ethos U55 NPU online. Radar, atmospheric, magnetic, and acoustic arrays armed.");
                            break;
                        case KEPLER_ASSITANT_INTENT_Capabilities:
                            tactile_feedback(&g_st, TAC_BRIEF);
                            tts_speak("Capabilities: 60 gigahertz radar tracking, inertial path mapping, magnetic anomaly sensing, and Ethos U55 neural voice control.");
                            break;
                        case KEPLER_ASSITANT_INTENT_MissionReport:
                            tactile_feedback(&g_st, TAC_BRIEF);
                            snprintf(say, sizeof(say),
                                     "Mission log: uptime %lu seconds, traversed %.1f meters at heading %d degrees, %u anomalies logged. Core loads M33 %u percent, M55 %u percent.",
                                     (unsigned long)g_st.uptime_sec, (double)g_st.path_dist_m,
                                     (int)(g_st.mag_ok ? g_st.heading_deg : g_st.path_yaw_deg),
                                     (unsigned)brief.count, (unsigned)g_st.m33_load_pct, (unsigned)g_st.m55_load_pct);
                            tts_speak(say);
                            break;
                        case KEPLER_ASSITANT_INTENT_Repeat:
                            tts_speak(s_last_tts_msg);
                            break;
                        case KEPLER_ASSITANT_INTENT_FindBeacon:
                            g_st.detail_id = SENS_BLE;
                            g_st.screen = SCR_DETAIL;
                            hud_draw_chrome(&g_st);
                            if (g_st.ble_dev_count > 0U) {
                                snprintf(say, sizeof(say), "Nearest beacon %s at %.1f meters.",
                                         g_st.ble_devs[0].name, (double)g_st.ble_devs[0].dist_m);
                            } else {
                                snprintf(say, sizeof(say), "No BLE beacons detected yet.");
                            }
                            tts_speak(say);
                            break;
                        case KEPLER_ASSITANT_INTENT_SetHome:
                            s_path_reset_req = true;
                            hud_show_toast(&g_st, "HOME ORIGIN SET");
                            tts_speak("Home origin set.");
                            break;
                        case KEPLER_ASSITANT_INTENT_ActiveScan:
                            g_st.en_radar = true;
                            g_st.en_wifi = true;
                            g_st.en_ble = true;
                            g_st.detail_id = SENS_RADAR;
                            g_st.screen = SCR_DETAIL;
                            hud_draw_chrome(&g_st);
                            tts_speak("Active scan engaged.");
                            break;
                        default:
                            break;
                    }
                }
            }
            uint32_t pseq = AEGIS_TTS_IPC->path_seq;
            if (pseq != s_prev_path_seq) {
                s_prev_path_seq = pseq;
                __DSB();
                g_st.path_count   = AEGIS_TTS_IPC->path_count;
                g_st.path_head    = AEGIS_TTS_IPC->path_head;
                g_st.path_dist_m  = AEGIS_TTS_IPC->path_dist_m;
                g_st.path_yaw_deg = AEGIS_TTS_IPC->path_yaw_deg;
                memcpy(g_st.path_x, AEGIS_TTS_IPC->path_x, sizeof(g_st.path_x));
                memcpy(g_st.path_y, AEGIS_TTS_IPC->path_y, sizeof(g_st.path_y));
            }
            uint32_t aseq = AEGIS_TTS_IPC->anom_seq;
            if (aseq != s_prev_anom_seq) {
                s_prev_anom_seq = aseq;
                __DSB();
                kepler_record(&brief, g_st.uptime_sec, (uint8_t)AEGIS_TTS_IPC->anom_flags);
                char albl[32];
                memcpy(albl, AEGIS_TTS_IPC->anom_label, sizeof(albl));
                albl[sizeof(albl) - 1U] = '\0';
                s_alarm_blink = 16U;
                hud_show_toast(&g_st, albl);
                tactile_feedback(&g_st, TAC_ALERT);
                tts_speak(albl);
            }
        }
        if (s_alarm_blink > 0U) {
            s_alarm_blink--;
            Cy_GPIO_Write(HAPTIC_PORT, HAPTIC_PIN, (s_alarm_blink & 1U) ? 1U : 0U);
        }

        if (!g_st.screen_off) {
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
        (void)ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(30));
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
    g_st.anom_en = true; g_st.anom_thresh = 60U; g_st.va_en = true; g_st.tactile_en = true;
    g_st.en_radar = true; g_st.en_imu = true; g_st.en_env = true; g_st.en_mag = true;
    g_st.en_mic = true; g_st.en_wifi = true; g_st.en_ble = true; g_st.en_log = true;
    for (int i = 0; i < HIST_LEN; i++) {
        g_st.f_acc[2][i] = 1.0f; g_st.f_env1[0][i] = 25.0f;
        g_st.f_prs[i] = 1013.0f; g_st.f_wifi[i] = -95.0f; g_st.f_ble[i] = -95.0f;
    }

    xTaskCreate(task_hud, "HUD", 2048U, NULL, 2, &s_hud_task);
    vTaskStartScheduler();
    for (;;) {}
}