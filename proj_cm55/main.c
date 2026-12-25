/*******************************************************************************
 * KEPLER-E84 — Cortex-M55 Co-Processor: eSpeak NG TTS + 3D Plasma Orb Renderer
 * Uses 16 MB External HyperRAM (S70KS1283 @ 0x64100000) for eSpeak arena
 * and cache-line-isolated m33_m55_shared (0x262FC000) IPC.
 *******************************************************************************/

#pragma GCC optimize("O2")
#include "cybsp.h"
#include "aegis_tts_ipc.h"
#include "orb_render.h"
#include "voice_assistant.h"
#include "acoustic_ml/model.h"
#include "app_Kepler_assitant.h"
#include <espeak-ng/speak_lib.h>
#include <math.h>
#include <string.h>

/* Required by audio-voice-core */
uint8_t bf_coeffs[1];
uint32_t bf_coeffs_total_len;

static aegis_tts_ipc_t * const g_ipc = AEGIS_TTS_IPC;
static uint32_t s_cur_samples = 0U;
static int32_t  s_cur_peak    = 0;
static bool     s_tts_reset_phase = true;
static void cm55_render_orb(void);

static uint8_t s_orb_heat[AEGIS_ORB_W * AEGIS_ORB_H];

static inline void dcache_clean(const volatile void *addr, uint32_t bytes)
{
    uintptr_t start = (uintptr_t)addr & ~((uintptr_t)31U);
    uintptr_t end   = ((uintptr_t)addr + bytes + 31U) & ~((uintptr_t)31U);
    SCB_CleanDCache_by_Addr((void *)start, (int32_t)(end - start));
}

static inline void dcache_inval(volatile void *addr, uint32_t bytes)
{
    uintptr_t start = (uintptr_t)addr & ~((uintptr_t)31U);
    uintptr_t end   = ((uintptr_t)addr + bytes + 31U) & ~((uintptr_t)31U);
    SCB_InvalidateDCache_by_Addr((void *)start, (int32_t)(end - start));
}

void HardFault_Handler(void)
{
    g_ipc->m55_sr       = SCB->CFSR;
    g_ipc->last_samples = SCB->BFAR;
    g_ipc->last_peak    = -999;
    dcache_clean(&g_ipc->magic, 32U);
    for (;;) {}
}

static void orb_init_lut(void)
{
    memset(s_orb_heat, 0, sizeof(s_orb_heat));
}

static void cm55_render_orb(void)
{
    orb_render_params_t op;
    op.theme_id   = g_ipc->orb_theme;
    op.va_state   = (uint8_t)g_ipc->va_event;
    op.pulse      = g_ipc->orb_pulse;
    op.ax_q8      = g_ipc->orb_ax_q8;
    op.ay_q8      = g_ipc->orb_ay_q8;
    for (int b = 0; b < 11; b++) {
        op.bands[b] = g_ipc->orb_bands[b];
    }
    op.frame_tick = (uint32_t)g_ipc->orb_anim;

    orb_render_frame(&op, s_orb_heat, g_ipc->orb_fb);
    dcache_clean(g_ipc->orb_fb, sizeof(g_ipc->orb_fb));
}

static int cm55_espeak_cb(short *wav, int numsamples, espeak_EVENT *events)
{
    (void)events;
    if (!wav || numsamples <= 0) return 0;

    /* Resample 22050 Hz -> 16000 Hz + 1st-order DC-blocker HPF on CM55 so CM33 does zero DSP */
    static int16_t  prev_s  = 0;
    static uint32_t pos_q16 = 0U;
    static int32_t  dc_x1   = 0, dc_y1 = 0;
    if (s_tts_reset_phase) {
        prev_s  = wav[0];
        pos_q16 = 0U;
        dc_x1   = wav[0];
        dc_y1   = 0;
        s_tts_reset_phase = false;
    }

    int16_t out16[256];
    uint32_t out_n = 0U;
    uint32_t limit_q16 = (uint32_t)numsamples << 16;
    uint32_t wr = g_ipc->wr_idx;

    while (pos_q16 < limit_q16) {
        uint32_t idx  = pos_q16 >> 16;
        int32_t  frac = (int32_t)(pos_q16 & 0xFFFFU);
        int32_t  s0   = (idx == 0U) ? (int32_t)prev_s : (int32_t)wav[idx - 1U];
        int32_t  s1   = (int32_t)wav[idx];
        int32_t  raw  = s0 + (((s1 - s0) * frac) >> 16);
        int32_t  out  = raw - dc_x1 + ((dc_y1 * 253) >> 8);
        dc_x1 = raw;
        dc_y1 = out;
        if (out > 32000) out = 32000;
        if (out < -32000) out = -32000;
        int32_t av = (out < 0) ? -out : out;
        if (av > s_cur_peak) s_cur_peak = av;
        out16[out_n++] = (int16_t)out;
        s_cur_samples++;
        pos_q16 += 90317U; /* 22050 / 16000 in Q16 */

        if (out_n == 256U || pos_q16 >= limit_q16) {
            uint32_t pushed = 0U;
            while (pushed < out_n) {
                dcache_inval(&g_ipc->rd_idx, 32U);
                uint32_t rd = g_ipc->rd_idx;
                uint32_t avail = AEGIS_PCM_RING_LEN - (wr - rd);
                if (avail == 0U) {
                    Cy_SysLib_Delay(2U);
                    continue;
                }
                uint32_t chunk = out_n - pushed;
                if (chunk > avail) chunk = avail;
                for (uint32_t k = 0U; k < chunk; k++) {
                    g_ipc->pcm[(wr + k) & (AEGIS_PCM_RING_LEN - 1U)] = out16[pushed + k];
                }
                uint32_t first_slot = wr & (AEGIS_PCM_RING_LEN - 1U);
                if (first_slot + chunk <= AEGIS_PCM_RING_LEN) {
                    dcache_clean(&g_ipc->pcm[first_slot], chunk * sizeof(int16_t));
                } else {
                    uint32_t part1 = AEGIS_PCM_RING_LEN - first_slot;
                    dcache_clean(&g_ipc->pcm[first_slot], part1 * sizeof(int16_t));
                    dcache_clean(&g_ipc->pcm[0], (chunk - part1) * sizeof(int16_t));
                }
                wr += chunk;
                g_ipc->wr_idx = wr;
                dcache_clean(&g_ipc->ack_seq, 32U);
                pushed += chunk;
            }
            out_n = 0U;
        }
    }
    pos_q16 -= limit_q16;
    prev_s = wav[numsamples - 1];

    /* Keep Plasma Orb alive during synthesis */
    dcache_inval(&g_ipc->orb_req_seq, 32U);
    uint32_t oreq = g_ipc->orb_req_seq;
    if (oreq != g_ipc->orb_ack_seq) {
        cm55_render_orb();
        g_ipc->orb_ack_seq = oreq;
        dcache_clean(&g_ipc->orb_ack_seq, 32U);
    }
    return 0;
}

/* =========================================================================
 * CM55 EXTERNAL SERIAL STORAGE LOGGER (S70KS1283 @ 0x64800000, 65% PRUNE)
 * ========================================================================= */
#define LOG_BASE_ADDR  (0x64800000UL)
#define LOG_MAX_RECS   (131072U) /* 131072 * 64B = 8 MB (0x64800000..0x64FFFFFF) */

typedef struct {
    uint32_t seq;
    float    ax, ay, az;
    float    gx, gy, gz;
    float    mag_x, mag_y, mag_z;
    float    temp_c, press_hpa, radar_motion; /* Linear motion-qualified SNR ratio, not m/s. */
    float    mic_l, mic_r;
    uint8_t  anom_score, anom_flags, _rsv[2];
} cm55_log_rec_t; /* 64 bytes */

static volatile cm55_log_rec_t * const s_log_mem = (volatile cm55_log_rec_t *)LOG_BASE_ADDR;
static uint32_t s_log_head  = 0U;
static uint32_t s_log_tail  = 0U;
static uint32_t s_log_count = 0U;
static uint32_t s_log_seq   = 0U;
static bool     s_log_ok    = false;

static void cm55_storage_init(void)
{
    volatile uint32_t *probe = (volatile uint32_t *)LOG_BASE_ADDR;
    uint32_t saved = *probe;
    *probe = 0xA55AE841UL;
    dcache_clean((const void *)probe, 32U);
    dcache_inval((void *)probe, 32U);
    s_log_ok = (*probe == 0xA55AE841UL);
    *probe = saved;
    dcache_clean((const void *)probe, 32U);
    g_ipc->storage_ok   = s_log_ok ? 1U : 0U;
    g_ipc->log_used_pct = 0U;
    g_ipc->log_records  = 0U;
    g_ipc->log_prunes   = 0U;
}

static void cm55_log_sample(const aegis_sens_sample_t *s, uint8_t score, uint8_t flags)
{
    if (!s_log_ok) return;
    /* Delete oldest 25% of logging data only when log partition reaches 65% */
    uint8_t pct = (uint8_t)(((uint64_t)s_log_count * 100ULL) / (uint64_t)LOG_MAX_RECS);
    if (pct >= 65U) {
        uint32_t drop = LOG_MAX_RECS / 4U;
        if (drop > s_log_count) drop = s_log_count;
        for (uint32_t i = 0U; i < drop; i++) {
            uint32_t idx = (s_log_tail + i) & (LOG_MAX_RECS - 1U);
            s_log_mem[idx].seq = 0U;
        }
        s_log_tail = (s_log_tail + drop) & (LOG_MAX_RECS - 1U);
        s_log_count -= drop;
        g_ipc->log_prunes++;
        pct = (uint8_t)(((uint64_t)s_log_count * 100ULL) / (uint64_t)LOG_MAX_RECS);
    }

    volatile cm55_log_rec_t *r = &s_log_mem[s_log_head];
    r->seq = ++s_log_seq;
    r->ax = s->ax; r->ay = s->ay; r->az = s->az;
    r->gx = s->gx; r->gy = s->gy; r->gz = s->gz;
    r->mag_x = s->mag_x; r->mag_y = s->mag_y; r->mag_z = s->mag_z;
    r->temp_c = s->temp_c; r->press_hpa = s->press_hpa; r->radar_motion = s->radar_motion;
    r->mic_l = s->mic_l; r->mic_r = s->mic_r;
    r->anom_score = score;
    r->anom_flags = flags;
    dcache_clean((const void *)r, sizeof(cm55_log_rec_t));

    s_log_head = (s_log_head + 1U) & (LOG_MAX_RECS - 1U);
    if (s_log_count < LOG_MAX_RECS) s_log_count++;
    g_ipc->log_records  = s_log_seq;
    g_ipc->log_used_pct = pct;
}

/* =========================================================================
 * CM55 2D VECTOR MAP PROCESSOR + CONTINUOUS ANOMALY DETECTOR
 * ========================================================================= */
static float s_pt_vx = 0.0f, s_pt_vy = 0.0f;
static float s_pt_px = 0.0f, s_pt_py = 0.0f;
static float s_pt_gbx = 0.0f, s_pt_gby = 0.0f;
static float s_pt_yaw = 0.0f;
static bool  s_pt_init = false;

static void cm55_path_reset(const aegis_sens_sample_t *s)
{
    s_pt_vx = 0.0f; s_pt_vy = 0.0f;
    s_pt_px = 0.0f; s_pt_py = 0.0f;
    s_pt_gbx = s->ax; s_pt_gby = s->ay;
    s_pt_yaw = (s->mag_ok && isfinite(s->heading_deg)) ? fmodf(s->heading_deg, 360.0f) : 0.0f;
    if (s_pt_yaw < 0.0f) s_pt_yaw += 360.0f;
    s_pt_init = true;
    memset(g_ipc->path_x, 0, sizeof(g_ipc->path_x));
    memset(g_ipc->path_y, 0, sizeof(g_ipc->path_y));
    g_ipc->path_count = 1U;
    g_ipc->path_head = 0U;
    g_ipc->path_dist_m = 0.0f;
    g_ipc->path_yaw_deg = s_pt_yaw;
    g_ipc->path_seq++;
}

static void cm55_path_update(const aegis_sens_sample_t *s)
{
    if (!s->imu_ok) return;
    if (s->reset_path || !s_pt_init || g_ipc->path_count == 0U) {
        cm55_path_reset(s);
        return;
    }
    if (!isfinite(s->dt_s) || s->dt_s <= 0.0f ||
        !isfinite(s->gz) || !isfinite(s->ax) || !isfinite(s->ay) || !isfinite(s->az)) {
        return;
    }
    float accel_g = sqrtf(s->ax * s->ax + s->ay * s->ay + s->az * s->az);
    bool stationary = (fabsf(accel_g - 1.0f) < 0.045f && fabsf(s->gz) < 3.5f);

    if (!stationary) {
        s_pt_yaw = fmodf(s_pt_yaw + s->gz * s->dt_s, 360.0f);
        if (s_pt_yaw < 0.0f) s_pt_yaw += 360.0f;
    }
    if (s->mag_ok && isfinite(s->heading_deg)) {
        float mh = fmodf(s->heading_deg, 360.0f);
        if (mh < 0.0f) mh += 360.0f;
        float diff = mh - s_pt_yaw;
        if (diff > 180.0f) diff -= 360.0f;
        else if (diff < -180.0f) diff += 360.0f;
        s_pt_yaw = fmodf(s_pt_yaw + 0.14f * diff, 360.0f);
        if (s_pt_yaw < 0.0f) s_pt_yaw += 360.0f;
    }
    g_ipc->path_yaw_deg = s_pt_yaw;

    if (stationary) {
        s_pt_gbx += 0.15f * (s->ax - s_pt_gbx);
        s_pt_gby += 0.15f * (s->ay - s_pt_gby);
        s_pt_vx *= 0.35f; s_pt_vy *= 0.35f;
        if (fabsf(s_pt_vx) < 0.015f) s_pt_vx = 0.0f;
        if (fabsf(s_pt_vy) < 0.015f) s_pt_vy = 0.0f;
        g_ipc->path_seq++;
        return;
    }

    float lax = (s->ax - s_pt_gbx) * 9.81f;
    float lay = (s->ay - s_pt_gby) * 9.81f;
    float rad = s_pt_yaw * 0.01745329f;
    float cr = cosf(rad), sr = sinf(rad);
    float wx = lax * sr + lay * cr;
    float wy = lax * cr - lay * sr;

    s_pt_vx = (s_pt_vx + wx * s->dt_s) * 0.90f;
    s_pt_vy = (s_pt_vy + wy * s->dt_s) * 0.90f;
    float spd2 = s_pt_vx * s_pt_vx + s_pt_vy * s_pt_vy;
    if (spd2 > 6.25f) {
        float inv = 2.5f / sqrtf(spd2);
        s_pt_vx *= inv; s_pt_vy *= inv;
    }
    s_pt_px += s_pt_vx * s->dt_s;
    s_pt_py += s_pt_vy * s->dt_s;

    float px_cm_f = s_pt_px * 100.0f;
    float py_cm_f = s_pt_py * 100.0f;
    if (!isfinite(px_cm_f) || !isfinite(py_cm_f)) return;
    int32_t cx_cm = (px_cm_f > 32000.0f) ? 32000 : (px_cm_f < -32000.0f) ? -32000 : (int32_t)px_cm_f;
    int32_t cy_cm = (py_cm_f > 32000.0f) ? 32000 : (py_cm_f < -32000.0f) ? -32000 : (int32_t)py_cm_f;

    uint8_t cnt = g_ipc->path_count;
    uint8_t hd  = g_ipc->path_head;
    uint8_t last_idx = (cnt < 64U) ? (uint8_t)(cnt - 1U) : (uint8_t)((hd + 63U) & 63U);
    int32_t dx = cx_cm - (int32_t)g_ipc->path_x[last_idx];
    int32_t dy = cy_cm - (int32_t)g_ipc->path_y[last_idx];
    int64_t d2 = (int64_t)dx * dx + (int64_t)dy * dy;
    if (d2 >= 9) {
        g_ipc->path_dist_m += sqrtf((float)d2) * 0.01f;
        if (cnt < 64U) {
            g_ipc->path_x[cnt] = (int16_t)cx_cm;
            g_ipc->path_y[cnt] = (int16_t)cy_cm;
            g_ipc->path_count = (uint8_t)(cnt + 1U);
        } else {
            g_ipc->path_x[hd] = (int16_t)cx_cm;
            g_ipc->path_y[hd] = (int16_t)cy_cm;
            g_ipc->path_head = (uint8_t)((hd + 1U) & 63U);
        }
    }
    g_ipc->path_seq++;
}

static float    s_mag_ema = 0.0f;
static bool     s_mag_ema_init = false;
static uint32_t s_anom_cd = 0U;

static void cm55_anomaly_detect(const aegis_sens_sample_t *s, uint8_t *out_score, uint8_t *out_flags)
{
    uint8_t flags = 0U;
    float score_f = 0.0f;

    if (s->imu_ok) {
        float ag = sqrtf(s->ax * s->ax + s->ay * s->ay + s->az * s->az);
        float dg = fabsf(ag - 1.0f);
        float gm = fabsf(s->gx) + fabsf(s->gy) + fabsf(s->gz);
        if (dg > 0.65f || gm > 260.0f) {
            flags |= 0x01U;
            score_f += 65.0f + dg * 25.0f;
        }
    }
    if (s->mag_ok) {
        float mt = sqrtf(s->mag_x * s->mag_x + s->mag_y * s->mag_y + s->mag_z * s->mag_z);
        if (!s_mag_ema_init) { s_mag_ema = mt; s_mag_ema_init = true; }
        float dm = fabsf(mt - s_mag_ema);
        if (mt > 190.0f || dm > 60.0f) {
            flags |= 0x02U;
            score_f += 70.0f;
        } else {
            s_mag_ema += 0.05f * (mt - s_mag_ema);
        }
    }
    /* Legacy radar_motion is a linear SNR ratio, not m/s: 55x ~= 17.4 dB. */
    if (s->radar_ok && s->radar_motion > 55.0f) {
        flags |= 0x04U;
        score_f += 60.0f;
    }
    float mic_pk = (s->mic_l > s->mic_r) ? s->mic_l : s->mic_r;
    /* Reduced acoustic anomaly threshold: raw microphone peak > 8000. */
    if (mic_pk > 8000.0f) {
        flags |= 0x08U;
        score_f += 60.0f;
    }

    uint8_t score = (score_f > 100.0f) ? 100U : (uint8_t)score_f;
    *out_score = score;
    *out_flags = flags;
    g_ipc->anom_score = score;

    if (s_anom_cd > 0U) {
        s_anom_cd--;
    } else {
        uint8_t thr = (g_ipc->cfg_anom_thresh >= 30U && g_ipc->cfg_anom_thresh <= 95U) ? g_ipc->cfg_anom_thresh : 60U;
        if (flags != 0U && score >= thr) {
            const char *lbl = (flags & 0x02U) ? "ANOMALY: MAG SPIKE" :
                              (flags & 0x01U) ? "ANOMALY: SHOCK/MOTION" :
                              (flags & 0x04U) ? "ANOMALY: RADAR TARGET" :
                                                "ANOMALY: ACOUSTIC";
            strncpy(g_ipc->anom_label, lbl, sizeof(g_ipc->anom_label) - 1U);
            g_ipc->anom_label[sizeof(g_ipc->anom_label) - 1U] = '\0';
            g_ipc->anom_flags = (uint32_t)flags;
            g_ipc->anom_seq++;
            s_anom_cd = 28U; /* ~3.8 s cooldown */
        }
    }
}

static volatile uint32_t s_va_sod_cnt = 0U;

void Kepler_assitant_wake_word_callback(mtb_wwd_nlu_events_t event)
{
    if (event == CY_EVENT_SOD) s_va_sod_cnt++;
}

int main(void)
{
    cy_rslt_t result = cybsp_init();
    if (CY_RSLT_SUCCESS != result) {
        __disable_irq();
        CY_ASSERT(0);
        while (true) {}
    }

    __enable_irq();
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    orb_init_lut();
    cm55_storage_init();

    int sr = espeak_Initialize(AUDIO_OUTPUT_SYNCHRONOUS, 100, "/espeak-ng-data", espeakINITIALIZE_DONT_EXIT);
    espeak_SetSynthCallback(cm55_espeak_cb);
    int vr = espeak_SetVoiceByName("en");
    espeak_SetParameter(espeakRATE, 120, 0);
    espeak_SetParameter(espeakPITCH, 50, 0);
    espeak_SetParameter(espeakVOLUME, 65, 0);
    espeak_SetParameter(espeakWORDGAP, 2, 0);

    dcache_inval(&g_ipc->cmd_seq, 128U);
    g_ipc->wr_idx       = 0U;
    g_ipc->ack_seq      = g_ipc->cmd_seq;
    dcache_clean(&g_ipc->ack_seq, 32U);

    g_ipc->orb_req_seq  = 0U;
    g_ipc->orb_ack_seq  = 0U;
    g_ipc->cfg_anom_en     = 1U;
    g_ipc->cfg_va_en       = 1U;
    g_ipc->cfg_log_en      = 1U;
    g_ipc->cfg_anom_thresh = 60U;
    dcache_clean(&g_ipc->orb_req_seq, 32U);

    dcache_inval(&g_ipc->va_wr_idx, 32U);
    g_ipc->va_rd_idx    = g_ipc->va_wr_idx;
    g_ipc->va_cmd_seq   = 0U;
    g_ipc->va_event     = 0U;
    g_ipc->va_intent    = -1;
    dcache_clean(&g_ipc->va_rd_idx, 64U);

    dcache_inval(&g_ipc->sens_wr_idx, 32U);
    g_ipc->sens_rd_idx  = g_ipc->sens_wr_idx;
    g_ipc->path_seq     = 0U;
    g_ipc->anom_seq     = 0U;
    dcache_clean(&g_ipc->sens_rd_idx, 512U);

    extern uint32_t g_va_last_err;
    va_rslt_t va_ok = voice_assistant_init(VA_MODE_WW_SINGLE_CMD);
    if (va_ok == VA_RSLT_SUCCESS) {
        (void)voice_assistant_set_command_timeout(5000U);
    } else {
        g_ipc->va_intent = (int32_t)g_va_last_err;
        dcache_clean(&g_ipc->va_rd_idx, 64U);
    }

    g_ipc->m55_sr       = (uint32_t)sr;
    g_ipc->m55_voice_ok = (int32_t)vr;
    g_ipc->last_samples = 0U;
    g_ipc->last_peak    = 0;
    g_ipc->m55_load_pct = 0U;
    g_ipc->va_ready     = (va_ok == VA_RSLT_SUCCESS) ? 1U : 0U;
    g_ipc->m55_ready    = 1U;
    g_ipc->magic        = AEGIS_TTS_MAGIC;
    dcache_clean(&g_ipc->magic, 32U);

    int16_t va_frame[160];
    va_event_t va_evt = VA_NO_EVENT;
    va_data_t va_data;
    bool ac_ml_ok = (IMAI_init() == 0);
    uint32_t ac_ml_cool_cyc = 0U;

    uint32_t win_start = DWT->CYCCNT;
    uint32_t busy_cyc  = 0U;
    for (;;) {
        uint32_t t0 = DWT->CYCCNT;
        bool did_work = false;

        /* Voice Assistant NPU inference on 160-sample (10 ms @ 16 kHz) PDM frames */
        dcache_inval(&g_ipc->orb_req_seq, 32U);
        bool va_enabled   = (g_ipc->cfg_va_en != 0U);
        bool anom_enabled = (g_ipc->cfg_anom_en != 0U);
        bool log_enabled  = (g_ipc->cfg_log_en != 0U);
        if (g_ipc->va_ready && va_enabled) {
            static bool s_prev_va_mute = false;
            dcache_inval((void *)&g_ipc->va_mute, 32U);
            bool muted_now = (g_ipc->va_mute != 0U);
            dcache_inval(&g_ipc->va_wr_idx, 32U);
            uint32_t vwr = g_ipc->va_wr_idx;
            uint32_t vrd = g_ipc->va_rd_idx;
            if (muted_now) {
                g_ipc->va_rd_idx = vwr;
                dcache_clean(&g_ipc->va_rd_idx, 64U);
                s_prev_va_mute = true;
            } else {
                if (s_prev_va_mute) {
                    s_prev_va_mute = false;
                    g_ipc->va_rd_idx = vwr;
                    dcache_clean(&g_ipc->va_rd_idx, 64U);
                    voice_assistant_reset();
                    vrd = vwr;
                }
            if ((vwr - vrd) >= 160U) {
                uint32_t first_slot = vrd & (AEGIS_VA_RING_LEN - 1U);
                if (first_slot + 160U <= AEGIS_VA_RING_LEN) {
                    dcache_inval(&g_ipc->va_pcm[first_slot], 160U * sizeof(int16_t));
                } else {
                    uint32_t p1 = AEGIS_VA_RING_LEN - first_slot;
                    dcache_inval(&g_ipc->va_pcm[first_slot], p1 * sizeof(int16_t));
                    dcache_inval(&g_ipc->va_pcm[0], (160U - p1) * sizeof(int16_t));
                }
                for (uint32_t i = 0; i < 160U; i++) {
                    va_frame[i] = g_ipc->va_pcm[(vrd + i) & (AEGIS_VA_RING_LEN - 1U)];
                }
                g_ipc->va_rd_idx = vrd + 160U;
                dcache_clean(&g_ipc->va_rd_idx, 64U);

                if (ac_ml_ok) {
                    for (uint32_t i = 0; i < 160U; i++) {
                        float s = (float)va_frame[i] * (1.0f / 32768.0f);
                        (void)IMAI_enqueue(&s);
                    }
                    float out_p[4] = {0};
                    while (IMAI_dequeue(out_p) == 0) {
                        static float   s_water_ring[20] = {0};
                        static uint8_t s_drone_ring[20] = {0};
                        static uint8_t s_ac_idx = 0U, s_ac_cnt = 0U;
                        static float   s_water_sum = 0.0f;
                        static uint8_t s_drone_hi_cnt = 0U;

                        uint8_t best_c = 0U;
                        float best_p = out_p[0];
                        for (uint8_t c = 1U; c < 4U; c++) {
                            if (out_p[c] > best_p) { best_p = out_p[c]; best_c = c; }
                        }
                        uint8_t conf = (uint8_t)(best_p * 100.0f);
                        if (conf > 100U) conf = 100U;
                        g_ipc->ml_class = best_c;
                        g_ipc->ml_conf_pct = conf;

                        if (s_ac_cnt >= 20U) {
                            s_water_sum -= s_water_ring[s_ac_idx];
                            s_drone_hi_cnt -= s_drone_ring[s_ac_idx];
                        } else {
                            s_ac_cnt++;
                        }
                        float wp = out_p[3];
                        uint8_t dh = (out_p[1] > 0.9f) ? 1U : 0U;
                        s_water_ring[s_ac_idx] = wp;
                        s_drone_ring[s_ac_idx] = dh;
                        s_water_sum += wp;
                        s_drone_hi_cnt += dh;
                        s_ac_idx = (uint8_t)((s_ac_idx + 1U) % 20U);

                        uint32_t now_c = DWT->CYCCNT;
                        if (anom_enabled && s_ac_cnt >= 20U &&
                            (ac_ml_cool_cyc == 0U || (now_c - ac_ml_cool_cyc) >= (SystemCoreClock * 2U))) {
                            if (s_water_sum > 5.0f) {
                                ac_ml_cool_cyc = now_c;
                                snprintf(g_ipc->anom_label, sizeof(g_ipc->anom_label), "FLOOD WARNING");
                                g_ipc->anom_flags |= 8U;
                                g_ipc->anom_score = (uint8_t)((s_water_sum * 5.0f > 100.0f) ? 100.0f : (s_water_sum * 5.0f));
                                __DSB();
                                g_ipc->anom_seq++;
                            } else if (s_drone_hi_cnt > 10U) {
                                ac_ml_cool_cyc = now_c;
                                snprintf(g_ipc->anom_label, sizeof(g_ipc->anom_label), "DRONE WARNING");
                                g_ipc->anom_flags |= 8U;
                                g_ipc->anom_score = (uint8_t)((s_drone_hi_cnt * 5U > 100U) ? 100U : (s_drone_hi_cnt * 5U));
                                __DSB();
                                g_ipc->anom_seq++;
                            }
                        }
                        dcache_clean(&g_ipc->sens_rd_idx, 512U);
                    }
                }

                {
                    static uint32_t s_va_prev_cyc = 0U;
                    static uint32_t s_vad_hang = 0U;
                    static uint8_t  s_vad_on_cnt = 0U;
                    static int16_t  s_preroll[12][160];
                    static uint8_t  s_pr_head = 0U, s_pr_cnt = 0U;
                    uint32_t now_cyc = DWT->CYCCNT;
                    uint32_t dt_us = (s_va_prev_cyc != 0U) ? ((now_cyc - s_va_prev_cyc) / (SystemCoreClock / 1000000U)) : 10000U;
                    s_va_prev_cyc = now_cyc;
                    if (dt_us > g_ipc->va_diag_dt_max_us) g_ipc->va_diag_dt_max_us = dt_us;
                    uint64_t sum_sq = 0ULL;
                    uint32_t pk = 0U, clips = 0U;
                    for (uint32_t i = 0; i < 160U; i++) {
                        int32_t s = va_frame[i];
                        uint32_t av = (uint32_t)((s < 0) ? -s : s);
                        sum_sq += (uint64_t)av * (uint64_t)av;
                        if (av > pk) pk = av;
                        if (av >= 32700U) clips++;
                    }
                    uint32_t frm_rms = (uint32_t)sqrtf((float)sum_sq / 160.0f);
                    g_ipc->va_diag_frames++;
                    g_ipc->va_diag_sod = s_va_sod_cnt;
                    g_ipc->va_diag_rms = frm_rms;
                    if (pk > g_ipc->va_diag_peak) g_ipc->va_diag_peak = pk;
                    g_ipc->va_diag_clip += clips;

                    /* Fast-response gate: require >=30ms (3 frames) of rms>=450. */
                    if (frm_rms >= 450U) {
                        if (s_vad_hang > 0U) {
                            s_vad_hang = 45U; /* 450 ms hangover */
                        } else {
                            if (s_vad_on_cnt < 10U) s_vad_on_cnt++;
                            if (s_vad_on_cnt >= 3U) {
                                if (s_pr_cnt > 0U) {
                                    uint8_t start = (uint8_t)((s_pr_head + 12U - s_pr_cnt) % 12U);
                                    for (uint8_t p = 0U; p < s_pr_cnt; p++) {
                                        va_evt = VA_NO_EVENT;
                                        memset(&va_data, 0, sizeof(va_data));
                                        (void)voice_assistant_process(s_preroll[(start + p) % 12U], &va_evt, &va_data);
                                    }
                                    s_pr_cnt = 0U;
                                }
                                s_vad_hang = 45U;
                            } else {
                                memcpy(s_preroll[s_pr_head], va_frame, sizeof(va_frame));
                                s_pr_head = (uint8_t)((s_pr_head + 1U) % 12U);
                                if (s_pr_cnt < 12U) s_pr_cnt++;
                                memset(va_frame, 0, sizeof(va_frame));
                            }
                        }
                    } else if (s_vad_hang > 0U) {
                        s_vad_hang--;
                        s_vad_on_cnt = 0U;
                    } else {
                        s_vad_on_cnt = 0U;
                        memcpy(s_preroll[s_pr_head], va_frame, sizeof(va_frame));
                        s_pr_head = (uint8_t)((s_pr_head + 1U) % 12U);
                        if (s_pr_cnt < 12U) s_pr_cnt++;
                        memset(va_frame, 0, sizeof(va_frame));
                    }
                }

                va_evt = VA_NO_EVENT;
                memset(&va_data, 0, sizeof(va_data));
                bool active_audio = false;
                for (uint32_t i = 0; i < 160U; i++) {
                    if (va_frame[i] != 0) { active_audio = true; break; }
                }
                if (active_audio && voice_assistant_process(va_frame, &va_evt, &va_data) == VA_RSLT_SUCCESS) {
                    if (va_evt == VA_EVENT_WW_DETECTED) g_ipc->va_diag_ww_det++;
                    else if (va_evt == VA_EVENT_WW_NOT_DETECTED) g_ipc->va_diag_ww_not++;
                    else if (va_evt == VA_EVENT_CMD_DETECTED) g_ipc->va_diag_cmd_det++;
                    else if (va_evt == VA_EVENT_CMD_TIMEOUT || va_evt == VA_EVENT_CMD_SILENCE_TIMEOUT) g_ipc->va_diag_cmd_to++;
                    if (va_evt == VA_EVENT_WW_DETECTED || va_evt == VA_EVENT_CMD_DETECTED ||
                        va_evt == VA_EVENT_CMD_TIMEOUT || va_evt == VA_EVENT_CMD_SILENCE_TIMEOUT) {
                        g_ipc->va_event  = (uint32_t)va_evt;
                        g_ipc->va_intent = (int32_t)va_data.intent_index;
                        g_ipc->va_cmd_text[0] = '\0';
                        g_ipc->va_num_var = 0U;
                        if (va_evt == VA_EVENT_CMD_DETECTED) {
                            int nvar = va_data.num_var;
                            if (nvar < 0) nvar = 0;
                            if (nvar > 4) nvar = 4;
                            g_ipc->va_num_var = (uint32_t)nvar;
                            for (int vi = 0; vi < nvar; vi++) {
                                g_ipc->va_var_val[vi]  = (int32_t)va_data.variable[vi].value;
                                g_ipc->va_var_unit[vi] = (int32_t)va_data.variable[vi].unit_idx;
                            }
                            char cbuf[128] = {0};
                            if (voice_assistant_get_command(cbuf) == VA_RSLT_SUCCESS) {
                                memcpy(g_ipc->va_cmd_text, cbuf, sizeof(g_ipc->va_cmd_text) - 1U);
                                g_ipc->va_cmd_text[sizeof(g_ipc->va_cmd_text) - 1U] = '\0';
                            }
                        }
                        dcache_clean((const void *)&g_ipc->va_num_var, 64U);
                        g_ipc->va_cmd_seq++;
                        dcache_clean(&g_ipc->va_rd_idx, 64U);
                    }
                }
                did_work = true;
            }
            }
        }

        dcache_inval(&g_ipc->orb_req_seq, 32U);
        uint32_t oreq = g_ipc->orb_req_seq;
        if (oreq != g_ipc->orb_ack_seq) {
            cm55_render_orb();
            g_ipc->orb_ack_seq = oreq;
            dcache_clean(&g_ipc->orb_ack_seq, 32U);
            did_work = true;
        }

        dcache_inval(&g_ipc->cmd_seq, 160U);
        uint32_t cmd = g_ipc->cmd_seq;
        if (cmd != g_ipc->ack_seq) {
            char text[156];
            memcpy(text, g_ipc->cmd_text, sizeof(text));
            text[sizeof(text) - 1U] = '\0';

            s_cur_samples = 0U;
            s_cur_peak    = 0;
            s_tts_reset_phase = true;
            g_ipc->last_samples = 1U;
            dcache_clean(&g_ipc->magic, 32U);
            if (text[0] != '\0' && g_ipc->m55_sr > 0U) {
                espeak_Synth(text, strlen(text) + 1U, 0U, POS_CHARACTER, 0U, espeakCHARS_AUTO, NULL, NULL);
            }

            g_ipc->last_samples = s_cur_samples;
            g_ipc->last_peak    = s_cur_peak;
            dcache_clean(&g_ipc->magic, 32U);

            g_ipc->ack_seq = cmd;
            dcache_clean(&g_ipc->ack_seq, 32U);
            dcache_inval(&g_ipc->va_wr_idx, 32U);
            g_ipc->va_rd_idx = g_ipc->va_wr_idx;
            dcache_clean(&g_ipc->va_rd_idx, 64U);
            if (g_ipc->va_ready) voice_assistant_change_state(VA_RUN_WWD);
            did_work = true;
        }

        /* Real-time CM33->CM55 Sensor Stream: Vector Map + Continuous Anomaly + 65% Auto-Prune Log */
        dcache_inval(&g_ipc->sens_wr_idx, 32U);
        uint32_t swr = g_ipc->sens_wr_idx;
        uint32_t srd = g_ipc->sens_rd_idx;
        while (srd != swr) {
            uint32_t slot = srd & (AEGIS_SENS_RING_LEN - 1U);
            dcache_inval(&g_ipc->sens_ring[slot], sizeof(aegis_sens_sample_t));
            aegis_sens_sample_t smp = g_ipc->sens_ring[slot];
            srd++;
            g_ipc->sens_rd_idx = srd;

            uint8_t ascore = 0U, aflags = 0U;
            cm55_path_update(&smp);
            if (anom_enabled) cm55_anomaly_detect(&smp, &ascore, &aflags);
            else g_ipc->anom_score = 0U;
            if (log_enabled) cm55_log_sample(&smp, ascore, aflags);
            dcache_clean(&g_ipc->sens_rd_idx, 512U);
            did_work = true;
        }

        busy_cyc += (DWT->CYCCNT - t0);
        if (!did_work) {
            Cy_SysLib_Delay(2U);
        }

        uint32_t elapsed = DWT->CYCCNT - win_start;
        if (elapsed >= 200000000U) {
            uint32_t pct = (uint32_t)(((uint64_t)busy_cyc * 100ULL) / (uint64_t)elapsed);
            if (pct > 100U) pct = 100U;
            g_ipc->m55_load_pct = (g_ipc->m55_load_pct * 2U + pct) / 3U;
            dcache_clean(&g_ipc->magic, 32U);
            win_start = DWT->CYCCNT;
            busy_cyc  = 0U;
        }
    }
}
