/*******************************************************************************
 * KEPLER-E84 â€” Cortex-M55 Co-Processor: eSpeak NG TTS + 3D Plasma Orb Renderer
 * Uses 16 MB External HyperRAM (S70KS1283 @ 0x64100000) for eSpeak arena
 * and cache-line-isolated m33_m55_shared (0x262FC000) IPC.
 *******************************************************************************/

#pragma GCC optimize("O2")
#include "cybsp.h"
#include "aegis_tts_ipc.h"
#include "orb_render.h"
#include "kepler_sensor_fusion.h"
#include "kepler_audio_gate.h"
#include "kepler_ext_log.h"
#include "voice_assistant.h"
#include "kepler_voice_stream.h"
#include "acoustic_ml/model.h"
#include "app_Kepler_assitant.h"
#include <espeak-ng/speak_lib.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

#define IPC_SENS_CLEAN_BYTES ((uint32_t)(offsetof(aegis_tts_ipc_t, va_num_var) - offsetof(aegis_tts_ipc_t, sens_rd_idx)))

/* Clearer eSpeak profile: measured rate, neutral-low pitch, clean volume below 100
 * to avoid compression/clipping, and 30 ms word gap for intelligibility. */
#define KEPLER_TTS_RATE_WPM        148
#define KEPLER_TTS_PITCH           48
#define KEPLER_TTS_VOLUME          82
#define KEPLER_TTS_WORD_GAP_10MS   3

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
    op.warn_level = (g_ipc->orb_warn_level > 2U) ? 2U : g_ipc->orb_warn_level;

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
        int32_t  raw  = s0 + (int32_t)(((int64_t)(s1 - s0) * frac) >> 16);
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
                /* Check even while the PCM ring is full. A nonzero callback
                 * return aborts synchronous eSpeak and releases the producer. */
                if (g_ipc->cancel_seq == g_ipc->cmd_seq) return 1;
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
 * CM55 EXTERNAL SERIAL STORAGE LOGGER (60% Sensor + 40% 3 Isolated Typed Sets)
 *   SET 1 WARN  (20%): warnings & anomalies
 *   SET 2 VOICE (12%): wake word & voice commands
 *   SET 3 SYS    (8%): boot, rollover & system status
 * ========================================================================= */
static uint32_t s_sens_head   = 0U, s_sens_count  = 0U, s_sens_seq  = 0U, s_sens_prunes  = 0U;
static uint32_t s_warn_head   = 0U, s_warn_count  = 0U, s_warn_seq  = 0U, s_warn_prunes  = 0U;
static uint32_t s_voice_head  = 0U, s_voice_count = 0U, s_voice_seq = 0U, s_voice_prunes = 0U;
static uint32_t s_sys_head    = 0U, s_sys_count   = 0U, s_sys_seq   = 0U;
static bool     s_log_ok      = false;
static bool     s_sens_60_notified = false;

/* Single CM55 writer. Sample at each CPU load window and before events
 * so a 32-bit DWT rollover cannot move the event clock backwards. */
static uint32_t cm55_log_uptime_ms(void)
{
    static uint32_t previous, milliseconds;
    static uint64_t remainder;
    uint32_t now = DWT->CYCCNT;
    uint32_t cycles_per_ms = SystemCoreClock / 1000U;
    if (cycles_per_ms == 0U) return milliseconds;
    remainder += (uint32_t)(now - previous);
    previous = now;
    milliseconds += (uint32_t)(remainder / cycles_per_ms);
    remainder %= cycles_per_ms;
    return milliseconds;
}

static void cm55_log_sync_hdr(void)
{
    volatile klog_hdr_t *h = KLOG_HDR;
    h->magic        = KLOG_MAGIC;
    h->sens_head    = s_sens_head;  h->sens_count   = s_sens_count;
    h->sens_seq     = s_sens_seq;   h->sens_prunes  = s_sens_prunes;
    h->warn_head    = s_warn_head;  h->warn_count   = s_warn_count;
    h->warn_seq     = s_warn_seq;   h->warn_prunes  = s_warn_prunes;
    h->voice_head   = s_voice_head; h->voice_count  = s_voice_count;
    h->voice_seq    = s_voice_seq;  h->voice_prunes = s_voice_prunes;
    h->sys_head     = s_sys_head;   h->sys_count    = s_sys_count;
    h->sys_seq      = s_sys_seq;
    klog_dcache_clean((const void *)h, sizeof(klog_hdr_t));
    uint32_t used = s_sens_count + s_warn_count + s_voice_count + s_sys_count;
    uint32_t cap  = KLOG_SENS_MAX_RECS + KLOG_WARN_MAX_RECS + KLOG_VOICE_MAX_RECS + KLOG_SYS_MAX_RECS;
    g_ipc->log_used_pct = (uint8_t)(((uint64_t)used * 100ULL) / (uint64_t)cap);
}

static void cm55_log_evt_to(volatile klog_evt_rec_t *ring, uint32_t cap,
                            uint32_t *head, uint32_t *count, uint32_t *seq, uint32_t *prunes,
                            uint8_t type, uint8_t flags, uint8_t score, uint16_t hits,
                            int32_t val0, int32_t val1, const char *text)
{
    if (!s_log_ok) return;
    if (*count == cap && prunes) (*prunes)++;
    volatile klog_evt_rec_t *dst = &ring[*head];
    klog_evt_rec_t rec;
    memset(&rec, 0, sizeof(rec));
    rec.seq         = ++(*seq);
    rec.uptime_ms   = cm55_log_uptime_ms();
    rec.type        = type;
    rec.flags       = flags;
    rec.score       = score;
    rec.ml_class    = g_ipc->ml_class;
    rec.hits        = hits;
    rec.ml_conf_pct = g_ipc->ml_conf_pct;
    rec.val0        = val0;
    rec.val1        = val1;
    if (text) {
        size_t n = strlen(text);
        if (n >= sizeof(rec.text)) n = sizeof(rec.text) - 1U;
        memcpy(rec.text, text, n);
        rec.text[n] = '\0';
    }
    memcpy((void *)dst, &rec, sizeof(rec));
    klog_dcache_clean((const void *)dst, sizeof(klog_evt_rec_t));
    (*head)++;
    if (*head >= cap) *head = 0U;
    if (*count < cap) (*count)++;
    cm55_log_sync_hdr();
}

static void cm55_log_warn(uint8_t type, uint8_t flags, uint8_t score, uint16_t hits,
                          int32_t val0, int32_t val1, const char *text)
{
    if (type == KLOG_TYPE_VA_WW || type == KLOG_TYPE_VA_CMD) {
        cm55_log_evt_to(KLOG_VOICE, KLOG_VOICE_MAX_RECS,
                        &s_voice_head, &s_voice_count, &s_voice_seq, &s_voice_prunes,
                        type, flags, score, hits, val0, val1, text);
    } else if (type == KLOG_TYPE_BOOT || type == KLOG_TYPE_SYS) {
        cm55_log_evt_to(KLOG_SYS, KLOG_SYS_MAX_RECS,
                        &s_sys_head, &s_sys_count, &s_sys_seq, NULL,
                        type, flags, score, hits, val0, val1, text);
    } else {
        cm55_log_evt_to(KLOG_WARN, KLOG_WARN_MAX_RECS,
                        &s_warn_head, &s_warn_count, &s_warn_seq, &s_warn_prunes,
                        type, flags, score, hits, val0, val1, text);
    }
}

static void cm55_storage_init(void)
{
    volatile uint32_t *probe = (volatile uint32_t *)KLOG_BASE_ADDR;
    uint32_t saved = *probe;
    *probe = 0xA55AE841UL;
    dcache_clean((const void *)probe, 32U);
    dcache_inval((void *)probe, 32U);
    s_log_ok = (*probe == 0xA55AE841UL);
    *probe = saved;
    dcache_clean((const void *)probe, 32U);
    s_sens_head = s_sens_count = s_sens_seq = s_sens_prunes = 0U;
    s_warn_head = s_warn_count = s_warn_seq = s_warn_prunes = 0U;
    s_voice_head = s_voice_count = s_voice_seq = s_voice_prunes = 0U;
    s_sys_head = s_sys_count = s_sys_seq = 0U;
    s_sens_60_notified = false;
    g_ipc->storage_ok   = s_log_ok ? 1U : 0U;
    g_ipc->log_used_pct = 0U;
    g_ipc->log_records  = 0U;
    g_ipc->log_prunes   = 0U;
    if (s_log_ok) {
        cm55_log_sync_hdr();
        cm55_log_warn(KLOG_TYPE_BOOT, 0U, 0U, 1U, 0, 0, "BOOT 60/40 4-SET LOG");
    }
}

static void cm55_log_sample(const aegis_sens_sample_t *s, uint8_t score, uint8_t flags)
{
    if (!s_log_ok) return;
    /* Cap sensor data at 60% of the log region; roll over ONLY oldest sensor records */
    if (s_sens_count == KLOG_SENS_MAX_RECS) {
        s_sens_prunes++;
        g_ipc->log_prunes = s_sens_prunes;
        if (!s_sens_60_notified) {
            s_sens_60_notified = true;
            cm55_log_warn(KLOG_TYPE_SYS, 0U, 60U, 1U, (int32_t)KLOG_SENS_MAX_RECS, 0, "SENS 60% FULL ROLLOVER");
        }
    }
    volatile klog_sens_rec_t *r = &KLOG_SENS[s_sens_head];
    r->seq          = ++s_sens_seq;
    r->ax           = s->ax; r->ay = s->ay; r->az = s->az;
    r->gx           = s->gx; r->gy = s->gy; r->gz = s->gz;
    r->mag_x        = s->mag_x; r->mag_y = s->mag_y; r->mag_z = s->mag_z;
    r->temp_c       = s->temp_c; r->press_hpa = s->press_hpa; r->radar_motion = s->radar_motion;
    r->mic_l        = s->mic_l; r->mic_r = s->mic_r;
    r->anom_score   = score;
    r->anom_flags   = flags;
    r->ml_class     = g_ipc->ml_class;
    r->ml_conf_pct  = g_ipc->ml_conf_pct;
    klog_dcache_clean((const void *)r, sizeof(klog_sens_rec_t));

    s_sens_head++;
    if (s_sens_head >= KLOG_SENS_MAX_RECS) s_sens_head = 0U;
    if (s_sens_count < KLOG_SENS_MAX_RECS) s_sens_count++;
    cm55_log_sync_hdr();
    g_ipc->log_records = s_sens_count;
}

/* =========================================================================
 * CM55 6-DOF SENSOR FUSION + VECTOR MAP PROCESSOR + CONTINUOUS ANOMALY
 * ========================================================================= */
static kepler_fusion_t s_fusion;

static void cm55_publish_home(void)
{
    g_ipc->home_yaw_deg     = s_fusion.yaw_deg;
    g_ipc->home_dist_m      = s_fusion.home_dist_m;
    g_ipc->home_bearing_deg = s_fusion.home_bearing_deg;
    g_ipc->home_pose_valid  = s_fusion.home_pose_valid ? 1U : 0U;
    __DSB();
    g_ipc->home_seq++;
    dcache_clean((const void *)&g_ipc->home_seq, 32U);
}

static void cm55_path_reset(const aegis_sens_sample_t *s, const aegis_step_sample_t *step)
{
    kepler_fusion_input_t fin = {
        .ax = s->ax, .ay = s->ay, .az = s->az,
        .gx = s->gx, .gy = s->gy, .gz = s->gz,
        .mag_x = s->mag_x, .mag_y = s->mag_y, .mag_z = s->mag_z,
        .dt_s = s->dt_s,
        .imu_ok = (s->imu_ok != 0U),
        .mag_ok = (s->mag_ok != 0U),
        .reset_path = true,
        .step_count = (step && step->valid) ? step->count : 0U,
        .step_ok = (step && step->valid) != 0,
        .step_stride_m = KEPLER_STEP_STRIDE_M
    };
    kepler_fusion_reset(&s_fusion, &fin);

    memset(g_ipc->path_x, 0, sizeof(g_ipc->path_x));
    memset(g_ipc->path_y, 0, sizeof(g_ipc->path_y));
    g_ipc->path_count   = 1U;
    g_ipc->path_head    = 0U;
    g_ipc->path_dist_m  = 0.0f;
    g_ipc->path_yaw_deg = s_fusion.yaw_deg;
    g_ipc->path_seq++;
    cm55_publish_home();
}

static void cm55_path_update(const aegis_sens_sample_t *s, const aegis_step_sample_t *step)
{
    if (!s->imu_ok) {
        s_fusion.vx = s_fusion.vy = s_fusion.motion_s = s_fusion.zupt_time_s = 0.0f;
        s_fusion.home_pose_valid = false;
        s_fusion.step_init = false;
        s_fusion.step_anchor_valid = false;
        s_fusion.step_pending = 0U;
        s_fusion.step_segment_active = false;
        s_fusion.step_delta = 0U;
        s_fusion.step_corrected = false;
        s_fusion.path_stop = false;
        kf_direction_reset(&s_fusion);
        cm55_publish_home();
        return;
    }
    if (s->reset_path || !s_fusion.initialized || g_ipc->path_count == 0U) {
        cm55_path_reset(s, step);
        return;
    }

    kepler_fusion_input_t fin = {
        .ax = s->ax, .ay = s->ay, .az = s->az,
        .gx = s->gx, .gy = s->gy, .gz = s->gz,
        .mag_x = s->mag_x, .mag_y = s->mag_y, .mag_z = s->mag_z,
        .dt_s = s->dt_s,
        .imu_ok = true,
        .mag_ok = (s->mag_ok != 0U),
        .reset_path = false,
        .step_count = (step && step->valid) ? step->count : 0U,
        .step_ok = (step && step->valid) != 0,
        .step_stride_m = KEPLER_STEP_STRIDE_M
    };
    kepler_fusion_step(&s_fusion, &fin);
    g_ipc->path_yaw_deg = s_fusion.yaw_deg;

    g_ipc->path_dist_m = s_fusion.path_dist_m;
    if (!s_fusion.stationary || s_fusion.step_corrected || s_fusion.path_stop) {
        float px_cm_f = s_fusion.px * 100.0f;
        float py_cm_f = s_fusion.py * 100.0f;
        if (isfinite(px_cm_f) && isfinite(py_cm_f)) {
            int32_t cx_cm = (px_cm_f > 32000.0f) ? 32000 : (px_cm_f < -32000.0f) ? -32000 : (int32_t)px_cm_f;
            int32_t cy_cm = (py_cm_f > 32000.0f) ? 32000 : (py_cm_f < -32000.0f) ? -32000 : (int32_t)py_cm_f;

            uint8_t cnt = g_ipc->path_count;
            uint8_t hd  = g_ipc->path_head;
            uint8_t last_idx = (cnt < 64U) ? (uint8_t)(cnt - 1U) : (uint8_t)((hd + 63U) & 63U);
            int32_t dx = cx_cm - (int32_t)g_ipc->path_x[last_idx];
            int32_t dy = cy_cm - (int32_t)g_ipc->path_y[last_idx];
            int64_t d2 = (int64_t)dx * dx + (int64_t)dy * dy;
            if (d2 >= 9) {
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
        }
    }

    g_ipc->path_seq++;
    cm55_publish_home();
}

static kt_shared_t s_limits = KT_DEFAULT_SHARED;
static float    s_mag_ema = 0.0f;
static bool     s_mag_ema_init = false;
static uint32_t s_anom_cd = 0U;
static void publish_alert(uint8_t flags, uint8_t score)
{
    uint32_t seq = g_ipc->anom_seq + 1U;
    volatile uint32_t *slot = &g_ipc->alert_ring[(seq-1U)&7U];
    *slot = (seq<<16) | ((uint32_t)score<<8) | flags;
    dcache_clean(slot, sizeof(*slot));
    __DSB();
    g_ipc->anom_flags = flags;
    g_ipc->anom_seq = seq;
    dcache_clean(&g_ipc->anom_seq, sizeof(uint32_t));
    const char *wlbl = (flags & 32U) ? "FLOOD WARNING" :
                       (flags & 16U) ? "DRONE WARNING" :
                       (flags & 4U)  ? "RADAR MOTION" :
                       (flags & 2U)  ? "MAGNETIC SPIKE" :
                       (flags & 1U)  ? "SUDDEN MOTION" :
                       (flags & 8U)  ? "LOUD AUDIO" : "ANOMALY";
    cm55_log_warn(KLOG_TYPE_ANOM, flags, score, g_ipc->anom_hits, (int32_t)seq, 0, wlbl);
}


static void cm55_anomaly_detect(const aegis_sens_sample_t *s, uint8_t *out_score, uint8_t *out_flags)
{
    uint8_t flags = 0U;
    float score_f = 0.0f;

    if (s->imu_ok) {
        float ag = sqrtf(s->ax * s->ax + s->ay * s->ay + s->az * s->az);
        float dg = fabsf(ag - 1.0f);
        float gm = fabsf(s->gx) + fabsf(s->gy) + fabsf(s->gz);
        if (dg > s_limits.accel / 100.0f || gm > s_limits.gyro * 10.0f) {
            flags |= 0x01U;
            score_f += 65.0f + dg * 25.0f;
        }
    }
    if (s->mag_ok) {
        float mt = sqrtf(s->mag_x * s->mag_x + s->mag_y * s->mag_y + s->mag_z * s->mag_z);
        if (!s_mag_ema_init) { s_mag_ema = mt; s_mag_ema_init = true; }
        float dm = fabsf(mt - s_mag_ema);
        if (mt > s_limits.mag || dm > s_limits.jump) {
            flags |= 0x02U;
            score_f += 70.0f;
        } else {
            s_mag_ema += 0.05f * (mt - s_mag_ema);
        }
    }
    /* CM33 qualifies range, persistence and re-arm on actual radar frames.
     * Preserve the raw SNR in the log without triggering on it again. */
    if (s->radar_event) {
        flags |= 0x04U;
        score_f += 60.0f;
    }
    /* Loud-audio peak anomaly (0x08U) disabled per user request; keep Drone (0x10U) & Water (0x20U) CNN alerts. */

    uint8_t score = (score_f > 100.0f) ? 100U : (uint8_t)score_f;
    *out_score = score;
    *out_flags = flags;
    /* Radar already has a dedicated popup. Never feed its one-shot score
     * back to the other core as a second, persistent threshold warning. */
    g_ipc->anom_score = flags == 4U ? 0U : score;

    if (s_anom_cd > 0U && !s->radar_event) {
        s_anom_cd--;
    } else {
        uint8_t thr = s_limits.score;
        if (flags != 0U && score >= thr) {
            publish_alert(flags, score);
            if (flags & ~0x04U) s_anom_cd = 28U; /* radar has its own latch */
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
    if (sr > 0 && vr == 0) {
        (void)espeak_SetParameter(espeakRATE, KEPLER_TTS_RATE_WPM, 0);
        (void)espeak_SetParameter(espeakPITCH, KEPLER_TTS_PITCH, 0);
        (void)espeak_SetParameter(espeakVOLUME, KEPLER_TTS_VOLUME, 0);
        (void)espeak_SetParameter(espeakWORDGAP, KEPLER_TTS_WORD_GAP_10MS, 0);
    }

    dcache_inval(&g_ipc->cmd_seq, 128U);
    g_ipc->wr_idx       = 0U;
    g_ipc->ack_seq      = g_ipc->cmd_seq;
    dcache_clean(&g_ipc->ack_seq, 32U);

    g_ipc->orb_req_seq  = 0U;
    g_ipc->orb_ack_seq  = 0U;
    g_ipc->cfg_anom_en     = 1U;
    g_ipc->cfg_va_en       = 1U;
    g_ipc->cfg_log_en      = 1U;
    g_ipc->cfg_mic_en      = 1U;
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
    dcache_clean(&g_ipc->sens_rd_idx, IPC_SENS_CLEAN_BYTES);

    g_ipc->home_seq         = 0U;
    g_ipc->home_dist_m      = 0.0f;
    g_ipc->home_bearing_deg = 0.0f;
    g_ipc->home_pose_valid  = 0U;
    dcache_clean((const void *)&g_ipc->home_seq, 32U);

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
    kepler_episode_t episode={0};
    uint32_t ac_listened_ms=0U;

    /* Gated 1-second continuous acoustic ML confirmation + EMA smoothing */
    static kepler_audio_ema_t s_ac_gate = {0};
    bool voice_paused = false;
    uint32_t s_va_prev_cyc = 0U;
    uint32_t win_start = DWT->CYCCNT;
    uint32_t busy_cyc  = 0U;
    for (;;) {
        uint32_t t0 = DWT->CYCCNT;
        bool did_work = false;

        /* Voice Assistant NPU inference on 160-sample (10 ms @ 16 kHz) PDM frames */
        dcache_inval(&g_ipc->orb_req_seq, 32U);
        /* Read a complete settings transaction from the existing M33 line. */
        static uint8_t last_tune;
        dcache_inval(&g_ipc->alert_ack_seq,32U);
        uint8_t rev = g_ipc->tune_version;
        if (rev && !(rev & 1U) && rev != last_tune) {
            kt_shared_t next = g_ipc->tune;
            __DMB();
            dcache_inval(&g_ipc->alert_ack_seq,32U);
            if (rev == g_ipc->tune_version && next.score >= 30 && next.score <= 95 &&
                next.wpm >= 108 && next.wpm <= 200 && next.water && next.drone) {
                if (next.drone!=s_limits.drone || next.water!=s_limits.water ||
                    next.dhits!=s_limits.dhits || next.whits!=s_limits.whits)
                    kepler_audio_ema_reset(&s_ac_gate);
                if (next.mag!=s_limits.mag || next.jump!=s_limits.jump) s_mag_ema_init=false;
                s_limits=next;
                last_tune=rev;
            }
        }
        bool va_enabled   = (g_ipc->cfg_va_en != 0U);
        bool anom_enabled = (g_ipc->cfg_anom_en != 0U);
        bool log_enabled  = (g_ipc->cfg_log_en != 0U);
        g_ipc->audio_enabled = (uint8_t)(ac_ml_ok && g_ipc->cfg_mic_en && va_enabled && g_ipc->va_ready);
        if (!g_ipc->audio_enabled || voice_paused) {
            g_ipc->ml_class = 0U; g_ipc->ml_conf_pct = 0U;
            kepler_audio_ema_reset(&s_ac_gate);
        }
        if (g_ipc->va_ready) {
            dcache_inval(&g_ipc->va_mute, 32U);
            dcache_inval(&g_ipc->va_wr_idx, 32U);
            uint32_t vwr = g_ipc->va_wr_idx;
            uint32_t vrd = g_ipc->va_rd_idx;
            voice_step_t step = voice_step(vwr, vrd, AEGIS_VA_RING_LEN,
                                          !va_enabled || g_ipc->va_mute, &voice_paused);
            if (step == VOICE_FLUSH || step == VOICE_RESUME || step == VOICE_OVERRUN) {
                if (vrd != vwr) {
                    g_ipc->va_rd_idx = vwr;
                    dcache_clean(&g_ipc->va_rd_idx, 32U);
                }
                if (step != VOICE_FLUSH) {
                    kepler_audio_ema_reset(&s_ac_gate);
                    g_ipc->ml_class = 0U; g_ipc->ml_conf_pct = 0U;
                    if (step == VOICE_OVERRUN) g_ipc->va_overruns++;
                    voice_assistant_reset();
                    g_ipc->va_restarts++;
                    s_va_prev_cyc = 0U;
                }
                if (g_ipc->va_listening || step != VOICE_FLUSH) {
                    g_ipc->va_listening = 0U;
                    dcache_clean(&g_ipc->va_diag_frames, 64U);
                }
            } else if (step == VOICE_FRAME) {
                if (vwr - vrd > g_ipc->va_max_pending) g_ipc->va_max_pending = vwr - vrd;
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
                /* A producer wrap during the copy invalidates the entire frame. */
                dcache_inval(&g_ipc->va_wr_idx, 32U);
                if (g_ipc->va_wr_idx - vrd > AEGIS_VA_RING_LEN) {
                    g_ipc->va_overruns++;
                    voice_paused = true;
                    continue;
                }
                g_ipc->va_rd_idx = vrd + 160U;
                dcache_clean(&g_ipc->va_rd_idx, 64U);

                if (ac_ml_ok && g_ipc->cfg_mic_en) {
                    ac_listened_ms+=10U;
                    /* Exact training-domain [-1, 1] normalization (no +6 dB shift that skews log-mel loudness) */
                    const float ac_scale = 1.0f / 32768.0f;
                    for (uint32_t i = 0; i < 160U; i++) {
                        float s = (float)va_frame[i] * ac_scale;
                        (void)IMAI_enqueue(&s);
                    }
                    float out_p[4] = {0};
                    float last_mel[20] = {0};
                    while (IMAI_dequeue(out_p) == 0) {
                        kepler_acoustic_get_last_log_mel(last_mel);
                        kepler_audio_t hit = kepler_audio_tuned(&s_limits, &s_ac_gate, out_p, last_mel, ac_listened_ms, 30U);
                        g_ipc->ml_class    = s_ac_gate.top_model_class;
                        g_ipc->ml_conf_pct = s_ac_gate.top_conf_pct;
                        for (int k = 0; k < 4; k++) {
                            int pv = (int)(s_ac_gate.last_p[k] * 100.0f + 0.5f);
                            g_ipc->ac_p[k] = (uint8_t)((pv < 0) ? 0 : (pv > 100 ? 100 : pv));
                        }
                        {
                            int td = (int)(s_ac_gate.tdiff_ema * 100.0f + 0.5f);
                            int fs = (int)(s_ac_gate.fstd_ema  * 100.0f + 0.5f);
                            int mn = (int)(s_ac_gate.mel_mean_ema * 10.0f + (s_ac_gate.mel_mean_ema >= 0.0f ? 0.5f : -0.5f));
                            int rl = (int)(s_ac_gate.mel_roll_ema * 10.0f + (s_ac_gate.mel_roll_ema >= 0.0f ? 0.5f : -0.5f));
                            g_ipc->ac_tdiff_x100 = (uint8_t)((td < 0) ? 0 : (td > 255 ? 255 : td));
                            g_ipc->ac_fstd_x100  = (uint8_t)((fs < 0) ? 0 : (fs > 255 ? 255 : fs));
                            g_ipc->ac_mel_mn_x10 = (int8_t)((mn < -128) ? -128 : (mn > 127 ? 127 : mn));
                            g_ipc->ac_mel_rl_x10 = (int8_t)((rl < -128) ? -128 : (rl > 127 ? 127 : rl));
                            g_ipc->ac_whits_3s   = s_ac_gate.last_w3s;
                            g_ipc->ac_dhits_3s   = s_ac_gate.last_d3s;
                            g_ipc->ac_wbkts_3s   = s_ac_gate.last_wbkts;
                            g_ipc->ac_dbkts_3s   = s_ac_gate.last_dbkts;
                            dcache_clean(&g_ipc->home_seq, 32U);
                        }

                        if (!anom_enabled || ac_listened_ms<4000U || g_ipc->va_listening) hit=K_AUDIO_UNKNOWN;
                        if (kepler_episode(&episode,&s_limits,ac_listened_ms,s_ac_gate.top_model_class,
                                           s_ac_gate.top_conf_pct,hit)) {
                            uint8_t conf = s_ac_gate.top_conf_pct;
                            g_ipc->anom_hits = s_ac_gate.gate.last_confirm_hits;
                            dcache_clean(&g_ipc->orb_req_seq, 32U);
                            publish_alert((hit == K_AUDIO_WATER) ? 32U : 16U, conf);
                        }
                        dcache_clean(&g_ipc->sens_rd_idx, 32U);
                    }
                }

                {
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

                }

                /* DEEPCRAFT SOD owns speech detection. Feed silence too, so NLU
                 * timeouts advance and no wake event is lost to preroll replay. */
                va_evt = VA_NO_EVENT;
                memset(&va_data, 0, sizeof(va_data));
                g_ipc->va_diag_calls++;
                va_rslt_t status = voice_assistant_process(va_frame, &va_evt, &va_data);
                if (status != VA_RSLT_SUCCESS) {
                    g_ipc->va_errors++;
                    g_ipc->va_listening = 0U;
                } else {
                    if (va_evt == VA_EVENT_WW_DETECTED) g_ipc->va_diag_ww_det++;
                    else if (va_evt == VA_EVENT_WW_NOT_DETECTED) g_ipc->va_diag_ww_not++;
                    else if (va_evt == VA_EVENT_CMD_DETECTED) g_ipc->va_diag_cmd_det++;
                    else if (va_evt == VA_EVENT_CMD_TIMEOUT || va_evt == VA_EVENT_CMD_SILENCE_TIMEOUT) g_ipc->va_diag_cmd_to++;
                    if (va_evt == VA_EVENT_WW_DETECTED || va_evt == VA_EVENT_CMD_DETECTED ||
                        va_evt == VA_EVENT_CMD_TIMEOUT || va_evt == VA_EVENT_CMD_SILENCE_TIMEOUT) {
                        char cbuf[256] = {0};
                        bool publish_va_evt = true;

                        g_ipc->va_listening = (va_evt == VA_EVENT_WW_DETECTED);
                        dcache_clean(&g_ipc->va_diag_frames, 64U);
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
                            if (voice_assistant_get_command(cbuf) == VA_RSLT_SUCCESS) {
                                memcpy(g_ipc->va_cmd_text, cbuf, sizeof(g_ipc->va_cmd_text) - 1U);
                                g_ipc->va_cmd_text[sizeof(g_ipc->va_cmd_text) - 1U] = '\0';
                            }
                            /* Scope lights_on_or_off strictly to "lights on" / "lights off";
                             * CM33 remains the sole writer of flashlight_mode. */
                            if (va_data.intent_index == KEPLER_ASSITANT_INTENT_lights_on_or_off) {
                                bool valid_on_off = (nvar >= 1) &&
                                    (va_data.variable[0].value == KEPLER_ASSITANT_VARIABLE_onoroff_on ||
                                     va_data.variable[0].value == KEPLER_ASSITANT_VARIABLE_onoroff_off);
                                bool valid_text = (cbuf[0] == '\0') || (strstr(cbuf, "lights") != NULL);
                                if (!valid_on_off || !valid_text) {
                                    publish_va_evt = false;
                                }
                            }
                        }
                        if (publish_va_evt) {
                            if (va_evt == VA_EVENT_WW_DETECTED) {
                                cm55_log_warn(KLOG_TYPE_VA_WW, 0U, 0U, 1U, 0, 0, "WAKE WORD");
                            } else if (va_evt == VA_EVENT_CMD_DETECTED) {
                                cm55_log_warn(KLOG_TYPE_VA_CMD, (uint8_t)va_data.num_var, 0U, 1U,
                                              (int32_t)va_data.intent_index,
                                              (va_data.num_var > 0) ? (int32_t)va_data.variable[0].value : -1,
                                              (cbuf[0] != '\0') ? cbuf : "VOICE CMD");
                            }
                            dcache_clean((const void *)&g_ipc->va_num_var, 64U);
                            g_ipc->va_cmd_seq++;
                            dcache_clean(&g_ipc->va_rd_idx, 64U);
                        }
                    }
                }
                dcache_clean(&g_ipc->va_diag_frames, 64U);
                did_work = true;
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
            dcache_inval(&g_ipc->rd_idx, 32U);
            if (text[0] != '\0' && g_ipc->m55_sr > 0U && g_ipc->cancel_seq != cmd) {
                static int applied_rate = KEPLER_TTS_RATE_WPM;
                if (s_limits.wpm != applied_rate) {
                    (void)espeak_SetParameter(espeakRATE, s_limits.wpm, 0);
                    applied_rate = s_limits.wpm;
                }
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
            voice_paused = true; /* reset both recognition stages after playback */
            did_work = true;
        }

        /* Real-time CM33->CM55 Sensor Stream: Vector Map + Continuous Anomaly + rolling log */
        dcache_inval(&g_ipc->sens_wr_idx, 32U);
        uint32_t swr = g_ipc->sens_wr_idx;
        uint32_t srd = g_ipc->sens_rd_idx;
        while (srd != swr) {
            uint32_t slot = srd & (AEGIS_SENS_RING_LEN - 1U);
            dcache_inval(&g_ipc->sens_ring[slot], sizeof(aegis_sens_sample_t));
            dcache_inval(&g_ipc->step_ring[slot], sizeof(g_ipc->step_ring[slot]));
            aegis_sens_sample_t smp = g_ipc->sens_ring[slot];
            aegis_step_sample_t step = g_ipc->step_ring[slot];
            srd++;
            g_ipc->sens_rd_idx = srd;

            uint8_t ascore = 0U, aflags = 0U;
            cm55_path_update(&smp, &step);
            if (anom_enabled) cm55_anomaly_detect(&smp, &ascore, &aflags);
            else g_ipc->anom_score = 0U;
            if (log_enabled) cm55_log_sample(&smp, ascore, aflags);
            dcache_clean(&g_ipc->sens_rd_idx, IPC_SENS_CLEAN_BYTES);
            did_work = true;
        }

        busy_cyc += (DWT->CYCCNT - t0);
        if (!did_work) {
            Cy_SysLib_Delay(2U);
        }

        uint32_t elapsed = DWT->CYCCNT - win_start;
        if (elapsed >= 200000000U) {
            (void)cm55_log_uptime_ms();
            uint32_t pct = (uint32_t)(((uint64_t)busy_cyc * 100ULL) / (uint64_t)elapsed);
            if (pct > 100U) pct = 100U;
            g_ipc->m55_load_pct = (g_ipc->m55_load_pct * 2U + pct) / 3U;
            dcache_clean(&g_ipc->magic, 32U);
            win_start = DWT->CYCCNT;
            busy_cyc  = 0U;
        }
    }
}
