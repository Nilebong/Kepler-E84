#ifndef AEGIS_TTS_IPC_H
#define AEGIS_TTS_IPC_H

#include <stddef.h>
#include "../common_ui/kepler_tuning.h"
#include <stdint.h>

/* Shared SOCMEM region (m33_m55_shared: 0x262FC000..0x2633BFFF, 256 KB) */
#define AEGIS_TTS_IPC_ADDR  (0x262FC000UL)
#define AEGIS_TTS_MAGIC     (0x41545453UL) /* "ATTS" */
#define AEGIS_PCM_RING_LEN  (65536U)       /* 64K samples @ 22050 Hz (~2.97 s) */
#define AEGIS_VA_RING_LEN   (4096U)        /* 4K samples @ 16000 Hz (256 ms) */
#define AEGIS_ORB_W         (88U)
#define AEGIS_ORB_H         (84U)
#define AEGIS_SENS_RING_LEN (32U)

typedef struct {
    float   ax, ay, az;
    float   gx, gy, gz;
    float   mag_x, mag_y, mag_z;
    float   heading_deg;
    float   temp_c, hum_pct, press_hpa;
    float   radar_motion; /* Legacy ABI name: linear SNR ratio of a motion-qualified peak. */
    float   mic_l, mic_r;
    float   dt_s;
    uint8_t imu_ok, mag_ok, radar_event, reset_path; /* one confirmed zone entry */
} aegis_sens_sample_t;

/* Append-only sideband for the BMI270 step counter.  It uses the same slot
 * index as sens_ring, but is stored at the end of the IPC so all existing
 * sample and IPC offsets remain unchanged. */
typedef struct {
    uint32_t count;
    uint8_t  valid;
    uint8_t  _pad[3];
} aegis_step_sample_t;

typedef struct {
    /* Cache line 0 (CM55-owned status) */
    volatile uint32_t magic        __attribute__((aligned(32)));
    volatile uint32_t m55_ready;
    volatile uint32_t m55_sr;
    volatile int32_t  m55_voice_ok;
    volatile uint32_t last_samples;
    volatile int32_t  last_peak;
    volatile uint32_t m55_load_pct;
    volatile uint32_t va_ready;

    /* Cache lines 1..5 (CM33-owned TTS command, 160 bytes) */
    volatile uint32_t cmd_seq      __attribute__((aligned(32)));
    char              cmd_text[156];

    /* Cache line 5 (CM55-owned TTS ack + write index) */
    volatile uint32_t ack_seq      __attribute__((aligned(32)));
    volatile uint32_t wr_idx;
    uint32_t          _pad1[6];

    /* Cache line 6 (CM33-owned TTS read index) */
    volatile uint32_t rd_idx       __attribute__((aligned(32)));
    volatile uint32_t cancel_seq; /* CM33 cancels this cmd_seq, same line as rd_idx. */
    uint32_t          _pad2[6];

    /* TTS PCM Ring Buffer (CM55 writes, CM33 reads; 32-byte aligned) */
    int16_t           pcm[AEGIS_PCM_RING_LEN] __attribute__((aligned(32)));

    /* CM33-owned Plasma Orb render request (32 bytes) */
    volatile uint32_t orb_req_seq  __attribute__((aligned(32)));
    volatile int16_t  orb_ax_q8;
    volatile int16_t  orb_ay_q8;
    volatile uint8_t  orb_pulse;
    volatile uint8_t  orb_theme;
    volatile uint16_t orb_anim;
    volatile uint8_t  orb_bands[11];
    volatile uint8_t  cfg_anom_en;
    volatile uint8_t  cfg_va_en;
    volatile uint8_t  cfg_log_en;
    volatile uint8_t  cfg_anom_thresh;
    volatile uint8_t  orb_warn_level;     /* 0=NOMINAL, 1=CAUTION, 2=CRITICAL */
    volatile uint8_t  cfg_mic_en;
    uint8_t           _pad3_align;
    volatile uint16_t anom_hits;

    /* CM55-owned Plasma Orb output framebuffer (32-byte aligned) */
    volatile uint32_t orb_ack_seq  __attribute__((aligned(32)));
    uint32_t          _pad4[7];
    uint16_t          orb_fb[AEGIS_ORB_W * AEGIS_ORB_H] __attribute__((aligned(32)));

    /* CM33-owned Voice Assistant 16 kHz mic ring */
    volatile uint32_t va_wr_idx    __attribute__((aligned(32)));
    uint32_t          _pad5[7];
    int16_t           va_pcm[AEGIS_VA_RING_LEN] __attribute__((aligned(32)));

    /* CM55-owned Voice Assistant read index & detected event */
    volatile uint32_t va_rd_idx    __attribute__((aligned(32)));
    volatile uint32_t va_cmd_seq;
    volatile uint32_t va_event;
    volatile int32_t  va_intent;
    char              va_cmd_text[48];

    /* CM33-owned real-time sensor stream to CM55 */
    volatile uint32_t sens_wr_idx  __attribute__((aligned(32)));
    uint32_t          _pad6[7];
    aegis_sens_sample_t sens_ring[AEGIS_SENS_RING_LEN] __attribute__((aligned(32)));

    /* CM55-owned processed map vectors, anomaly alarm, & serial storage stats */
    volatile uint32_t sens_rd_idx  __attribute__((aligned(32)));
    volatile uint32_t path_seq;
    volatile uint8_t  path_count;
    volatile uint8_t  path_head;
    volatile uint8_t  anom_score;
    volatile uint8_t  storage_ok;
    volatile uint8_t  log_used_pct;
    volatile uint8_t  ml_class;      /* 0=unlabeled, 1=drone, 2=safe_ambient, 3=water */
    volatile uint8_t  ml_conf_pct;   /* 0..100 */
    volatile uint8_t  audio_enabled; /* model initialized and processing */
    volatile float    path_dist_m;
    volatile float    path_yaw_deg;
    int16_t           path_x[64];
    int16_t           path_y[64];
    volatile uint32_t anom_seq;
    volatile uint32_t anom_flags;
    volatile uint32_t log_records;
    volatile uint32_t log_prunes;
    /* Eight compact, sequenced alerts. Publish anom_seq after the payload.
     * bits 31:16 sequence low word, 15:8 score, 7:0 detector mask. */
    volatile uint32_t alert_ring[8];

    /* CM55-owned Voice Assistant extracted NLU variables (32-byte aligned) */
    volatile uint32_t va_num_var   __attribute__((aligned(32)));
    volatile int32_t  va_var_val[4];
    volatile int32_t  va_var_unit[4];

    /* CM55-owned WWD diagnostic counters (32-byte aligned) */
    volatile uint32_t va_diag_frames __attribute__((aligned(32)));
    volatile uint32_t va_diag_sod;
    volatile uint32_t va_diag_ww_det;
    volatile uint32_t va_diag_ww_not;
    volatile uint32_t va_diag_cmd_det;
    volatile uint32_t va_diag_cmd_to;
    volatile uint32_t va_diag_rms;
    volatile uint32_t va_diag_peak;
    volatile uint32_t va_diag_clip;
    volatile uint32_t va_diag_dt_max_us;
    /* CM55 diagnostics occupy the remaining six words before CM33's mute line. */
    volatile uint32_t va_overruns;
    volatile uint32_t va_errors;
    volatile uint32_t va_listening;
    volatile uint32_t va_max_pending;
    volatile uint32_t va_restarts;
    volatile uint32_t va_diag_calls;
    volatile uint32_t va_mute        __attribute__((aligned(32)));

    /* CM33-owned containment, flashlight, servo & ACK state (32-byte cache line, sole writer: CM33) */
    volatile uint32_t alert_ack_seq       __attribute__((aligned(32))); /* Incremented on P9_2 / HUD ACK / VA ACK */
    volatile uint8_t  flashlight_mode;    /* flashlight_mode_t: 0=OFF..4=STROBE (CM33 sole writer) */
    volatile uint8_t  warn_level;         /* warn_level_t: 0=NOMINAL, 1=CAUTION, 2=CRITICAL */
    volatile uint8_t  containment_risk_pct; /* 0..100 */
    volatile uint8_t  servo_deg;          /* 0..180 */
    volatile uint8_t  warn_ack_active;    /* 1 while 15 s ACK cooldown suppresses alarm chime/TTS/sweep */
    volatile uint8_t  tune_version;
    volatile kt_shared_t tune;
    uint8_t           _pad_m33_io[22-sizeof(kt_shared_t)];

    /* CM55-owned fused return-home navigation vector (32-byte cache line, sole writer: CM55) */
    volatile uint32_t home_seq            __attribute__((aligned(32)));
    volatile float    home_dist_m;        /* Euclidean distance from origin (m) */
    volatile float    home_bearing_deg;   /* Bearing back to origin [0, 360) deg */
    volatile uint8_t  home_pose_valid;    /* 1 when fused heading + path reset valid */
    /* Live acoustic ML diagnostics (12 bytes packed inside cache line; zero ABI shift) */
    volatile uint8_t  ac_p[4];            /* raw CNN softmax [unlab, drone, safe, water] x100 */
    volatile uint8_t  ac_tdiff_x100;      /* EMA temporal log-mel flux x100 */
    volatile uint8_t  ac_fstd_x100;       /* EMA frequency log-mel std x100 */
    volatile int8_t   ac_mel_mn_x10;      /* EMA mean log-mel x10 */
    volatile int8_t   ac_mel_rl_x10;      /* EMA (f17..19 - f11..14) rolloff x10 */
    volatile uint8_t  ac_whits_3s;        /* water hits in 3s window */
    volatile uint8_t  ac_dhits_3s;        /* drone hits in 3s window */
    volatile uint8_t  ac_wbkts_3s;        /* water 100ms buckets in 3s window */
    volatile uint8_t  ac_dbkts_3s;        /* drone 100ms buckets in 3s window */
    uint8_t           _pad_m55_home[3];
    volatile float    home_yaw_deg; /* Same sample as home bearing */

    /* CM33-owned BMI270 step-counter sideband; append only. */
    aegis_step_sample_t step_ring[AEGIS_SENS_RING_LEN] __attribute__((aligned(32)));
} aegis_tts_ipc_t;

_Static_assert(offsetof(aegis_tts_ipc_t, va_mute) - offsetof(aegis_tts_ipc_t, va_diag_frames) == 64U,
               "Voice diagnostics must end before the CM33 mute line");
_Static_assert(sizeof(aegis_step_sample_t) == 8U,
               "Step sideband entry must remain eight bytes");
_Static_assert(offsetof(aegis_tts_ipc_t, orb_fb) == 0x20140U,
               "aegis_tts_ipc_t orb_fb ABI offset changed");
_Static_assert((offsetof(aegis_tts_ipc_t, alert_ack_seq) & 31U) == 0U,
               "alert_ack_seq must be 32-byte cache-line aligned");
_Static_assert((offsetof(aegis_tts_ipc_t, home_seq) & 31U) == 0U,
               "home_seq must be 32-byte cache-line aligned");
_Static_assert(sizeof(aegis_tts_ipc_t) <= 0x3C000U,
               "aegis_tts_ipc_t exceeds SOCMEM region before rdr_fifo_buf (0x26338000)");

#define AEGIS_TTS_IPC ((aegis_tts_ipc_t *)AEGIS_TTS_IPC_ADDR)

#endif /* AEGIS_TTS_IPC_H */
