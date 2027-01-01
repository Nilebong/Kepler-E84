#ifndef KEPLER_AUDIO_GATE_H
#define KEPLER_AUDIO_GATE_H
#include <stdint.h>
#include "../common_ui/kepler_tuning.h"
#include <stdbool.h>
#include <stddef.h>
#include <math.h>

/* Map the exported labels explicitly. These are not model output indices.
 * Feed PCM window start times, not wall time spent processing a batch. */
typedef enum {
    K_AUDIO_UNKNOWN, K_AUDIO_AMBIENT, K_AUDIO_DRONE, K_AUDIO_WATER
} kepler_audio_t;
typedef struct {
    kepler_audio_t candidate, latched;
    uint32_t start_ms, last_ms;
    uint16_t hit_cnt;
    uint16_t last_confirm_hits;
} kepler_gate_t;

/* Zero-init per session. Return one event per confirmed class change.
 * Requires 3000 ms consecutive anomaly confirmation; ambient audio rearms. */
static inline kepler_audio_t kepler_gate_step(kepler_gate_t *g, kepler_audio_t label,
                                              uint32_t ms, uint32_t max_gap_ms)
{
    if (label != g->candidate || ms - g->last_ms > max_gap_ms) {
        g->candidate = label;
        g->start_ms = ms;
        g->hit_cnt = 1U;
    } else {
        if (g->hit_cnt < 65000U) g->hit_cnt++;
    }
    g->last_ms = ms;
    if (label == K_AUDIO_UNKNOWN) return K_AUDIO_UNKNOWN;
    if (label == K_AUDIO_AMBIENT) {
        if (ms - g->start_ms >= 1000U) g->latched = K_AUDIO_UNKNOWN;
        return K_AUDIO_UNKNOWN;
    }
    if (ms - g->start_ms < 3000U) return K_AUDIO_UNKNOWN;
    if (g->latched != label) {
        g->latched = label;
        g->last_confirm_hits = g->hit_cnt;
        return label;
    }
    return K_AUDIO_UNKNOWN;
}

typedef struct {
    float ema_p[4];
    float prev_mel[20];
    float tdiff_ema;         /* Gain-invariant log-mel temporal flux (drone ~0.17, water ~0.30) */
    float fstd_ema;          /* Gain-invariant log-mel frequency std (drone ~0.70, water ~0.45, amb ~0.30) */
    float mel_mean_ema;      /* Mean log-mel level (ambient ~0.0, water ~+0.5) */
    float mel_roll_ema;      /* High-band rolloff: mean(f17..19) - mean(f11..14) */
    float last_p[4];         /* Latest raw CNN softmax probabilities */
    uint8_t last_w3s, last_d3s, last_wbkts, last_dbkts;
    bool mel_init;
    bool initialized;
    kepler_gate_t gate;
    uint8_t top_model_class; /* 0=unlabeled, 1=drone, 2=safe_ambient, 3=water */
    uint8_t top_conf_pct;    /* 0..100 */
    uint8_t water_hits[30];  /* 30 x 100ms = 3.0s sliding window */
    uint8_t drone_hits[30];
    uint32_t bucket_base_ms;
    uint8_t bucket_idx;
    uint32_t cool_ms;
} kepler_audio_ema_t;

static inline kepler_audio_t kepler_audio_map_class(uint8_t model_class)
{
    switch (model_class) {
        case 1U: return K_AUDIO_DRONE;
        case 2U: return K_AUDIO_AMBIENT;
        case 3U: return K_AUDIO_WATER;
        default: return K_AUDIO_UNKNOWN;
    }
}

/* Smooth 4-class softmax probabilities for HUD display, then verify with
 * optional gain-invariant log-mel spectral features (eliminates drone/water
 * mix-ups caused by absolute volume differences in un-normalized log-mel)
 * inside a 3.0 s sliding window (30 x 100 ms buckets). */
static inline kepler_audio_t kepler_audio_tuned(const kt_shared_t *tune, kepler_audio_ema_t *st,
                                                        const float out_p[4],
                                                        const float log_mel[20],
                                                        uint32_t ms,
                                                        uint32_t max_gap_ms)
{
    (void)max_gap_ms;
    if (!st || !out_p) return K_AUDIO_UNKNOWN;
    for (int i = 0; i < 4; i++) {
        st->last_p[i] = (out_p[i] >= 0.0f && out_p[i] <= 1.0f) ? out_p[i] : 0.0f;
    }
    const float alpha = 0.25f;
    if (!st->initialized) {
        for (int i = 0; i < 4; i++) {
            float v = (out_p[i] >= 0.0f && out_p[i] <= 1.0f) ? out_p[i] : 0.0f;
            st->ema_p[i] = v;
        }
        st->bucket_base_ms = ms;
        st->bucket_idx = 0U;
        st->initialized = true;
    } else {
        for (int i = 0; i < 4; i++) {
            float v = (out_p[i] >= 0.0f && out_p[i] <= 1.0f) ? out_p[i] : 0.0f;
            st->ema_p[i] += alpha * (v - st->ema_p[i]);
        }
    }

    bool feat_ok = false;
    if (log_mel) {
        float m_sum = 0.0f;
        for (int k = 0; k < 20; k++) m_sum += log_mel[k];
        float m_mean = m_sum * (1.0f / 20.0f);
        float var_sum = 0.0f;
        for (int k = 0; k < 20; k++) {
            float d = log_mel[k] - m_mean;
            var_sum += d * d;
        }
        float fstd = sqrtf(var_sum * (1.0f / 20.0f));
        float mel_hf = (log_mel[17] + log_mel[18] + log_mel[19]) * (1.0f / 3.0f);
        float mel_md = (log_mel[11] + log_mel[12] + log_mel[13] + log_mel[14]) * 0.25f;
        float mel_rl = mel_hf - mel_md;
        if (!st->mel_init) {
            for (int k = 0; k < 20; k++) st->prev_mel[k] = log_mel[k];
            st->fstd_ema = fstd;
            st->mel_mean_ema = m_mean;
            st->mel_roll_ema = mel_rl;
            st->tdiff_ema = 0.20f;
            st->mel_init = true;
        } else {
            float td_sum = 0.0f;
            for (int k = 0; k < 20; k++) {
                float d = log_mel[k] - st->prev_mel[k];
                td_sum += (d < 0.0f) ? -d : d;
                st->prev_mel[k] = log_mel[k];
            }
            float tdiff = td_sum * (1.0f / 20.0f);
            st->tdiff_ema    += 0.08f * (tdiff  - st->tdiff_ema);
            st->fstd_ema     += 0.08f * (fstd   - st->fstd_ema);
            st->mel_mean_ema += 0.08f * (m_mean - st->mel_mean_ema);
            st->mel_roll_ema += 0.08f * (mel_rl - st->mel_roll_ema);
            feat_ok = true;
        }
    }

    uint8_t best_c = 0U;
    float best_p = st->ema_p[0];
    float second_p = 0.0f;
    for (uint8_t c = 1U; c < 4U; c++) {
        if (st->ema_p[c] > best_p) {
            second_p = best_p;
            best_p = st->ema_p[c];
            best_c = c;
        } else if (st->ema_p[c] > second_p) {
            second_p = st->ema_p[c];
        }
    }

    int conf = (int)(best_p * 100.0f + 0.5f);
    if (conf < 0) conf = 0;
    if (conf > 100) conf = 100;
    st->top_model_class = best_c;
    st->top_conf_pct = (uint8_t)conf;

    /* Advance 30 x 100ms sliding window */
    if (ms - st->bucket_base_ms >= 3000U) {
        for (int i = 0; i < 30; i++) {
            st->water_hits[i] = 0U;
            st->drone_hits[i] = 0U;
        }
        st->bucket_base_ms = ms;
        st->bucket_idx = 0U;
    } else {
        while (ms - st->bucket_base_ms >= 100U) {
            st->bucket_idx = (uint8_t)((st->bucket_idx + 1U) % 30U);
            st->water_hits[st->bucket_idx] = 0U;
            st->drone_hits[st->bucket_idx] = 0U;
            st->bucket_base_ms += 100U;
        }
    }

    /* Require dominant EMA-smoothed class + margin + gain-invariant physics signature:
     *   water: relaxed for low-volume / steady running water (tdiff >= 0.185, p > 0.55, margin >= 0.12)
     *          while keeping ambient (p_water ~0.00) and drone (p_water ~0.00) firmly rejected.
     *   drone: unchanged (p > 0.85, margin >= 0.25, tdiff <= 0.245 && fstd >= 0.45). */
    bool water_phys = (!feat_ok) || (st->tdiff_ema >= 0.185f);
    bool drone_phys = (!feat_ok) || (st->tdiff_ema <= 0.245f && st->fstd_ema >= 0.45f);
    bool water_now = best_c==3U && best_p>tune->water/100.0f && best_p-second_p>=0.12f && water_phys;
    bool drone_now = best_c==1U && best_p>tune->drone/100.0f && best_p-second_p>=0.25f && drone_phys;
    if (water_now &&
        st->water_hits[st->bucket_idx] < 255U) {
        st->water_hits[st->bucket_idx]++;
    } else if (drone_now &&
               st->drone_hits[st->bucket_idx] < 255U) {
        st->drone_hits[st->bucket_idx]++;
    }

    uint16_t water_3s = 0U;
    uint16_t drone_3s = 0U;
    uint8_t water_bkts = 0U;
    uint8_t drone_bkts = 0U;
    for (int i = 0; i < 30; i++) {
        water_3s = (uint16_t)(water_3s + st->water_hits[i]);
        drone_3s = (uint16_t)(drone_3s + st->drone_hits[i]);
        if (st->water_hits[i] > 0U) water_bkts++;
        if (st->drone_hits[i] > 0U) drone_bkts++;
    }

    if (water_3s == 0U && drone_3s == 0U) {
        st->gate.latched = K_AUDIO_UNKNOWN;
    }
    st->last_w3s   = (water_3s > 255U) ? 255U : (uint8_t)water_3s;
    st->last_d3s   = (drone_3s > 255U) ? 255U : (uint8_t)drone_3s;
    st->last_wbkts = water_bkts;
    st->last_dbkts = drone_bkts;

    const uint16_t kMinWaterHits3s = tune->whits;
    const uint8_t  kMinWaterBkts3s = 18U;
    const uint16_t kMinDroneHits3s = tune->dhits;
    const uint8_t  kMinDroneBkts3s = 18U;
    if (water_now && water_3s >= kMinWaterHits3s && water_bkts >= kMinWaterBkts3s &&
        (st->cool_ms == 0U || (ms - st->cool_ms) >= 1000U * tune->pause)) {
        st->cool_ms = ms;
        st->gate.latched = K_AUDIO_WATER;
        st->gate.last_confirm_hits = water_3s;
        st->top_model_class = 3U;
        return K_AUDIO_WATER;
    }
    if (drone_now && drone_3s >= kMinDroneHits3s && drone_bkts >= kMinDroneBkts3s &&
        (st->cool_ms == 0U || (ms - st->cool_ms) >= 1000U * tune->pause)) {
        st->cool_ms = ms;
        st->gate.latched = K_AUDIO_DRONE;
        st->gate.last_confirm_hits = drone_3s;
        st->top_model_class = 1U;
        return K_AUDIO_DRONE;
    }
    return K_AUDIO_UNKNOWN;
}

/* Retained across speech pauses. Only listened audio can establish quiet.
 * Each class rearms independently after three seconds below its threshold. */
typedef struct {
    uint32_t last_match[2], last_alert;
    uint8_t latched;
    bool published;
} kepler_episode_t;

static inline bool kepler_episode(kepler_episode_t *e,const kt_shared_t *limits,
    uint32_t ms, uint8_t cls,uint8_t score,kepler_audio_t candidate)
{
    for (unsigned i=0;i<2;++i) {
        uint8_t bit=(uint8_t)(1U<<i);
        if (cls==(i?3U:1U) && score>=(i?limits->water:limits->drone))
            e->last_match[i]=ms;
        else if (ms-e->last_match[i]>=3000U)
            e->latched&=(uint8_t)~bit;
    }
    if (candidate!=K_AUDIO_WATER && candidate!=K_AUDIO_DRONE) return false;
    unsigned id=candidate==K_AUDIO_WATER?1U:0U;
    if ((e->latched & (1U<<id)) || (e->published && ms-e->last_alert<1000U*limits->pause))
        return false;
    e->published=true;
    e->last_alert=e->last_match[id]=ms;
    e->latched|=(uint8_t)(1U<<id);
    return true;
}

static inline kepler_audio_t kepler_audio_ema_step_feat(kepler_audio_ema_t *st,
    const float out_p[4], const float mel[20], uint32_t ms, uint32_t gap)
{
    static const kt_shared_t defaults = KT_DEFAULT_SHARED;
    return kepler_audio_tuned(&defaults,st,out_p,mel,ms,gap);
}

static inline kepler_audio_t kepler_audio_ema_step(kepler_audio_ema_t *st,
                                                   const float out_p[4],
                                                   uint32_t ms,
                                                   uint32_t max_gap_ms)
{
    return kepler_audio_ema_step_feat(st, out_p, NULL, ms, max_gap_ms);
}

static inline void kepler_audio_ema_reset(kepler_audio_ema_t *st)
{
    if (!st) return;
    for (int i = 0; i < 4; i++) st->ema_p[i] = 0.0f;
    for (int k = 0; k < 20; k++) st->prev_mel[k] = 0.0f;
    for (int i = 0; i < 30; i++) {
        st->water_hits[i] = 0U;
        st->drone_hits[i] = 0U;
    }
    st->tdiff_ema = 0.20f;
    st->fstd_ema = 0.0f;
    st->mel_mean_ema = 0.0f;
    st->mel_roll_ema = 0.0f;
    for (int i = 0; i < 4; i++) st->last_p[i] = 0.0f;
    st->last_w3s = st->last_d3s = st->last_wbkts = st->last_dbkts = 0U;
    st->mel_init = false;
    st->bucket_base_ms = 0U;
    st->bucket_idx = 0U;
    st->cool_ms = 0U;
    st->initialized = false;
    st->gate = (kepler_gate_t){0};
    st->top_model_class = 0U;
    st->top_conf_pct = 0U;
}
#endif
