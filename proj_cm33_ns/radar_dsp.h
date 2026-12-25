#ifndef KEPLER_RADAR_DSP_H
#define KEPLER_RADAR_DSP_H

/*
 * Bounded P2 BGT60TR13C range/Doppler processor.
 *
 * P2 is a one-RX, real-ADC, 128-sample x 16-chirp preset.  This module does
 * not claim AoA or an approach/recede sign.  It performs a windowed range DFT
 * for every chirp and estimates radial speed from the phase slope between
 * adjacent chirps.  The phase estimator has finer resolution than a 16-point
 * Doppler FFT, but retains the same unambiguous velocity interval.
 *
 * All work storage is caller-owned.  The target places it in the reserved
 * shared-memory tail; no heap or large stack array is required.
 */

#include <stdint.h>
#include <stdbool.h>
#include <math.h>
#include "dev_bgt60trxx_settings.h"

#define RDR_DSP_N             P2_XENSIV_BGT60TRXX_CONF_NUM_SAMPLES_PER_CHIRP
#define RDR_DSP_C             P2_XENSIV_BGT60TRXX_CONF_NUM_CHIRPS_PER_FRAME
#define RDR_DSP_RX            P2_XENSIV_BGT60TRXX_CONF_NUM_RX_ANTENNAS
#define RDR_DSP_RANGE_BINS    16U
#define RDR_DSP_MAX_TARGETS   4U
#define RDR_DSP_DFT_SHIFT     8
#define RDR_DSP_C_LIGHT       299792458.0f
#define RDR_DSP_PI            3.14159265358979323846f

#define RDR_DSP_BANDWIDTH_HZ  ((float)(P2_XENSIV_BGT60TRXX_CONF_END_FREQ_HZ - \
                                       P2_XENSIV_BGT60TRXX_CONF_START_FREQ_HZ))
#define RDR_DSP_CARRIER_HZ    ((float)(((double)P2_XENSIV_BGT60TRXX_CONF_START_FREQ_HZ + \
                                        (double)P2_XENSIV_BGT60TRXX_CONF_END_FREQ_HZ) * 0.5))
#define RDR_DSP_LAMBDA_M      (RDR_DSP_C_LIGHT / RDR_DSP_CARRIER_HZ)
#define RDR_DSP_CHIRP_TIME_S  ((float)RDR_DSP_N / (float)P2_XENSIV_BGT60TRXX_CONF_SAMPLE_RATE)
/* r_k = k*c*fs*T_c/(2*B*N); with T_c=N/fs this is c/(2B). */
#define RDR_DSP_RANGE_BIN_M   (RDR_DSP_C_LIGHT * RDR_DSP_CHIRP_TIME_S * \
                               (float)P2_XENSIV_BGT60TRXX_CONF_SAMPLE_RATE / \
                               (2.0f * RDR_DSP_BANDWIDTH_HZ * (float)RDR_DSP_N))
#define RDR_DSP_CHIRP_REP_S   ((float)P2_XENSIV_BGT60TRXX_CONF_CHIRP_REPETITION_TIME_S)
/* Unambiguous |v| is lambda/(4*chirp_repetition_time): 17.619 m/s for P2.
 * Faster motion aliases; it is not a valid unambiguous speed measurement. */
#define RDR_DSP_SPEED_SCALE   (RDR_DSP_LAMBDA_M / \
                               (4.0f * RDR_DSP_PI * RDR_DSP_CHIRP_REP_S))

/* Initial detection gates.  They are deliberately explicit and calibratable. */
#define RDR_DSP_MIN_SNR_DB       6.0f
#define RDR_DSP_MIN_COHERENCE    0.35f
#define RDR_DSP_MIN_SPEED_MPS    0.20f
#define RDR_DSP_MIN_PEAK_SEP     2U
#define RDR_DSP_WARMUP_FRAMES    3U
/* Reject isolated nonlinear artifacts; 1e-5 is approximately -50 dB. */
#define RDR_DSP_RELATIVE_FLOOR   1.0e-5f
#define RDR_DSP_MIN_NEIGHBOR_RATIO 0.18f

typedef struct {
    int16_t hann_q15[RDR_DSP_N];
    int16_t cos_q15[RDR_DSP_N];
    int16_t win[RDR_DSP_N];
    int32_t range_re[RDR_DSP_C][RDR_DSP_RANGE_BINS];
    int32_t range_im[RDR_DSP_C][RDR_DSP_RANGE_BINS];
    int32_t diff_re[RDR_DSP_C - 1U];
    int32_t diff_im[RDR_DSP_C - 1U];
    float range_power[RDR_DSP_RANGE_BINS];
    float range_snr_db[RDR_DSP_RANGE_BINS];
    float range_speed[RDR_DSP_RANGE_BINS];
    float range_coh[RDR_DSP_RANGE_BINS];
    float sorted[RDR_DSP_RANGE_BINS];
    uint8_t warmup_cnt;
} rdr_dsp_work_t;

typedef struct {
    uint8_t count;
    uint8_t bins[RDR_DSP_MAX_TARGETS];
    float range_m[RDR_DSP_MAX_TARGETS];
    float speed_mps[RDR_DSP_MAX_TARGETS];
    float snr_db[RDR_DSP_MAX_TARGETS];
    float snr_ratio;                 /* linear power ratio, legacy IPC metric */
    float spectrum_db[RDR_DSP_RANGE_BINS];
    bool active;
} rdr_dsp_result_t;

_Static_assert((RDR_DSP_N & (RDR_DSP_N - 1U)) == 0U,
               "Radar range DFT requires a power-of-two sample count");
_Static_assert(RDR_DSP_C >= 2U, "Doppler phase estimation needs at least two chirps");
_Static_assert(RDR_DSP_RANGE_BINS <= (RDR_DSP_N / 2U),
               "Range bins exceed the real-FFT Nyquist bin");

static void rdr_dsp_reset(rdr_dsp_work_t *w)
{
    w->warmup_cnt = 0U;
}

static void rdr_dsp_init(rdr_dsp_work_t *w)
{
    for (uint32_t n = 0U; n < RDR_DSP_N; n++) {
        float th = 2.0f * RDR_DSP_PI * (float)n / (float)RDR_DSP_N;
        w->hann_q15[n] = (int16_t)(16383.5f * (1.0f - cosf(th)));
        w->cos_q15[n] = (int16_t)(32767.0f * cosf(th));
    }
    rdr_dsp_reset(w);
}

static int32_t rdr_dsp_scale_dft(int64_t v)
{
    /* Defined truncation toward zero; keeps the complex work arrays int32. */
    return (int32_t)(v / (int64_t)(1UL << RDR_DSP_DFT_SHIFT));
}

static float rdr_dsp_range_from_bin(const rdr_dsp_work_t *w, uint8_t b)
{
    float delta = 0.0f;
    if ((b > 0U) && (b < (RDR_DSP_RANGE_BINS - 1U))) {
        float pl = w->range_power[b - 1U];
        float pc = w->range_power[b];
        float pr = w->range_power[b + 1U];
        if ((pl > 0.0f) && (pc > 0.0f) && (pr > 0.0f)) {
            float ll = logf(pl);
            float lc = logf(pc);
            float lr = logf(pr);
            float den = ll - 2.0f * lc + lr;
            if (fabsf(den) > 1.0e-6f) {
                delta = 0.5f * (ll - lr) / den;
                if (delta > 0.5f) delta = 0.5f;
                if (delta < -0.5f) delta = -0.5f;
            }
        }
    }
    float range = ((float)b + 1.0f + delta) * RDR_DSP_RANGE_BIN_M;
    float max_range = (float)RDR_DSP_RANGE_BINS * RDR_DSP_RANGE_BIN_M;
    if (range < RDR_DSP_RANGE_BIN_M) range = RDR_DSP_RANGE_BIN_M;
    if (range > max_range) range = max_range;
    return range;
}

static void rdr_dsp_process(const uint16_t *raw, rdr_dsp_work_t *w,
                            rdr_dsp_result_t *out)
{
    const uint32_t n_samples = RDR_DSP_N;
    const uint32_t n_chirps = RDR_DSP_C;

    out->count = 0U;
    out->active = false;
    out->snr_ratio = 0.0f;

    /* Per-chirp mean removal, Hann window, and 16 range DFT bins.
     * No fast-time background average is used: it can distort a moving
     * target's inter-chirp phase.  Clutter is removed in complex range-Doppler
     * domain below, while velocity is measured from first differences of the
     * unaveraged range samples. */
    for (uint32_t c = 0U; c < n_chirps; c++) {
        int32_t sum_x = 0;
        for (uint32_t n = 0U; n < n_samples; n++) {
            int32_t x = (int32_t)(raw[c * n_samples + n] & 0x0FFFU) - 2048;
            w->win[n] = (int16_t)x;
            sum_x += x;
        }
        int32_t mean_x = sum_x / (int32_t)n_samples;
        for (uint32_t n = 0U; n < n_samples; n++) {
            int32_t x = (int32_t)w->win[n] - mean_x;
            int32_t y = (int32_t)(((int64_t)x * w->hann_q15[n]) / 32768);
            w->win[n] = (int16_t)y;
        }

        for (uint32_t b = 0U; b < RDR_DSP_RANGE_BINS; b++) {
            uint32_t k = b + 1U;
            int64_t re = 0;
            int64_t im = 0;
            for (uint32_t n = 0U; n < n_samples; n++) {
                uint32_t ic = (k * n) & (RDR_DSP_N - 1U);
                uint32_t isin = (ic + (RDR_DSP_N * 3U / 4U)) & (RDR_DSP_N - 1U);
                int32_t x = w->win[n];
                re += (int64_t)x * w->cos_q15[ic];
                im -= (int64_t)x * w->cos_q15[isin];
            }
            w->range_re[c][b] = rdr_dsp_scale_dft(re);
            w->range_im[c][b] = rdr_dsp_scale_dft(im);
        }
    }

    /* Chirp-mean MTI power for sensitivity, and first-difference phase for
     * Doppler.  D[Z] cancels constant same-bin clutter exactly; for
     * Z[c]=B+A*exp(j*phi*c), D[Z][c]=A*(exp(j*phi)-1)*exp(j*phi*c),
     * so the difference autocorrelation phase is phi without clutter bias. */
    for (uint32_t b = 0U; b < RDR_DSP_RANGE_BINS; b++) {
        int64_t sum_re = 0;
        int64_t sum_im = 0;
        int64_t power = 0;
        int64_t diff_power = 0;
        int64_t ar = 0;
        int64_t ai = 0;
        for (uint32_t c = 0U; c < n_chirps; c++) {
            sum_re += w->range_re[c][b];
            sum_im += w->range_im[c][b];
        }
        int32_t mean_re = (int32_t)(sum_re / (int64_t)n_chirps);
        int32_t mean_im = (int32_t)(sum_im / (int64_t)n_chirps);
        for (uint32_t c = 0U; c < n_chirps; c++) {
            int32_t mr = w->range_re[c][b] - mean_re;
            int32_t mi = w->range_im[c][b] - mean_im;
            power += (int64_t)mr * mr + (int64_t)mi * mi;
        }
        for (uint32_t c = 0U; c < (n_chirps - 1U); c++) {
            int32_t dr = w->range_re[c + 1U][b] - w->range_re[c][b];
            int32_t di = w->range_im[c + 1U][b] - w->range_im[c][b];
            w->diff_re[c] = dr;
            w->diff_im[c] = di;
            diff_power += (int64_t)dr * dr + (int64_t)di * di;
        }
        for (uint32_t c = 0U; c < (n_chirps - 2U); c++) {
            int32_t r0 = w->diff_re[c];
            int32_t i0 = w->diff_im[c];
            int32_t r1 = w->diff_re[c + 1U];
            int32_t i1 = w->diff_im[c + 1U];
            ar += (int64_t)r1 * r0 + (int64_t)i1 * i0;
            ai += (int64_t)i1 * r0 - (int64_t)r1 * i0;
        }
        w->range_power[b] = (float)power;
        float p = (float)diff_power;
        float coherence = 0.0f;
        if (p > 0.0f) {
            float arf = (float)ar;
            float aif = (float)ai;
            coherence = sqrtf(arf * arf + aif * aif) / p;
            if (coherence > 1.0f) coherence = 1.0f;
        }
        w->range_coh[b] = coherence;
        float phase = atan2f((float)ai, (float)ar);
        /* Publish magnitude only: real one-RX ADC phase sign is not calibrated. */
        w->range_speed[b] = fabsf(RDR_DSP_SPEED_SCALE * phase);
    }

    /* Median power is a robust noise estimate with only 16 range bins. */
    for (uint32_t b = 0U; b < RDR_DSP_RANGE_BINS; b++) {
        w->sorted[b] = w->range_power[b];
    }
    for (uint32_t i = 1U; i < RDR_DSP_RANGE_BINS; i++) {
        float key = w->sorted[i];
        int32_t j = (int32_t)i - 1;
        while ((j >= 0) && (w->sorted[j] > key)) {
            w->sorted[j + 1] = w->sorted[j];
            j--;
        }
        w->sorted[j + 1] = key;
    }
    float noise = 0.5f * (w->sorted[RDR_DSP_RANGE_BINS / 2U - 1U] +
                          w->sorted[RDR_DSP_RANGE_BINS / 2U]);
    if (noise < 1.0f) noise = 1.0f;

    for (uint32_t b = 0U; b < RDR_DSP_RANGE_BINS; b++) {
        float ratio = w->range_power[b] / noise;
        float db = 10.0f * log10f(ratio + 1.0e-6f);
        if (db < -60.0f) db = -60.0f;
        if (db > 60.0f) db = 60.0f;
        w->range_snr_db[b] = db;
        out->spectrum_db[b] = db;
    }

    /* Collect coherent, moving local maxima, then select separated peaks. */
    uint8_t cand_bin[RDR_DSP_RANGE_BINS];
    float cand_power[RDR_DSP_RANGE_BINS];
    uint8_t cand_count = 0U;
    float max_power = 0.0f;
    for (uint32_t b = 0U; b < RDR_DSP_RANGE_BINS; b++) {
        if (w->range_power[b] > max_power) max_power = w->range_power[b];
    }
    float relative_floor = max_power * RDR_DSP_RELATIVE_FLOOR;
    if (w->warmup_cnt >= RDR_DSP_WARMUP_FRAMES) {
        for (uint32_t b = 0U; b < RDR_DSP_RANGE_BINS; b++) {
            bool local_max = ((b == 0U) || (w->range_power[b] > w->range_power[b - 1U])) &&
                             ((b == (RDR_DSP_RANGE_BINS - 1U)) ||
                              (w->range_power[b] >= w->range_power[b + 1U]));
            float left = (b > 0U) ? w->range_power[b - 1U] : 0.0f;
            float right = (b < (RDR_DSP_RANGE_BINS - 1U)) ? w->range_power[b + 1U] : 0.0f;
            float shape = (w->range_power[b] > 0.0f) ?
                          ((left > right) ? left / w->range_power[b] : right / w->range_power[b]) : 0.0f;
            if (local_max && (w->range_snr_db[b] >= RDR_DSP_MIN_SNR_DB) &&
                (w->range_coh[b] >= RDR_DSP_MIN_COHERENCE) &&
                (w->range_speed[b] >= RDR_DSP_MIN_SPEED_MPS) &&
                (w->range_power[b] >= relative_floor) &&
                (shape >= RDR_DSP_MIN_NEIGHBOR_RATIO)) {
                cand_bin[cand_count] = (uint8_t)b;
                cand_power[cand_count] = w->range_power[b];
                cand_count++;
            }
        }
    }

    /* Descending-power insertion sort; at most 16 small entries. */
    for (uint32_t i = 1U; i < cand_count; i++) {
        uint8_t bin_key = cand_bin[i];
        float power_key = cand_power[i];
        int32_t j = (int32_t)i - 1;
        while ((j >= 0) && (cand_power[j] < power_key)) {
            cand_bin[j + 1] = cand_bin[j];
            cand_power[j + 1] = cand_power[j];
            j--;
        }
        cand_bin[j + 1] = bin_key;
        cand_power[j + 1] = power_key;
    }

    for (uint32_t i = 0U; (i < cand_count) && (out->count < RDR_DSP_MAX_TARGETS); i++) {
        uint8_t b = cand_bin[i];
        bool separated = true;
        bool harmonic = false;
        for (uint8_t t = 0U; t < out->count; t++) {
            int32_t k = (int32_t)b + 1;
            int32_t selected_k = (int32_t)out->bins[t];
            if ((k > selected_k) && (selected_k > 0) && ((k % selected_k) == 0)) {
                int32_t h = k / selected_k;
                float expected = w->range_speed[selected_k - 1U] * (float)h;
                float tolerance = 0.25f * expected + 0.05f;
                /* Only reject a weaker, Doppler-consistent nonlinear harmonic. */
                if ((fabsf(w->range_speed[b] - expected) <= tolerance) &&
                    (w->range_power[b] < 0.1f * w->range_power[selected_k - 1U])) {
                    harmonic = true;
                }
            }
            int32_t d = k - selected_k;
            if (d < 0) d = -d;
            if (d < (int32_t)RDR_DSP_MIN_PEAK_SEP) separated = false;
        }
        if (!separated || harmonic) continue;
        uint8_t idx = out->count;
        out->bins[idx] = (uint8_t)(b + 1U);
        out->range_m[idx] = rdr_dsp_range_from_bin(w, b);
        out->speed_mps[idx] = w->range_speed[b];
        out->snr_db[idx] = w->range_snr_db[b];
        if (idx == 0U) out->snr_ratio = w->range_power[b] / noise;
        out->count++;
    }
    out->active = (out->count > 0U);
    if (w->warmup_cnt < RDR_DSP_WARMUP_FRAMES) w->warmup_cnt++;
}

#endif /* KEPLER_RADAR_DSP_H */
