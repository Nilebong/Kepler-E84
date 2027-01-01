#ifndef KEPLER_RADAR_DSP_H
#define KEPLER_RADAR_DSP_H

/*
 * Bounded P2 BGT60TR13C range/Doppler processor.
 *
 * P2 is a one-RX, real-ADC, 128-sample x 16-chirp preset.  This module does
 * not claim AoA or an approach/recede sign.  It performs a windowed in-place
 * 128-point Radix-2 range FFT for every chirp (reusing cos_q15), EMA range-bin
 * clutter subtraction, dB-calibrated CA/OS-CFAR noise estimation, inter-chirp
 * phase-difference Doppler estimation, 2-of-3 frame track persistence, and
 * alpha-beta speed smoothing.
 *
 * All work storage is caller-owned.  The target places it in the reserved
 * shared-memory tail (<= RDR_WORK_CAPACITY = 12,288 B); no heap or large stack
 * array is required.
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
#define RDR_DSP_FRAME_REP_S   ((float)P2_XENSIV_BGT60TRXX_CONF_FRAME_REPETITION_TIME_S)
/* Unambiguous |v| is lambda/(4*chirp_repetition_time): 17.619 m/s for P2.
 * Faster motion aliases; it is not a valid unambiguous speed measurement. */
#define RDR_DSP_SPEED_SCALE   (RDR_DSP_LAMBDA_M / \
                               (4.0f * RDR_DSP_PI * RDR_DSP_CHIRP_REP_S))

/* Detection gates tuned for reliable 2-3 m+ human motion (max 5.2 m across 16 bins). */
#define RDR_DSP_MIN_SNR_DB       5.2f
#define RDR_DSP_MIN_COHERENCE    0.55f
#define RDR_DSP_MIN_SPEED_MPS    0.10f
#define RDR_DSP_MIN_PEAK_SEP     2U
#define RDR_DSP_WARMUP_FRAMES    3U
#define RDR_DSP_CLUTTER_ALPHA    0.05f
#define RDR_DSP_TRACK_ALPHA      0.55f
#define RDR_DSP_TRACK_BETA       0.15f
#define RDR_DSP_PERSIST_MIN_HITS 2U
/* Reject isolated nonlinear artifacts; 1e-5 is approximately -50 dB. */
#define RDR_DSP_RELATIVE_FLOOR   1.0e-5f
#define RDR_DSP_MIN_NEIGHBOR_RATIO 0.10f

typedef struct {
    int16_t hann_q15[RDR_DSP_N];
    int16_t cos_q15[RDR_DSP_N];
    int16_t win[RDR_DSP_N];
    int32_t fft_re[RDR_DSP_N];
    int32_t fft_im[RDR_DSP_N];
    int32_t range_re[RDR_DSP_C][RDR_DSP_RANGE_BINS];
    int32_t range_im[RDR_DSP_C][RDR_DSP_RANGE_BINS];
    int32_t diff_re[RDR_DSP_C];
    int32_t diff_im[RDR_DSP_C];
    float raw_mti_power[RDR_DSP_RANGE_BINS];
    float range_power[RDR_DSP_RANGE_BINS];
    float clutter_ema[RDR_DSP_RANGE_BINS];
    float range_snr_db[RDR_DSP_RANGE_BINS];
    float range_speed[RDR_DSP_RANGE_BINS];
    float range_coh[RDR_DSP_RANGE_BINS];
    float sorted[RDR_DSP_RANGE_BINS];
    float cfar_tr[8];
    float track_range[RDR_DSP_RANGE_BINS];
    float track_speed[RDR_DSP_RANGE_BINS];
    float track_spd_dot[RDR_DSP_RANGE_BINS];
    uint8_t track_hist[RDR_DSP_RANGE_BINS];
    uint8_t warmup_cnt;
    uint8_t clutter_init;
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
               "Radar range FFT requires a power-of-two sample count");
_Static_assert(RDR_DSP_N == 128U,
               "Radix-2 FFT bit-reversal assumes 128-point range chirps");
_Static_assert(RDR_DSP_C >= 2U, "Doppler phase estimation needs at least two chirps");
_Static_assert(RDR_DSP_RANGE_BINS <= (RDR_DSP_N / 2U),
               "Range bins exceed the real-FFT Nyquist bin");
_Static_assert(sizeof(rdr_dsp_work_t) <= 12288U,
               "rdr_dsp_work_t must stay within RDR_WORK_CAPACITY (12288 B)");

static void rdr_dsp_reset(rdr_dsp_work_t *w)
{
    w->warmup_cnt = 0U;
    w->clutter_init = 0U;
    for (uint32_t b = 0U; b < RDR_DSP_RANGE_BINS; b++) {
        w->clutter_ema[b] = 0.0f;
        w->track_range[b] = 0.0f;
        w->track_speed[b] = 0.0f;
        w->track_spd_dot[b] = 0.0f;
        w->track_hist[b] = 0U;
    }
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

static inline uint32_t rdr_dsp_bitrev7(uint32_t x)
{
    x = ((x & 0x55U) << 1) | ((x >> 1) & 0x55U);
    x = ((x & 0x33U) << 2) | ((x >> 2) & 0x33U);
    x = ((x & 0x0FU) << 4) | ((x >> 4) & 0x0FU);
    return x >> 1;
}

/* Fixed-point 1/32767 scaling using only shift-add (zero SDIV, <1e-5 error). */
static inline int32_t rdr_dsp_q15_div32767(int64_t p)
{
    int64_t adj = p + (p >> 15);
    /* Arithmetic shift rounds down, including for negative products. */
    int64_t rnd = adj + 16384;
    return (int32_t)(rnd >> 15);
}

/*
 * In-place 128-point Radix-2 DIT range FFT reusing cos_q15 LUT.
 * Input x_in[0..127] is real Q0; output fft_re/fft_im is scaled by 2^7
 * (matching legacy DFT output scaling within <= 1e-4 normalized error).
 */
static inline void rdr_dsp_fft128_q15(const int16_t *x_in, const int16_t *cos_q15,
                                      int32_t *fft_re, int32_t *fft_im)
{
    /* Fuse bit reversal and the real four-point transform. At this
     * stage the only nontrivial twiddle is -i, an exact sign swap. */
    for (uint32_t i = 0; i < RDR_DSP_N; i += 4U) {
        uint32_t n = rdr_dsp_bitrev7(i);
        int32_t a = x_in[n], b = x_in[n+64U];
        int32_t c = x_in[n+32U], d = x_in[n+96U];
        fft_re[i] = (a+b+c+d)*256;
        fft_re[i+2U] = (a+b-c-d)*256;
        fft_re[i+1U] = fft_re[i+3U] = (a-b)*256;
        fft_im[i] = fft_im[i+2U] = 0;
        fft_im[i+1U] = (d-c)*256;
        fft_im[i+3U] = (c-d)*256;
    }

    for (uint32_t len = 8U; len <= RDR_DSP_N; len <<= 1) {
        uint32_t half = len >> 1;
        uint32_t step = RDR_DSP_N / len;
        for (uint32_t i = 0U; i < RDR_DSP_N; i += len) {
            /* j = 0: twiddle = 1 + j*0 (zero multiplies) */
            {
                int32_t ur = fft_re[i];
                int32_t ui = fft_im[i];
                int32_t vr = fft_re[i + half];
                int32_t vi = fft_im[i + half];
                fft_re[i]        = ur + vr;
                fft_im[i]        = ui + vi;
                fft_re[i + half] = ur - vr;
                fft_im[i + half] = ui - vi;
            }
            for (uint32_t j = 1U; j < half; j++) {
                uint32_t tw = j * step;
                int32_t wr = (int32_t)cos_q15[tw];
                int32_t wi = (int32_t)cos_q15[(tw + (RDR_DSP_N / 4U)) & (RDR_DSP_N - 1U)];
                uint32_t idx1 = i + j;
                uint32_t idx2 = idx1 + half;
                int32_t tr = fft_re[idx2];
                int32_t ti = fft_im[idx2];
                int32_t vr = rdr_dsp_q15_div32767((int64_t)tr * wr - (int64_t)ti * wi);
                int32_t vi = rdr_dsp_q15_div32767((int64_t)tr * wi + (int64_t)ti * wr);
                int32_t ur = fft_re[idx1];
                int32_t ui = fft_im[idx1];
                fft_re[idx1] = ur + vr;
                fft_im[idx1] = ui + vi;
                fft_re[idx2] = ur - vr;
                fft_im[idx2] = ui - vi;
            }
        }
    }
}

static float rdr_dsp_range_from_bin(const rdr_dsp_work_t *w, uint8_t b)
{
    float delta = 0.0f;
    if ((b > 0U) && (b < (RDR_DSP_RANGE_BINS - 1U))) {
        /* Use unclamped raw MTI power so clutter clamping never skews the Hann mainlobe peak */
        float pl = w->raw_mti_power[b - 1U];
        float pc = w->raw_mti_power[b];
        float pr = w->raw_mti_power[b + 1U];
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
    if (b==0U || b==RDR_DSP_RANGE_BINS-1U) {
        /* One-sided Hann main-lobe ratio for a missing outer neighbour. */
        float a = sqrtf(w->raw_mti_power[b]);
        float n = sqrtf(w->raw_mti_power[b==0U ? 1U : b-1U]);
        float frac = (2*n-a)/(a+n);
        if (frac > 0.0f) delta = (b==0U ? 1.0f : -1.0f)*fminf(frac,0.5f);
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
    _Static_assert(RDR_DSP_C==16 && RDR_DSP_N==128 && RDR_DSP_RX==1, "P2 geometry");
    const uint32_t n_samples = RDR_DSP_N;
    const uint32_t n_chirps = RDR_DSP_C;

    out->count = 0U;
    out->active = false;
    out->snr_ratio = 0.0f;

    /* ADC centering, Hann window, and in-place 128-pt Radix-2 range FFT. */
    for (uint32_t c = 0U; c < n_chirps; c++) {
        /* Remove fixed ADC midscale here. Slow-time MTI removes static DC.
         * Subtracting a separate fast-time mean leaks motion into bin one. */
        for (uint32_t n = 0U; n < n_samples; n++) {
            int32_t x = (int32_t)(raw[c * n_samples + n] & 0x0FFFU) - 2048;
            int32_t y = (int32_t)(((int64_t)x * w->hann_q15[n]) / 32768);
            w->win[n] = (int16_t)y;
        }

        rdr_dsp_fft128_q15(w->win, w->cos_q15, w->fft_re, w->fft_im);
        for (uint32_t b = 0U; b < RDR_DSP_RANGE_BINS; b++) {
            uint32_t k = b + 1U;
            w->range_re[c][b] = w->fft_re[k] >> 1;
            w->range_im[c][b] = w->fft_im[k] >> 1;
        }
    }

    /* Chirp-mean MTI power + direct lag-1 phase autocorrelation (no -24 dB diff penalty on slow motion). */
    for (uint32_t b = 0U; b < RDR_DSP_RANGE_BINS; b++) {
        int64_t sum_re = 0;
        int64_t sum_im = 0;
        int64_t power = 0;
        int64_t lag_den = 0;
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
            w->diff_re[c] = mr;
            w->diff_im[c] = mi;
            power += (int64_t)mr * mr + (int64_t)mi * mi;
        }
        for (uint32_t c = 0U; c < (n_chirps - 1U); c++) {
            int32_t r0 = w->diff_re[c];
            int32_t i0 = w->diff_im[c];
            int32_t r1 = w->diff_re[c + 1U];
            int32_t i1 = w->diff_im[c + 1U];
            ar += (int64_t)r1 * r0 + (int64_t)i1 * i0;
            ai += (int64_t)i1 * r0 - (int64_t)r1 * i0;
            lag_den += (int64_t)r0 * r0 + (int64_t)i0 * i0 +
                       (int64_t)r1 * r1 + (int64_t)i1 * i1;
        }

        float p = 0.5f * (float)lag_den;
        float coherence = 0.0f;
        if (p > 0.0f) {
            float arf = (float)ar;
            float aif = (float)ai;
            coherence = sqrtf(arf * arf + aif * aif) / p;
            if (coherence > 1.0f) coherence = 1.0f;
        }
        w->range_coh[b] = coherence;
        float phase = atan2f((float)ai, (float)ar);
        /* For slow motion the lag of mean-subtracted samples is biased.
         * Compare two identical four-chirp differences spaced 8 chirps
         * apart. Constant clutter cancels. Lag one resolves phase wrap. */
        if (coherence > 0.70f && fabsf(phase)<0.65f) {
            float xr=0,xi=0,yr=0,yi=0;
            for (unsigned j=0; j<4; ++j) {
                xr += w->diff_re[j+4]-w->diff_re[j];
                xi += w->diff_im[j+4]-w->diff_im[j];
                yr += w->diff_re[j+12]-w->diff_re[j+8];
                yi += w->diff_im[j+12]-w->diff_im[j+8];
            }
            float fine = atan2f(yi*xr-yr*xi,yr*xr+yi*xi);
            float err = remainderf(fine-8*phase,2*RDR_DSP_PI);
            if (fabsf(err)<0.6f) phase += err*0.125f;
        }
        /* Publish magnitude only: real one-RX ADC phase sign is not calibrated. */
        w->range_speed[b] = fabsf(RDR_DSP_SPEED_SCALE * phase);

        float raw_pwr = (float)power;
        float clamped_pwr = (raw_pwr > 1.0f) ? raw_pwr : 1.0f;
        w->raw_mti_power[b] = clamped_pwr;
        w->range_power[b] = clamped_pwr;
    }

    /* Ordered-statistic (median) noise floor from raw MTI power (prevents collapse). */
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
    float median_noise = 0.5f * (w->sorted[RDR_DSP_RANGE_BINS / 2U - 1U] +
                                 w->sorted[RDR_DSP_RANGE_BINS / 2U]);
    if (median_noise < 1.0f) median_noise = 1.0f;

    /* Adaptive EMA clutter map: never absorb coherent moving targets during cold-start
     * warmup; always allow upward decay when instantaneous power drops below clutter_ema. */
    for (uint32_t b = 0U; b < RDR_DSP_RANGE_BINS; b++) {
        bool stationary_bin = (w->range_coh[b] < RDR_DSP_MIN_COHERENCE) ||
                              (w->range_speed[b] < RDR_DSP_MIN_SPEED_MPS);
        if (w->clutter_init == 0U) {
            w->clutter_ema[b] = stationary_bin ? w->range_power[b] : median_noise;
        } else if (w->range_power[b] < w->clutter_ema[b]) {
            w->clutter_ema[b] += 0.15f * (w->range_power[b] - w->clutter_ema[b]);
        } else if (stationary_bin) {
            w->clutter_ema[b] += RDR_DSP_CLUTTER_ALPHA * (w->range_power[b] - w->clutter_ema[b]);
        }
    }
    w->clutter_init = 1U;

    /* Subtract excess static clutter EMA (alpha=0.05) above thermal floor per bin. */
    for (uint32_t b = 0U; b < RDR_DSP_RANGE_BINS; b++) {
        float excess = w->clutter_ema[b] - 1.5f * median_noise;
        if (excess > 0.0f) {
            float sub_pwr = w->range_power[b] - excess;
            w->range_power[b] = (sub_pwr > median_noise) ? sub_pwr : median_noise;
        }
    }

    /* OS-CFAR noise estimator (60th-percentile of up to 6 training cells, excludes guard cells)
     * prevents strong adjacent targets from masking weaker targets and eliminates 0.85x bias. */
    float cfar_noise_bins[RDR_DSP_RANGE_BINS];
    for (uint32_t b = 0U; b < RDR_DSP_RANGE_BINS; b++) {
        uint32_t cnt_tr = 0U;
        for (int32_t off = -4; off <= 4; off++) {
            if ((off >= -1) && (off <= 1)) continue; /* CUT + 1 guard cell each side */
            int32_t nb = (int32_t)b + off;
            if ((nb >= 0) && (nb < (int32_t)RDR_DSP_RANGE_BINS) && (cnt_tr < 8U)) {
                w->cfar_tr[cnt_tr++] = w->range_power[nb];
            }
        }
        float local_noise = median_noise;
        if (cnt_tr > 0U) {
            for (uint32_t i = 1U; i < cnt_tr; i++) {
                float key = w->cfar_tr[i];
                int32_t j = (int32_t)i - 1;
                while ((j >= 0) && (w->cfar_tr[j] > key)) {
                    w->cfar_tr[j + 1] = w->cfar_tr[j];
                    j--;
                }
                w->cfar_tr[j + 1] = key;
            }
            uint32_t rank = (cnt_tr * 3U) / 5U;
            if (rank >= cnt_tr) rank = cnt_tr - 1U;
            local_noise = w->cfar_tr[rank];
        }
        float noise_b = (local_noise > median_noise) ? local_noise : median_noise;
        if (noise_b < 1.0f) noise_b = 1.0f;
        cfar_noise_bins[b] = noise_b;

        float ratio = w->range_power[b] / noise_b;
        float db = 10.0f * log10f(ratio + 1.0e-6f);
        if (db < -60.0f) db = -60.0f;
        if (db > 60.0f) db = 60.0f;
        w->range_snr_db[b] = db;
        out->spectrum_db[b] = db;
    }

    /* Collect coherent, moving local maxima, apply 2-of-3 frame persistence + alpha-beta smoothing. */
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
            bool is_cand = local_max && (w->range_snr_db[b] >= RDR_DSP_MIN_SNR_DB) &&
                           (w->range_coh[b] >= RDR_DSP_MIN_COHERENCE) &&
                           (w->range_speed[b] >= RDR_DSP_MIN_SPEED_MPS) &&
                           (w->range_power[b] >= relative_floor) &&
                           (shape >= RDR_DSP_MIN_NEIGHBOR_RATIO);

            uint8_t h = (uint8_t)(((w->track_hist[b] << 1) | (is_cand ? 1U : 0U)) & 0x07U);
            w->track_hist[b] = h;
            uint8_t hits = (uint8_t)((h & 1U) + ((h >> 1) & 1U) + ((h >> 2) & 1U));

            if (is_cand && (hits >= RDR_DSP_PERSIST_MIN_HITS)) {
                if (w->track_speed[b] <= 0.0f) {
                    w->track_speed[b] = w->range_speed[b];
                    w->track_spd_dot[b] = 0.0f;
                } else {
                    float pred = w->track_speed[b] + w->track_spd_dot[b] * RDR_DSP_FRAME_REP_S;
                    float res = w->range_speed[b] - pred;
                    w->track_speed[b] = pred + RDR_DSP_TRACK_ALPHA * res;
                    w->track_spd_dot[b] += (RDR_DSP_TRACK_BETA / RDR_DSP_FRAME_REP_S) * res;
                    if (w->track_speed[b] < 0.0f) w->track_speed[b] = 0.0f;
                }
                cand_bin[cand_count] = (uint8_t)b;
                cand_power[cand_count] = w->range_power[b];
                cand_count++;
            } else if (hits == 0U) {
                w->track_range[b] = 0.0f;
                w->track_speed[b] = 0.0f;
                w->track_spd_dot[b] = 0.0f;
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
                float expected = w->track_speed[selected_k - 1U] * (float)h;
                float tolerance = 0.25f * expected + 0.05f;
                /* Only reject a weaker, Doppler-consistent nonlinear harmonic. */
                if ((fabsf(w->track_speed[b] - expected) <= tolerance) &&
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
        float inst_r = rdr_dsp_range_from_bin(w, b);
        if (w->track_range[b] <= 0.0f) w->track_range[b] = inst_r;
        else w->track_range[b] += 0.35f * (inst_r - w->track_range[b]);
        out->range_m[idx] = w->track_range[b];
        out->speed_mps[idx] = (w->track_speed[b] > 0.0f) ? w->track_speed[b] : w->range_speed[b];
        out->snr_db[idx] = w->range_snr_db[b];
        if (idx == 0U) out->snr_ratio = w->range_power[b] / cfar_noise_bins[b];
        out->count++;
    }
    out->active = (out->count > 0U);
    if (w->warmup_cnt < RDR_DSP_WARMUP_FRAMES) w->warmup_cnt++;
}

#endif /* KEPLER_RADAR_DSP_H */
