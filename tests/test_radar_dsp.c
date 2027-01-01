#define _POSIX_C_SOURCE 199309L
#include "../proj_cm33_ns/radar_dsp.h"
#include <assert.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <time.h>

#ifndef KEPLER_FUNCTIONAL_ONLY
static double now_sec(void)
{
#ifdef _WIN32
    return (double)clock() / CLOCKS_PER_SEC;
#else
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (double)ts.tv_sec + (double)ts.tv_nsec * 1.0e-9;
#endif
}

#endif
static void baseline_dft_16bins(const int16_t *win, const int16_t *cos_q15,
                                int32_t *out_re, int32_t *out_im)
{
    for (uint32_t b = 0U; b < RDR_DSP_RANGE_BINS; b++) {
        uint32_t k = b + 1U;
        int64_t re = 0;
        int64_t im = 0;
        for (uint32_t n = 0U; n < RDR_DSP_N; n++) {
            uint32_t ic = (k * n) & (RDR_DSP_N - 1U);
            uint32_t isin = (ic + (RDR_DSP_N * 3U / 4U)) & (RDR_DSP_N - 1U);
            int32_t x = win[n];
            re += (int64_t)x * cos_q15[ic];
            im -= (int64_t)x * cos_q15[isin];
        }
        out_re[b] = (int32_t)(re / (int64_t)(1UL << RDR_DSP_DFT_SHIFT));
        out_im[b] = (int32_t)(im / (int64_t)(1UL << RDR_DSP_DFT_SHIFT));
    }
}

static void make_synthetic_frame(uint16_t *raw, uint32_t frame_idx,
                                 bool has_target, float tgt_bin_f, float tgt_amp,
                                 float tgt_speed_mps, float static_clutter_amp,
                                 float speed_jitter_mps)
{
    const float w_r = 2.0f * RDR_DSP_PI * tgt_bin_f / (float)RDR_DSP_N;
    const float v_inst = tgt_speed_mps + speed_jitter_mps;
    const float dphi_c = v_inst / RDR_DSP_SPEED_SCALE;
    const float w_clut = 2.0f * RDR_DSP_PI * 4.0f / (float)RDR_DSP_N;

    for (uint32_t c = 0U; c < RDR_DSP_C; c++) {
        for (uint32_t n = 0U; n < RDR_DSP_N; n++) {
            /* Deterministic pseudo-thermal noise floor (~+/- 8 ADC counts) */
            uint32_t h = (frame_idx * 2654435761U) ^ (c * 2246822519U) ^ (n * 3266489917U);
            h ^= (h >> 13);
            h *= 1274126177U;
            float noise = (float)((int32_t)(h & 0x0FU) - 8);

            float sig = 2048.0f + noise;
            /* Static clutter with tiny incoherent per-chirp micro-jitter (~1%) */
            float clut_jit = 0.01f * (float)((int32_t)((h >> 8) & 0x0FU) - 8) / 8.0f;
            sig += static_clutter_amp * (1.0f + clut_jit) * cosf(w_clut * (float)n + 0.4f);

            if (has_target) {
                float phase = w_r * (float)n + dphi_c * (float)c + (float)frame_idx * 0.31f;
                sig += tgt_amp * cosf(phase);
            }
            if (sig < 0.0f) sig = 0.0f;
            if (sig > 4095.0f) sig = 4095.0f;
            raw[c * RDR_DSP_N + n] = (uint16_t)(sig + 0.5f);
        }
    }
}

int main(void)
{
    static rdr_dsp_work_t work;
    rdr_dsp_init(&work);

    /* 1. Capacity check */
    assert(rdr_dsp_q15_div32767(-32767) == -1);
    assert(rdr_dsp_q15_div32767(32767) == 1);
    assert(sizeof(rdr_dsp_work_t) <= 12288U);
    printf("sizeof(rdr_dsp_work_t) = %zu B (<= 12288 B)\n", sizeof(rdr_dsp_work_t));

    /* 2. Radix-2 128-pt FFT vs Baseline 128-pt DFT normalized accuracy <= 1e-4 */
    double max_norm_err = 0.0;
    for (int trial = 0; trial < 16; trial++) {
        int16_t x_in[RDR_DSP_N];
        for (uint32_t n = 0U; n < RDR_DSP_N; n++) {
            double s = 600.0 * cos(2.0 * RDR_DSP_PI * (3.0 + 0.25 * trial) * (double)n / 128.0)
                     + 350.0 * sin(2.0 * RDR_DSP_PI * 11.0 * (double)n / 128.0 + (double)trial)
                     + 120.0 * cos(2.0 * RDR_DSP_PI * 27.0 * (double)n / 128.0);
            int32_t y = (int32_t)(((int64_t)s * work.hann_q15[n]) / 32768);
            x_in[n] = (int16_t)y;
        }

        int32_t ref_re[RDR_DSP_RANGE_BINS], ref_im[RDR_DSP_RANGE_BINS];
        baseline_dft_16bins(x_in, work.cos_q15, ref_re, ref_im);

        int32_t fft_re[RDR_DSP_N], fft_im[RDR_DSP_N];
        rdr_dsp_fft128_q15(x_in, work.cos_q15, fft_re, fft_im);

        double err_sq = 0.0;
        double ref_sq = 0.0;
        for (uint32_t b = 0U; b < RDR_DSP_RANGE_BINS; b++) {
            double fre = (double)(fft_re[b + 1U] >> 1);
            double fim = (double)(fft_im[b + 1U] >> 1);
            double dre = fre - (double)ref_re[b];
            double dim = fim - (double)ref_im[b];
            err_sq += dre * dre + dim * dim;
            ref_sq += (double)ref_re[b] * (double)ref_re[b] +
                      (double)ref_im[b] * (double)ref_im[b];
        }
        double norm_err = sqrt(err_sq / (ref_sq + 1.0));
        if (norm_err > max_norm_err) max_norm_err = norm_err;
        assert(norm_err <= 1.0e-4);
    }
    printf("FFT vs DFT max normalized L2 error = %.6e (<= 1e-4 PASS)\n", max_norm_err);

#ifndef KEPLER_FUNCTIONAL_ONLY
    /* 3. Speedup benchmark: 16 chirps x 16-bin DFT vs 16 chirps x 128-pt Radix-2 FFT */
    /* Vary the input and consume all 16 bins in both implementations.
     * A constant frame and a single consumed bin permit loop hoisting. */
    const int bench_frames = 4000;
    int16_t bench_win[RDR_DSP_N];
    for (uint32_t n = 0U; n < RDR_DSP_N; n++) {
        bench_win[n] = (int16_t)(500.0 * cos(2.0 * RDR_DSP_PI * 6.0 * (double)n / 128.0));
    }
    volatile int64_t sink = 0;

    double t0 = now_sec();
    for (int f = 0; f < bench_frames; f++) {
        for (uint32_t c = 0U; c < RDR_DSP_C; c++) {
            int32_t re[RDR_DSP_RANGE_BINS], im[RDR_DSP_RANGE_BINS];
            bench_win[0] = (int16_t)((f + c) & 511);
            baseline_dft_16bins(bench_win, work.cos_q15, re, im);
            for (unsigned b=0; b<RDR_DSP_RANGE_BINS; ++b) sink += re[b] + im[b];
        }
    }
    double dt_dft = now_sec() - t0;

    double t1 = now_sec();
    for (int f = 0; f < bench_frames; f++) {
        for (uint32_t c = 0U; c < RDR_DSP_C; c++) {
            int32_t fre[RDR_DSP_N], fim[RDR_DSP_N];
            bench_win[0] = (int16_t)((f + c) & 511);
            rdr_dsp_fft128_q15(bench_win, work.cos_q15, fre, fim);
            for (unsigned b=1; b<=RDR_DSP_RANGE_BINS; ++b) sink += (fre[b] >> 1) + (fim[b] >> 1);
        }
    }
    double dt_fft = now_sec() - t1;
    (void)sink;

    double us_dft = (dt_dft * 1.0e6) / (double)bench_frames;
    double us_fft = (dt_fft * 1.0e6) / (double)bench_frames;
    double speedup = us_dft / (us_fft > 1e-9 ? us_fft : 1e-9);
    const uint32_t dft_macs_per_frame = RDR_DSP_C * RDR_DSP_RANGE_BINS * RDR_DSP_N; /* 32,768 */
    const uint32_t fft_nontrivial_bfly = RDR_DSP_C * (64U * 5U - 31U);            /* 4,624 */
    printf("Benchmark (%d frames x 16 chirps): DFT=%.2f us/frame (%u MACs), Radix-2 FFT=%.2f us/frame (%u bfly), Speedup=%.2fx\n",
           bench_frames, us_dft, (unsigned)dft_macs_per_frame, us_fft, (unsigned)fft_nontrivial_bfly, speedup);
    fflush(stdout);
    assert(fft_nontrivial_bfly * 6U < dft_macs_per_frame);
#ifdef __OPTIMIZE__
    assert(speedup > 1.5);
#else
    assert(speedup >= 1.1);
#endif

#endif
    /* 4. Static clutter EMA suppression + 1-frame burst rejection */
    rdr_dsp_reset(&work);
    uint16_t raw[RDR_DSP_C * RDR_DSP_N];
    rdr_dsp_result_t res;

    for (uint32_t f = 0U; f < 12U; f++) {
        make_synthetic_frame(raw, f, false, 6.0f, 0.0f, 0.0f, 420.0f, 0.0f);
        rdr_dsp_process(raw, &work, &res);
        if (res.active) {
            fprintf(stderr, "Unexpected active on clutter frame %u: bin=%u snr=%.2f spd=%.2f coh=%.2f\n",
                    f, res.bins[0], res.snr_db[0], res.speed_mps[0], work.range_coh[res.bins[0] - 1U]);
        }
        assert(!res.active);
        assert(res.count == 0U);
    }

    /* Single-frame transient burst at bin 6 MUST be rejected by 2-of-3 persistence */
    make_synthetic_frame(raw, 12U, true, 6.0f, 350.0f, 2.5f, 420.0f, 0.0f);
    rdr_dsp_process(raw, &work, &res);
    assert(!res.active);
    assert(res.count == 0U);
    printf("Static clutter + 1-frame burst rejection: PASS\n");

    /* 5. Persistent moving target + alpha-beta speed smoothing */
    const float true_v = 2.40f;
    float raw_err_sq = 0.0f;
    float filt_err_sq = 0.0f;
    uint32_t det_frames = 0U;
    static const float jitter_seq[12] = {
        0.38f, -0.34f, 0.42f, -0.39f, 0.35f, -0.40f,
        0.33f, -0.36f, 0.41f, -0.37f, 0.34f, -0.35f
    };

    /* Clear 1-frame history from transient test */
    make_synthetic_frame(raw, 13U, false, 6.0f, 0.0f, 0.0f, 420.0f, 0.0f);
    rdr_dsp_process(raw, &work, &res);
    make_synthetic_frame(raw, 14U, false, 6.0f, 0.0f, 0.0f, 420.0f, 0.0f);
    rdr_dsp_process(raw, &work, &res);

    for (uint32_t i = 0U; i < 12U; i++) {
        make_synthetic_frame(raw, 20U + i, true, 6.0f, 350.0f, true_v, 420.0f, jitter_seq[i]);
        rdr_dsp_process(raw, &work, &res);
        if (i >= 1U) {
            assert(res.active);
            assert(res.count >= 1U);
            assert(res.bins[0] == 6U);
            assert(fabsf(res.range_m[0] - 6.0f * RDR_DSP_RANGE_BIN_M) < 0.20f);
            float er = work.range_speed[5] - true_v;
            float ef = res.speed_mps[0] - true_v;
            raw_err_sq += er * er;
            filt_err_sq += ef * ef;
            det_frames++;
        }
    }
    assert(det_frames == 11U);
    float raw_rms = sqrtf(raw_err_sq / (float)det_frames);
    float filt_rms = sqrtf(filt_err_sq / (float)det_frames);
    printf("Alpha-beta speed smoothing (true=%.2f m/s): raw_rms=%.3f m/s -> smoothed_rms=%.3f m/s\n",
           true_v, raw_rms, filt_rms);
    assert(filt_rms < raw_rms);

    puts("ALL RADAR DSP TESTS PASSED");
    return 0;
}
