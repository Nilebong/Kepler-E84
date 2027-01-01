/*
 * Gate 2 Regression Tests — Boundary, UBSan, Clutter-Warmup & UI Bounds
 *
 * Exercises:
 *   1. radar_dsp.h: negative Q15 left-shift UB, moving-target clutter_ema freeze
 *      during warmup, zero/DC-only frames, boundary range bins 0 & 15.
 *   2. kepler_sensor_fusion.h: zero/negative/NaN dt, NaN/Inf IMU+mag, +-90 deg
 *      gimbal pitch, rapid yaw spin, mag zero & saturation spikes.
 *   3. kepler_audio_gate.h & kepler_home.h: uint32 ms wraparound, NaN/Inf probs,
 *      degenerate home inputs.
 *   4. common_ui/hud_render.h & orb_render.h: canary-guarded RGB565 bounds across
 *      warn_level 0..2, flashlight_mode 0..4, containment_risk_pct 0/100,
 *      screens 0..4, and NaN/Inf auto-graph floats (signed overflow check).
 */

#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../proj_cm33_ns/radar_dsp.h"
#include "../proj_cm33_ns/kepler_home.h"
#include "../proj_cm55/kepler_sensor_fusion.h"
#include "../proj_cm55/kepler_audio_gate.h"
#include "../common_ui/hud_render.h"
#include "../common_ui/orb_render.h"

static void gen_radar_frame(uint16_t *raw, uint32_t f, bool has_tgt, float bin_k, float amp, float spd)
{
    float w_r = 2.0f * RDR_DSP_PI * bin_k / (float)RDR_DSP_N;
    float dphi = spd / RDR_DSP_SPEED_SCALE;
    for (uint32_t c = 0U; c < RDR_DSP_C; c++) {
        for (uint32_t n = 0U; n < RDR_DSP_N; n++) {
            uint32_t h = (f * 2654435761U) ^ (c * 2246822519U) ^ (n * 3266489917U);
            h ^= (h >> 13);
            h *= 1274126177U;
            float noise = (float)((int32_t)(h & 0x0FU) - 8);
            float sig = 2048.0f + noise;
            if (has_tgt) {
                sig += amp * cosf(w_r * (float)n + dphi * (float)c + (float)f * 0.31f);
            }
            if (sig < 0.0f) sig = 0.0f;
            if (sig > 4095.0f) sig = 4095.0f;
            raw[c * RDR_DSP_N + n] = (uint16_t)(sig + 0.5f);
        }
    }
}

static void test_radar_edge_cases(void)
{
    static rdr_dsp_work_t w;
    static uint16_t raw[RDR_DSP_C * RDR_DSP_N];
    rdr_dsp_result_t res;
    rdr_dsp_init(&w);

    /* Extreme Q15 full-scale inputs (-32768, +-32767) without signed left-shift UB */
    int16_t x_q15[RDR_DSP_N];
    int32_t re[RDR_DSP_N], im[RDR_DSP_N];
    for (uint32_t n = 0U; n < RDR_DSP_N; n++) x_q15[n] = -32768;
    rdr_dsp_fft128_q15(x_q15, w.cos_q15, re, im);
    assert(re[0] == -1073741824 && im[0] == 0);

    for (uint32_t n = 0U; n < RDR_DSP_N; n++) x_q15[n] = (n & 1U) ? -32767 : 32767;
    rdr_dsp_fft128_q15(x_q15, w.cos_q15, re, im);
    assert(re[64] > 1000000000);

    /* Zero-signal and DC-only inputs must never activate or produce NaN */
    const uint16_t dc_vals[3] = {0U, 2048U, 4095U};
    for (int d = 0; d < 3; d++) {
        rdr_dsp_reset(&w);
        for (uint32_t i = 0U; i < RDR_DSP_C * RDR_DSP_N; i++) raw[i] = dc_vals[d];
        for (int f = 0; f < 6; f++) {
            rdr_dsp_process(raw, &w, &res);
            assert(!res.active && res.count == 0U);
            for (uint32_t b = 0U; b < RDR_DSP_RANGE_BINS; b++) {
                assert(isfinite(res.spectrum_db[b]));
            }
        }
    }

    /* Boundary range bins 0 (k=1) and 15 (k=16) after clean warmup */
    for (int k = 1; k <= 16; k += 15) {
        rdr_dsp_reset(&w);
        int hits = 0;
        for (int f = 0; f < 15; f++) {
            gen_radar_frame(raw, (uint32_t)f, (f >= 5), (float)k, 350.0f, 2.4f);
            rdr_dsp_process(raw, &w, &res);
            if (res.active && res.bins[0] == (uint8_t)k) hits++;
        }
        assert(hits >= 8);
    }

    /* Moving target already present on frame 0 must NOT be frozen into clutter_ema */
    rdr_dsp_reset(&w);
    int cold_start_hits = 0;
    for (int f = 0; f < 20; f++) {
        gen_radar_frame(raw, (uint32_t)f, true, 6.0f, 350.0f, 2.4f);
        rdr_dsp_process(raw, &w, &res);
        if (f >= (int)RDR_DSP_WARMUP_FRAMES + 1 && res.active && res.bins[0] == 6U) {
            cold_start_hits++;
        }
    }
    assert(cold_start_hits >= 12);
}

static void assert_kf_finite(const kepler_fusion_t *kf)
{
    assert(isfinite(kf->qw) && isfinite(kf->qx) && isfinite(kf->qy) && isfinite(kf->qz));
    assert(isfinite(kf->px) && isfinite(kf->py) && isfinite(kf->vx) && isfinite(kf->vy));
    assert(isfinite(kf->yaw_deg) && kf->yaw_deg >= 0.0f && kf->yaw_deg < 360.0f);
    assert(isfinite(kf->pitch_deg) && isfinite(kf->roll_deg));
    assert(isfinite(kf->home_dist_m) && isfinite(kf->home_bearing_deg));
    assert(kf->home_bearing_deg >= 0.0f && kf->home_bearing_deg < 360.0f);
}

static void test_fusion_edge_cases(void)
{
    kepler_fusion_t kf;
    kepler_fusion_input_t base = {
        .ax = 0.0f, .ay = 0.0f, .az = 1.0f,
        .gx = 0.0f, .gy = 0.0f, .gz = 0.0f,
        .mag_x = 0.0f, .mag_y = 22.0f, .mag_z = -42.0f,
        .dt_s = 0.02f, .imu_ok = true, .mag_ok = true, .reset_path = true
    };
    kepler_fusion_reset(&kf, &base);
    base.reset_path = false;

    /* Zero dt, negative dt, NaN/Inf inputs */
    kepler_fusion_input_t bad = base;
    bad.dt_s = 0.0f; kepler_fusion_step(&kf, &bad); assert_kf_finite(&kf);
    bad.dt_s = -0.1f; kepler_fusion_step(&kf, &bad); assert_kf_finite(&kf);
    bad.dt_s = NAN; kepler_fusion_step(&kf, &bad); assert_kf_finite(&kf);
    bad = base; bad.ax = NAN; kepler_fusion_step(&kf, &bad); assert_kf_finite(&kf);
    bad = base; bad.gz = INFINITY; kepler_fusion_step(&kf, &bad); assert_kf_finite(&kf);
    bad = base; bad.mag_x = NAN; kepler_fusion_step(&kf, &bad); assert_kf_finite(&kf);

    /* +-90 deg gimbal pitch */
    for (int sgn = -1; sgn <= 1; sgn += 2) {
        kepler_fusion_input_t g90 = {
            .ax = 0.0f, .ay = (float)sgn, .az = 0.0f,
            .mag_x = 0.0f, .mag_y = (float)(-sgn) * 42.0f, .mag_z = -22.0f,
            .dt_s = 0.02f, .imu_ok = true, .mag_ok = true, .reset_path = true
        };
        kepler_fusion_reset(&kf, &g90);
        g90.reset_path = false;
        for (int i = 0; i < 30; i++) {
            kepler_fusion_step(&kf, &g90);
            assert_kf_finite(&kf);
        }
    }

    /* Rapid yaw spin + mag zero & saturation spikes */
    kepler_fusion_reset(&kf, &base);
    for (int i = 0; i < 100; i++) {
        kepler_fusion_input_t sp = base;
        sp.gz = 2000.0f;
        sp.mag_x = (i & 1) ? 0.0f : 1e6f;
        sp.mag_y = 0.0f;
        sp.mag_z = 0.0f;
        kepler_fusion_step(&kf, &sp);
        assert(kf.mag_disturbed);
        assert_kf_finite(&kf);
    }
}

static void test_audio_home_edge_cases(void)
{
    kepler_audio_ema_t eg = {0};
    const float bad_p[4] = {NAN, INFINITY, -1.0f, 2.0f};
    assert(kepler_audio_ema_step(&eg, bad_p, 10U, 15U) == K_AUDIO_UNKNOWN);
    for (int i = 0; i < 4; i++) assert(isfinite(eg.ema_p[i]));

    kepler_gate_t g = {0};
    uint32_t base_ms = UINT32_MAX - 500U;
    bool wrapped_fire = false;
    for (uint32_t i = 0U; i <= 310U; i++) {
        if (kepler_gate_step(&g, K_AUDIO_DRONE, base_ms + i * 10U, 15U) == K_AUDIO_DRONE) {
            assert(i == 300U && !wrapped_fire); /* Exactly 3 seconds across wrap */
            wrapped_fire = true;
        }
    }
    assert(wrapped_fire);

    int16_t x[64] = {0}, y[64] = {0};
    assert(kepler_home(x, y, 1, 0, -0.01f, true, 90.0f, 60.0f, false, 30U).state == HOME_INVALID);
    assert(kepler_home(x, y, 1, 0, 360.0f, true, 90.0f, 60.0f, false, 30U).state == HOME_INVALID);
    assert(kepler_home(x, y, 1, 0, 0.0f, true, 90.0f, 0.0f, false, 30U).state == HOME_INVALID);
}

#define GUARD_N 2048U
#define CANARY16 0xBEEFU
#define CANARY8  0xA5U

static void test_ui_framebuffer_bounds(void)
{
    static struct { uint16_t pre[GUARD_N]; uint16_t buf[HUD_W * HUD_H]; uint16_t post[GUARD_N]; } st_fb, wk_fb;
    static struct { uint8_t pre[GUARD_N]; uint8_t buf[ORB_RENDER_W * ORB_RENDER_H]; uint8_t post[GUARD_N]; } ht_fb;
    static struct { uint16_t pre[GUARD_N]; uint16_t buf[ORB_RENDER_W * ORB_RENDER_H]; uint16_t post[GUARD_N]; } ob_fb;

    for (size_t i = 0; i < GUARD_N; i++) {
        st_fb.pre[i] = st_fb.post[i] = CANARY16;
        wk_fb.pre[i] = wk_fb.post[i] = CANARY16;
        ob_fb.pre[i] = ob_fb.post[i] = CANARY16;
        ht_fb.pre[i] = ht_fb.post[i] = CANARY8;
    }
    memset(ht_fb.buf, 0, sizeof(ht_fb.buf));

    hud_state_t st;
    memset(&st, 0, sizeof(st));
    st.imu_ok = st.radar_stream_ok = st.mag_ok = st.wifi_init_ok = st.ble_init_ok = true;
    st.orb_ack_seq = 1U;
    st.path_count = 64U;
    hud_dirty_list_t dirty;

    for (int scr = 0; scr <= 4; scr++) {
        for (int wl = 0; wl <= 2; wl++) {
            for (int fl = 0; fl <= 4; fl++) {
                for (int rk = 0; rk <= 100; rk += 100) {
                    orb_render_params_t op = {0};
                    op.theme_id = (uint8_t)(scr % 3);
                    op.pulse = 14U;
                    op.ax_q8 = 32767;
                    op.ay_q8 = -32768;
                    op.warn_level = (uint8_t)wl;
                    orb_render_frame(&op, ht_fb.buf, ob_fb.buf);

                    st.screen = (hud_screen_t)scr;
                    st.warn_level = (uint8_t)wl;
                    st.flashlight_mode = (uint8_t)fl;
                    st.containment_risk_pct = (uint8_t)rk;
                    st.detail_id = (hud_sensor_id_t)(fl % 7);
                    st.theme_id = (uint8_t)(scr % 3);

                    hud_render_reset_cache();
                    hud_render_chrome(st_fb.buf, (uint8_t)st.screen, st.theme_id, (uint8_t)st.detail_id);
                    hud_render_dynamic(&st, st_fb.buf, wk_fb.buf, ob_fb.buf, &dirty);

                    for (size_t i = 0; i < GUARD_N; i++) {
                        assert(st_fb.pre[i] == CANARY16 && st_fb.post[i] == CANARY16);
                        assert(wk_fb.pre[i] == CANARY16 && wk_fb.post[i] == CANARY16);
                        assert(ob_fb.pre[i] == CANARY16 && ob_fb.post[i] == CANARY16);
                        assert(ht_fb.pre[i] == CANARY8  && ht_fb.post[i] == CANARY8);
                    }
                }
            }
        }
    }

    /* NaN/extreme-float trace values must not trigger signed overflow UB in hud_fb_draw_auto_graph */
    st.screen = SCR_DETAIL;
    st.detail_id = SENS_IMU;
    for (int i = 0; i < HIST_LEN; i++) {
        st.f_acc[0][i] = NAN;
        st.f_acc[1][i] = 1e12f;
        st.f_acc[2][i] = -1e12f;
    }
    hud_render_reset_cache();
    hud_render_chrome(st_fb.buf, (uint8_t)st.screen, 0U, (uint8_t)st.detail_id);
    hud_render_dynamic(&st, st_fb.buf, wk_fb.buf, ob_fb.buf, &dirty);
    for (size_t i = 0; i < GUARD_N; i++) {
        assert(wk_fb.pre[i] == CANARY16 && wk_fb.post[i] == CANARY16);
    }
}

int main(void)
{
    test_radar_edge_cases();
    test_fusion_edge_cases();
    test_audio_home_edge_cases();
    test_ui_framebuffer_bounds();
    puts("GATE 2 REGRESSION TESTS PASSED");
    return 0;
}
