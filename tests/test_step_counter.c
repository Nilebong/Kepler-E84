#include "../proj_cm55/kepler_sensor_fusion.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static void run_gentle_profile(float sign, int hz)
{
    kepler_fusion_input_t in = {
        .az = 1.0f, .mag_y = 22.0f, .mag_z = -42.0f,
        .dt_s = 1.0f / (float)hz, .imu_ok = true, .mag_ok = true
    };
    kepler_fusion_t k;
    kepler_fusion_reset(&k, &in);

    /* 1 m/s^2 for one second, then equal braking for one second:
     * the ideal rest-to-rest displacement is 1 m. */
    for (int i = 0; i < 3 * hz; ++i) {
        in.ay = (i < hz) ? sign / KEPLER_FUSION_G_MPS2 :
                (i < 2 * hz) ? -sign / KEPLER_FUSION_G_MPS2 : 0.0f;
        kepler_fusion_step(&k, &in);
    }
    printf("gentle sign=%+.0f hz=%d: py=%.4f path=%.4f stationary=%d\n",
           sign, hz, k.py, k.path_dist_m, (int)k.stationary);
    assert(fabsf(k.py - sign) < 0.08f);
    assert(fabsf(k.path_dist_m - 1.0f) < 0.08f);
    assert(k.stationary);
    assert(fabsf(k.vy) < 0.03f);
}

static void run_gentle_out_back(void)
{
    const int hz = 50;
    kepler_fusion_input_t in = {
        .az = 1.0f, .mag_y = 22.0f, .mag_z = -42.0f,
        .dt_s = 1.0f / (float)hz, .imu_ok = true, .mag_ok = true
    };
    kepler_fusion_t k;
    kepler_fusion_reset(&k, &in);
    for (int i = 0; i < 5 * hz; ++i) {
        float a = 0.0f;
        if (i < 2 * hz) {
            a = (i < hz) ? 1.0f : -1.0f;       /* forward leg */
        } else if (i >= 3 * hz) {
            int j = i - 3 * hz;
            a = (j < hz) ? -1.0f : 1.0f;       /* backward leg */
        }
        in.ay = a / KEPLER_FUSION_G_MPS2;
        kepler_fusion_step(&k, &in);
    }
    printf("gentle out/back: py=%.4f home=%.4f path=%.4f\n",
           k.py, k.home_dist_m, k.path_dist_m);
    assert(fabsf(k.py) < 0.08f);
    assert(fabsf(k.home_dist_m) < 0.08f);
    assert(fabsf(k.path_dist_m - 2.0f) < 0.12f);
}

static void test_stationary_steps_do_not_create_path(void)
{
    kepler_fusion_input_t in = {
        .az = 1.0f, .mag_y = 22.0f, .mag_z = -42.0f,
        .dt_s = 0.02f, .imu_ok = true, .mag_ok = true,
        .step_ok = true, .step_count = 100U, .step_stride_m = 0.5f
    };
    kepler_fusion_t k;
    kepler_fusion_reset(&k, &in);
    for (int i = 0; i < 20; ++i) {
        in.step_count += 2U;
        kepler_fusion_step(&k, &in);
    }
    assert(k.px == 0.0f && k.py == 0.0f && k.path_dist_m == 0.0f);
}

static void run_step_guided_profile(float sign)
{
    const int hz = 50;
    kepler_fusion_input_t in = {
        .az = 1.0f, .mag_y = 22.0f, .mag_z = -42.0f,
        .dt_s = 1.0f / (float)hz, .imu_ok = true, .mag_ok = true,
        .step_ok = true, .step_count = 100U, .step_stride_m = 0.5f
    };
    kepler_fusion_t k;
    kepler_fusion_reset(&k, &in);
    for (int i = 0; i < 3 * hz; ++i) {
        in.ay = (i < hz) ? sign / KEPLER_FUSION_G_MPS2 :
                (i < 2 * hz) ? -sign / KEPLER_FUSION_G_MPS2 : 0.0f;
        if (i == 12 || i == 37) in.step_count += 1U;
        kepler_fusion_step(&k, &in);
    }
    printf("step-guided sign=%+.0f: py=%.4f path=%.4f steps=%.4f\n",
           sign, k.py, k.path_dist_m, k.step_distance_m);
    assert(fabsf(k.py - sign) < 0.08f);
    assert(fabsf(k.path_dist_m - 1.0f) < 0.08f);
    assert(fabsf(k.step_distance_m - 1.0f) < 0.0001f);
}

static void test_counter_state(void)
{
    kepler_fusion_input_t in = {
        .az = 1.0f, .dt_s = 0.02f, .imu_ok = true,
        .step_ok = true, .step_count = 100U, .step_stride_m = 0.0f
    };
    kepler_fusion_t k;
    kepler_fusion_reset(&k, &in);

    in.step_count = 102U;
    kf_step_counter_sample(&k, &in);
    assert(k.step_delta == 2U && !k.step_reset);

    in.step_count = 7U; /* ordinary reset, not a wrap */
    kf_step_counter_sample(&k, &in);
    assert(k.step_delta == 0U && k.step_reset && k.last_step_count == 7U);
    in.step_count = 9U;
    kf_step_counter_sample(&k, &in);
    assert(k.step_delta == 2U && !k.step_reset);

    in.step_ok = false;
    kf_step_counter_sample(&k, &in);
    assert(!k.step_init && k.step_delta == 0U);
    in.step_ok = true;
    in.step_count = 500U;
    kf_step_counter_sample(&k, &in);
    assert(k.step_init && k.step_delta == 0U);
    in.step_count = 502U;
    kf_step_counter_sample(&k, &in);
    assert(k.step_delta == 2U);

    in.step_count = 0U;
    kf_step_counter_sample(&k, &in); /* establish zero baseline */
    kepler_fusion_reset(&k, &in);
    in.step_count = KEPLER_STEP_MAX_DELTA + 1U;
    kf_step_counter_sample(&k, &in);
    assert(k.step_delta == 0U && k.step_reset);

    in.step_count = UINT32_MAX - 2U;
    kepler_fusion_reset(&k, &in);
    in.step_count = 1U;
    kf_step_counter_sample(&k, &in);
    assert(k.step_delta == 4U && !k.step_reset);
}

static void test_anchor_arithmetic(void)
{
    kepler_fusion_t k = {0};
    k.step_init = true;
    k.step_anchor_valid = true;
    k.step_segment_active = true;
    k.stationary = true;
    k.step_stride_m = 0.5f;
    k.step_pending = 2U; /* two calibrated 0.5 m steps = 1 m */
    k.px = 5.0f;
    k.path_dist_m = 5.0f;
    kf_step_anchor_update(&k);
    printf("anchor forward: px=%.4f path=%.4f\n", k.px, k.path_dist_m);
    assert(fabsf(k.px - 1.0f) < 0.0001f);
    assert(fabsf(k.path_dist_m - 1.0f) < 0.0001f);

    k = (kepler_fusion_t){0};
    k.step_init = true;
    k.step_anchor_valid = true;
    k.step_segment_active = true;
    k.stationary = true;
    k.step_stride_m = 0.5f;
    k.step_pending = 2U;
    k.px = -5.0f;
    k.path_dist_m = 5.0f;
    kf_step_anchor_update(&k);
    assert(fabsf(k.px + 1.0f) < 0.0001f);
    assert(fabsf(k.path_dist_m - 1.0f) < 0.0001f);

    /* No inertial displacement means no direction: do not invent a path. */
    k = (kepler_fusion_t){0};
    k.step_init = true;
    k.step_anchor_valid = true;
    k.step_segment_active = true;
    k.stationary = true;
    k.step_stride_m = 0.5f;
    k.step_pending = 2U;
    kf_step_anchor_update(&k);
    assert(k.px == 0.0f && k.py == 0.0f && k.path_dist_m == 0.0f);

    k.px = 5.0f;
    k.path_dist_m = 5.0f;
    k.step_segment_active = true;
    k.step_pending = 2U;
    k.step_stride_m = 0.0f;
    kf_step_anchor_update(&k);
    assert(k.px == 5.0f && k.path_dist_m == 5.0f && !k.step_anchor_valid);

    /* A reset invalidates the segment instead of turning it into distance. */
    k = (kepler_fusion_t){0};
    k.step_init = true;
    k.step_anchor_valid = true;
    k.step_segment_active = true;
    k.stationary = true;
    k.step_stride_m = 0.5f;
    k.step_pending = 2U;
    k.step_reset = true;
    k.px = 5.0f;
    k.path_dist_m = 5.0f;
    kf_step_anchor_update(&k);
    assert(k.px == 5.0f && k.path_dist_m == 5.0f);
    assert(!k.step_segment_active && k.step_pending == 0U);
}

int main(void)
{
    const int rates[] = {20, 25, 50, 100};
    for (unsigned i = 0; i < sizeof(rates) / sizeof(rates[0]); ++i) {
        run_gentle_profile(1.0f, rates[i]);
        run_gentle_profile(-1.0f, rates[i]);
    }
    run_gentle_out_back();
    run_step_guided_profile(1.0f);
    run_step_guided_profile(-1.0f);
    test_stationary_steps_do_not_create_path();
    test_counter_state();
    test_anchor_arithmetic();
    puts("STEP_COUNTER_TEST_PASS");
    return 0;
}
