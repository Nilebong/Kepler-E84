#include "../proj_cm55/kepler_sensor_fusion.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static void test_zoh_constant_acceleration(void)
{
    float next_v, displacement;
    const float v0 = 0.7f, a = 1.2f, dt = 0.04f;
    kf_zoh_axis_step(v0, a, 0.0f, dt, &next_v, &displacement);
    assert(fabsf(next_v - (v0 + a * dt)) < 1e-6f);
    assert(fabsf(displacement - (v0 * dt + 0.5f * a * dt * dt)) < 1e-6f);
}

static void test_zoh_damped_against_rk4(void)
{
    const float v0 = 0.7f, a = 1.2f, w = KEPLER_FUSION_DAMP_RATE, dt = 0.04f;
    float next_v, displacement;
    kf_zoh_axis_step(v0, a, w, dt, &next_v, &displacement);

    /* Independent numerical integration of v' = a - w*v. */
    const int n = 20000;
    double h = (double)dt / n;
    double t = 0.0, v = v0, x = 0.0;
    for (int i = 0; i < n; ++i) {
        double k1 = (double)a - (double)w * v;
        double k2 = (double)a - (double)w * (v + 0.5 * h * k1);
        double k3 = (double)a - (double)w * (v + 0.5 * h * k2);
        double k4 = (double)a - (double)w * (v + h * k3);
        double vn = v + h * (k1 + 2.0 * k2 + 2.0 * k3 + k4) / 6.0;
        x += 0.5 * (v + vn) * h;
        v = vn;
        t += h;
    }
    (void)t;
    assert(fabsf(next_v - (float)v) < 2e-6f);
    assert(fabsf(displacement - (float)x) < 2e-6f);
}

static void test_zoh_near_zero_damping(void)
{
    float next_v, displacement;
    kf_zoh_axis_step(0.7f, 1.2f, 1e-5f, 0.04f, &next_v, &displacement);
    assert(isfinite(next_v) && isfinite(displacement));
    assert(fabsf(next_v - 0.748f) < 1e-5f);
    assert(fabsf(displacement - 0.02896f) < 1e-5f);
}

static void check_body_axis(float yaw_deg, float bx, float by,
                            float expected_east, float expected_north)
{
    kepler_fusion_t kf = {0};
    float half = -0.5f * yaw_deg * KEPLER_FUSION_DEG2RAD;
    kf.qw = cosf(half);
    kf.qz = sinf(half);
    float r[3][3];
    kf_rot_matrix(&kf, r);
    float east, north;
    kf_body_linear_to_enu(r, bx, by, 0.0f, &east, &north);
    assert(fabsf(east - expected_east * KEPLER_FUSION_G_MPS2) < 1e-4f);
    assert(fabsf(north - expected_north * KEPLER_FUSION_G_MPS2) < 1e-4f);
}

static void test_body_to_enu_axes(void)
{
    const float yaws[] = {0.0f, 90.0f, 37.0f};
    for (unsigned i = 0; i < sizeof(yaws) / sizeof(yaws[0]); ++i) {
        float yaw = yaws[i] * KEPLER_FUSION_DEG2RAD;
        float s = sinf(yaw), c = cosf(yaw);
        /* Body +X is right; body +Y is forward. */
        check_body_axis(yaws[i], 1.0f, 0.0f, c, -s);
        check_body_axis(yaws[i], 0.0f, 1.0f, s, c);
    }
}

static void test_stride_calibration_gate(void)
{
    const float invalid[] = {
        0.0f, -0.1f, 0.01f, KEPLER_STEP_MIN_STRIDE_M,
        KEPLER_STEP_MAX_STRIDE_M, 2.0f, NAN, INFINITY
    };
    for (unsigned i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
        kepler_fusion_input_t in = {
            .az = 1.0f, .dt_s = 0.02f, .imu_ok = true,
            .step_ok = true, .step_count = 100U, .step_stride_m = invalid[i]
        };
        kepler_fusion_t kf;
        kepler_fusion_reset(&kf, &in);
        in.step_count = 102U;
        kepler_fusion_step(&kf, &in);
        assert(kf.step_stride_m == 0.0f);
        assert(kf.step_distance_m == 0.0f);
        assert(!kf.step_anchor_valid);
    }

    kepler_fusion_input_t in = {
        .az = 1.0f, .dt_s = 0.02f, .imu_ok = true,
        .step_ok = true, .step_count = 100U, .step_stride_m = 0.5f
    };
    kepler_fusion_t kf;
    kepler_fusion_reset(&kf, &in);
    in.step_count = 102U;
    kepler_fusion_step(&kf, &in);
    assert(kf.step_stride_m == 0.5f);
    assert(fabsf(kf.step_distance_m - 1.0f) < 1e-6f);
}

int main(void)
{
    test_zoh_constant_acceleration();
    test_zoh_damped_against_rk4();
    test_zoh_near_zero_damping();
    test_body_to_enu_axes();
    test_stride_calibration_gate();
    puts("ZOH_TRANSFORM_CALIBRATION_TEST_PASS");
    return 0;
}
