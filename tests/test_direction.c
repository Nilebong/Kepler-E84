#include "../proj_cm55/kepler_sensor_fusion.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

static void run_balanced(float ax, float ay, bool use_steps, const char *name)
{
    const int hz = 50;
    kepler_fusion_input_t in = {
        .az = 1.0f, .mag_x = 0.0f, .mag_y = 22.0f, .mag_z = -42.0f,
        .dt_s = 1.0f / hz, .imu_ok = true, .mag_ok = true,
        .step_ok = use_steps, .step_count = 100U,
        .step_stride_m = use_steps ? 0.5f : 0.0f
    };
    kepler_fusion_t k;
    kepler_fusion_reset(&k, &in);
    for (int i = 0; i < 3 * hz; ++i) {
        float a = (i < hz) ? 1.0f : (i < 2 * hz) ? -1.0f : 0.0f;
        in.ax = ax * a / KEPLER_FUSION_G_MPS2;
        in.ay = ay * a / KEPLER_FUSION_G_MPS2;
        if (use_steps && (i == 12 || i == 37)) in.step_count += 1U;
        kepler_fusion_step(&k, &in);
    }
    kepler_direction_t expected = (ax > 0.0f) ? KEPLER_DIR_RIGHT :
                                  (ax < 0.0f) ? KEPLER_DIR_LEFT :
                                  (ay > 0.0f) ? KEPLER_DIR_FORWARD : KEPLER_DIR_BACKWARD;
    printf("%s steps=%d: px=% .4f py=% .4f path=%.4f dir=%d conf=%.3f\n",
           name, (int)use_steps, k.px, k.py, k.path_dist_m,
           (int)k.direction, k.direction_confidence);
    assert(fabsf(k.px - ax) < 0.08f);
    assert(fabsf(k.py - ay) < 0.08f);
    assert(fabsf(k.path_dist_m - 1.0f) < 0.08f);
    assert(k.direction_valid && k.direction == expected);
    assert(k.direction_confidence >= KEPLER_DIR_MIN_COHERENCE);
    assert(k.direction_x * ax + k.direction_y * ay > 0.99f);
}

static void run_gentle(float ax, float ay, const char *name)
{
    const int hz = 50;
    kepler_fusion_input_t in = {
        .az = 1.0f, .mag_x = 0.0f, .mag_y = 22.0f, .mag_z = -42.0f,
        .dt_s = 1.0f / hz, .imu_ok = true, .mag_ok = true
    };
    kepler_fusion_t k;
    kepler_fusion_reset(&k, &in);
    for (int i = 0; i < 5 * hz; ++i) {
        float t = (float)i / hz;
        float phase = fmodf(t, 0.5f);
        float horizontal = (phase < 0.25f) ? 0.20f : -0.20f;
        if (t >= 4.0f) horizontal = 0.0f;
        float vertical = 1.5f * sinf(2.0f * 3.14159265358979f * 2.0f * t);
        in.ax = ax * horizontal / KEPLER_FUSION_G_MPS2;
        in.ay = ay * horizontal / KEPLER_FUSION_G_MPS2;
        in.az = 1.0f + vertical / KEPLER_FUSION_G_MPS2;
        kepler_fusion_step(&k, &in);
    }
    /* Finish with a real still interval so the rest-to-rest classifier runs. */
    in.ax = 0.0f;
    in.ay = 0.0f;
    in.az = 1.0f;
    for (int i = 0; i < 40; ++i) kepler_fusion_step(&k, &in);
    float along = k.px * ax + k.py * ay;
    float cross = -k.px * ay + k.py * ax;
    kepler_direction_t expected = (ax > 0.0f) ? KEPLER_DIR_RIGHT :
                                  (ax < 0.0f) ? KEPLER_DIR_LEFT :
                                  (ay > 0.0f) ? KEPLER_DIR_FORWARD : KEPLER_DIR_BACKWARD;
    printf("gentle %s: along=% .4f cross=% .4f path=%.4f dir=%d conf=%.3f\n",
           name, along, cross, k.path_dist_m, (int)k.direction, k.direction_confidence);
    assert(along > 0.02f);
    assert(fabsf(cross) < 0.03f);
    assert(k.path_dist_m > 0.02f);
    assert(k.direction_valid && k.direction == expected);
    assert(k.direction_x * ax + k.direction_y * ay > 0.95f);
}

static void run_ambiguous_out_back(void)
{
    const int hz = 50;
    kepler_fusion_input_t in = {
        .az = 1.0f, .mag_x = 0.0f, .mag_y = 22.0f, .mag_z = -42.0f,
        .dt_s = 1.0f / hz, .imu_ok = true, .mag_ok = true,
        .step_ok = true, .step_count = 100U, .step_stride_m = 0.5f
    };
    kepler_fusion_t k;
    kepler_fusion_reset(&k, &in);
    bool saw_correction = false;
    for (int i = 0; i < 3 * hz; ++i) {
        /* Continuous out-and-back within the existing 3 s coasting bound. */
        float a = (i < hz / 2) ? 1.0f : (i < 3 * hz / 2) ? -1.0f :
                  (i < 2 * hz) ? 1.0f : 0.0f;
        in.ay = a / KEPLER_FUSION_G_MPS2;
        if (i == 12 || i == 37) in.step_count += 1U;
        kepler_fusion_step(&k, &in);
        if (k.step_corrected) saw_correction = true;
    }
    printf("ambiguous out/back: py=% .4f path=%.4f dir=%d valid=%d corrected=%d\n",
           k.py, k.path_dist_m, (int)k.direction, (int)k.direction_valid,
           (int)saw_correction);
    assert(fabsf(k.py) < 0.08f);
    assert(fabsf(k.path_dist_m - 0.5f) < 0.08f);
    assert(!k.direction_valid && k.direction == KEPLER_DIR_UNKNOWN);
    assert(!saw_correction);
}

static void test_direction_projection_and_reset(void)
{
    /* At yaw 90 deg, body forward is world +X and body right is world -Y. */
    kepler_fusion_t k = {0};
    float half = -0.5f * 90.0f * KEPLER_FUSION_DEG2RAD;
    k.qw = cosf(half);
    k.qz = sinf(half);
    k.stationary = true;
    k.step_segment_active = true;
    k.step_init = false; /* Direction must work with calibration disabled. */
    const float displacement[4][2] = {{1, 0}, {-1, 0}, {0, -1}, {0, 1}};
    const kepler_direction_t expected[4] = {
        KEPLER_DIR_FORWARD, KEPLER_DIR_BACKWARD, KEPLER_DIR_RIGHT, KEPLER_DIR_LEFT
    };
    for (unsigned i = 0; i < 4; ++i) {
        k.px = displacement[i][0];
        k.py = displacement[i][1];
        k.path_dist_m = 1.0f;
        k.step_anchor_px = 0.0f;
        k.step_anchor_py = 0.0f;
        k.step_anchor_path = 0.0f;
        kf_direction_update(&k);
        assert(k.direction_valid && k.direction == expected[i]);
        assert(k.direction_x * displacement[i][0] +
               k.direction_y * displacement[i][1] > 0.99f);
    }

    k.stationary = false;
    k.step_segment_active = false;
    kf_direction_update(&k);
    assert(!k.direction_valid && k.direction == KEPLER_DIR_UNKNOWN);

    k.stationary = true;
    k.step_segment_active = true;
    k.step_reset = true;
    kf_direction_update(&k);
    assert(!k.direction_valid && k.direction == KEPLER_DIR_UNKNOWN);
}

static void test_stop_transition(void)
{
    kepler_fusion_input_t in = {
        .az = 1.0f, .mag_x = 0.0f, .mag_y = 22.0f, .mag_z = -42.0f,
        .dt_s = 0.02f, .imu_ok = true, .mag_ok = true
    };
    kepler_fusion_t k;
    kepler_fusion_reset(&k, &in);
    bool saw_stop = false;
    for (int i = 0; i < 20; ++i) {
        kepler_fusion_step(&k, &in);
        if (k.stationary && !saw_stop) {
            assert(k.path_stop);
            saw_stop = true;
        } else {
            assert(!k.path_stop);
        }
    }
    assert(saw_stop);

    in.ay = 1.0f / KEPLER_FUSION_G_MPS2;
    kepler_fusion_step(&k, &in);
    assert(!k.stationary && !k.path_stop);
    in.ay = 0.0f;
    saw_stop = false;
    for (int i = 0; i < 30; ++i) {
        kepler_fusion_step(&k, &in);
        if (k.stationary && !saw_stop) {
            assert(k.path_stop);
            saw_stop = true;
        } else {
            assert(!k.path_stop);
        }
    }
    assert(saw_stop);
}

int main(void)
{
    const float axes[4][2] = {{0, 1}, {0, -1}, {1, 0}, {-1, 0}};
    const char *names[4] = {"forward", "backward", "right", "left"};
    for (unsigned i = 0; i < 4; ++i) {
        run_balanced(axes[i][0], axes[i][1], false, names[i]);
        run_balanced(axes[i][0], axes[i][1], true, names[i]);
        run_gentle(axes[i][0], axes[i][1], names[i]);
    }
    run_ambiguous_out_back();
    test_direction_projection_and_reset();
    test_stop_transition();
    puts("FOUR_DIRECTION_AND_STOP_TEST_PASS");
    return 0;
}
