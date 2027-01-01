#include "../proj_cm55/kepler_sensor_fusion.h"

#include <assert.h>
#include <stdio.h>

static void run_steps(kepler_fusion_t *kf, kepler_fusion_input_t *in, int count)
{
    for (int i = 0; i < count; ++i) {
        kepler_fusion_step(kf, in);
    }
}

int main(void)
{
    kepler_fusion_input_t in = {
        .ax = 0.20f, .ay = 0.0f, .az = 1.0f,
        .gx = 0.0f, .gy = 0.0f, .gz = 0.0f,
        .mag_x = 0.0f, .mag_y = 22.0f, .mag_z = -42.0f,
        .dt_s = 0.02f, .imu_ok = true, .mag_ok = true, .reset_path = true
    };
    kepler_fusion_t a, other, fresh;

    kepler_fusion_reset(&a, &in);
    kepler_fusion_reset(&other, &in);
    kepler_fusion_reset(&fresh, &in);
    in.reset_path = false;

    /* Build sensor fusion history in two independent instances. */
    run_steps(&a, &in, 40);
    run_steps(&other, &in, 40);

    /* Cover both reset entry points; no hidden state may survive. */
    in.reset_path = true;
    kepler_fusion_step(&a, &in);       /* reset_path entry point */
    kepler_fusion_reset(&fresh, &in); /* direct reset entry point */
    in.reset_path = false;
    run_steps(&a, &in, 40);
    run_steps(&fresh, &in, 40);

    assert(a.px == fresh.px);
    assert(a.py == fresh.py);
    assert(a.vx == fresh.vx);
    assert(a.vy == fresh.vy);
    assert(a.path_dist_m == fresh.path_dist_m);
    assert(a.yaw_deg == fresh.yaw_deg);

    puts("FUSION_STATE_TEST_PASS");
    return 0;
}
