#include "../proj_cm55/kepler_sensor_fusion.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

/* Baseline 2D algorithm (exact model of pre-M3 cm55_path_update) for A/B comparison */
typedef struct {
    float vx, vy, px, py, gbx, gby, yaw;
    bool init;
} baseline_2d_t;

static void baseline_2d_step(baseline_2d_t *b, const kepler_fusion_input_t *in, float heading_2d)
{
    if (!in->imu_ok) return;
    if (in->reset_path || !b->init) {
        b->vx = 0.0f; b->vy = 0.0f; b->px = 0.0f; b->py = 0.0f;
        b->gbx = in->ax; b->gby = in->ay;
        b->yaw = in->mag_ok ? kf_wrap_360(heading_2d) : 0.0f;
        b->init = true;
        return;
    }
    float accel_g = sqrtf(in->ax * in->ax + in->ay * in->ay + in->az * in->az);
    bool stationary = (fabsf(accel_g - 1.0f) < 0.045f && fabsf(in->gz) < 3.5f);
    if (!stationary) {
        b->yaw = kf_wrap_360(b->yaw + in->gz * in->dt_s);
    }
    if (in->mag_ok) {
        float mh = kf_wrap_360(heading_2d);
        float diff = mh - b->yaw;
        if (diff > 180.0f) diff -= 360.0f;
        else if (diff < -180.0f) diff += 360.0f;
        b->yaw = kf_wrap_360(b->yaw + 0.14f * diff);
    }
    if (stationary) {
        b->gbx += 0.15f * (in->ax - b->gbx);
        b->gby += 0.15f * (in->ay - b->gby);
        b->vx *= 0.35f; b->vy *= 0.35f;
        if (fabsf(b->vx) < 0.015f) b->vx = 0.0f;
        if (fabsf(b->vy) < 0.015f) b->vy = 0.0f;
        return;
    }
    float lax = (in->ax - b->gbx) * 9.81f;
    float lay = (in->ay - b->gby) * 9.81f;
    float rad = b->yaw * KEPLER_FUSION_DEG2RAD;
    float cr = cosf(rad), sr = sinf(rad);
    float wx = lax * sr + lay * cr;
    float wy = lax * cr - lay * sr;
    b->vx = (b->vx + wx * in->dt_s) * 0.90f;
    b->vy = (b->vy + wy * in->dt_s) * 0.90f;
    b->px += b->vx * in->dt_s;
    b->py += b->vy * in->dt_s;
}

static float angle_diff_deg(float a, float b)
{
    float d = fmodf(a - b + 540.0f, 360.0f) - 180.0f;
    return fabsf(d);
}

/* Rotate world vector v_w into body frame for a given (yaw_cw_deg, pitch_deg, roll_deg)
 * matching kepler_sensor_fusion.h conventions:
 *   World: X=East, Y=North, Z=Up
 *   q = R_z(-yaw) * R_x(pitch) * R_y(roll)
 */
static void euler_world_to_body(float yaw_cw_deg, float pitch_deg, float roll_deg,
                                const float vw[3], float vb[3])
{
    float y = -yaw_cw_deg * KEPLER_FUSION_DEG2RAD;
    float p =  pitch_deg  * KEPLER_FUSION_DEG2RAD;
    float r =  roll_deg   * KEPLER_FUSION_DEG2RAD;

    float cy = cosf(y), sy = sinf(y);
    float cp = cosf(p), sp = sinf(p);
    float cr = cosf(r), sr = sinf(r);

    /* R = Rz(y) * Rx(p) * Ry(r) */
    float R[3][3] = {
        { cy * cr - sy * sp * sr, -sy * cp, cy * sr + sy * sp * cr },
        { sy * cr + cy * sp * sr,  cy * cp, sy * sr - cy * sp * cr },
        { -cp * sr,                sp,      cp * cr }
    };
    /* vb = R^T * vw */
    vb[0] = R[0][0] * vw[0] + R[1][0] * vw[1] + R[2][0] * vw[2];
    vb[1] = R[0][1] * vw[0] + R[1][1] * vw[1] + R[2][1] * vw[2];
    vb[2] = R[0][2] * vw[0] + R[1][2] * vw[1] + R[2][2] * vw[2];
}

int main(void)
{
    /* 1. Reset & origin check */
    kepler_fusion_t kf;
    kepler_fusion_input_t init_in = {
        .ax = 0.0f, .ay = 0.0f, .az = 1.0f,
        .gx = 0.3f, .gy = -0.2f, .gz = 0.4f,
        .mag_x = 0.0f, .mag_y = 22.0f, .mag_z = -42.0f,
        .dt_s = 0.02f, .imu_ok = true, .mag_ok = true, .reset_path = true
    };
    kepler_fusion_reset(&kf, &init_in);
    assert(kf.initialized);
    assert(kf.home_pose_valid);
    assert(fabsf(kf.home_dist_m) < 1e-5f);
    assert(angle_diff_deg(kf.yaw_deg, 0.0f) < 1.0f);

    /* 2. Tilted in-place rotation drift benchmark (Baseline 2D vs 6-DoF Mahony)
     * Simulate realistic live 10 Hz cadence (dt=0.10 s): device starts level,
     * tilts to pitch=+22 deg, roll=-16 deg over 2 s, then yaws slowly (5 deg/s,
     * 0.00 m true translation) for 8 s with 0.4 deg/s gyro bias + accel noise. */
    baseline_2d_t b2 = {0};
    kepler_fusion_reset(&kf, &init_in);
    baseline_2d_step(&b2, &init_in, 0.0f);

    const float gw[3] = { 0.0f, 0.0f, 1.0f };
    const float mw[3] = { 0.0f, 22.0f, -42.0f }; /* Earth field: North=22 uT, Down=-42 uT */
    float dt_bench = 0.10f;
    for (int step = 0; step < 100; step++) {
        float t_end = (float)(step + 1) * dt_bench;
        float t_mid = ((float)step + 0.5f) * dt_bench;
        float pitch = (t_end < 2.0f) ? (22.0f * (t_end / 2.0f)) : 22.0f;
        float roll  = (t_end < 2.0f) ? (-16.0f * (t_end / 2.0f)) : -16.0f;
        float yaw   = (t_end < 2.0f) ? 0.0f : kf_wrap_360(5.0f * (t_end - 2.0f));
        float pitch_m = (t_mid < 2.0f) ? (22.0f * (t_mid / 2.0f)) : 22.0f;
        float roll_m  = (t_mid < 2.0f) ? (-16.0f * (t_mid / 2.0f)) : -16.0f;
        float yaw_m   = (t_mid < 2.0f) ? 0.0f : kf_wrap_360(5.0f * (t_mid - 2.0f));
        float dp = (t_mid < 2.0f) ? (22.0f / 2.0f) : 0.0f;
        float dr = (t_mid < 2.0f) ? (-16.0f / 2.0f) : 0.0f;
        float wz_w = (t_mid < 2.0f) ? 0.0f : -5.0f;

        /* Exact body angular rate for R = Rz(-yaw) * Rx(pitch) * Ry(roll):
         * omega_b = Ry(roll)^T * [dp, 0, 0]^T + [0, dr, 0]^T + R^T * [0, 0, wz_w]^T */
        float rr = roll_m * KEPLER_FUSION_DEG2RAD;
        float gx_true = cosf(rr) * dp;
        float gy_true = dr;
        float gz_true = sinf(rr) * dp;

        float ab[3], mb[3], gb[3];
        const float omega_w[3] = { 0.0f, 0.0f, wz_w };
        euler_world_to_body(yaw, pitch, roll, gw, ab);
        euler_world_to_body(yaw, pitch, roll, mw, mb);
        euler_world_to_body(yaw_m, pitch_m, roll_m, omega_w, gb);

        float n1 = 0.008f * sinf((float)step * 0.7f);
        float n2 = 0.008f * cosf((float)step * 1.1f);
        kepler_fusion_input_t in = {
            .ax = ab[0] + n1, .ay = ab[1] + n2, .az = ab[2],
            .gx = gb[0] + gx_true + 0.4f, .gy = gb[1] + gy_true - 0.3f, .gz = gb[2] + gz_true + 0.35f,
            .mag_x = mb[0], .mag_y = mb[1], .mag_z = mb[2],
            .dt_s = dt_bench, .imu_ok = true, .mag_ok = true, .reset_path = false
        };
        kepler_fusion_step(&kf, &in);
        float h2d = atan2f(mb[0], mb[1]) * KEPLER_FUSION_RAD2DEG;
        baseline_2d_step(&b2, &in, h2d);
    }
    float base_tilt_drift_m = hypotf(b2.px, b2.py);
    float imp_tilt_drift_m  = hypotf(kf.px, kf.py);
    printf("BENCHMARK_TILT_DRIFT: baseline_2d=%.3fm improved_6dof=%.3fm (pitch=%.1f roll=%.1f)\n",
           base_tilt_drift_m, imp_tilt_drift_m, kf.pitch_deg, kf.roll_deg);
    fflush(stdout);
    assert(base_tilt_drift_m > 2.0f);
    assert(imp_tilt_drift_m < 0.25f);
    assert(fabsf(kf.pitch_deg - 22.0f) < 2.5f);
    assert(fabsf(kf.roll_deg  - (-16.0f)) < 2.5f);

    float dt = 0.02f;

    /* 3. Tilted magnetometer heading benchmark (pitch=+25 deg, roll=-20 deg, yaw sweeps 0..300 deg) */
    kepler_fusion_input_t tilt_init = init_in;
    float ab0[3], mb0[3];
    euler_world_to_body(0.0f, 25.0f, -20.0f, gw, ab0);
    euler_world_to_body(0.0f, 25.0f, -20.0f, mw, mb0);
    tilt_init.ax = ab0[0]; tilt_init.ay = ab0[1]; tilt_init.az = ab0[2];
    tilt_init.mag_x = mb0[0]; tilt_init.mag_y = mb0[1]; tilt_init.mag_z = mb0[2];
    kepler_fusion_reset(&kf, &tilt_init);

    float max_base_hdg_err = 0.0f, max_imp_hdg_err = 0.0f;
    float yaw_rate_cw = 30.0f; /* deg/s CW around world Z */
    for (int step = 0; step < 500; step++) {
        float t = (float)step * dt;
        float yaw_true = kf_wrap_360(yaw_rate_cw * t);
        float ab[3], mb[3], gb[3];
        const float omega_w[3] = { 0.0f, 0.0f, -yaw_rate_cw };
        euler_world_to_body(yaw_true, 25.0f, -20.0f, gw, ab);
        euler_world_to_body(yaw_true, 25.0f, -20.0f, mw, mb);
        euler_world_to_body(yaw_true, 25.0f, -20.0f, omega_w, gb);

        kepler_fusion_input_t in = {
            .ax = ab[0], .ay = ab[1], .az = ab[2],
            .gx = gb[0], .gy = gb[1], .gz = gb[2],
            .mag_x = mb[0], .mag_y = mb[1], .mag_z = mb[2],
            .dt_s = dt, .imu_ok = true, .mag_ok = true, .reset_path = false
        };
        kepler_fusion_step(&kf, &in);
        float raw_2d_hdg = kf_wrap_360(atan2f(mb[0], mb[1]) * KEPLER_FUSION_RAD2DEG);
        float be = angle_diff_deg(raw_2d_hdg, yaw_true);
        float ie = angle_diff_deg(kf.yaw_deg, yaw_true);
        if (be > max_base_hdg_err) max_base_hdg_err = be;
        if (ie > max_imp_hdg_err)  max_imp_hdg_err = ie;
    }
    printf("BENCHMARK_TILT_HEADING: baseline_2d_max_err=%.1fdeg improved_6dof_max_err=%.1fdeg\n",
           max_base_hdg_err, max_imp_hdg_err);
    assert(max_base_hdg_err > 25.0f);
    assert(max_imp_hdg_err < 5.0f);

    /* 4. Magnetic disturbance rejection (240 uT iron spike for 2s while stationary at yaw=90 deg) */
    euler_world_to_body(90.0f, 0.0f, 0.0f, gw, ab0);
    euler_world_to_body(90.0f, 0.0f, 0.0f, mw, mb0);
    tilt_init.ax = ab0[0]; tilt_init.ay = ab0[1]; tilt_init.az = ab0[2];
    tilt_init.mag_x = mb0[0]; tilt_init.mag_y = mb0[1]; tilt_init.mag_z = mb0[2];
    kepler_fusion_reset(&kf, &tilt_init);
    for (int step = 0; step < 100; step++) {
        kepler_fusion_input_t in = {
            .ax = ab0[0], .ay = ab0[1], .az = ab0[2],
            .gx = 0.0f, .gy = 0.0f, .gz = 0.0f,
            .mag_x = 220.0f, .mag_y = -90.0f, .mag_z = 50.0f,
            .dt_s = dt, .imu_ok = true, .mag_ok = true, .reset_path = false
        };
        kepler_fusion_step(&kf, &in);
        assert(kf.mag_disturbed);
    }
    assert(angle_diff_deg(kf.yaw_deg, 90.0f) < 2.0f);

    /* 5. Walk North then East -> verify return-home vector points South-West (~225 deg) */
    kepler_fusion_reset(&kf, &init_in);
    /* Leg 1: Two walking strides North (+Y), then brief ZUPT stop */
    for (int step = 0; step < 120; step++) {
        int ph = step % 50;
        float ay_lin = (step >= 100) ? 0.0f : (ph < 25) ? 0.28f : -0.20f;
        kepler_fusion_input_t in = {
            .ax = 0.0f, .ay = ay_lin, .az = 1.0f,
            .gx = 0.0f, .gy = 0.0f, .gz = 0.0f,
            .mag_x = 0.0f, .mag_y = 22.0f, .mag_z = -42.0f,
            .dt_s = dt, .imu_ok = true, .mag_ok = true, .reset_path = false
        };
        kepler_fusion_step(&kf, &in);
    }
    /* Turn 90 deg CW (East) over 1s */
    for (int step = 0; step < 50; step++) {
        float t = (float)(step + 1) * dt;
        float yaw_true = 90.0f * (t / 1.0f);
        float mb[3];
        euler_world_to_body(yaw_true, 0.0f, 0.0f, mw, mb);
        kepler_fusion_input_t in = {
            .ax = 0.0f, .ay = 0.0f, .az = 1.0f,
            .gx = 0.0f, .gy = 0.0f, .gz = -90.0f,
            .mag_x = mb[0], .mag_y = mb[1], .mag_z = mb[2],
            .dt_s = dt, .imu_ok = true, .mag_ok = true, .reset_path = false
        };
        kepler_fusion_step(&kf, &in);
    }
    /* Leg 2: Two walking strides forward (now East +X), then brief ZUPT stop */
    for (int step = 0; step < 120; step++) {
        int ph = step % 50;
        float ay_lin = (step >= 100) ? 0.0f : (ph < 25) ? 0.28f : -0.20f;
        float mb[3];
        euler_world_to_body(90.0f, 0.0f, 0.0f, mw, mb);
        kepler_fusion_input_t in = {
            .ax = 0.0f, .ay = ay_lin, .az = 1.0f,
            .gx = 0.0f, .gy = 0.0f, .gz = 0.0f,
            .mag_x = mb[0], .mag_y = mb[1], .mag_z = mb[2],
            .dt_s = dt, .imu_ok = true, .mag_ok = true, .reset_path = false
        };
        kepler_fusion_step(&kf, &in);
    }
    printf("RETURN_HOME_CHECK: pos=(%.2f, %.2f)m home_dist=%.2fm home_bearing=%.1fdeg valid=%d\n",
           kf.px, kf.py, kf.home_dist_m, kf.home_bearing_deg, (int)kf.home_pose_valid);
    fflush(stdout);
    assert(kf.home_pose_valid);
    assert(kf.px > 0.8f && kf.py > 0.8f);
    assert(kf.home_dist_m > 1.2f);
    assert(angle_diff_deg(kf.home_bearing_deg, 225.0f) < 12.0f);

    printf("ALL SENSOR FUSION TESTS PASSED\n");
    return 0;
}
