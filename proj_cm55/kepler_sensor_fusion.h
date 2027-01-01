#ifndef KEPLER_SENSOR_FUSION_H
#define KEPLER_SENSOR_FUSION_H

#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#define KEPLER_FUSION_DEG2RAD (0.017453292519943295f)
#define KEPLER_FUSION_RAD2DEG (57.29577951308232f)
#define KEPLER_FUSION_G_MPS2  (9.80665f)

/* BMI270 supplies a count, not a direction or stride.  Zero disables the
 * optional step-distance anchor until a measured metres/step value is set. */
#ifndef KEPLER_STEP_STRIDE_M
#define KEPLER_STEP_STRIDE_M (0.0f)
#endif
#define KEPLER_STEP_MAX_DELTA (1024U)
#define KEPLER_STEP_MIN_STRIDE_M (0.05f)
#define KEPLER_STEP_MAX_STRIDE_M (1.50f)
#define KEPLER_FUSION_DAMP_RATE (0.65f)
#define KEPLER_DIR_MIN_NET_M       (0.02f)
#define KEPLER_DIR_MIN_PATH_M      (0.02f)
#define KEPLER_DIR_MIN_COHERENCE   (0.22f)

typedef struct {
    float ax, ay, az;       /* BMI270 accel in g */
    float gx, gy, gz;       /* BMI270 gyro in deg/s */
    float mag_x, mag_y, mag_z; /* BMM350 mag in uT */
    float dt_s;             /* sample period in seconds */
    bool  imu_ok;
    bool  mag_ok;
    bool  reset_path;
    uint32_t step_count;    /* Raw BMI270 BMI2_STEP_COUNTER output */
    bool  step_ok;          /* False invalidates the counter baseline */
    float step_stride_m;    /* Measured metres/step; 0 disables anchoring */
} kepler_fusion_input_t;

typedef enum {
    KEPLER_DIR_UNKNOWN = 0,
    KEPLER_DIR_FORWARD,
    KEPLER_DIR_BACKWARD,
    KEPLER_DIR_LEFT,
    KEPLER_DIR_RIGHT
} kepler_direction_t;

typedef struct {
    float qw, qx, qy, qz;   /* Body-to-World (ENU: X=East, Y=North, Z=Up) */
    float gbx, gby, gbz;    /* Estimated gyro bias (deg/s) */
    float abx, aby, abz;    /* Residual body accel bias (g) */
    float last_ax, last_ay, last_az, stable_s;
    bool braking;
    float motion_s; /* Time since last zero-velocity update */
    float heading_age_s; /* Seconds since accepted magnetic reference */
    float vx, vy;           /* World-frame horizontal velocity (m/s) */
    float px, py;           /* World-frame horizontal position (m) */
    float yaw_deg;          /* Heading clockwise from North [0, 360) */
    float pitch_deg;        /* Pitch (deg) */
    float roll_deg;         /* Roll (deg) */
    float path_dist_m;      /* Accumulated path distance (m) */
    kepler_direction_t direction; /* Validated dominant direction of the last motion segment */
    float direction_x, direction_y; /* Unit ENU net-displacement vector, if valid */
    float direction_confidence;     /* Net displacement / scalar path length */
    bool  direction_valid;
    float home_dist_m;      /* Euclidean distance back to origin (m) */
    float home_bearing_deg; /* Bearing back to origin [0, 360) deg */
    float mag_ref_ut;       /* Adaptive undisturbed Earth mag magnitude (uT) */
    float zupt_time_s;      /* Continuous stationary duration (s) */
    bool  initialized;
    bool  stationary;
    bool  mag_disturbed;
    bool  mag_ref_init;
    bool  heading_valid;
    bool  home_pose_valid;
    uint32_t last_step_count;
    uint32_t step_delta;    /* Accepted count delta for this sample */
    float step_distance_m;  /* Calibrated unsigned step distance, diagnostic */
    float step_stride_m;
    float step_anchor_px, step_anchor_py, step_anchor_path;
    uint32_t step_pending;  /* Accepted steps in the current motion segment */
    bool  step_init;
    bool  step_anchor_valid;
    bool  step_segment_active;
    bool  step_reset;       /* Counter discontinuity; no delta was accepted */
    bool  step_corrected;   /* Anchor changed pose; publish the final map point */
    bool  path_stop;        /* Motion-to-stop transition; publish the final map point */
} kepler_fusion_t;

static inline float kf_clampf(float v, float lo, float hi)
{
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

/* Exact zero-order-hold update for v' = a - w*v over one sample.
 * The same solution is integrated once more to obtain displacement, avoiding
 * the trapezoidal error when exponential damping is active.  w=0 is the
 * constant-acceleration limit; a short series avoids cancellation near zero. */
static inline void kf_zoh_axis_step(float v, float a, float w, float dt,
                                    float *next_v, float *displacement)
{
    if (w > 1e-6f) {
        float x = w * dt;
        float decay = expf(-x);
        if (fabsf(x) < 1e-3f) {
            float x2 = x * x;
            float x3 = x2 * x;
            float gain = dt * (1.0f - 0.5f * x + x2 / 6.0f - x3 / 24.0f);
            *next_v = v * decay + a * gain;
            *displacement = v * gain + a * dt * dt *
                            (0.5f - x / 6.0f + x2 / 24.0f - x3 / 120.0f);
        } else {
            float gain = (1.0f - decay) / w;
            *next_v = v * decay + a * gain;
            *displacement = v * gain + a * (dt - gain) / w;
        }
    } else {
        *next_v = v + a * dt;
        *displacement = v * dt + 0.5f * a * dt * dt;
    }
}

static inline float kf_wrap_360(float deg)
{
    float d = fmodf(deg, 360.0f);
    if (d < 0.0f) d += 360.0f;
    if (d >= 360.0f) d -= 360.0f;
    return d;
}

static inline void kf_quat_normalize(kepler_fusion_t *kf)
{
    float n = sqrtf(kf->qw * kf->qw + kf->qx * kf->qx +
                    kf->qy * kf->qy + kf->qz * kf->qz);
    if (!isfinite(n) || n < 1e-6f) {
        kf->qw = 1.0f; kf->qx = 0.0f; kf->qy = 0.0f; kf->qz = 0.0f;
        return;
    }
    float inv = 1.0f / n;
    kf->qw *= inv;
    kf->qx *= inv;
    kf->qy *= inv;
    kf->qz *= inv;
}

static inline void kf_rot_matrix(const kepler_fusion_t *kf, float r[3][3])
{
    float w = kf->qw, x = kf->qx, y = kf->qy, z = kf->qz;
    r[0][0] = 1.0f - 2.0f * (y * y + z * z);
    r[0][1] = 2.0f * (x * y - w * z);
    r[0][2] = 2.0f * (x * z + w * y);
    r[1][0] = 2.0f * (x * y + w * z);
    r[1][1] = 1.0f - 2.0f * (x * x + z * z);
    r[1][2] = 2.0f * (y * z - w * x);
    r[2][0] = 2.0f * (x * z - w * y);
    r[2][1] = 2.0f * (y * z + w * x);
    r[2][2] = 1.0f - 2.0f * (x * x + y * y);
}

/* Body +X is right, +Y is forward, and +Z is up.  Use the final
 * body-to-ENU attitude directly; this estimator derives yaw_deg from that
 * same attitude, so a second compass-yaw rotation would be incorrect. */
static inline void kf_body_linear_to_enu(const float r[3][3],
                                         float bx, float by, float bz,
                                         float *east, float *north)
{
    *east  = (r[0][0] * bx + r[0][1] * by + r[0][2] * bz) *
             KEPLER_FUSION_G_MPS2;
    *north = (r[1][0] * bx + r[1][1] * by + r[1][2] * bz) *
             KEPLER_FUSION_G_MPS2;
}

static inline void kf_update_euler_and_home(kepler_fusion_t *kf, const float r[3][3])
{
    /* World-frame projection of body +Y (forward) -> (r01, r11, r21) */
    float hor = hypotf(r[0][1], r[1][1]);
    if (hor > 0.1f) {
        kf->yaw_deg = kf_wrap_360(atan2f(r[0][1], r[1][1]) * KEPLER_FUSION_RAD2DEG);
    }
    /* Body gravity reaction vector g_b = (r20, r21, r22) for Rz(-yaw)*Rx(pitch)*Ry(roll) */
    kf->pitch_deg = asinf(kf_clampf(r[2][1], -1.0f, 1.0f)) * KEPLER_FUSION_RAD2DEG;
    kf->roll_deg  = atan2f(-r[2][0], r[2][2]) * KEPLER_FUSION_RAD2DEG;

    kf->home_dist_m = hypotf(kf->px, kf->py);
    if (kf->home_dist_m < 0.05f) {
        kf->home_bearing_deg = 0.0f;
    } else {
        kf->home_bearing_deg = kf_wrap_360(atan2f(-kf->px, -kf->py) * KEPLER_FUSION_RAD2DEG);
    }
    kf->home_pose_valid = (kf->initialized && kf->heading_valid && hor > 0.1f);
}

/* Zero means calibration is disabled.  A positive value is accepted only as
 * an explicit measured stride in the physical human-step range; never invent
 * a provisional stride to enable distance output. */
static inline float kf_valid_stride_value(float stride)
{
    if (!isfinite(stride) || stride <= KEPLER_STEP_MIN_STRIDE_M ||
        stride >= KEPLER_STEP_MAX_STRIDE_M) return 0.0f;
    return stride;
}

static inline float kf_valid_step_stride(const kepler_fusion_input_t *in)
{
    return in ? kf_valid_stride_value(in->step_stride_m) : 0.0f;
}

static inline void kf_direction_reset(kepler_fusion_t *kf)
{
    kf->direction = KEPLER_DIR_UNKNOWN;
    kf->direction_x = 0.0f;
    kf->direction_y = 0.0f;
    kf->direction_confidence = 0.0f;
    kf->direction_valid = false;
}

/* Classify a rest-to-rest segment from its signed ENU displacement, never from
 * the board heading alone.  The scalar path is the sum of integrated chord
 * lengths; net/path therefore rejects out-and-back and low-coherence shake. */
static inline void kf_direction_update(kepler_fusion_t *kf)
{
    if (kf->step_reset) {
        kf_direction_reset(kf);
        return;
    }
    if (!kf->stationary) {
        /* A new motion segment starts after the previous stop. */
        if (!kf->step_segment_active) kf_direction_reset(kf);
        return;
    }
    if (!kf->step_segment_active) return;
    if (kf->step_init && kf_valid_stride_value(kf->step_stride_m) > 0.0f &&
        !kf->step_anchor_valid) {
        /* A counter reset/calibration change invalidates this whole segment. */
        kf_direction_reset(kf);
        return;
    }

    float dx = kf->px - kf->step_anchor_px;
    float dy = kf->py - kf->step_anchor_py;
    float path = kf->path_dist_m - kf->step_anchor_path;
    float net = hypotf(dx, dy);
    if (!isfinite(dx) || !isfinite(dy) || !isfinite(path) || !isfinite(net) ||
        path <= 0.0f) {
        kf_direction_reset(kf);
        return;
    }
    float coherence = net / path;
    kf->direction = KEPLER_DIR_UNKNOWN;
    kf->direction_x = 0.0f;
    kf->direction_y = 0.0f;
    kf->direction_valid = false;
    kf->direction_confidence = isfinite(coherence) ? kf_clampf(coherence, 0.0f, 1.0f) : 0.0f;
    if (net < KEPLER_DIR_MIN_NET_M || path < KEPLER_DIR_MIN_PATH_M ||
        coherence < KEPLER_DIR_MIN_COHERENCE) {
        return;
    }

    /* Use the current attitude, not a stale cached yaw value.  Body +Y is
     * forward and body +X is right; yaw is clockwise from world +Y/North. */
    float r[3][3];
    kf_rot_matrix(kf, r);
    float yaw = (hypotf(r[0][1], r[1][1]) > 0.1f) ?
                atan2f(r[0][1], r[1][1]) : kf->yaw_deg * KEPLER_FUSION_DEG2RAD;
    float sy = sinf(yaw), cy = cosf(yaw);
    float fwd = dx * sy + dy * cy;
    float rgt = dx * cy - dy * sy;
    if (!isfinite(fwd) || !isfinite(rgt)) {
        kf_direction_reset(kf);
        return;
    }

    kf->direction_x = dx / net;
    kf->direction_y = dy / net;
    if (fabsf(fwd) >= fabsf(rgt)) {
        kf->direction = (fwd >= 0.0f) ? KEPLER_DIR_FORWARD : KEPLER_DIR_BACKWARD;
    } else {
        kf->direction = (rgt >= 0.0f) ? KEPLER_DIR_RIGHT : KEPLER_DIR_LEFT;
    }
    kf->direction_valid = true;
}

static inline void kf_step_anchor_rebase(kepler_fusion_t *kf)
{
    kf->step_anchor_px = kf->px;
    kf->step_anchor_py = kf->py;
    kf->step_anchor_path = kf->path_dist_m;
    kf->step_anchor_valid = kf->step_init &&
                            kf_valid_stride_value(kf->step_stride_m) > 0.0f;
}

static inline void kf_step_counter_init(kepler_fusion_t *kf, const kepler_fusion_input_t *in)
{
    kf->step_delta = 0U;
    kf->step_pending = 0U;
    kf->step_segment_active = false;
    kf->step_reset = false;
    kf->step_stride_m = kf_valid_step_stride(in);
    kf->step_init = (in != NULL) && in->step_ok;
    if (kf->step_init) kf->last_step_count = in->step_count;
    kf->step_anchor_valid = false;
    kf_step_anchor_rebase(kf);
}

static inline void kf_step_counter_sample(kepler_fusion_t *kf, const kepler_fusion_input_t *in)
{
    float stride = kf_valid_step_stride(in);
    kf->step_delta = 0U;
    kf->step_reset = false;

    if (!in->step_ok) {
        /* Do not accumulate a jump across an invalid/stale counter sample. */
        kf->step_init = false;
        kf->step_anchor_valid = false;
        kf->step_pending = 0U;
        kf->step_stride_m = stride;
        return;
    }
    if (!kf->step_init || stride != kf->step_stride_m) {
        /* First sample, or a calibration change: establish a new baseline. */
        kf->last_step_count = in->step_count;
        kf->step_init = true;
        kf->step_stride_m = stride;
        kf->step_anchor_valid = false;
        kf->step_pending = 0U;
        return;
    }
    kf->step_stride_m = stride;

    uint32_t current = in->step_count;
    uint32_t last = kf->last_step_count;
    uint32_t delta = 0U;
    bool discontinuity = false;
    if (current >= last) {
        delta = current - last;
        if (delta > KEPLER_STEP_MAX_DELTA) discontinuity = true;
    } else {
        /* A small decrease near UINT32_MAX is a wrap.  A decrease elsewhere
         * is a reset/rebase and must never become a huge positive distance. */
        uint64_t wrapped = (uint64_t)UINT32_MAX - (uint64_t)last +
                           (uint64_t)current + 1ULL;
        if (wrapped <= (uint64_t)KEPLER_STEP_MAX_DELTA) delta = (uint32_t)wrapped;
        else discontinuity = true;
    }
    kf->last_step_count = current;
    if (discontinuity) {
        kf->step_reset = true;
        kf->step_anchor_valid = false;
        kf->step_pending = 0U;
        kf_direction_reset(kf);
        return;
    }

    kf->step_delta = delta;
    if (delta != 0U && stride > 0.0f) {
        if (delta > UINT32_MAX - kf->step_pending) {
            /* Overflow invalidates this segment's anchor; never wrap to a
             * plausible but false step count. */
            kf->step_pending = 0U;
            kf->step_anchor_valid = false;
        } else {
            kf->step_pending += delta;
        }
        float ds = (float)delta * stride;
        float next = kf->step_distance_m + ds;
        if (isfinite(ds) && isfinite(next)) kf->step_distance_m = next;
    }
}

static inline void kf_step_anchor_update(kepler_fusion_t *kf)
{
    /* Direction is independent of stride calibration: classify the inertial
     * segment before any calibration-only early return. */
    kf_direction_update(kf);

    if (!kf->step_init || kf_valid_stride_value(kf->step_stride_m) <= 0.0f) {
        kf->step_anchor_valid = false;
        kf->step_pending = 0U;
        if (kf->stationary) {
            kf->step_segment_active = false;
            kf_step_anchor_rebase(kf);
        } else if (!kf->step_segment_active) {
            /* No calibrated measurement for this segment; do not correct it. */
            kf->step_segment_active = true;
            kf->step_anchor_px = kf->px;
            kf->step_anchor_py = kf->py;
            kf->step_anchor_path = kf->path_dist_m;
        }
        return;
    }

    if (kf->step_reset || !kf->step_anchor_valid) {
        if (kf->stationary) {
            /* A discontinuity invalidates the whole current segment. */
            kf->step_segment_active = false;
            kf->step_pending = 0U;
            kf_step_anchor_rebase(kf);
        } else if (!kf->step_segment_active) {
            kf->step_segment_active = true;
            kf->step_anchor_px = kf->px;
            kf->step_anchor_py = kf->py;
            kf->step_anchor_path = kf->path_dist_m;
            kf->step_anchor_valid = false;
            kf->step_pending = 0U;
        }
        return;
    }

    if (kf->stationary) {
        if (kf->step_segment_active && kf->step_pending != 0U && kf->direction_valid) {
            float ins_ds = kf->path_dist_m - kf->step_anchor_path;
            float measured_ds = (float)kf->step_pending * kf->step_stride_m;
            if (isfinite(ins_ds) && isfinite(measured_ds) &&
                ins_ds >= 0.02f && measured_ds > 0.0f) {
                float scale = measured_ds / ins_ds;
                /* Correct the complete rest-to-rest segment, including the
                 * braking tail after the last hardware step event. */
                if (isfinite(scale) && scale >= 0.05f && scale <= 20.0f) {
                    kf->px = kf->step_anchor_px + (kf->px - kf->step_anchor_px) * scale;
                    kf->py = kf->step_anchor_py + (kf->py - kf->step_anchor_py) * scale;
                    kf->path_dist_m = kf->step_anchor_path + measured_ds;
                    kf->step_corrected = true;
                }
            }
        }
        kf->step_segment_active = false;
        kf->step_pending = 0U;
        kf_step_anchor_rebase(kf);
        return;
    }

    if (!kf->step_segment_active) {
        /* The anchor was rebased at the previous stop.  Steps accepted on
         * this transition sample remain pending for this new segment. */
        kf->step_segment_active = true;
    }
}

static inline void kepler_fusion_reset(kepler_fusion_t *kf, const kepler_fusion_input_t *in)
{
    memset(kf, 0, sizeof(*kf));
    kf->qw = 1.0f;

    if (in && in->imu_ok &&
        isfinite(in->ax) && isfinite(in->ay) && isfinite(in->az)) {
        float an = sqrtf(in->ax * in->ax + in->ay * in->ay + in->az * in->az);
        if (an > 0.5f && an < 1.8f) {
            /* Align initial body gravity vector to world +Z = (0, 0, 1) */
            float ux = in->ax / an;
            float uy = in->ay / an;
            float uz = in->az / an;
            /* Quaternion rotating u_b -> (0, 0, 1): axis = u_b x (0,0,1) = (uy, -ux, 0) */
            float dot = kf_clampf(uz, -1.0f, 1.0f);
            if (dot < -0.999f) {
                kf->qw = 0.0f; kf->qx = 1.0f; kf->qy = 0.0f; kf->qz = 0.0f;
            } else {
                float s = sqrtf((1.0f + dot) * 2.0f);
                kf->qw = 0.5f * s;
                kf->qx = uy / s;
                kf->qy = -ux / s;
                kf->qz = 0.0f;
                kf_quat_normalize(kf);
            }
        }
    }

    if (in && in->mag_ok &&
        isfinite(in->mag_x) && isfinite(in->mag_y) && isfinite(in->mag_z)) {
        float mn = sqrtf(in->mag_x * in->mag_x + in->mag_y * in->mag_y + in->mag_z * in->mag_z);
        if (mn >= 18.0f && mn <= 90.0f) {
            kf->mag_ref_ut = mn;
            kf->mag_ref_init = true;
            float r[3][3];
            kf_rot_matrix(kf, r);
            float mwx = r[0][0] * in->mag_x + r[0][1] * in->mag_y + r[0][2] * in->mag_z;
            float mwy = r[1][0] * in->mag_x + r[1][1] * in->mag_y + r[1][2] * in->mag_z;
            if (hypotf(mwx, mwy) > 2.0f) {
                /* Rotate around world Z by +yaw_err to align horizontal mag to +Y_w */
                float yaw_cw = -atan2f(mwx, mwy);
                float half = -0.5f * yaw_cw;
                float cz = cosf(half), sz = sinf(half);
                float nw = cz * kf->qw - sz * kf->qz;
                float nx = cz * kf->qx - sz * kf->qy;
                float ny = cz * kf->qy + sz * kf->qx;
                float nz = cz * kf->qz + sz * kf->qw;
                kf->qw = nw; kf->qx = nx; kf->qy = ny; kf->qz = nz;
                kf_quat_normalize(kf);
                kf->heading_valid = true;
            }
        }
    }

    kf->initialized = (in != NULL) && in->imu_ok;
    float r[3][3];
    kf_rot_matrix(kf, r);
    kf_update_euler_and_home(kf, r);
    kf_step_counter_init(kf, in);
}

static inline void kepler_fusion_step(kepler_fusion_t *kf, const kepler_fusion_input_t *in)
{
    if (!kf || !in) return;
    kf->step_corrected = false;
    kf->path_stop = false;

    if (!in->imu_ok || !isfinite(in->dt_s) || in->dt_s <= 0.0f || in->dt_s > 0.20f ||
        !isfinite(in->ax) || !isfinite(in->ay) || !isfinite(in->az) ||
        !isfinite(in->gx) || !isfinite(in->gy) || !isfinite(in->gz)) {
        kf->vx = kf->vy = kf->zupt_time_s = kf->motion_s = 0.0f;
        kf->stable_s = 0; kf->braking = false;
        kf->home_pose_valid = kf->heading_valid = kf->stationary = false;
        kf->step_init = false;
        kf->step_anchor_valid = false;
        kf->step_pending = 0U;
        kf->step_segment_active = false;
        kf->step_delta = 0U;
        kf->step_reset = false;
        kf_direction_reset(kf);
        return;
    }
    if (in->reset_path || !kf->initialized) {
        kepler_fusion_reset(kf, in);
        return;
    }

    bool was_stationary = kf->stationary;
    kf_step_counter_sample(kf, in);
    float dt = in->dt_s;
    float gx_c = in->gx - kf->gbx;
    float gy_c = in->gy - kf->gby;
    float gz_c = in->gz - kf->gbz;
    float g_norm = sqrtf(gx_c * gx_c + gy_c * gy_c + gz_c * gz_c);
    float a_norm = sqrtf(in->ax * in->ax + in->ay * in->ay + in->az * in->az);

    /* 1. Predictor step: propagate attitude with bias-corrected gyro to t_{k+1} */
    {
        float wx = gx_c * KEPLER_FUSION_DEG2RAD;
        float wy = gy_c * KEPLER_FUSION_DEG2RAD;
        float wz = gz_c * KEPLER_FUSION_DEG2RAD;
        float w_mag = sqrtf(wx * wx + wy * wy + wz * wz);
        float half_theta = 0.5f * w_mag * dt;
        if (w_mag > 1e-6f && half_theta > 1e-7f) {
            if (half_theta > 1.5f) half_theta = 1.5f;
            float s = sinf(half_theta) / w_mag;
            float dqw = cosf(half_theta), dqx = wx * s, dqy = wy * s, dqz = wz * s;
            float qw = kf->qw, qx = kf->qx, qy = kf->qy, qz = kf->qz;
            kf->qw = qw * dqw - qx * dqx - qy * dqy - qz * dqz;
            kf->qx = qw * dqx + qx * dqw + qy * dqz - qz * dqy;
            kf->qy = qw * dqy - qx * dqz + qy * dqw + qz * dqx;
            kf->qz = qw * dqz + qx * dqy - qy * dqx + qz * dqw;
            kf_quat_normalize(kf);
        }
    }

    float r[3][3];
    kf_rot_matrix(kf, r);
    float gb_x = r[2][0], gb_y = r[2][1], gb_z = r[2][2];

    /* 2. Robust 6-DoF ZUPT stationary detection: prevents 1-2 m drift while resting
     * on a desk or held gently in hand. */
    float lin_dx = in->ax - gb_x - kf->abx;
    float lin_dy = in->ay - gb_y - kf->aby;
    float lin_dz = in->az - gb_z - kf->abz;
    float lin_norm = sqrtf(lin_dx * lin_dx + lin_dy * lin_dy + lin_dz * lin_dz);
    /* A constant speed segment also measures 1 g. Preserve its velocity
     * briefly until a braking pulse, then settle promptly. A second, raw
     * stability check recovers from stale tilt after samples were dropped. */
    float dax = in->ax-kf->last_ax, day = in->ay-kf->last_ay, daz = in->az-kf->last_az;
    kf->last_ax=in->ax; kf->last_ay=in->ay; kf->last_az=in->az;
    bool stable = fabsf(a_norm-1.0f)<0.055f && g_norm<2.0f &&
                  lin_norm<0.032f &&
                  dax*dax+day*day+daz*daz < 0.012f*0.012f;
    kf->stable_s = stable ? kf->stable_s+dt : 0.0f;
    bool quiet = fabsf(a_norm-1.0f)<0.045f && lin_norm<0.032f && g_norm<3.0f;
    kf->zupt_time_s = quiet ? kf->zupt_time_s+dt : 0.0f;
    float speed = hypotf(kf->vx,kf->vy);
    float stop_delay = (speed>0.16f && !kf->braking) ? 0.80f : 0.10f;
    kf->stationary = kf->zupt_time_s>=stop_delay || kf->stable_s>=0.85f;
    kf->path_stop = kf->stationary && !was_stationary;

    /* 3. Corrector step at t_{k+1}: Mahony accel tilt + integral gyro bias */
    float ex = 0.0f, ey = 0.0f, ez = 0.0f;
    float kp_acc = 0.0f;
    if (a_norm > 0.5f && a_norm < 1.8f) {
        float inv_a = 1.0f / a_norm;
        float ax_u = in->ax * inv_a;
        float ay_u = in->ay * inv_a;
        float az_u = in->az * inv_a;
        ex = ay_u * gb_z - az_u * gb_y;
        ey = az_u * gb_x - ax_u * gb_z;
        ez = ax_u * gb_y - ay_u * gb_x;
        float dev = fabsf(a_norm - 1.0f);
        if (kf->stationary) {
            kp_acc = 4.0f;
        } else if (kf->motion_s > 0.0f || lin_norm > 0.032f) {
            kp_acc = 0.0f;
        } else if (dev < 0.15f && lin_norm < 0.10f) {
            kp_acc = 0.8f;
        } else if (dev < 0.35f && lin_norm < 0.10f) {
            kp_acc = 0.12f;
        } else {
            kp_acc = 0.0f;
        }
    }

    /* 4. Tilt-compensated BMM350 magnetometer yaw correction with strict local
     * magnetic-interference rejection (laptop speakers, USB hubs, motors). */
    float wz_mag_w = 0.0f;
    kf->heading_age_s += dt;
    if (kf->heading_age_s > 0.5f) kf->heading_valid = false;
    kf->mag_disturbed = false;
    if (in->mag_ok && isfinite(in->mag_x) && isfinite(in->mag_y) && isfinite(in->mag_z)) {
        float mn = sqrtf(in->mag_x * in->mag_x + in->mag_y * in->mag_y + in->mag_z * in->mag_z);
        if (mn < 18.0f || mn > 90.0f) {
            kf->mag_disturbed = true;
        } else if (!kf->mag_ref_init) {
            kf->mag_ref_ut = mn;
            kf->mag_ref_init = true;
        } else if (fabsf(mn - kf->mag_ref_ut) > 9.0f) {
            kf->mag_disturbed = true;
        } else {
            float alpha_m = kf_clampf(dt * 0.03f, 0.001f, 0.01f);
            kf->mag_ref_ut += alpha_m * (mn - kf->mag_ref_ut);
        }

        if (!kf->mag_disturbed) {
            float mwx = r[0][0] * in->mag_x + r[0][1] * in->mag_y + r[0][2] * in->mag_z;
            float mwy = r[1][0] * in->mag_x + r[1][1] * in->mag_y + r[1][2] * in->mag_z;
            if (hypotf(mwx, mwy) > 2.0f) {
                float yaw_err = atan2f(mwx, mwy);
                /* Keep a straight stroke in one frame even beside local magnets. */
                float kp_mag = (kf->heading_valid && !kf->stationary) ? 0.08f : 1.8f;
                if (kf->heading_valid && fabsf(yaw_err) > 0.70f) {
                    kf->mag_disturbed = true;
                } else {
                    wz_mag_w = kp_mag * yaw_err;
                    if (fabsf(yaw_err) < 0.17f) {
                        kf->heading_age_s = 0.0f;
                        kf->heading_valid = true;
                    }
                }
            }
        }
    }

    /* 5. Mahony integral gyro-bias tracking (only during low-dynamics near 1g).
     * Linear acceleration must not be learned as gyro bias or gravity tilt. */
    if (a_norm > 0.5f && fabsf(a_norm - 1.0f) < 0.04f && g_norm < 15.0f &&
        lin_norm < 0.045f) {
        const float ki_acc_deg = 0.25f * KEPLER_FUSION_RAD2DEG;
        kf->gbx = kf_clampf(kf->gbx - ki_acc_deg * ex * dt, -12.0f, 12.0f);
        kf->gby = kf_clampf(kf->gby - ki_acc_deg * ey * dt, -12.0f, 12.0f);
        kf->gbz = kf_clampf(kf->gbz - ki_acc_deg * ez * dt, -12.0f, 12.0f);
    }

    /* 6. Apply accel + mag attitude correction */
    {
        float cx = kp_acc * ex + wz_mag_w * gb_x;
        float cy = kp_acc * ey + wz_mag_w * gb_y;
        float cz = kp_acc * ez + wz_mag_w * gb_z;
        float c_mag = sqrtf(cx * cx + cy * cy + cz * cz);
        float half_theta = 0.5f * c_mag * dt;
        if (c_mag > 1e-6f && half_theta > 1e-7f) {
            if (half_theta > 0.5f) half_theta = 0.5f;
            float s = sinf(half_theta) / c_mag;
            float dqw = cosf(half_theta), dqx = cx * s, dqy = cy * s, dqz = cz * s;
            float qw = kf->qw, qx = kf->qx, qy = kf->qy, qz = kf->qz;
            kf->qw = qw * dqw - qx * dqx - qy * dqy - qz * dqz;
            kf->qx = qw * dqx + qx * dqw + qy * dqz - qz * dqy;
            kf->qy = qw * dqy - qx * dqz + qy * dqw + qz * dqx;
            kf->qz = qw * dqz + qx * dqy - qy * dqx + qz * dqw;
            kf_quat_normalize(kf);
        }
    }

    kf_rot_matrix(kf, r);
    gb_x = r[2][0]; gb_y = r[2][1]; gb_z = r[2][2];

    /* 5. Adaptive bias estimation & gravity-compensated XY velocity/position */
    if (kf->stationary) {
        float alpha_gb = kf_clampf(dt / 1.5f, 0.01f, 0.15f);
        kf->gbx = kf_clampf(kf->gbx + alpha_gb * (in->gx - kf->gbx), -12.0f, 12.0f);
        kf->gby = kf_clampf(kf->gby + alpha_gb * (in->gy - kf->gby), -12.0f, 12.0f);
        kf->gbz = kf_clampf(kf->gbz + alpha_gb * (in->gz - kf->gbz), -12.0f, 12.0f);

        float alpha_ab = kf_clampf(dt / 1.2f, 0.01f, 0.15f);
        kf->abx = kf_clampf(kf->abx + alpha_ab * ((in->ax - gb_x) - kf->abx), -0.08f, 0.08f);
        kf->aby = kf_clampf(kf->aby + alpha_ab * ((in->ay - gb_y) - kf->aby), -0.08f, 0.08f);
        kf->abz = kf_clampf(kf->abz + alpha_ab * ((in->az - gb_z) - kf->abz), -0.08f, 0.08f);

        kf->vx = 0.0f;
        kf->vy = kf->motion_s = 0.0f;
        kf->braking = false;
    } else {
        /* Recompute gravity compensation with the corrected attitude so the
         * body linear vector and the rotation matrix use the same frame. */
        float lin_fx = in->ax - gb_x - kf->abx;
        float lin_fy = in->ay - gb_y - kf->aby;
        float lin_fz = in->az - gb_z - kf->abz;
        float aw_x, aw_y;
        kf_body_linear_to_enu(r, lin_fx, lin_fy, lin_fz, &aw_x, &aw_y);
        /* Keep the braking impulse symmetric. Quiet rotation alone must
         * not integrate tilt residuals. Bound prolonged unanchored coasting. */
        float old_x = kf->vx, old_y = kf->vy;
        if (quiet || hypotf(aw_x, aw_y) < (g_norm > 6.0f ? 0.45f : 0.15f)) {
            aw_x = aw_y = 0.0f;
        }
        if (speed > 0.12f && aw_x*old_x + aw_y*old_y < -0.30f*speed)
            kf->braking = true;
        /* A turn in place does not start a translation interval. */
        if (aw_x != 0 || aw_y != 0 || old_x != 0 || old_y != 0)
            kf->motion_s += dt;
        /* Bound free integration if neither a stop nor a new reference arrives. */
        bool coasting = (aw_x == 0.0f && aw_y == 0.0f);
        float damp_rate = (kf->motion_s > 1.2f && coasting) ?
                          KEPLER_FUSION_DAMP_RATE : 0.0f;
        if (kf->motion_s > 3.0f || (quiet && kf->braking)) {
            old_x = old_y = aw_x = aw_y = 0.0f;
        }
        float next_x, next_y, dx, dy;
        kf_zoh_axis_step(old_x, aw_x, damp_rate, dt, &next_x, &dx);
        kf_zoh_axis_step(old_y, aw_y, damp_rate, dt, &next_y, &dy);
        float spd = hypotf(next_x, next_y);
        if (spd > 2.2f) {
            float inv_s = 2.2f / spd;
            next_x *= inv_s;
            next_y *= inv_s;
            spd = 2.2f;
            /* Preserve the existing bounded-speed position behavior. */
            dx = (old_x + next_x) * (0.5f * dt);
            dy = (old_y + next_y) * (0.5f * dt);
        }
        kf->vx = next_x;
        kf->vy = next_y;
        if (spd >= 0.01f) {
            kf->px += dx;
            kf->py += dy;
            kf->path_dist_m += hypotf(dx, dy);
        }
    }

    kf_step_anchor_update(kf);
    kf_update_euler_and_home(kf, r);
}

#ifdef __cplusplus
}
#endif

#endif /* KEPLER_SENSOR_FUSION_H */
