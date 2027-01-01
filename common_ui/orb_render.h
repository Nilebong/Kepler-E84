#ifndef COMMON_UI_ORB_RENDER_H
#define COMMON_UI_ORB_RENDER_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#define ORB_RENDER_W 88U
#define ORB_RENDER_H 84U

typedef struct {
    uint8_t theme_id;
    uint8_t va_state;
    uint8_t pulse;
    int16_t ax_q8;
    int16_t ay_q8;
    uint8_t bands[11];
    uint32_t frame_tick;
    uint8_t warn_level; /* 0=NOMINAL, 1=CAUTION, 2=CRITICAL */
} orb_render_params_t;

static const int16_t orb_q15_sin91[91] = {
    0, 572, 1144, 1715, 2286, 2856, 3425, 3993, 4560, 5126,
    5690, 6252, 6813, 7371, 7927, 8481, 9032, 9580, 10126, 10668,
    11207, 11743, 12275, 12803, 13328, 13848, 14364, 14876, 15383, 15886,
    16383, 16876, 17364, 17846, 18323, 18794, 19260, 19720, 20173, 20621,
    21062, 21497, 21925, 22347, 22762, 23170, 23571, 23964, 24351, 24730,
    25101, 25465, 25821, 26169, 26509, 26841, 27165, 27481, 27788, 28087,
    28377, 28659, 28932, 29196, 29451, 29697, 29934, 30162, 30381, 30591,
    30791, 30982, 31163, 31335, 31498, 31650, 31794, 31927, 32051, 32165,
    32269, 32364, 32448, 32523, 32587, 32642, 32687, 32722, 32747, 32762,
    32767
};

static inline int32_t orb_q15_sin(int deg)
{
    deg %= 360;
    if (deg < 0) {
        deg += 360;
    }
    if (deg <= 90) {
        return (int32_t)orb_q15_sin91[deg];
    }
    if (deg <= 180) {
        return (int32_t)orb_q15_sin91[180 - deg];
    }
    if (deg <= 270) {
        return -(int32_t)orb_q15_sin91[deg - 180];
    }
    return -(int32_t)orb_q15_sin91[360 - deg];
}

static inline int32_t orb_q15_cos(int deg)
{
    return orb_q15_sin(deg + 90);
}

static inline void orb_add_heat(uint8_t *heat_buf, int x, int y, uint16_t val)
{
    if (x < 0 || y < 0 || x >= (int)ORB_RENDER_W || y >= (int)ORB_RENDER_H) {
        return;
    }
    int idx = y * (int)ORB_RENDER_W + x;
    uint16_t s = (uint16_t)heat_buf[idx] + val;
    heat_buf[idx] = (s > 255U) ? 255U : (uint8_t)s;
}

static inline uint16_t orb_palette_le(uint8_t heat, uint8_t theme_id)
{
    if (heat < 10U) {
        return 0x0000U;
    }
    if (theme_id == 2U) {
        if (heat < 55U)  return 0x3040U;
        if (heat < 115U) return 0x9180U;
        if (heat < 180U) return 0xFB80U;
        if (heat < 225U) return 0xFEE4U;
        return 0xFFF7U;
    }
    if (theme_id == 1U) {
        if (heat < 55U)  return 0x1806U;
        if (heat < 115U) return 0x4811U;
        if (heat < 180U) return 0x801FU;
        if (heat < 225U) return 0xBC7FU;
        return 0xF6FFU;
    }
    if (heat < 55U)  return 0x0140U;
    if (heat < 115U) return 0x0380U;
    if (heat < 180U) return 0x07E0U;
    if (heat < 225U) return 0x9FF4U;
    return 0xEFFFU;
}

static inline uint16_t orb_palette_warn_le(uint8_t heat, uint8_t theme_id, uint8_t warn_level)
{
    if (heat < 10U) {
        return 0x0000U;
    }
    if (warn_level >= 2U) {
        /* Crimson-magenta containment alert plasma */
        if (heat < 55U)  return 0x3004U;
        if (heat < 115U) return 0x900AU;
        if (heat < 180U) return 0xF80EU;
        if (heat < 225U) return 0xFBBFU;
        return 0xFFFFU;
    }
    if (warn_level == 1U) {
        /* Amber caution plasma */
        if (heat < 55U)  return 0x3060U;
        if (heat < 115U) return 0x9180U;
        if (heat < 180U) return 0xFD20U;
        if (heat < 225U) return 0xFEE8U;
        return 0xFFF7U;
    }
    return orb_palette_le(heat, theme_id);
}

static inline void orb_px_le(uint16_t *orb_fb, int x, int y, uint16_t col_le)
{
    if (x < 0 || y < 0 || x >= (int)ORB_RENDER_W || y >= (int)ORB_RENDER_H) {
        return;
    }
    orb_fb[y * (int)ORB_RENDER_W + x] = col_le;
}

static inline void orb_line_le(uint16_t *orb_fb, int x0, int y0, int x1, int y1, uint16_t col_le)
{
    int dx = (x1 > x0) ? (x1 - x0) : (x0 - x1);
    int dy = -((y1 > y0) ? (y1 - y0) : (y0 - y1));
    int sx = (x0 < x1) ? 1 : -1;
    int sy = (y0 < y1) ? 1 : -1;
    int err = dx + dy;

    for (;;) {
        orb_px_le(orb_fb, x0, y0, col_le);
        if (x0 == x1 && y0 == y1) {
            break;
        }
        int e2 = 2 * err;
        if (e2 >= dy) {
            err += dy;
            x0 += sx;
        }
        if (e2 <= dx) {
            err += dx;
            y0 += sy;
        }
    }
}

static inline void orb_render_frame(const orb_render_params_t *p, uint8_t *heat_buf_88x84, uint16_t *orb_fb_88x84)
{
    if (!p || !heat_buf_88x84 || !orb_fb_88x84) {
        return;
    }

    for (uint32_t i = 0U; i < (ORB_RENDER_W * ORB_RENDER_H); i++) {
        heat_buf_88x84[i] = (uint8_t)(((uint16_t)heat_buf_88x84[i] * 148U) >> 8);
    }

    int cx = (int)ORB_RENDER_W / 2;
    int cy = (int)ORB_RENDER_H / 2;
    int anim = (int)(p->frame_tick & 0xFFFFU);
    int pitch = ((int)p->ay_q8 * 60) >> 8;
    int roll = -(((int)p->ax_q8 * 60) >> 8);
    int32_t cp = orb_q15_cos(pitch);
    int32_t sp = orb_q15_sin(pitch);
    int32_t cr = orb_q15_cos(roll);
    int32_t sr = orb_q15_sin(roll);
    int pulse = (int)p->pulse + ((p->va_state != 0U) ? 2 : 0) + ((p->warn_level > 0U) ? ((int)p->warn_level * 2) : 0);
    if (pulse > 14) {
        pulse = 14;
    }
    uint8_t theme_id = p->theme_id % 3U;
    uint8_t warn_level = (p->warn_level > 2U) ? 2U : p->warn_level;

    for (int i = 0; i < 165; i++) {
        int sh = i % 3;
        /* Collapse tightly to core in silence; expand dramatically with sound/voice */
        int base_r = (sh == 0) ? 3 : ((sh == 1) ? 6 : 9);
        int lon0 = (i * 137) % 360;
        int lat0 = ((i * 29) % 148) - 74;

        int band = (int)p->bands[i % 11];
        int exp_r = ((pulse * (sh + 1) * 9) >> 4) + ((band * (sh + 2)) >> 2);
        int swirl = (sh == 0) ? (anim * 9) : ((sh == 1) ? (-anim * 6) : (anim * 4));
        int lon = lon0 + swirl + ((orb_q15_sin(lat0 * 2 + anim * 5) * 18) >> 15);
        int lat = lat0 + ((orb_q15_sin(lon0 * 2 + anim * 6) * (6 + pulse * 2)) >> 15);
        int turb = (orb_q15_sin(lon * 3 + anim * 8) * orb_q15_cos(lat * 2 - anim * 5)) >> 15;
        int r_dyn = base_r + exp_r + ((turb * (2 + pulse)) >> 15);
        if (r_dyn > 34) {
            r_dyn = 34;
        }

        int32_t cl = orb_q15_cos(lat);
        int32_t sl = orb_q15_sin(lat);
        int32_t x = (r_dyn * ((cl * orb_q15_cos(lon)) >> 15)) >> 15;
        int32_t y = (r_dyn * sl) >> 15;
        int32_t z = (r_dyn * ((cl * orb_q15_sin(lon)) >> 15)) >> 15;

        int32_t y1 = (y * cp - z * sp) >> 15;
        int32_t z1 = (y * sp + z * cp) >> 15;
        int32_t x2 = (x * cr - y1 * sr) >> 15;
        int32_t y2 = (x * sr + y1 * cr) >> 15;
        int32_t denom = 74 - z1;
        if (denom < 24) {
            denom = 24;
        }
        int sx = cx + (int)((x2 * 64) / denom);
        int sy = cy + (int)((y2 * 64) / denom);

        uint16_t pwr = (z1 > 0) ? (uint16_t)(120 + pulse * 8 + band * 4) : (uint16_t)(42 + band * 2);
        orb_add_heat(heat_buf_88x84, sx, sy, pwr);
        orb_add_heat(heat_buf_88x84, sx - 1, sy, pwr >> 1);
        orb_add_heat(heat_buf_88x84, sx + 1, sy, pwr >> 1);
        orb_add_heat(heat_buf_88x84, sx, sy - 1, pwr >> 1);
        orb_add_heat(heat_buf_88x84, sx, sy + 1, pwr >> 1);
        if (z1 > 10) {
            orb_add_heat(heat_buf_88x84, sx - 1, sy - 1, pwr >> 2);
            orb_add_heat(heat_buf_88x84, sx + 1, sy + 1, pwr >> 2);
        }
    }

    for (uint32_t y = 0U; y < ORB_RENDER_H; y++) {
        for (uint32_t x = 0U; x < ORB_RENDER_W; x++) {
            uint8_t hval = heat_buf_88x84[y * ORB_RENDER_W + x];
            orb_fb_88x84[y * ORB_RENDER_W + x] = orb_palette_warn_le(hval, theme_id, warn_level);
        }
    }

    uint16_t accent = (theme_id == 2U) ? 0xFFE0U : ((theme_id == 1U) ? 0xA27FU : 0x07E0U);
    uint16_t dim    = (theme_id == 2U) ? 0x4100U : ((theme_id == 1U) ? 0x482DU : 0x1322U);
    uint16_t core_c = (theme_id == 2U) ? 0xFB80U : ((theme_id == 1U) ? 0xBD5FU : 0x5FE0U);
    if (warn_level >= 2U) {
        accent = 0xF800U;
        dim    = 0x600CU;
        core_c = 0xF81FU;
    } else if (warn_level == 1U) {
        accent = 0xFFE0U;
        dim    = 0x4100U;
        core_c = 0xFD20U;
    }
    /* Outer rotating reticle segments (strictly inside r=38 so they never touch cardinal ticks) */
    for (int i = 0; i < 12; i++) {
        int a0 = i * 30 + anim * 2;
        int x0 = cx + ((37 * orb_q15_cos(a0)) >> 15);
        int y0 = cy + ((37 * orb_q15_sin(a0)) >> 15);
        int x1 = cx + ((37 * orb_q15_cos(a0 + 9)) >> 15);
        int y1 = cy + ((37 * orb_q15_sin(a0 + 9)) >> 15);
        orb_line_le(orb_fb_88x84, x0, y0, x1, y1, (i % 3 == 0) ? accent : dim);
    }
    /* Counter-rotating inner telemetry ring */
    for (int i = 0; i < 8; i++) {
        int a0 = i * 45 - anim * 3;
        int x0 = cx + ((31 * orb_q15_cos(a0)) >> 15);
        int y0 = cy + ((31 * orb_q15_sin(a0)) >> 15);
        int x1 = cx + ((31 * orb_q15_cos(a0 + 10)) >> 15);
        int y1 = cy + ((31 * orb_q15_sin(a0 + 10)) >> 15);
        if ((i & 1) == 0) {
            orb_line_le(orb_fb_88x84, x0, y0, x1, y1, core_c);
        }
    }
    /* Strictly external 2px cardinal ticks (no fusion with rotating rings) */
    orb_line_le(orb_fb_88x84, cx - 43, cy, cx - 40, cy, accent);
    orb_line_le(orb_fb_88x84, cx + 40, cy, cx + 43, cy, accent);
    orb_line_le(orb_fb_88x84, cx, cy - 41, cx, cy - 39, accent);
    orb_line_le(orb_fb_88x84, cx, cy + 39, cx, cy + 41, accent);
}

#ifdef __cplusplus
}
#endif

#endif /* COMMON_UI_ORB_RENDER_H */
