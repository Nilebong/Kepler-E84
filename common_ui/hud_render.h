#ifndef COMMON_UI_HUD_RENDER_H
#define COMMON_UI_HUD_RENDER_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#endif

#define HUD_W       320U
#define HUD_H       240U
#define HIST_LEN    48
#define ORB_W       88
#define ORB_H       84

typedef enum { SCR_MAIN = 0, SCR_SENSORS = 1, SCR_DETAIL = 2, SCR_SETTINGS = 3 } hud_screen_t;
typedef enum {
    SENS_RADAR = 0, SENS_IMU = 1, SENS_ENV = 2,
    SENS_MAG = 3, SENS_MIC = 4, SENS_WIFI = 5, SENS_BLE = 6
} hud_sensor_id_t;

typedef struct {
    uint16_t bg;
    uint16_t panel;
    uint16_t primary;
    uint16_t accent;
    uint16_t secondary;
    uint16_t dim;
    uint16_t grid;
    uint16_t text_hi;
    uint16_t text_muted;
    uint16_t warn;
    uint16_t danger;
} hud_theme_t;

typedef struct { char ssid[20]; int16_t rssi; } wifi_ap_info_t;
typedef struct { char name[20]; int16_t rssi; float dist_m; } ble_dev_info_t;

typedef struct {
    float ax, ay, az, gx, gy, gz, accel_g;
    float temp_c, hum_pct, press_hpa, alt_m;
    float mag_x, mag_y, mag_z, mag_tot, heading_deg;
    /* radar_motion is the legacy linear SNR ratio used by the CM55 IPC. */
    float radar_snr_db, radar_motion, radar_range_m, radar_speed_mps;
    uint32_t radar_id, radar_gsr0, mic_l, mic_r;
    uint8_t radar_bins[16], radar_peak_bin;
    uint8_t radar_hist[24][16];
    uint8_t radar_hist_head;
    uint8_t radar_tgt_bin[4]; /* Range-peak bins only; one RX provides no AoA/x/y. */
    uint8_t radar_tgt_count;
    bool radar_target_active;

    float f_acc[3][HIST_LEN], f_gyr[3][HIST_LEN];
    float f_env1[2][HIST_LEN], f_prs[HIST_LEN];
    float f_mag[3][HIST_LEN], f_mag_tot[HIST_LEN];
    float f_mic[2][HIST_LEN], f_wifi[HIST_LEN], f_ble[HIST_LEN];
    float f_rdr_raw[HIST_LEN]; /* Raw IF peak-to-peak history for the radar graph. */
    float f_rdr[HIST_LEN];     /* Motion-qualified SNR dB history. */

    uint8_t audio_mesh[13][8];
    uint8_t audio_pulse;
    uint8_t imu_pct, env_pct, core_pct, wave_src, theme_id, anim_phase, vol_pct, m33_load_pct, m55_load_pct;
    uint16_t last_z1, last_rx, last_ry;
    hud_screen_t screen;
    hud_sensor_id_t detail_id;

    bool muted, imu_ok, radar_chip_ok, radar_stream_ok, mag_ok, amp_ok;
    bool wifi_init_ok, ble_init_ok;
    int16_t wifi_best_rssi, ble_best_rssi;
    float ble_best_dist_m;
    uint8_t wifi_ap_count, ble_dev_count;
    wifi_ap_info_t wifi_aps[3];
    ble_dev_info_t ble_devs[3];
    char wifi_status[24];
    char ble_status[24];
    char toast_msg[28];
    uint8_t toast_ticks;
    uint32_t uptime_sec;
    uint32_t orb_ack_seq;
    int16_t path_x[64];
    int16_t path_y[64];
    uint8_t path_count;
    uint8_t path_head;
    uint8_t path_map_mode; /* 0 = 2D Sci-Fi Path Map, 1 = 3-axis Mag Graph */
    float path_dist_m;
    float path_yaw_deg;
    uint8_t settings_tab;  /* 0 = SYS/AI, 1 = SENS/RF */
    uint8_t layout_id;     /* 0 = CYBER, 1 = COMPACT, 2 = TACTICAL */
    uint8_t anom_score;
    uint8_t anom_thresh;
    uint8_t log_used_pct;
    uint8_t bl_pct;        /* 20, 40, 60, 80, 100 */
    bool screen_off;
    bool anom_en, va_en, tactile_en;
    bool en_radar, en_imu, en_env, en_mag, en_mic, en_wifi, en_ble, en_log;
} hud_state_t;

typedef struct {
    uint16_t x;
    uint16_t y;
    uint16_t w;
    uint16_t h;
} hud_dirty_rect_t;

typedef struct {
    hud_dirty_rect_t rects[16];
    uint8_t count;
} hud_dirty_list_t;

typedef struct {
    bool valid;
    uint8_t prev_screen;
    uint8_t prev_theme;
    uint8_t prev_detail;
    uint8_t prev_wave_src;
    uint8_t prev_m33;
    uint8_t prev_m55;
    uint8_t prev_vol_pct;
    uint8_t prev_sens_mask;
    bool prev_muted;
    bool prev_radar_ok;
    bool prev_toast_active;
    uint32_t prev_uptime_sec;
    uint32_t prev_orb_ack_seq;
    uint32_t tick_div;
    char prev_toast_msg[28];
} hud_render_cache_t;

static const hud_theme_t HUD_THEMES[3] = {
    {
        /* 0: Cyber Matrix Green */
        0x0841U, 0x0000U, 0x5FE0U, 0x07E0U, 0x05E0U,
        0x1322U, 0x0A41U, 0xE7FCU, 0x4C89U, 0xFFE0U, 0xF800U
    },
    {
        /* 1: Neon Cyan/Magenta */
        0x0825U, 0x0000U, 0x07FFU, 0xF81FU, 0x7FFFU,
        0x1148U, 0x0946U, 0xFFFFU, 0x6B6DU, 0xF81FU, 0xF800U
    },
    {
        /* 2: Tactical Amber */
        0x1040U, 0x0000U, 0xFD20U, 0xFFE0U, 0xFF00U,
        0x4100U, 0x2100U, 0xFFF8U, 0x9CD3U, 0xFFE0U, 0xF800U
    }
};

static const int16_t hud_q15_sin91[91] = {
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

static uint8_t hud_active_theme_id = 0U;
static hud_render_cache_t hud_render_cache;

static inline void hud_render_init_theme(uint8_t theme_id)
{
    hud_active_theme_id = (uint8_t)(theme_id % 3U);
}

static inline const hud_theme_t *hud_get_theme(uint8_t theme_id)
{
    return &HUD_THEMES[theme_id % 3U];
}

static inline void hud_render_reset_cache(void)
{
    memset(&hud_render_cache, 0, sizeof(hud_render_cache));
}

static inline int32_t hud_q15_sin(int deg)
{
    deg %= 360;
    if (deg < 0) deg += 360;
    if (deg <= 90)  return (int32_t)hud_q15_sin91[deg];
    if (deg <= 180) return (int32_t)hud_q15_sin91[180 - deg];
    if (deg <= 270) return -(int32_t)hud_q15_sin91[deg - 180];
    return -(int32_t)hud_q15_sin91[360 - deg];
}

static inline int32_t hud_q15_cos(int deg)
{
    return hud_q15_sin(deg + 90);
}

/* =========================================================================
 * INTEGER FIXED-POINT STRING FORMATTERS (ZERO printf/snprintf/double)
 * ========================================================================= */
static inline size_t hud_str_append(char *dst, size_t cap, size_t pos, const char *src)
{
    if (!dst || cap == 0U || !src) return pos;
    while (*src && (pos + 1U) < cap) {
        dst[pos++] = *src++;
    }
    dst[pos] = '\0';
    return pos;
}

static inline size_t hud_str_append_n(char *dst, size_t cap, size_t pos, const char *src, size_t max_chars)
{
    if (!dst || cap == 0U || !src) return pos;
    size_t i = 0U;
    while (src[i] && i < max_chars && (pos + 1U) < cap) {
        dst[pos++] = src[i++];
    }
    dst[pos] = '\0';
    return pos;
}

static inline size_t hud_fmt_i32_append(char *dst, size_t cap, size_t pos, int32_t val, uint8_t min_width, char pad_ch)
{
    if (!dst || cap == 0U) return pos;
    char rev[12];
    size_t r = 0U;
    bool neg = (val < 0);
    uint32_t u = neg ? (uint32_t)(-(int64_t)val) : (uint32_t)val;
    if (u == 0U) {
        rev[r++] = '0';
    } else {
        while (u > 0U && r < sizeof(rev)) {
            rev[r++] = (char)('0' + (u % 10U));
            u /= 10U;
        }
    }
    size_t total = r + (neg ? 1U : 0U);
    if (neg && pad_ch == '0' && (pos + 1U) < cap) {
        dst[pos++] = '-';
        neg = false;
    }
    while (total < min_width && (pos + 1U) < cap) {
        dst[pos++] = pad_ch;
        total++;
    }
    if (neg && (pos + 1U) < cap) {
        dst[pos++] = '-';
    }
    while (r > 0U && (pos + 1U) < cap) {
        dst[pos++] = rev[--r];
    }
    dst[pos] = '\0';
    return pos;
}

static inline size_t hud_fmt_fixed_append(char *dst, size_t cap, size_t pos, float val, uint8_t decimals)
{
    if (!dst || cap == 0U) return pos;
    if (!(val >= -999999.0f && val <= 999999.0f)) {
        val = 0.0f;
    }
    uint32_t mult = (decimals == 2U) ? 100U : 10U;
    float fmult = (decimals == 2U) ? 100.0f : 10.0f;
    int32_t scaled = (int32_t)((val >= 0.0f) ? (val * fmult + 0.5f) : (val * fmult - 0.5f));
    if (scaled < 0) {
        if ((pos + 1U) < cap) dst[pos++] = '-';
        scaled = -scaled;
    }
    uint32_t u = (uint32_t)scaled;
    uint32_t whole = u / mult;
    uint32_t frac = u % mult;
    pos = hud_fmt_i32_append(dst, cap, pos, (int32_t)whole, 1U, ' ');
    if ((pos + 1U) < cap) dst[pos++] = '.';
    pos = hud_fmt_i32_append(dst, cap, pos, (int32_t)frac, decimals, '0');
    dst[pos] = '\0';
    return pos;
}

static inline size_t hud_fmt_hex_append(char *dst, size_t cap, size_t pos, uint32_t val, uint8_t digits)
{
    static const char hex[] = "0123456789ABCDEF";
    if (!dst || cap == 0U) return pos;
    for (int i = (int)digits - 1; i >= 0; i--) {
        if ((pos + 1U) >= cap) break;
        dst[pos++] = hex[(val >> ((uint32_t)i * 4U)) & 0x0FU];
    }
    dst[pos] = '\0';
    return pos;
}

/* =========================================================================
 * PURE RGB565_LE FRAMEBUFFER PRIMITIVES (320x240)
 * ========================================================================= */
static inline void hud_fb_px(uint16_t *fb, int x, int y, uint16_t col)
{
    if ((unsigned)x >= HUD_W || (unsigned)y >= HUD_H) return;
    fb[(uint32_t)y * HUD_W + (uint32_t)x] = col;
}

static inline void hud_fb_fill(uint16_t *fb, int x, int y, int w, int h, uint16_t col)
{
    if (w <= 0 || h <= 0 || x >= (int)HUD_W || y >= (int)HUD_H) return;
    if (x < 0) { w += x; x = 0; }
    if (y < 0) { h += y; y = 0; }
    if (x + w > (int)HUD_W) w = (int)HUD_W - x;
    if (y + h > (int)HUD_H) h = (int)HUD_H - y;
    if (w <= 0 || h <= 0) return;

    for (int yy = y; yy < y + h; yy++) {
        uint16_t *row = &fb[(uint32_t)yy * HUD_W + (uint32_t)x];
        for (int xx = 0; xx < w; xx++) {
            row[xx] = col;
        }
    }
}

static inline void hud_fb_box(uint16_t *fb, int x, int y, int w, int h, uint16_t col)
{
    if (w <= 0 || h <= 0) return;
    hud_fb_fill(fb, x, y, w, 1, col);
    hud_fb_fill(fb, x, y + h - 1, w, 1, col);
    hud_fb_fill(fb, x, y, 1, h, col);
    hud_fb_fill(fb, x + w - 1, y, 1, h, col);
}

static inline void hud_fb_line(uint16_t *fb, int x0, int y0, int x1, int y1, uint16_t col)
{
    if (y0 == y1) {
        int lx = (x0 < x1) ? x0 : x1;
        int lw = ((x0 < x1) ? (x1 - x0) : (x0 - x1)) + 1;
        hud_fb_fill(fb, lx, y0, lw, 1, col);
        return;
    }
    if (x0 == x1) {
        int ly = (y0 < y1) ? y0 : y1;
        int lh = ((y0 < y1) ? (y1 - y0) : (y0 - y1)) + 1;
        hud_fb_fill(fb, x0, ly, 1, lh, col);
        return;
    }
    int dx = (x1 > x0) ? (x1 - x0) : (x0 - x1);
    int dy = -((y1 > y0) ? (y1 - y0) : (y0 - y1));
    int sx = (x0 < x1) ? 1 : -1;
    int sy = (y0 < y1) ? 1 : -1;
    int err = dx + dy;
    for (;;) {
        hud_fb_px(fb, x0, y0, col);
        if (x0 == x1 && y0 == y1) break;
        int e2 = 2 * err;
        if (e2 >= dy) { err += dy; x0 += sx; }
        if (e2 <= dx) { err += dx; y0 += sy; }
    }
}

static inline void hud_fb_chamfer(uint16_t *fb, int x, int y, int w, int h, int cut, uint16_t brd, uint16_t fill)
{
    hud_fb_fill(fb, x + 1, y + 1, w - 2, h - 2, fill);
    hud_fb_line(fb, x + cut, y, x + w - 1 - cut, y, brd);
    hud_fb_line(fb, x + w - 1 - cut, y, x + w - 1, y + cut, brd);
    hud_fb_line(fb, x + w - 1, y + cut, x + w - 1, y + h - 1 - cut, brd);
    hud_fb_line(fb, x + w - 1, y + h - 1 - cut, x + w - 1 - cut, y + h - 1, brd);
    hud_fb_line(fb, x + w - 1 - cut, y + h - 1, x + cut, y + h - 1, brd);
    hud_fb_line(fb, x + cut, y + h - 1, x, y + h - 1 - cut, brd);
    hud_fb_line(fb, x, y + h - 1 - cut, x, y + cut, brd);
    hud_fb_line(fb, x, y + cut, x + cut, y, brd);
}

static inline void hud_fb_copy_rect(const uint16_t *src, uint16_t *dst, uint16_t x, uint16_t y, uint16_t w, uint16_t h)
{
    if (x == 0U && y == 0U && w == HUD_W && h == HUD_H) {
        memcpy(dst, src, (size_t)HUD_W * HUD_H * sizeof(uint16_t));
        return;
    }
    if (x >= HUD_W || y >= HUD_H) return;
    if ((uint32_t)x + w > HUD_W) w = (uint16_t)(HUD_W - x);
    if ((uint32_t)y + h > HUD_H) h = (uint16_t)(HUD_H - y);
    for (uint16_t r = 0U; r < h; r++) {
        uint32_t off = (uint32_t)(y + r) * HUD_W + x;
        memcpy(&dst[off], &src[off], (size_t)w * sizeof(uint16_t));
    }
}

/* =========================================================================
 * 16-SEGMENT VECTOR FONT (PURE FRAMEBUFFER)
 * ========================================================================= */
#define HUD_SEG_T   (1U << 0)
#define HUD_SEG_ML  (1U << 1)
#define HUD_SEG_MR  (1U << 2)
#define HUD_SEG_B   (1U << 3)
#define HUD_SEG_TL  (1U << 4)
#define HUD_SEG_BL  (1U << 5)
#define HUD_SEG_TR  (1U << 6)
#define HUD_SEG_BR  (1U << 7)
#define HUD_SEG_TC  (1U << 8)
#define HUD_SEG_BC  (1U << 9)
#define HUD_SEG_DTL (1U << 10)
#define HUD_SEG_DTR (1U << 11)
#define HUD_SEG_DBL (1U << 12)
#define HUD_SEG_DBR (1U << 13)
#define HUD_SEG_SL  (1U << 14)

static inline uint16_t hud_char_mask(char ch)
{
    if (ch >= 'a' && ch <= 'z') ch = (char)(ch - 'a' + 'A');
    switch (ch) {
        case '0': return HUD_SEG_T|HUD_SEG_B|HUD_SEG_TL|HUD_SEG_BL|HUD_SEG_TR|HUD_SEG_BR|HUD_SEG_SL;
        case '1': return HUD_SEG_TC|HUD_SEG_BC|HUD_SEG_B;
        case '2': return HUD_SEG_T|HUD_SEG_TR|HUD_SEG_ML|HUD_SEG_MR|HUD_SEG_BL|HUD_SEG_B;
        case '3': return HUD_SEG_T|HUD_SEG_TR|HUD_SEG_ML|HUD_SEG_MR|HUD_SEG_BR|HUD_SEG_B;
        case '4': return HUD_SEG_TL|HUD_SEG_ML|HUD_SEG_MR|HUD_SEG_TR|HUD_SEG_BR;
        case '5': return HUD_SEG_T|HUD_SEG_TL|HUD_SEG_ML|HUD_SEG_MR|HUD_SEG_BR|HUD_SEG_B;
        case '6': return HUD_SEG_T|HUD_SEG_TL|HUD_SEG_BL|HUD_SEG_ML|HUD_SEG_MR|HUD_SEG_BR|HUD_SEG_B;
        case '7': return HUD_SEG_T|HUD_SEG_TR|HUD_SEG_BR;
        case '8': return HUD_SEG_T|HUD_SEG_B|HUD_SEG_TL|HUD_SEG_BL|HUD_SEG_TR|HUD_SEG_BR|HUD_SEG_ML|HUD_SEG_MR;
        case '9': return HUD_SEG_T|HUD_SEG_TL|HUD_SEG_TR|HUD_SEG_ML|HUD_SEG_MR|HUD_SEG_BR|HUD_SEG_B;
        case 'A': return HUD_SEG_T|HUD_SEG_TL|HUD_SEG_BL|HUD_SEG_TR|HUD_SEG_BR|HUD_SEG_ML|HUD_SEG_MR;
        case 'B': return HUD_SEG_T|HUD_SEG_B|HUD_SEG_TC|HUD_SEG_BC|HUD_SEG_TR|HUD_SEG_BR|HUD_SEG_MR;
        case 'C': return HUD_SEG_T|HUD_SEG_TL|HUD_SEG_BL|HUD_SEG_B;
        case 'D': return HUD_SEG_T|HUD_SEG_B|HUD_SEG_TC|HUD_SEG_BC|HUD_SEG_TR|HUD_SEG_BR;
        case 'E': return HUD_SEG_T|HUD_SEG_TL|HUD_SEG_BL|HUD_SEG_ML|HUD_SEG_B;
        case 'F': return HUD_SEG_T|HUD_SEG_TL|HUD_SEG_BL|HUD_SEG_ML;
        case 'G': return HUD_SEG_T|HUD_SEG_TL|HUD_SEG_BL|HUD_SEG_B|HUD_SEG_BR|HUD_SEG_MR;
        case 'H': return HUD_SEG_TL|HUD_SEG_BL|HUD_SEG_TR|HUD_SEG_BR|HUD_SEG_ML|HUD_SEG_MR;
        case 'I': return HUD_SEG_T|HUD_SEG_B|HUD_SEG_TC|HUD_SEG_BC;
        case 'J': return HUD_SEG_TR|HUD_SEG_BR|HUD_SEG_B|HUD_SEG_BL;
        case 'K': return HUD_SEG_TL|HUD_SEG_BL|HUD_SEG_ML|HUD_SEG_DTR|HUD_SEG_DBR;
        case 'L': return HUD_SEG_TL|HUD_SEG_BL|HUD_SEG_B;
        case 'M': return HUD_SEG_TL|HUD_SEG_BL|HUD_SEG_TR|HUD_SEG_BR|HUD_SEG_DTL|HUD_SEG_DTR;
        case 'N': return HUD_SEG_TL|HUD_SEG_BL|HUD_SEG_TR|HUD_SEG_BR|HUD_SEG_DTL|HUD_SEG_DBR;
        case 'O': return HUD_SEG_T|HUD_SEG_B|HUD_SEG_TL|HUD_SEG_BL|HUD_SEG_TR|HUD_SEG_BR;
        case 'P': return HUD_SEG_T|HUD_SEG_TL|HUD_SEG_BL|HUD_SEG_TR|HUD_SEG_ML|HUD_SEG_MR;
        case 'Q': return HUD_SEG_T|HUD_SEG_B|HUD_SEG_TL|HUD_SEG_BL|HUD_SEG_TR|HUD_SEG_BR|HUD_SEG_DBR;
        case 'R': return HUD_SEG_T|HUD_SEG_TL|HUD_SEG_BL|HUD_SEG_TR|HUD_SEG_ML|HUD_SEG_MR|HUD_SEG_DBR;
        case 'S': return HUD_SEG_T|HUD_SEG_TL|HUD_SEG_ML|HUD_SEG_MR|HUD_SEG_BR|HUD_SEG_B;
        case 'T': return HUD_SEG_T|HUD_SEG_TC|HUD_SEG_BC;
        case 'U': return HUD_SEG_TL|HUD_SEG_BL|HUD_SEG_B|HUD_SEG_TR|HUD_SEG_BR;
        case 'V': return HUD_SEG_TL|HUD_SEG_TR|HUD_SEG_BL|HUD_SEG_SL;
        case 'W': return HUD_SEG_TL|HUD_SEG_BL|HUD_SEG_TR|HUD_SEG_BR|HUD_SEG_DBL|HUD_SEG_DBR;
        case 'X': return HUD_SEG_DTL|HUD_SEG_DTR|HUD_SEG_DBL|HUD_SEG_DBR;
        case 'Y': return HUD_SEG_DTL|HUD_SEG_DTR|HUD_SEG_BC;
        case 'Z': return HUD_SEG_T|HUD_SEG_B|HUD_SEG_SL;
        case '-': return HUD_SEG_ML|HUD_SEG_MR;
        case '+': return HUD_SEG_ML|HUD_SEG_MR|HUD_SEG_TC|HUD_SEG_BC;
        case '>': return HUD_SEG_DTL|HUD_SEG_DBL;
        case '<': return HUD_SEG_DTR|HUD_SEG_DBR;
        case '/': return HUD_SEG_SL;
        case '%': return HUD_SEG_SL;
        default:  return 0U;
    }
}

static inline void hud_fb_vec_char(uint16_t *fb, int x, int y, char ch, int sc, uint16_t fg)
{
    int w = 4 * sc, h = 6 * sc, mx = x + w / 2, my = y + h / 2;
    if (ch == ':') {
        hud_fb_fill(fb, mx, y + sc, sc, sc, fg);
        hud_fb_fill(fb, mx, y + h - 2 * sc, sc, sc, fg);
        return;
    }
    if (ch == '.') {
        hud_fb_fill(fb, mx, y + h - sc, sc, sc, fg);
        return;
    }
    if (ch == '%') {
        hud_fb_fill(fb, x, y, sc, sc, fg);
        hud_fb_fill(fb, x + w - sc, y + h - sc, sc, sc, fg);
    }
    uint16_t m = hud_char_mask(ch);
    if (m & HUD_SEG_T)   hud_fb_line(fb, x, y, x + w, y, fg);
    if (m & HUD_SEG_ML)  hud_fb_line(fb, x, my, mx, my, fg);
    if (m & HUD_SEG_MR)  hud_fb_line(fb, mx, my, x + w, my, fg);
    if (m & HUD_SEG_B)   hud_fb_line(fb, x, y + h, x + w, y + h, fg);
    if (m & HUD_SEG_TL)  hud_fb_line(fb, x, y, x, my, fg);
    if (m & HUD_SEG_BL)  hud_fb_line(fb, x, my, x, y + h, fg);
    if (m & HUD_SEG_TR)  hud_fb_line(fb, x + w, y, x + w, my, fg);
    if (m & HUD_SEG_BR)  hud_fb_line(fb, x + w, my, x + w, y + h, fg);
    if (m & HUD_SEG_TC)  hud_fb_line(fb, mx, y, mx, my, fg);
    if (m & HUD_SEG_BC)  hud_fb_line(fb, mx, my, mx, y + h, fg);
    if (m & HUD_SEG_DTL) hud_fb_line(fb, x, y, mx, my, fg);
    if (m & HUD_SEG_DTR) hud_fb_line(fb, x + w, y, mx, my, fg);
    if (m & HUD_SEG_DBL) hud_fb_line(fb, x, y + h, mx, my, fg);
    if (m & HUD_SEG_DBR) hud_fb_line(fb, x + w, y + h, mx, my, fg);
    if (m & HUD_SEG_SL)  hud_fb_line(fb, x, y + h, x + w, y, fg);
}

static inline void hud_fb_text(uint16_t *fb, int x, int y, const char *s, int sc, uint16_t fg)
{
    if (!s) return;
    while (*s) {
        if (*s != ' ') {
            hud_fb_vec_char(fb, x, y, *s, sc, fg);
        }
        x += 6 * sc;
        s++;
    }
}

/* =========================================================================
 * GRAPH, PANEL & GAUGE COMPONENTS (PURE FRAMEBUFFER)
 * ========================================================================= */
static inline uint16_t hud_rgb565_scale(uint16_t col, uint8_t shift)
{
    if (shift == 1U) return (uint16_t)((col >> 1) & 0x7BEFU);
    if (shift == 2U) return (uint16_t)((col >> 2) & 0x39E7U);
    return (uint16_t)((col >> 3) & 0x18E3U);
}

static inline void hud_fb_cyber_panel(uint16_t *fb, int x, int y, int w, int h, int cut,
                                      uint16_t brd, uint16_t fill, uint16_t corner_col)
{
    (void)cut;
    if (fill != 0x0000U) {
        hud_fb_fill(fb, x, y, w, h, fill);
    }
    /* Open HUD framing: thin top hairline + crisp 6px corner L-brackets (no heavy enclosed boxes) */
    int b = (w >= 48 && h >= 20) ? 6 : 4;
    hud_fb_fill(fb, x + b + 2, y, w - (b + 2) * 2, 1, brd);
    /* Top-left L */
    hud_fb_fill(fb, x, y, b, 1, corner_col);
    hud_fb_fill(fb, x, y, 1, b, corner_col);
    /* Top-right L */
    hud_fb_fill(fb, x + w - b, y, b, 1, corner_col);
    hud_fb_fill(fb, x + w - 1, y, 1, b, corner_col);
    /* Bottom-left L */
    hud_fb_fill(fb, x, y + h - 1, b, 1, corner_col);
    hud_fb_fill(fb, x, y + h - b, 1, b, corner_col);
    /* Bottom-right L */
    hud_fb_fill(fb, x + w - b, y + h - 1, b, 1, corner_col);
    hud_fb_fill(fb, x + w - 1, y + h - b, 1, b, corner_col);
}

static inline void hud_fb_seg_bar(uint16_t *fb, int x, int y, int w, int h, int pct,
                                  uint16_t fg, uint16_t dim)
{
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    hud_fb_box(fb, x, y, w, h, dim);
    int inner_w = w - 4;
    int fill_w = (inner_w * pct) / 100;
    for (int dx = 0; dx < inner_w; dx += 5) {
        int sw = ((dx + 4) <= inner_w) ? 4 : (inner_w - dx);
        uint16_t c = (dx < fill_w) ? fg : hud_rgb565_scale(dim, 1U);
        hud_fb_fill(fb, x + 2 + dx, y + 2, sw, h - 4, c);
    }
}

static inline void hud_fb_rssi_bars(uint16_t *fb, int x, int y, int bars_lit,
                                    uint16_t fg, uint16_t dim)
{
    for (int i = 0; i < 4; i++) {
        int bh = 3 + i * 2;
        int by = y + (9 - bh);
        hud_fb_fill(fb, x + i * 4, by, 3, bh, (i < bars_lit) ? fg : dim);
    }
}

static inline uint16_t hud_rgb565_scale_pct(uint16_t col, uint8_t pct)
{
    uint32_t r = ((uint32_t)(col >> 11) * pct) / 100U;
    uint32_t g = (((uint32_t)(col >> 5) & 0x3FU) * pct) / 100U;
    uint32_t b = ((uint32_t)(col & 0x1FU) * pct) / 100U;
    return (uint16_t)((r << 11) | (g << 5) | b);
}

static inline void hud_fb_draw_auto_graph(uint16_t *fb, int x, int y, int w, int h,
                                          const float *t0, const float *t1, const float *t2,
                                          float min_span, const char *title, const char *leg,
                                          const hud_theme_t *t)
{
    /* Open graph rails: subtle top/bottom axis lines + corner ticks (no heavy closed box) */
    hud_fb_fill(fb, x, y, w, 1, t->dim);
    hud_fb_fill(fb, x, y + h - 1, w, 1, t->primary);
    hud_fb_fill(fb, x, y, 4, 2, t->accent);
    hud_fb_fill(fb, x, y + h - 4, 1, 4, t->accent);
    hud_fb_fill(fb, x + w - 4, y + h - 2, 4, 2, t->accent);
    hud_fb_fill(fb, x + w - 1, y, 1, 4, t->accent);

    /* Distinct high-contrast hues for multi-axis plots (no same-green collision) */
    bool multi = (t1 != NULL);
    uint16_t c0 = multi ? ((t->primary == 0x07FFU) ? 0x07FFU : 0x07FFU) : t->primary; /* Cyan */
    uint16_t c1 = multi ? ((t->primary == 0x07FFU) ? 0xF81FU : 0x5FE0U) : t->accent;  /* Green / Magenta */
    uint16_t c2 = multi ? 0xFFE0U : t->warn;                                           /* Yellow */
    uint16_t cols[3] = { c0, c1, c2 };

    int hdr_x = x + 2;
    if (title) {
        hud_fb_text(fb, hdr_x, y - 10, title, 1, t->accent);
        hdr_x += (int)strlen(title) * 6 + 4;
    }
    if (leg && w >= 160) {
        if (multi && leg[0] == 'X' && leg[1] == 'Y' && leg[2] == 'Z') {
            hud_fb_text(fb, hdr_x, y - 10, "X", 1, c0);
            hud_fb_text(fb, hdr_x + 7, y - 10, "Y", 1, c1);
            hud_fb_text(fb, hdr_x + 14, y - 10, "Z", 1, c2);
            hdr_x += 24;
        } else if (multi && leg[0] == 'L' && leg[1] == '/' && leg[2] == 'R') {
            hud_fb_text(fb, hdr_x, y - 10, "L", 1, c0);
            hud_fb_text(fb, hdr_x + 7, y - 10, "R", 1, c1);
            hdr_x += 18;
        } else {
            hud_fb_text(fb, hdr_x, y - 10, leg, 1, t->primary);
            hdr_x += (int)strlen(leg) * 6 + 4;
        }
    }

    const float *trs[3] = { t0, t1, t2 };
    float vmin = 1e9f, vmax = -1e9f;
    for (int k = 0; k < 3; k++) {
        if (!trs[k]) continue;
        for (int i = 0; i < HIST_LEN; i++) {
            float v = trs[k][i];
            if (v < vmin) vmin = v;
            if (v > vmax) vmax = v;
        }
    }
    if (vmax < vmin) { vmin = 0.0f; vmax = min_span; }

    float span = vmax - vmin;
    if (span < min_span) {
        float mid = 0.5f * (vmax + vmin);
        vmin = mid - 0.5f * min_span;
        vmax = mid + 0.5f * min_span;
        span = min_span;
    }

    /* >=15% lower and >=30% upper headroom so traces never kiss borders */
    float pad_bot = span * 0.16f;
    float pad_top = span * 0.30f;
    float lo = vmin - pad_bot;
    float hi = vmax + pad_top;
    float rng = hi - lo;
    if (rng < 1e-4f) rng = 1.0f;

    char sb[24];
    size_t pos = 0U;
    sb[0] = '\0';
    if (w >= 160) {
        pos = hud_fmt_fixed_append(sb, sizeof(sb), pos, lo, 1U);
        pos = hud_str_append(sb, sizeof(sb), pos, "..");
        pos = hud_fmt_fixed_append(sb, sizeof(sb), pos, hi, 1U);
    } else {
        float cur = t0 ? t0[HIST_LEN - 1] : hi;
        pos = hud_fmt_fixed_append(sb, sizeof(sb), pos, cur, 1U);
    }
    int rx = x + w - (int)pos * 6 - 2;
    if (rx >= hdr_x + 4) {
        hud_fb_text(fb, rx, y - 10, sb, 1, t->warn);
    }

    int gx0 = x + 2, gw = w - 4, gy0 = y + 2, gh = h - 4;
    /* Subtle 3x3 dashed/dim background grid */
    for (int g = 1; g <= 3; g++) {
        int gy = gy0 + (gh * g) / 4;
        for (int dx = 0; dx < gw; dx += 4) {
            hud_fb_px(fb, gx0 + dx, gy, t->grid);
        }
        int gx = gx0 + (gw * g) / 4;
        for (int dy = 0; dy < gh; dy += 4) {
            hud_fb_px(fb, gx, gy0 + dy, t->grid);
        }
    }

    float inv_rng = (float)gh / rng;

    /* Smooth continuous per-row gradient fill under single-trace plots only
       (multi-trace plots omit solid fill so secondary lines stay crystal clear) */
    if (t0 && !multi) {
        int gy_bot = gy0 + gh;
        for (int i = 0; i < HIST_LEN - 1; i++) {
            int px0 = gx0 + (i * gw) / (HIST_LEN - 1);
            int px1 = gx0 + ((i + 1) * gw) / (HIST_LEN - 1);
            int py0 = gy_bot - (int)((t0[i] - lo) * inv_rng);
            int py1 = gy_bot - (int)((t0[i + 1] - lo) * inv_rng);
            if (py0 < gy0) py0 = gy0;
            if (py0 > gy_bot) py0 = gy_bot;
            if (py1 < gy0) py1 = gy0;
            if (py1 > gy_bot) py1 = gy_bot;
            int seg_w = px1 - px0;
            if (seg_w < 1) seg_w = 1;
            for (int px = px0; px < px1; px++) {
                int py = py0 + ((py1 - py0) * (px - px0)) / seg_w;
                int col_h = gy_bot - py - 1;
                if (col_h > 0) {
                    for (int dy = 1; dy <= col_h; dy++) {
                        uint8_t pct = (uint8_t)(60 - ((dy * 50) / col_h));
                        hud_fb_px(fb, px, py + dy, hud_rgb565_scale_pct(t->primary, pct));
                    }
                }
            }
        }
    }

    for (int k = 0; k < 3; k++) {
        if (!trs[k]) continue;
        int last_x = gx0, last_y = gy0 + gh;
        for (int i = 0; i < HIST_LEN - 1; i++) {
            int px0 = gx0 + (i * gw) / (HIST_LEN - 1);
            int px1 = gx0 + ((i + 1) * gw) / (HIST_LEN - 1);
            int py0 = gy0 + gh - (int)((trs[k][i] - lo) * inv_rng);
            int py1 = gy0 + gh - (int)((trs[k][i + 1] - lo) * inv_rng);
            if (py0 < gy0) py0 = gy0;
            if (py0 > gy0 + gh) py0 = gy0 + gh;
            if (py1 < gy0) py1 = gy0;
            if (py1 > gy0 + gh) py1 = gy0 + gh;
            hud_fb_line(fb, px0, py0, px1, py1, cols[k]);
            last_x = px1;
            last_y = py1;
        }
        /* Highlighted live endpoint node inset 2px from right border */
        if (last_x > gx0 + gw - 3) last_x = gx0 + gw - 3;
        hud_fb_fill(fb, last_x - 1, last_y - 1, 3, 3, t->text_hi);
    }
}

static inline void hud_fb_arc_gauge(uint16_t *fb, int cx, int cy, int r, int pct, int spin, uint16_t fg, uint16_t dim)
{
    int lit = (pct * 16) / 100;
    for (int i = 0; i < 16; i++) {
        int deg = -90 + i * 22;
        int32_t ca = hud_q15_cos(deg), sa = hud_q15_sin(deg);
        /* Short 3px ticks (r-3..r) so center percentage has >=3px black gap */
        int x0 = cx + (((r - 3) * ca) >> 15), y0 = cy + (((r - 3) * sa) >> 15);
        int x1 = cx + ((r * ca) >> 15),       y1 = cy + ((r * sa) >> 15);
        uint16_t c = (i < lit) ? fg : dim;
        hud_fb_line(fb, x0, y0, x1, y1, c);
        hud_fb_line(fb, x0 + 1, y0, x1 + 1, y1, c);
        if (((i + spin) & 15) == 0) {
            int ox = cx + (((r + 2) * ca) >> 15);
            int oy = cy + (((r + 2) * sa) >> 15);
            hud_fb_fill(fb, ox, oy, 2, 2, 0xFFFFU);
        }
    }
}

/* =========================================================================
 * STATIC CHROME RENDERER (INTO static_fb, ZERO SPI CALLS)
 * ========================================================================= */
static inline void hud_render_chrome(uint16_t *static_fb, uint8_t screen, uint8_t theme_id, uint8_t detail_id)
{
    if (!static_fb) return;
    hud_render_init_theme(theme_id);
    const hud_theme_t *t = hud_get_theme(theme_id);

    hud_fb_fill(static_fb, 0, 0, (int)HUD_W, (int)HUD_H, t->bg);

    if (screen == SCR_MAIN) {
        /* Open header bar: subtle bottom accent line + corner ticks */
        hud_fb_fill(static_fb, 4, 19, 66, 1, t->primary);
        for (int b = 0; b < 3; b++) {
            hud_fb_fill(static_fb, 73 + b * 6, 6, 3, 11, t->accent);
        }
        hud_fb_fill(static_fb, 92, 19, 116, 1, t->accent);
        hud_fb_text(static_fb, 102, 8, "KEPLER CYBER HUD", 1, t->text_hi);
        hud_fb_cyber_panel(static_fb, 212, 3, 34, 17, 3, t->primary, t->panel, t->accent);
        hud_fb_text(static_fb, 220, 8, "SET", 1, t->accent);
        hud_fb_cyber_panel(static_fb, 250, 3, 66, 17, 4, t->accent, t->panel, t->warn);
        hud_fb_text(static_fb, 266, 8, "THEME", 1, t->warn);

        /* Open left column: graph has its own open rails; menu & buttons use light corner brackets */
        hud_fb_cyber_panel(static_fb, 4, 114, 108, 48, 5, t->accent, t->panel, t->warn);
        hud_fb_text(static_fb, 12, 127, ">> SENSOR MENU", 1, t->warn);
        hud_fb_text(static_fb, 22, 143, "07 MODULES", 1, t->primary);
        hud_fb_cyber_panel(static_fb, 4, 166, 52, 50, 4, t->accent, t->panel, t->primary);
        hud_fb_text(static_fb, 15, 184, "SCAN", 1, t->primary);
        hud_fb_fill(static_fb, 15, 198, 30, 3, t->accent);
        hud_fb_cyber_panel(static_fb, 60, 166, 52, 50, 4, t->warn, t->panel, t->accent);
        hud_fb_text(static_fb, 74, 178, "PATH", 1, t->warn);
        hud_fb_text(static_fb, 77, 191, "MAP", 1, t->primary);
        hud_fb_fill(static_fb, 71, 203, 30, 2, t->accent);

        /* Open center column: floating AI CORE orb + open IMU/ENV ring gauges */
        hud_fb_fill(static_fb, 122, 24, 84, 1, t->dim);
        hud_fb_text(static_fb, 136, 27, "AI CORE", 1, t->accent);
        hud_fb_fill(static_fb, 118, 132, 42, 1, t->dim);
        hud_fb_text(static_fb, 128, 137, "IMU", 1, t->accent);
        hud_fb_fill(static_fb, 168, 132, 42, 1, t->dim);
        hud_fb_text(static_fb, 178, 137, "ENV", 1, t->accent);

        /* Open right column: wave selector, Atmos/RF, CPU Load separated by thin rules */
        hud_fb_fill(static_fb, 218, 100, 96, 1, t->dim);
        hud_fb_fill(static_fb, 218, 150, 96, 1, t->dim);
        hud_fb_text(static_fb, 224, 155, "CPU LOAD", 1, t->primary);
    } else if (screen == SCR_SENSORS) {
        hud_fb_cyber_panel(static_fb, 4, 3, 66, 19, 4, t->accent, t->panel, t->warn);
        hud_fb_text(static_fb, 12, 9, "< HOME", 1, t->warn);
        hud_fb_cyber_panel(static_fb, 76, 3, 184, 19, 5, t->primary, t->panel, t->accent);
        hud_fb_text(static_fb, 96, 9, "ONBOARD + RF SENSORS", 1, t->text_hi);
        hud_fb_cyber_panel(static_fb, 264, 3, 52, 19, 4, t->accent, t->panel, t->warn);
        hud_fb_text(static_fb, 281, 9, "SET", 1, t->accent);

        static const char * const names[7] = {
            "01 60G RADAR", "02 BMI270 IMU", "03 ENV ATMOS",
            "04 BMM350 MAG", "05 PDM AUDIO", "06 WIFI CYW", "07 BLE CYW"
        };
        for (int i = 0; i < 7; i++) {
            int bx = (i < 4) ? 8 : 164;
            int by = 30 + (i % 4) * 48;
            hud_fb_cyber_panel(static_fb, bx, by, 148, 42, 4, t->primary, t->panel, t->accent);
            hud_fb_text(static_fb, bx + 8, by + 10, names[i], 1, t->primary);
        }
        hud_fb_cyber_panel(static_fb, 164, 174, 42, 42, 4, t->accent, t->panel, t->warn);
        hud_fb_text(static_fb, 181, 191, "-", 1, t->warn);
        hud_fb_cyber_panel(static_fb, 210, 174, 56, 42, 4, t->primary, t->panel, t->accent);
        hud_fb_cyber_panel(static_fb, 270, 174, 42, 42, 4, t->accent, t->panel, t->warn);
        hud_fb_text(static_fb, 287, 191, "+", 1, t->warn);
    } else if (screen == SCR_DETAIL) {
        hud_fb_cyber_panel(static_fb, 4, 3, 54, 19, 4, t->accent, t->panel, t->warn);
        hud_fb_text(static_fb, 9, 9, "< LIST", 1, t->warn);
        hud_fb_cyber_panel(static_fb, 62, 3, 48, 19, 3, t->primary, t->panel, t->accent);
        hud_fb_text(static_fb, 68, 9, "< PREV", 1, t->primary);
        hud_fb_cyber_panel(static_fb, 114, 3, 150, 19, 4, t->primary, t->panel, t->accent);
        static const char * const tits[7] = {
            "60G RADAR 1RX R/D", "6-AXIS IMU BMI270", "ENV SHT40+DPS368",
            "MAGNETOMETER BMM350", "STEREO PDM AUDIO", "WIFI SPECTRUM CYW", "BLE PROXIMITY CYW"
        };
        hud_fb_text(static_fb, 122, 9, tits[detail_id % 7U], 1, t->text_hi);
        hud_fb_cyber_panel(static_fb, 268, 3, 48, 19, 3, t->primary, t->panel, t->accent);
        hud_fb_text(static_fb, 274, 9, "NEXT >", 1, t->primary);
        if (detail_id == SENS_RADAR) {
            hud_fb_cyber_panel(static_fb, 6, 26, 308, 196, 4, t->primary, t->panel, t->accent);
        } else {
            hud_fb_cyber_panel(static_fb, 6, 26, 308, 92, 4, t->primary, t->panel, t->accent);
            hud_fb_cyber_panel(static_fb, 6, 124, 308, 98, 4, t->accent, t->panel, t->primary);
        }
    } else if (screen == SCR_SETTINGS) {
        hud_fb_cyber_panel(static_fb, 4, 3, 62, 19, 4, t->accent, t->panel, t->warn);
        hud_fb_text(static_fb, 11, 9, "< HOME", 1, t->warn);
        hud_fb_text(static_fb, 76, 9, "KEPLER CONFIG", 1, t->text_hi);
        hud_fb_fill(static_fb, 4, 220, 312, 1, t->dim);
    }
}

static inline int hud_path_clamp_int(int v, int lo, int hi)
{
    return (v < lo) ? lo : (v > hi) ? hi : v;
}

/* Twelve-segment reticle rings use only integer/Q15 math (no libm). */
static inline void hud_path_reticle_ring(uint16_t *fb, int cx, int cy, int radius, uint16_t color)
{
    int first_x = cx + radius;
    int first_y = cy;
    int prev_x = first_x;
    int prev_y = first_y;
    for (int deg = 30; deg < 360; deg += 30) {
        int x = cx + ((radius * hud_q15_cos(deg)) / 32768);
        int y = cy + ((radius * hud_q15_sin(deg)) / 32768);
        hud_fb_line(fb, prev_x, prev_y, x, y, color);
        prev_x = x;
        prev_y = y;
    }
    hud_fb_line(fb, prev_x, prev_y, first_x, first_y, color);
}

static inline void hud_fb_draw_path_map(uint16_t *fb, const hud_state_t *st, const hud_theme_t *t)
{
    const int frame_x = 10, frame_y = 132, frame_w = 204, frame_h = 84;
    const bool compact = (st->theme_id & 1U) != 0U;
    const int mx = compact ? frame_x + 8 : frame_x;
    const int my = compact ? frame_y + 4 : frame_y;
    const int mw = compact ? frame_w - 16 : frame_w;
    const int mh = compact ? frame_h - 8 : frame_h;
    const int grid_x = compact ? 32 : 24;
    const int grid_y = compact ? 24 : 20;
    uint16_t grid_c = hud_rgb565_scale_pct(t->dim, 45U);
    uint16_t grid_major_c = hud_rgb565_scale_pct(t->dim, 70U);
    uint16_t node_halo_c = hud_rgb565_scale_pct(t->primary, 35U);
    uint16_t path_glow_c = hud_rgb565_scale_pct(t->accent, 25U);
    uint16_t scan_c = hud_rgb565_scale_pct(t->accent, 30U);
    uint16_t scan_lead_c = hud_rgb565_scale_pct(t->accent, 65U);
    uint16_t reticle_c = hud_rgb565_scale_pct(t->accent, 22U);
    hud_fb_fill(fb, frame_x, frame_y, frame_w, frame_h, hud_rgb565_scale_pct(t->bg, 80U));
    hud_fb_box(fb, frame_x, frame_y, frame_w, frame_h, grid_major_c);
    if (compact) {
        hud_fb_fill(fb, mx, my, mw, mh, hud_rgb565_scale_pct(t->bg, 65U));
        hud_fb_box(fb, mx, my, mw, mh, grid_major_c);
    }
    for (int gx = mx + grid_x; gx < mx + mw; gx += grid_x) hud_fb_line(fb, gx, my, gx, my + mh - 1, grid_c);
    for (int gy = my + grid_y; gy < my + mh; gy += grid_y) hud_fb_line(fb, mx, gy, mx + mw - 1, gy, grid_c);
    for (int gx = mx + grid_x * 2; gx < mx + mw; gx += grid_x * 2) hud_fb_line(fb, gx, my, gx, my + mh - 1, grid_major_c);
    for (int gy = my + grid_y * 2; gy < my + mh; gy += grid_y * 2) hud_fb_line(fb, mx, gy, mx + mw - 1, gy, grid_major_c);
    int reticle_cx = mx + mw / 2;
    int reticle_cy = my + mh / 2;
    int reticle_r = mh / 2 - 4;
    hud_path_reticle_ring(fb, reticle_cx, reticle_cy, reticle_r, reticle_c);
    hud_path_reticle_ring(fb, reticle_cx, reticle_cy, reticle_r / 2, grid_c);
    hud_fb_line(fb, reticle_cx - reticle_r, reticle_cy, reticle_cx + reticle_r, reticle_cy, grid_c);
    hud_fb_line(fb, reticle_cx, reticle_cy - reticle_r, reticle_cx, reticle_cy + reticle_r, grid_c);
    int scan_x = mx + 4 + (int)((uint32_t)((int)st->anim_phase) % (uint32_t)(mw - 8));
    if (scan_x > mx + 5) {
        hud_fb_line(fb, scan_x - 2, my + 3, scan_x - 2, my + mh - 4, scan_c);
    }
    hud_fb_line(fb, scan_x, my + 3, scan_x, my + mh - 4, scan_lead_c);
    /* Sci-fi reticle ticks; telemetry and interactive regions remain fixed. */
    hud_fb_line(fb, mx + mw / 2 - 4, my, mx + mw / 2 + 4, my, t->accent);
    hud_fb_line(fb, mx + mw / 2 - 4, my + mh - 1, mx + mw / 2 + 4, my + mh - 1, t->accent);
    hud_fb_line(fb, mx, my + mh / 2 - 4, mx, my + mh / 2 + 4, t->accent);
    hud_fb_line(fb, mx + mw - 1, my + mh / 2 - 4, mx + mw - 1, my + mh / 2 + 4, t->accent);
    /* Tactical corner brackets on the outer frame */
    hud_fb_line(fb, frame_x, frame_y, frame_x + 10, frame_y, t->primary);
    hud_fb_line(fb, frame_x, frame_y, frame_x, frame_y + 8, t->primary);
    hud_fb_line(fb, frame_x + frame_w - 11, frame_y, frame_x + frame_w - 1, frame_y, t->primary);
    hud_fb_line(fb, frame_x + frame_w - 1, frame_y, frame_x + frame_w - 1, frame_y + 8, t->primary);
    hud_fb_line(fb, frame_x, frame_y + frame_h - 1, frame_x + 10, frame_y + frame_h - 1, t->primary);
    hud_fb_line(fb, frame_x, frame_y + frame_h - 9, frame_x, frame_y + frame_h - 1, t->primary);
    hud_fb_line(fb, frame_x + frame_w - 11, frame_y + frame_h - 1, frame_x + frame_w - 1, frame_y + frame_h - 1, t->primary);
    hud_fb_line(fb, frame_x + frame_w - 1, frame_y + frame_h - 9, frame_x + frame_w - 1, frame_y + frame_h - 1, t->primary);

    uint8_t n = st->path_count;
    if (n > 64U) n = 64U;
    int32_t min_x = -50, max_x = 50, min_y = -50, max_y = 50;
    for (uint8_t i = 0U; i < n; i++) {
        uint8_t idx = (n < 64U) ? i : (uint8_t)((st->path_head + i) & 63U);
        int32_t px = st->path_x[idx];
        int32_t py = st->path_y[idx];
        if (px < min_x) min_x = px;
        if (px > max_x) max_x = px;
        if (py < min_y) min_y = py;
        if (py > max_y) max_y = py;
    }
    int32_t span_x = max_x - min_x + 30;
    int32_t span_y = max_y - min_y + 30;
    if (span_x < 100) span_x = 100;
    if (span_y < 100) span_y = 100;
    int32_t cx_w = (min_x + max_x) / 2;
    int32_t cy_w = (min_y + max_y) / 2;
    /* Uniform scale (cm -> px) so aspect ratio stays true */
    int32_t sc_x = ((mw - 16) * 256) / span_x;
    int32_t sc_y = ((mh - 14) * 256) / span_y;
    int32_t sc = (sc_x < sc_y) ? sc_x : sc_y;
    if (sc < 1) sc = 1;

    int ox = mx + mw / 2 + (int)(((0 - cx_w) * sc) >> 8);
    int oy = my + mh / 2 - (int)(((0 - cy_w) * sc) >> 8);
    if (ox >= mx + 3 && ox < mx + mw - 3 && oy >= my + 3 && oy < my + mh - 3) {
        hud_fb_line(fb, ox - 3, oy, ox + 3, oy, t->warn);
        hud_fb_line(fb, ox, oy - 3, ox, oy + 3, t->warn);
    }

    int cur_sx = mx + mw / 2, cur_sy = my + mh / 2;
    int prev_sx = cur_sx, prev_sy = cur_sy;
    for (uint8_t i = 0U; i < n; i++) {
        uint8_t idx = (n < 64U) ? i : (uint8_t)((st->path_head + i) & 63U);
        int sx = mx + mw / 2 + (int)(((st->path_x[idx] - cx_w) * sc) >> 8);
        int sy = my + mh / 2 - (int)(((st->path_y[idx] - cy_w) * sc) >> 8);
        if (sx < mx + 2) sx = mx + 2;
        if (sx > mx + mw - 3) sx = mx + mw - 3;
        if (sy < my + 2) sy = my + 2;
        if (sy > my + mh - 3) sy = my + mh - 3;
        if (i > 0U) {
            uint16_t lc = (i > (uint8_t)((n * 3U) / 4U)) ? t->text_hi :
                          (i > (uint8_t)(n / 2U)) ? t->accent : t->primary;
            if (i > (uint8_t)(n / 2U)) {
                /* Neon underlay on the recent half of the trace. */
                hud_fb_line(fb, prev_sx + 1, prev_sy + 1, sx + 1, sy + 1, path_glow_c);
            }
            hud_fb_line(fb, prev_sx, prev_sy, sx, sy, lc);
        }
        if ((i & 3U) == 0U) {
            hud_fb_fill(fb, sx - 2, sy - 2, 4, 4, node_halo_c);
            hud_fb_fill(fb, sx - 1, sy - 1, 2, 2, t->primary);
        }
        prev_sx = sx;
        prev_sy = sy;
        cur_sx = sx;
        cur_sy = sy;
    }

    if (n > 0U) {
        /* Current position + heading vector arrow (clamped inside map) */
        int hdeg = (int)st->path_yaw_deg - 90;
        int ax = cur_sx + ((10 * hud_q15_cos(hdeg)) / 32768);
        int ay = cur_sy + ((10 * hud_q15_sin(hdeg)) / 32768);
        ax = hud_path_clamp_int(ax, mx + 2, mx + mw - 3);
        ay = hud_path_clamp_int(ay, my + 2, my + mh - 3);
        if (cur_sx >= mx + 3 && cur_sx <= mx + mw - 4 &&
            cur_sy >= my + 3 && cur_sy <= my + mh - 4) {
            hud_fb_fill(fb, cur_sx - 3, cur_sy - 3, 6, 6, node_halo_c);
        }
        hud_fb_line(fb, cur_sx, cur_sy, ax, ay, t->warn);
        int fx = ax - cur_sx;
        int fy = ay - cur_sy;
        if (fx != 0 || fy != 0) {
            int bx = ax - (fx * 3) / 10;
            int by = ay - (fy * 3) / 10;
            int px = -fy;
            int py = fx;
            int w1x = hud_path_clamp_int(bx + (px * 2) / 10, mx + 2, mx + mw - 3);
            int w1y = hud_path_clamp_int(by + (py * 2) / 10, my + 2, my + mh - 3);
            int w2x = hud_path_clamp_int(bx - (px * 2) / 10, mx + 2, mx + mw - 3);
            int w2y = hud_path_clamp_int(by - (py * 2) / 10, my + 2, my + mh - 3);
            hud_fb_line(fb, ax, ay, w1x, w1y, t->warn);
            hud_fb_line(fb, ax, ay, w2x, w2y, t->warn);
        }
        hud_fb_fill(fb, cur_sx - 2, cur_sy - 2, 4, 4, t->text_hi);
    } else {
        hud_fb_text(fb, mx + 8, my + mh / 2 - 4, "NO PATH DATA", 1, t->text_muted);
    }

    /* Right-side tactical telemetry */
    char pbuf[32];
    const int rx = 220;
    hud_fb_fill(fb, rx, 132, 3, 8, t->accent);
    hud_fb_text(fb, rx + 6, 132, compact ? "NAV//HOLO" : "2D PATH MAP", 1, t->accent);
    hud_fb_fill(fb, rx + 86, 132, 4, 4,
                ((uint32_t)((int)st->anim_phase) & 1U) ? t->warn : scan_c);
    hud_fb_line(fb, rx, 141, 311, 141, grid_c);
    size_t p = 0U;
    p = hud_str_append(pbuf, sizeof(pbuf), p, "DST:");
    p = hud_fmt_fixed_append(pbuf, sizeof(pbuf), p, st->path_dist_m, 2U);
    (void)hud_str_append(pbuf, sizeof(pbuf), p, "M");
    hud_fb_text(fb, rx, 146, pbuf, 1, t->primary);

    p = 0U;
    p = hud_str_append(pbuf, sizeof(pbuf), p, "YAW:");
    p = hud_fmt_i32_append(pbuf, sizeof(pbuf), p, (int32_t)st->path_yaw_deg, 1U, ' ');
    (void)hud_str_append(pbuf, sizeof(pbuf), p, "D");
    hud_fb_text(fb, rx, 160, pbuf, 1, t->warn);

    p = 0U;
    p = hud_str_append(pbuf, sizeof(pbuf), p, "PTS:");
    p = hud_fmt_i32_append(pbuf, sizeof(pbuf), p, (int32_t)n, 1U, ' ');
    (void)hud_str_append(pbuf, sizeof(pbuf), p, "/64");
    hud_fb_text(fb, rx, 174, pbuf, 1, t->text_hi);

    uint16_t status_c = st->mag_ok ? t->accent : t->warn;
    hud_fb_fill(fb, rx, 186, 92, 12, hud_rgb565_scale_pct(status_c, 25U));
    hud_fb_fill(fb, rx, 186, 2, 12, status_c);
    hud_fb_text(fb, rx + 6, 188, st->mag_ok ? "MAG:ALIGN" : "IMU:ONLY", 1, status_c);
    hud_fb_line(fb, rx + 80, 188, rx + 88, 196, hud_rgb565_scale_pct(status_c, 45U));
    hud_fb_line(fb, rx, 201, 311, 201, grid_c);
    hud_fb_text(fb, rx, 204, "[P] GRAPH", 1, t->text_muted);
}

/* =========================================================================
 * DYNAMIC RENDERER WITH DIRTY-RECT TRACKING & RATE-GATING
 * ========================================================================= */
static inline void hud_dirty_add(hud_dirty_list_t *dirty, uint16_t x, uint16_t y, uint16_t w, uint16_t h)
{
    if (!dirty || dirty->count >= 16U || w == 0U || h == 0U) return;
    dirty->rects[dirty->count].x = x;
    dirty->rects[dirty->count].y = y;
    dirty->rects[dirty->count].w = w;
    dirty->rects[dirty->count].h = h;
    dirty->count++;
}

static inline void hud_render_dynamic(const hud_state_t *st, const uint16_t *static_fb, uint16_t *work_fb,
                                      const uint16_t *orb_fb, hud_dirty_list_t *dirty)
{
    if (!st || !static_fb || !work_fb || !dirty) return;
    dirty->count = 0U;

    const hud_theme_t *t = hud_get_theme(st->theme_id);
    hud_render_cache_t *c = &hud_render_cache;
    bool full = (!c->valid) ||
                (c->prev_screen != (uint8_t)st->screen) ||
                (c->prev_theme  != st->theme_id) ||
                (c->prev_detail != (uint8_t)st->detail_id);

    if (full) {
        hud_fb_copy_rect(static_fb, work_fb, 0U, 0U, HUD_W, HUD_H);
    }

    char buf[48];

    if (st->screen == SCR_MAIN) {
        /* 1. Uptime + live bus heartbeat: ~10 Hz */
        if (full || st->uptime_sec != c->prev_uptime_sec || (c->tick_div & 1U) == 0U) {
            if (!full) hud_fb_copy_rect(static_fb, work_fb, 12U, 7U, 68U, 10U);
            size_t p = 0U;
            p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)((st->uptime_sec / 60U) % 60U), 2U, '0');
            p = hud_str_append(buf, sizeof(buf), p, ":");
            (void)hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)(st->uptime_sec % 60U), 2U, '0');
            hud_fb_text(work_fb, 14, 8, buf, 1, t->primary);
            for (int hb = 0; hb < 4; hb++) {
                int hh = 2 + (int)((st->anim_phase + (uint32_t)hb * 2U + st->audio_pulse) % 6U);
                uint16_t hc = (st->radar_tgt_count > 0U && hb == 3) ? t->warn :
                              ((hb & 1) ? t->accent : t->primary);
                hud_fb_fill(work_fb, 54 + hb * 5, 16 - hh, 3, hh, hc);
            }
            if (!full) hud_dirty_add(dirty, 12U, 7U, 68U, 10U);
            c->prev_uptime_sec = st->uptime_sec;
        }

        /* 2. (MUTE replaced by static PATH MAP shortcut on bottom-left) */

        /* 3. Wave 2x2 matrix: open corner-ticked selector tiles (no heavy boxes) */
        if (full || st->wave_src != c->prev_wave_src) {
            static const char * const tl[4] = { "01 RDR", "02 IMU", "03 ENV", "04 MIC" };
            if (!full) hud_fb_copy_rect(static_fb, work_fb, 220U, 29U, 92U, 62U);
            for (uint8_t i = 0U; i < 4U; i++) {
                int tx = 220 + (int)(i % 2U) * 47;
                int ty = 29 + (int)(i / 2U) * 32;
                bool active = (st->wave_src == i);
                hud_fb_fill(work_fb, tx, ty, 45, 30, active ? t->dim : t->panel);
                hud_fb_box(work_fb, tx, ty, 45, 30,
                           active ? t->accent : hud_rgb565_scale_pct(t->dim, 35U));
                hud_fb_fill(work_fb, tx, ty + 28, 45, 2, active ? t->warn : t->dim);
                if (active) {
                    hud_fb_line(work_fb, tx + 3, ty + 3, tx + 10, ty + 3, t->warn);
                    hud_fb_line(work_fb, tx + 3, ty + 3, tx + 3, ty + 10, t->warn);
                }
                hud_fb_text(work_fb, tx + 4, ty + 11, tl[i], 1, active ? t->text_hi : t->primary);
            }
            if (!full) hud_dirty_add(dirty, 220U, 29U, 92U, 62U);
        }

        /* 4. Center Core: Layout 0=CYBER Orb, 1=COMPACT Orb+Telemetry, 2=TACTICAL Scope */
        if (st->layout_id == 2U) {
            if (full || (c->tick_div % 3U) == 0U) {
                hud_fb_fill(work_fb, 120, 39, ORB_W, ORB_H, hud_rgb565_scale_pct(t->bg, 75U));
                int scx = 164, scy = 77;
                hud_path_reticle_ring(work_fb, scx, scy, 32, t->dim);
                hud_path_reticle_ring(work_fb, scx, scy, 16, hud_rgb565_scale_pct(t->primary, 55U));
                hud_fb_line(work_fb, scx - 34, scy, scx + 34, scy, t->dim);
                hud_fb_line(work_fb, scx, scy - 34, scx, scy + 34, t->dim);
                int hdeg = (int)st->heading_deg - 90;
                int hx = scx + ((28 * hud_q15_cos(hdeg)) / 32768);
                int hy = scy + ((28 * hud_q15_sin(hdeg)) / 32768);
                hud_fb_line(work_fb, scx, scy, hx, hy, t->warn);
                /* One RX: range marker stays on the vertical range axis; no AoA. */
                if (st->radar_stream_ok && st->radar_target_active) {
                    int tr = 6 + (int)st->radar_peak_bin * 3 / 2;
                    if (tr > 30) tr = 30;
                    hud_fb_fill(work_fb, scx - 2, scy - tr - 2, 5, 5, t->warn);
                }
                hud_fb_fill(work_fb, scx - 2, scy - 2, 4, 4, t->text_hi);
                size_t p = 0U;
                p = hud_str_append(buf, sizeof(buf), p, "ANM:");
                p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)st->anom_score, 2U, ' ');
                (void)hud_str_append(buf, sizeof(buf), p, "%");
                hud_fb_text(work_fb, 134, 114, buf, 1, (st->anom_score >= 60U) ? t->warn : t->primary);
                if (!full) hud_dirty_add(dirty, 120U, 39U, ORB_W, ORB_H);
            }
        } else if (orb_fb && st->orb_ack_seq > 0U && (full || st->orb_ack_seq != c->prev_orb_ack_seq)) {
            for (uint16_t oy = 0U; oy < ORB_H; oy++) {
                memcpy(&work_fb[(uint32_t)(39U + oy) * HUD_W + 120U],
                       &orb_fb[(uint32_t)oy * ORB_W],
                       (size_t)ORB_W * sizeof(uint16_t));
            }
            if (st->layout_id == 1U) {
                size_t p = 0U;
                p = hud_str_append(buf, sizeof(buf), p, "M");
                p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)st->mag_tot, 2U, '0');
                p = hud_str_append(buf, sizeof(buf), p, " H");
                p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)st->heading_deg, 3U, '0');
                (void)hud_str_append(buf, sizeof(buf), p, "D");
                hud_fb_text(work_fb, 126, 113, buf, 1, t->accent);
            }
            if (!full) hud_dirty_add(dirty, 120U, 39U, ORB_W, ORB_H);
            c->prev_orb_ack_seq = st->orb_ack_seq;
        }

        /* 5. Staggered Element-by-Element Updates (lively, never full-screen at once) */
        bool wave_due = full || ((c->tick_div & 1U) == 0U) ||
                        (st->wave_src != c->prev_wave_src) ||
                        (st->radar_stream_ok != c->prev_radar_ok);
        if (wave_due) {
            static const char * const wlbl[4] = { "60G RAW", "IMU ACC", "ENV TMP", "PDM MIC" };
            if (!full) hud_fb_copy_rect(static_fb, work_fb, 8U, 27U, 100U, 78U);
            hud_fb_line(work_fb, 8, 27, 18, 27, t->accent);
            hud_fb_line(work_fb, 8, 27, 8, 37, t->accent);
            hud_fb_line(work_fb, 106, 104, 96, 104, t->dim);
            hud_fb_line(work_fb, 106, 104, 106, 94, t->dim);
            if (st->wave_src == 0U && !st->radar_stream_ok) {
                hud_fb_text(work_fb, 10, 29, wlbl[0], 1, t->warn);
                hud_fb_box(work_fb, 8, 39, 100, 64, t->dim);
                hud_fb_line(work_fb, 10, 71, 105, 71, t->dim);
                hud_fb_fill(work_fb, 20, 62, 76, 16, t->dim);
                hud_fb_text(work_fb, 26, 66, "NO CONN", 1, t->warn);
            } else {
                const float *wp = (st->wave_src == 1U) ? st->f_acc[2] :
                                  (st->wave_src == 2U) ? st->f_env1[0] :
                                  (st->wave_src == 3U) ? st->f_mic[0] : st->f_rdr_raw;
                float mspan = (st->wave_src == 1U) ? 0.05f : (st->wave_src == 2U) ? 0.25f :
                              (st->wave_src == 0U) ? 1.0f : 50.0f;
                const char *lbl = wlbl[st->wave_src % 4U];
                if (st->wave_src == 0U && st->radar_tgt_count > 0U) {
                    size_t rp = 0U;
                    rp = hud_str_append(buf, sizeof(buf), rp, "60G T:");
                    (void)hud_fmt_i32_append(buf, sizeof(buf), rp, (int32_t)st->radar_tgt_count, 1U, '0');
                    lbl = buf;
                }
                hud_fb_draw_auto_graph(work_fb, 8, 39, 100, 64, wp, NULL, NULL, mspan, lbl, NULL, t);
                if (st->wave_src == 0U) {
                    for (int rb = 0; rb < 16; rb++) {
                        uint8_t rv = st->radar_bins[rb];
                        uint16_t rc = (rv >= 28U) ? t->warn : ((rv >= 10U) ? t->accent : t->dim);
                        hud_fb_fill(work_fb, 10 + rb * 6, 102, 4, 2, rc);
                    }
                }
            }
            if (!full) hud_dirty_add(dirty, 8U, 27U, 100U, 78U);
        }
        c->prev_wave_src = st->wave_src;
        c->prev_radar_ok = st->radar_stream_ok;

        /* 5b. IMU Gauge: ~7.3 Hz (phase 1 of 3) */
        if (full || (c->tick_div % 3U) == 1U) {
            if (!full) hud_fb_copy_rect(static_fb, work_fb, 118U, 150U, 42U, 62U);
            hud_fb_line(work_fb, 118, 150, 126, 150, t->accent);
            hud_fb_line(work_fb, 118, 150, 118, 158, t->accent);
            hud_fb_line(work_fb, 158, 211, 150, 211, t->dim);
            hud_fb_line(work_fb, 158, 211, 158, 203, t->dim);
            hud_fb_arc_gauge(work_fb, 139, 172, 18, (int)st->imu_pct, (int)st->anim_phase, t->primary, t->dim);
            size_t p = 0U;
            p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)st->imu_pct, 2U, ' ');
            (void)hud_str_append(buf, sizeof(buf), p, "%");
            hud_fb_text(work_fb, 129, 169, buf, 1, t->text_hi);
            p = 0U;
            p = hud_fmt_fixed_append(buf, sizeof(buf), p, st->accel_g, 1U);
            (void)hud_str_append(buf, sizeof(buf), p, "G");
            hud_fb_text(work_fb, 127, 198, buf, 1, t->accent);
            if (!full) hud_dirty_add(dirty, 118U, 150U, 42U, 62U);
        }

        /* 5c. ENV Gauge: ~7.3 Hz (phase 2 of 3) */
        if (full || (c->tick_div % 3U) == 2U) {
            if (!full) hud_fb_copy_rect(static_fb, work_fb, 168U, 150U, 42U, 62U);
            hud_fb_line(work_fb, 168, 150, 176, 150, t->accent);
            hud_fb_line(work_fb, 168, 150, 168, 158, t->accent);
            hud_fb_line(work_fb, 208, 211, 200, 211, t->dim);
            hud_fb_line(work_fb, 208, 211, 208, 203, t->dim);
            hud_fb_arc_gauge(work_fb, 189, 172, 18, (int)st->env_pct, (int)st->anim_phase + 8, t->accent, t->dim);
            size_t p = 0U;
            p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)st->env_pct, 2U, ' ');
            (void)hud_str_append(buf, sizeof(buf), p, "%");
            hud_fb_text(work_fb, 180, 169, buf, 1, t->text_hi);
            p = 0U;
            p = hud_fmt_fixed_append(buf, sizeof(buf), p, st->temp_c, 1U);
            (void)hud_str_append(buf, sizeof(buf), p, "C");
            hud_fb_text(work_fb, 173, 198, buf, 1, t->primary);
            if (!full) hud_dirty_add(dirty, 168U, 150U, 42U, 62U);
        }

        /* 5d. Atmos / RF: ~5.5 Hz (phase 1 of 4) */
        if (full || (c->tick_div % 4U) == 1U) {
            if (!full) hud_fb_copy_rect(static_fb, work_fb, 220U, 103U, 92U, 40U);
            hud_fb_fill(work_fb, 220, 103, 2, 40, t->accent);
            size_t p = 0U;
            p = hud_str_append(buf, sizeof(buf), p, "P:");
            p = hud_fmt_fixed_append(buf, sizeof(buf), p, st->press_hpa, 1U);
            p = hud_str_append(buf, sizeof(buf), p, " H:");
            p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)st->hum_pct, 2U, ' ');
            (void)hud_str_append(buf, sizeof(buf), p, "%");
            hud_fb_text(work_fb, 222, 105, buf, 1, t->primary);

            p = 0U;
            p = hud_str_append(buf, sizeof(buf), p, "WIFI:");
            (void)hud_str_append(buf, sizeof(buf), p, st->wifi_init_ok ? (st->wifi_ap_count ? "SCAN" : "RDY") : "NO");
            hud_fb_text(work_fb, 222, 118, buf, 1, st->wifi_init_ok ? t->primary : t->warn);
            int wbars = !st->wifi_init_ok ? 0 : (st->wifi_ap_count ? 4 : 2);
            hud_fb_rssi_bars(work_fb, 294, 117, wbars, t->accent, t->dim);

            p = 0U;
            p = hud_str_append(buf, sizeof(buf), p, "BLE:");
            if (!st->ble_init_ok) {
                (void)hud_str_append(buf, sizeof(buf), p, "NO");
            } else if (st->ble_dev_count > 0U) {
                p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)st->ble_best_rssi, 1U, ' ');
                (void)hud_str_append(buf, sizeof(buf), p, "DB");
            } else {
                (void)hud_str_append(buf, sizeof(buf), p, "SCAN");
            }
            hud_fb_text(work_fb, 222, 131, buf, 1, st->ble_init_ok ? t->accent : t->warn);
            int bbars = !st->ble_init_ok ? 0 : (st->ble_dev_count ? 4 : 1);
            hud_fb_rssi_bars(work_fb, 294, 130, bbars, t->primary, t->dim);
            if (!full) hud_dirty_add(dirty, 220U, 103U, 92U, 40U);
        }

        /* 6. CPU Load: ~4.4 Hz (phase 3 of 5) or on value change */
        if (full || st->m33_load_pct != c->prev_m33 || st->m55_load_pct != c->prev_m55 || (c->tick_div % 5U) == 3U) {
            if (!full) hud_fb_copy_rect(static_fb, work_fb, 220U, 165U, 92U, 50U);
            hud_fb_fill(work_fb, 220, 165, 2, 50, t->accent);
            hud_fb_line(work_fb, 220, 165, 311, 165, t->dim);
            uint8_t m33 = (st->m33_load_pct > 100U) ? 100U : st->m33_load_pct;
            uint8_t m55 = (st->m55_load_pct > 100U) ? 100U : st->m55_load_pct;

            size_t p = 0U;
            p = hud_str_append(buf, sizeof(buf), p, "CM33: ");
            p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)m33, 3U, ' ');
            (void)hud_str_append(buf, sizeof(buf), p, "%");
            hud_fb_text(work_fb, 222, 167, buf, 1, t->primary);
            hud_fb_fill(work_fb, 304, 169, 4, 4, (st->anim_phase & 4U) ? t->text_hi : t->primary);
            hud_fb_seg_bar(work_fb, 222, 178, 88, 9, (int)m33, (m33 > 80U) ? t->warn : t->primary, t->dim);

            p = 0U;
            p = hud_str_append(buf, sizeof(buf), p, "CM55: ");
            p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)m55, 3U, ' ');
            (void)hud_str_append(buf, sizeof(buf), p, "%");
            hud_fb_text(work_fb, 222, 192, buf, 1, t->accent);
            hud_fb_fill(work_fb, 304, 194, 4, 4, (st->anim_phase & 4U) ? t->accent : t->text_hi);
            hud_fb_seg_bar(work_fb, 222, 203, 88, 9, (int)m55, (m55 > 80U) ? t->warn : t->accent, t->dim);

            if (!full) hud_dirty_add(dirty, 220U, 165U, 92U, 50U);
            c->prev_m33 = st->m33_load_pct;
            c->prev_m55 = st->m55_load_pct;
        }

        /* 7. Footer: on toast state/text change or 4 Hz (never 22 Hz!) */
        bool toast_active = (st->toast_ticks > 0U);
        bool toast_changed = (toast_active != c->prev_toast_active) ||
                             (toast_active && strncmp(c->prev_toast_msg, st->toast_msg, sizeof(c->prev_toast_msg)) != 0);
        if (full || toast_changed || (!toast_active && (c->tick_div % 5U) == 0U)) {
            if (toast_active) {
                hud_fb_fill(work_fb, 6, 223, 308, 13, t->dim);
                hud_fb_box(work_fb, 6, 223, 308, 13, (st->anim_phase & 2U) ? t->warn : t->accent);
                hud_fb_fill(work_fb, 9, 227, 4, 5, t->warn);
                hud_fb_text(work_fb, 17, 226, st->toast_msg, 1, t->text_hi);
                memcpy(c->prev_toast_msg, st->toast_msg, sizeof(c->prev_toast_msg));
            } else {
                hud_fb_fill(work_fb, 6, 223, 308, 13, t->bg);
                hud_fb_fill(work_fb, 6, 222, 308, 1, t->dim);
                hud_fb_fill(work_fb, 8, 227, 3, 5, (st->anim_phase & 4U) ? t->accent : t->primary);
                hud_fb_text(work_fb, 14, 226,
                            ((st->uptime_sec / 6U) & 1U) ? "KEPLER-E84 // U55 NPU" : "KEPLER-E84 ONLINE",
                            1, t->primary);
                int off = (int)(st->anim_phase % 12U);
                for (int lx = 186 + off; lx <= 300; lx += 12) {
                    hud_fb_line(work_fb, lx, 234, lx + 5, 225, t->dim);
                    hud_fb_line(work_fb, lx + 1, 234, lx + 6, 225, t->accent);
                }
                c->prev_toast_msg[0] = '\0';
            }
            if (!full) hud_dirty_add(dirty, 6U, 223U, 308U, 13U);
            c->prev_toast_active = toast_active;
        }
    } else if (st->screen == SCR_SENSORS) {
        uint8_t sens_mask = 0U;
        if (st->radar_stream_ok) sens_mask |= (1U << 0);
        if (st->imu_ok)          sens_mask |= (1U << 1);
        sens_mask |= (1U << 2);
        if (st->mag_ok)          sens_mask |= (1U << 3);
        sens_mask |= (1U << 4);
        if (st->wifi_init_ok)    sens_mask |= (1U << 5);
        if (st->ble_init_ok)     sens_mask |= (1U << 6);

        if (full || sens_mask != c->prev_sens_mask || (c->tick_div % 5U) == 0U) {
            const char *badges[7] = {
                st->radar_stream_ok ? "LIVE" : "NO CONN",
                st->imu_ok ? "LIVE" : "NO CONN",
                "LIVE",
                st->mag_ok ? "LIVE" : "NO CONN",
                "LIVE",
                st->wifi_init_ok ? "LIVE SCAN" : "NO CONN",
                st->ble_init_ok ? "LIVE SCAN" : "NO CONN"
            };
            for (int i = 0; i < 7; i++) {
                int bx = (i < 4) ? 8 : 164;
                int by = 30 + (i % 4) * 48;
                bool ok = (((sens_mask >> i) & 1U) != 0U);
                if (!full) hud_fb_copy_rect(static_fb, work_fb, (uint16_t)(bx + 6), (uint16_t)(by + 21), 136U, 15U);
                /* Status dot + badge on left */
                hud_fb_fill(work_fb, bx + 8, by + 26, 4, 4, ok ? t->accent : t->warn);
                hud_fb_text(work_fb, bx + 16, by + 24, badges[i], 1, ok ? t->accent : t->warn);

                /* Right-aligned live metric readout */
                size_t mp = 0U;
                buf[0] = '\0';
                if (i == 0 && st->radar_stream_ok) {
                    mp = hud_fmt_fixed_append(buf, sizeof(buf), mp, st->radar_snr_db, 1U);
                    mp = hud_str_append(buf, sizeof(buf), mp, "DB");
                } else if (i == 1 && st->imu_ok) {
                    mp = hud_fmt_fixed_append(buf, sizeof(buf), mp, st->accel_g, 1U);
                    mp = hud_str_append(buf, sizeof(buf), mp, "G");
                } else if (i == 2) {
                    mp = hud_fmt_fixed_append(buf, sizeof(buf), mp, st->temp_c, 1U);
                    mp = hud_str_append(buf, sizeof(buf), mp, "C");
                } else if (i == 3 && st->mag_ok) {
                    mp = hud_fmt_fixed_append(buf, sizeof(buf), mp, st->mag_tot, 1U);
                    mp = hud_str_append(buf, sizeof(buf), mp, "U");
                } else if (i == 4) {
                    mp = hud_fmt_i32_append(buf, sizeof(buf), mp, (int32_t)st->mic_l, 1U, ' ');
                } else if (i == 5 && st->wifi_init_ok) {
                    mp = hud_fmt_i32_append(buf, sizeof(buf), mp, (int32_t)st->wifi_ap_count, 1U, ' ');
                    mp = hud_str_append(buf, sizeof(buf), mp, "AP");
                } else if (i == 6 && st->ble_init_ok) {
                    mp = hud_fmt_i32_append(buf, sizeof(buf), mp, (int32_t)st->ble_dev_count, 1U, ' ');
                    mp = hud_str_append(buf, sizeof(buf), mp, "DV");
                }
                if (mp > 0U) {
                    hud_fb_text(work_fb, bx + 140 - (int)mp * 6, by + 24, buf, 1, t->text_hi);
                }
                if (!full) hud_dirty_add(dirty, (uint16_t)(bx + 6), (uint16_t)(by + 21), 136U, 15U);
            }
            c->prev_sens_mask = sens_mask;
        }

        uint8_t vp = st->vol_pct ? st->vol_pct : 70U;
        if (full || vp != c->prev_vol_pct) {
            if (!full) hud_fb_copy_rect(static_fb, work_fb, 212U, 186U, 52U, 16U);
            size_t p = 0U;
            p = hud_str_append(buf, sizeof(buf), p, "VOL:");
            p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)vp, 1U, ' ');
            (void)hud_str_append(buf, sizeof(buf), p, "%");
            hud_fb_text(work_fb, 215, 191, buf, 1, t->primary);
            if (!full) hud_dirty_add(dirty, 212U, 186U, 52U, 16U);
            c->prev_vol_pct = vp;
        }
    } else if (st->screen == SCR_DETAIL) {
        /* SCR_DETAIL: ~10 Hz live panels */
        if (full || (c->tick_div & 1U) == 0U) {
            /* TOP PANEL interior (or full PPI scope for SENS_RADAR) */
            if (!full) hud_fb_copy_rect(static_fb, work_fb, 8U, 28U, 304U, (st->detail_id == SENS_RADAR) ? 192U : 88U);
            if (st->detail_id == SENS_IMU) {
                /* Left Circular Target Reticle G-TILT (cx=49, cy=74, r=26) + Right ACC XYZ Graph */
                int icx = 49, icy = 74;
                hud_fb_text(work_fb, 18, 33, "G-TILT", 1, t->accent);
                for (int rr = 13; rr <= 26; rr += 13) {
                    for (int a = 0; a < 360; a += 6) {
                        int px = icx + ((rr * hud_q15_cos(a)) >> 15);
                        int py = icy + ((rr * hud_q15_sin(a)) >> 15);
                        hud_fb_px(work_fb, px, py, (rr == 26) ? t->primary : t->dim);
                    }
                }
                hud_fb_line(work_fb, icx - 28, icy, icx + 28, icy, t->grid);
                hud_fb_line(work_fb, icx, icy - 28, icx, icy + 28, t->grid);
                int gx_pt = icx + (int)(st->ax * 22.0f);
                int gy_pt = icy + (int)(st->ay * 22.0f);
                if (gx_pt < icx - 22) gx_pt = icx - 22;
                if (gx_pt > icx + 22) gx_pt = icx + 22;
                if (gy_pt < icy - 22) gy_pt = icy - 22;
                if (gy_pt > icy + 22) gy_pt = icy + 22;
                hud_fb_line(work_fb, icx, icy, gx_pt, gy_pt, t->accent);
                hud_fb_fill(work_fb, gx_pt - 2, gy_pt - 2, 5, 5, t->text_hi);

                size_t p = 0U;
                p = hud_str_append(buf, sizeof(buf), p, "A:");
                p = hud_fmt_fixed_append(buf, sizeof(buf), p, st->ax, 2U);
                p = hud_str_append(buf, sizeof(buf), p, " ");
                p = hud_fmt_fixed_append(buf, sizeof(buf), p, st->ay, 2U);
                p = hud_str_append(buf, sizeof(buf), p, " ");
                p = hud_fmt_fixed_append(buf, sizeof(buf), p, st->az, 2U);
                (void)hud_str_append(buf, sizeof(buf), p, "G");
                hud_fb_text(work_fb, 94, 29, buf, 1, t->primary);
                hud_fb_draw_auto_graph(work_fb, 94, 50, 214, 62, st->f_acc[0], st->f_acc[1], st->f_acc[2], 0.05f, "ACC", "XYZ", t);
            } else if (st->detail_id == SENS_ENV) {
                /* 3-Card KPI Hero: TEMP | HUM | BARO (open corner-bracketed cards) */
                hud_fb_cyber_panel(work_fb, 10, 30, 96, 82, 4, t->dim, t->bg, t->primary);
                hud_fb_text(work_fb, 18, 35, "TEMP C", 1, t->accent);
                size_t p = 0U;
                p = hud_fmt_fixed_append(buf, sizeof(buf), p, st->temp_c, 1U);
                (void)hud_str_append(buf, sizeof(buf), p, "C");
                hud_fb_text(work_fb, 18, 54, buf, 2, t->text_hi);
                hud_fb_seg_bar(work_fb, 18, 92, 80, 10, (int)st->env_pct, t->primary, t->dim);

                hud_fb_cyber_panel(work_fb, 112, 30, 96, 82, 4, t->dim, t->bg, t->accent);
                hud_fb_text(work_fb, 120, 35, "HUM %", 1, t->primary);
                p = 0U;
                p = hud_fmt_fixed_append(buf, sizeof(buf), p, st->hum_pct, 1U);
                (void)hud_str_append(buf, sizeof(buf), p, "%");
                hud_fb_text(work_fb, 120, 54, buf, 2, t->accent);
                hud_fb_seg_bar(work_fb, 120, 92, 80, 10, (int)st->hum_pct, t->accent, t->dim);

                hud_fb_cyber_panel(work_fb, 214, 30, 96, 82, 4, t->dim, t->bg, t->warn);
                hud_fb_text(work_fb, 222, 35, "BARO HPA", 1, t->warn);
                p = 0U;
                (void)hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)(st->press_hpa + 0.5f), 1U, ' ');
                hud_fb_text(work_fb, 222, 54, buf, 2, t->text_hi);
                p = 0U;
                p = hud_str_append(buf, sizeof(buf), p, "ALT:");
                p = hud_fmt_fixed_append(buf, sizeof(buf), p, st->alt_m, 0U);
                (void)hud_str_append(buf, sizeof(buf), p, "M");
                hud_fb_text(work_fb, 222, 78, buf, 1, t->primary);
                int bpct = (int)((st->press_hpa - 900.0f) * 0.7f);
                if (bpct < 10) bpct = 10;
                if (bpct > 100) bpct = 100;
                hud_fb_seg_bar(work_fb, 222, 92, 80, 10, bpct, t->warn, t->dim);
            } else if (st->detail_id == SENS_RADAR) {
                /* One-RX range/speed scope (cx=102, cy=124, R=84) + range spectrum + SNR */
                const int rcx = 102, rcy = 124, R = 84;
                uint16_t gc = hud_rgb565_scale_pct(t->dim, 55U);
                for (int gy = -80; gy <= 80; gy += 16) {
                    for (int gx = -80; gx <= 80; gx += 2) {
                        if (gx * gx + gy * gy <= R * R) hud_fb_px(work_fb, rcx + gx, rcy + gy, gc);
                    }
                }
                for (int gx = -80; gx <= 80; gx += 16) {
                    for (int gy = -80; gy <= 80; gy += 2) {
                        if (gx * gx + gy * gy <= R * R) hud_fb_px(work_fb, rcx + gx, rcy + gy, gc);
                    }
                }
                for (int rr = 21; rr <= 84; rr += 21) {
                    int step = (rr >= 80) ? 2 : 4;
                    for (int a = 0; a < 360; a += step) {
                        int px = rcx + ((rr * hud_q15_cos(a)) / 32768);
                        int py = rcy + ((rr * hud_q15_sin(a)) / 32768);
                        hud_fb_px(work_fb, px, py, (rr >= 80) ? t->accent : t->primary);
                    }
                }
                hud_fb_line(work_fb, rcx - R, rcy, rcx + R, rcy, t->dim);
                hud_fb_line(work_fb, rcx, rcy - R, rcx, rcy + R, t->dim);

                if (!st->radar_stream_ok) {
                    hud_fb_fill(work_fb, rcx - 36, rcy - 8, 72, 16, t->dim);
                    hud_fb_text(work_fb, rcx - 30, rcy - 4, "NO CONN", 1, t->warn);
                } else {
                    /* One-RX range-only display: peaks stay on the forward axis.
                     * No angle, x/y position, sweep direction, or synthetic trail. */
                    const uint16_t r_red = 0xF800U;
                    const uint16_t r_dim_red = 0x9000U;
                    for (uint8_t ti = 0U; ti < st->radar_tgt_count && ti < 4U; ti++) {
                        int bin = (int)st->radar_tgt_bin[ti];
                        if (bin < 1) bin = 1;
                        if (bin > 16) bin = 16;
                        int bx = rcx;
                        int by = rcy - (bin * 76) / 16;
                        hud_fb_line(work_fb, bx, by - 5, bx + 5, by, r_red);
                        hud_fb_line(work_fb, bx + 5, by, bx, by + 5, r_red);
                        hud_fb_line(work_fb, bx, by + 5, bx - 5, by, r_red);
                        hud_fb_line(work_fb, bx - 5, by, bx, by - 5, r_red);
                        hud_fb_fill(work_fb, bx - 1, by - 1, 3, 3, r_dim_red);
                    }
                    hud_fb_fill(work_fb, rcx - 3, rcy - 3, 6, 6, t->warn);
                    hud_fb_fill(work_fb, rcx - 1, rcy - 1, 2, 2, t->text_hi);

                    /* Right-side telemetry + Range Spectrum + Doppler */
                    hud_fb_fill(work_fb, 194, 32, 2, 184, t->accent);
                    size_t p = 0U;
                    p = hud_str_append(buf, sizeof(buf), p, "PEAKS: ");
                    p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)st->radar_tgt_count, 1U, ' ');
                    (void)hud_str_append(buf, sizeof(buf), p, st->radar_target_active ? " MOV" : " CLR");
                    hud_fb_text(work_fb, 202, 30, buf, 1, st->radar_target_active ? r_red : t->primary);
                    p = 0U;
                    p = hud_str_append(buf, sizeof(buf), p, "RNG:");
                    if (st->radar_target_active) {
                        p = hud_fmt_fixed_append(buf, sizeof(buf), p, st->radar_range_m, 2U);
                        (void)hud_str_append(buf, sizeof(buf), p, "M");
                    } else {
                        (void)hud_str_append(buf, sizeof(buf), p, "--.--");
                    }
                    hud_fb_text(work_fb, 202, 43, buf, 1, t->text_hi);
                    p = 0U;
                    p = hud_str_append(buf, sizeof(buf), p, "SPD:");
                    if (st->radar_target_active) {
                        p = hud_fmt_fixed_append(buf, sizeof(buf), p, st->radar_speed_mps, 2U);
                        (void)hud_str_append(buf, sizeof(buf), p, "M/S");
                    } else {
                        (void)hud_str_append(buf, sizeof(buf), p, "--.--");
                    }
                    hud_fb_text(work_fb, 202, 56, buf, 1, t->accent);
                    p = 0U;
                    p = hud_str_append(buf, sizeof(buf), p, "SNR:");
                    p = hud_fmt_fixed_append(buf, sizeof(buf), p, st->radar_snr_db, 1U);
                    (void)hud_str_append(buf, sizeof(buf), p, "DB");
                    hud_fb_text(work_fb, 202, 69, buf, 1, t->primary);

                    /* 16-Bin live range spectrum (0.326M .. 5.216M), red = detected peaks */
                    hud_fb_text(work_fb, 202, 84, "RANGE SPECTRUM", 1, t->accent);
                    hud_fb_fill(work_fb, 202, 134, 106, 1, t->dim);
                    for (int b = 0; b < 16; b++) {
                        int v = (int)st->radar_bins[b];
                        if (v > 100) v = 100;
                        int bh = (v * 38) / 100;
                        if (bh < 2) bh = 2;
                        bool is_pk = false;
                        for (uint8_t ti = 0U; ti < st->radar_tgt_count && ti < 4U; ti++) {
                            if ((int)st->radar_tgt_bin[ti] == (b + 1)) is_pk = true;
                        }
                        uint16_t bc = is_pk ? r_red : ((v > 40) ? t->accent : t->primary);
                        hud_fb_fill(work_fb, 204 + b * 6, 133 - bh, 4, bh, bc);
                    }
                    hud_fb_text(work_fb, 202, 137, "0.3M", 1, t->text_muted);
                    hud_fb_text(work_fb, 282, 137, "5.2M", 1, t->text_muted);
                    /* Raw IF peak-to-peak history; processed SNR remains in telemetry. */
                    hud_fb_draw_auto_graph(work_fb, 202, 160, 106, 54, st->f_rdr_raw, NULL, NULL, 1.0f, "RAW", "IF PP", t);
                }
            } else if (st->detail_id == SENS_MAG) {
                /* Left Compass Rose (cx=56, cy=72, r=34) with 45-deg ticks + pointed arrow needle */
                int ccx = 56, ccy = 72;
                for (int a = 0; a < 360; a += 6) {
                    int px = ccx + ((32 * hud_q15_cos(a)) >> 15);
                    int py = ccy + ((32 * hud_q15_sin(a)) >> 15);
                    hud_fb_px(work_fb, px, py, t->primary);
                }
                for (int a = 0; a < 360; a += 45) {
                    int tx0 = ccx + ((27 * hud_q15_cos(a)) >> 15);
                    int ty0 = ccy + ((27 * hud_q15_sin(a)) >> 15);
                    int tx1 = ccx + ((32 * hud_q15_cos(a)) >> 15);
                    int ty1 = ccy + ((32 * hud_q15_sin(a)) >> 15);
                    hud_fb_line(work_fb, tx0, ty0, tx1, ty1, t->dim);
                }
                hud_fb_text(work_fb, ccx - 2, ccy - 41, "N", 1, t->warn);
                hud_fb_text(work_fb, ccx - 2, ccy + 34, "S", 1, t->text_muted);
                hud_fb_text(work_fb, ccx + 35, ccy - 4, "E", 1, t->text_muted);
                hud_fb_text(work_fb, ccx - 41, ccy - 4, "W", 1, t->text_muted);
                if (!st->mag_ok) {
                    hud_fb_fill(work_fb, 20, 64, 72, 16, t->dim);
                    hud_fb_text(work_fb, 26, 68, "NO CONN", 1, t->warn);
                    hud_fb_text(work_fb, 110, 56, "COULD NOT CONNECT BMM350", 1, t->warn);
                } else {
                    int hdeg = (int)st->heading_deg - 90;
                    int nx = ccx + ((26 * hud_q15_cos(hdeg)) >> 15);
                    int ny = ccy + ((26 * hud_q15_sin(hdeg)) >> 15);
                    int bx = ccx - ((12 * hud_q15_cos(hdeg)) >> 15);
                    int by = ccy - ((12 * hud_q15_sin(hdeg)) >> 15);
                    int ax1 = ccx + ((18 * hud_q15_cos(hdeg + 14)) >> 15);
                    int ay1 = ccy + ((18 * hud_q15_sin(hdeg + 14)) >> 15);
                    int ax2 = ccx + ((18 * hud_q15_cos(hdeg - 14)) >> 15);
                    int ay2 = ccy + ((18 * hud_q15_sin(hdeg - 14)) >> 15);
                    hud_fb_line(work_fb, bx, by, nx, ny, t->warn);
                    hud_fb_line(work_fb, nx, ny, ax1, ay1, t->text_hi);
                    hud_fb_line(work_fb, nx, ny, ax2, ay2, t->text_hi);
                    hud_fb_fill(work_fb, ccx - 2, ccy - 2, 4, 4, t->accent);

                    /* Balanced open right-side field block */
                    hud_fb_fill(work_fb, 108, 32, 2, 78, t->primary);
                    size_t p = 0U;
                    p = hud_str_append(buf, sizeof(buf), p, "X:");
                    p = hud_fmt_fixed_append(buf, sizeof(buf), p, st->mag_x, 1U);
                    p = hud_str_append(buf, sizeof(buf), p, " Y:");
                    p = hud_fmt_fixed_append(buf, sizeof(buf), p, st->mag_y, 1U);
                    (void)hud_str_append(buf, sizeof(buf), p, "UT");
                    hud_fb_text(work_fb, 118, 38, buf, 1, t->primary);
                    p = 0U;
                    p = hud_str_append(buf, sizeof(buf), p, "Z:");
                    p = hud_fmt_fixed_append(buf, sizeof(buf), p, st->mag_z, 1U);
                    p = hud_str_append(buf, sizeof(buf), p, " |B|:");
                    p = hud_fmt_fixed_append(buf, sizeof(buf), p, st->mag_tot, 1U);
                    (void)hud_str_append(buf, sizeof(buf), p, "UT");
                    hud_fb_text(work_fb, 118, 54, buf, 1, t->accent);
                    p = 0U;
                    p = hud_str_append(buf, sizeof(buf), p, "HDG: ");
                    p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)st->heading_deg, 1U, ' ');
                    (void)hud_str_append(buf, sizeof(buf), p, " DEG");
                    hud_fb_text(work_fb, 118, 70, buf, 1, t->warn);
                    int bpct = (int)(st->mag_tot * 1.2f);
                    if (bpct > 100) bpct = 100;
                    hud_fb_seg_bar(work_fb, 118, 86, 176, 9, bpct, t->primary, t->dim);
                }
            } else if (st->detail_id == SENS_MIC) {
                size_t p = 0U;
                p = hud_str_append(buf, sizeof(buf), p, "PDM L:");
                p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)st->mic_l, 1U, ' ');
                p = hud_str_append(buf, sizeof(buf), p, " R:");
                (void)hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)st->mic_r, 1U, ' ');
                hud_fb_text(work_fb, 12, 29, buf, 1, t->primary);
                hud_fb_text(work_fb, 214, 29, "11-BAND EQ", 1, t->accent);
                /* Segmented 11-Band LED EQ Spectrum Bars + freq labels (open, no box) */
                hud_fb_fill(work_fb, 10, 101, 300, 1, t->dim);
                for (int b = 0; b < 11; b++) {
                    int lvl = (int)st->audio_mesh[1 + b][7];
                    if (lvl < 2) lvl = 2;
                    if (lvl > 13) lvl = 13;
                    int bx = 18 + b * 26;
                    for (int seg = 0; seg < 13; seg++) {
                        int sy = 96 - seg * 4;
                        if (seg < lvl) {
                            uint16_t bc = (seg >= 10) ? t->warn : ((seg >= 5) ? t->accent : t->primary);
                            hud_fb_fill(work_fb, bx, sy, 18, 3, bc);
                        } else {
                            hud_fb_fill(work_fb, bx, sy, 18, 3, hud_rgb565_scale_pct(t->dim, 45U));
                        }
                    }
                    int cap_y = 96 - lvl * 4;
                    if (cap_y >= 43) hud_fb_fill(work_fb, bx, cap_y, 18, 2, t->text_hi);
                }
                hud_fb_text(work_fb, 18, 106, "60", 1, t->text_muted);
                hud_fb_text(work_fb, 70, 106, "250", 1, t->text_muted);
                hud_fb_text(work_fb, 148, 106, "1K", 1, t->text_muted);
                hud_fb_text(work_fb, 224, 106, "4K", 1, t->text_muted);
                hud_fb_text(work_fb, 276, 106, "16K", 1, t->text_muted);
            } else if (st->detail_id == SENS_WIFI) {
                hud_fb_text(work_fb, 12, 30, st->wifi_status, 1, st->wifi_init_ok ? t->primary : t->warn);
                hud_fb_text(work_fb, 232, 30, "2.4/5GHZ", 1, t->accent);
                if (!st->wifi_init_ok) {
                    hud_fb_fill(work_fb, 16, 60, 180, 18, t->dim);
                    hud_fb_text(work_fb, 22, 65, "WIFI: COULD NOT CONNECT", 1, t->warn);
                } else {
                    for (uint8_t a = 0U; a < 3U; a++) {
                        int ry = 44 + (int)a * 22;
                        hud_fb_fill(work_fb, 12, ry + 18, 296, 1, t->dim);
                        hud_fb_fill(work_fb, 12, ry + 3, 2, 12, (a < st->wifi_ap_count) ? t->accent : t->dim);
                        if (a < st->wifi_ap_count) {
                            size_t p = 0U;
                            p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)(a + 1U), 1U, ' ');
                            p = hud_str_append(buf, sizeof(buf), p, ":");
                            p = hud_str_append_n(buf, sizeof(buf), p, st->wifi_aps[a].ssid, 14U);
                            p = hud_str_append(buf, sizeof(buf), p, " ");
                            p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)st->wifi_aps[a].rssi, 1U, ' ');
                            (void)hud_str_append(buf, sizeof(buf), p, "DBM");
                            hud_fb_text(work_fb, 18, ry + 6, buf, 1, (a == 0U) ? t->primary : t->accent);
                            int bars = (st->wifi_aps[a].rssi > -55) ? 4 : ((st->wifi_aps[a].rssi > -70) ? 3 : ((st->wifi_aps[a].rssi > -85) ? 2 : 1));
                            hud_fb_rssi_bars(work_fb, 284, ry + 5, bars, t->accent, t->dim);
                        } else {
                            size_t p = 0U;
                            p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)(a + 1U), 1U, ' ');
                            (void)hud_str_append(buf, sizeof(buf), p, ": -- SCANNING CHANNEL --");
                            hud_fb_text(work_fb, 18, ry + 6, buf, 1, t->text_muted);
                            hud_fb_rssi_bars(work_fb, 284, ry + 5, 0, t->accent, t->dim);
                        }
                    }
                }
            } else {
                hud_fb_text(work_fb, 12, 30, st->ble_status[0] ? st->ble_status : "BLE PROXIMITY SCAN", 1, t->accent);
                hud_fb_text(work_fb, 232, 30, "BLE 5.3", 1, t->primary);
                if (!st->ble_init_ok) {
                    hud_fb_fill(work_fb, 16, 60, 180, 18, t->dim);
                    hud_fb_text(work_fb, 22, 65, "BLE: COULD NOT CONNECT", 1, t->warn);
                } else {
                    for (uint8_t b = 0U; b < 3U; b++) {
                        int ry = 44 + (int)b * 22;
                        hud_fb_fill(work_fb, 12, ry + 18, 296, 1, t->dim);
                        hud_fb_fill(work_fb, 12, ry + 3, 2, 12, (b < st->ble_dev_count) ? t->primary : t->dim);
                        if (b < st->ble_dev_count) {
                            size_t p = 0U;
                            p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)(b + 1U), 1U, ' ');
                            p = hud_str_append(buf, sizeof(buf), p, ":");
                            p = hud_str_append_n(buf, sizeof(buf), p, st->ble_devs[b].name, 12U);
                            p = hud_str_append(buf, sizeof(buf), p, " ");
                            p = hud_fmt_fixed_append(buf, sizeof(buf), p, st->ble_devs[b].dist_m, 1U);
                            (void)hud_str_append(buf, sizeof(buf), p, "M");
                            hud_fb_text(work_fb, 18, ry + 6, buf, 1, (b == 0U) ? t->primary : t->accent);
                            int prox = 100 - (int)(st->ble_devs[b].dist_m * 10.0f);
                            if (prox < 10) prox = 10;
                            if (prox > 100) prox = 100;
                            hud_fb_seg_bar(work_fb, 224, ry + 5, 76, 9, prox, t->primary, t->dim);
                        } else {
                            size_t p = 0U;
                            p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)(b + 1U), 1U, ' ');
                            (void)hud_str_append(buf, sizeof(buf), p, ": -- ADVERTISING SLOT --");
                            hud_fb_text(work_fb, 18, ry + 6, buf, 1, t->text_muted);
                            hud_fb_seg_bar(work_fb, 224, ry + 5, 76, 9, 0, t->primary, t->dim);
                        }
                    }
                }
            }
            if (!full) hud_dirty_add(dirty, 8U, 28U, 304U, (st->detail_id == SENS_RADAR) ? 192U : 88U);

            /* BOTTOM PANEL interior (8, 126, 304, 94) - skipped for full-height SENS_RADAR PPI */
            if (st->detail_id != SENS_RADAR) {
            if (!full) hud_fb_copy_rect(static_fb, work_fb, 8U, 126U, 304U, 94U);
            if (st->detail_id == SENS_IMU) {
                size_t p = 0U;
                p = hud_str_append(buf, sizeof(buf), p, "GYR:");
                p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)st->gx, 1U, ' ');
                p = hud_str_append(buf, sizeof(buf), p, " ");
                p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)st->gy, 1U, ' ');
                p = hud_str_append(buf, sizeof(buf), p, " ");
                p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)st->gz, 1U, ' ');
                (void)hud_str_append(buf, sizeof(buf), p, " DPS");
                hud_fb_text(work_fb, 12, 128, buf, 1, t->accent);
                hud_fb_draw_auto_graph(work_fb, 10, 152, 300, 64, st->f_gyr[0], st->f_gyr[1], st->f_gyr[2], 3.0f, "GYR", "XYZ", t);
            } else if (st->detail_id == SENS_ENV) {
                size_t p = 0U;
                p = hud_str_append(buf, sizeof(buf), p, "BARO P:");
                p = hud_fmt_fixed_append(buf, sizeof(buf), p, st->press_hpa, 2U);
                p = hud_str_append(buf, sizeof(buf), p, "HPA ALT:");
                p = hud_fmt_fixed_append(buf, sizeof(buf), p, st->alt_m, 1U);
                (void)hud_str_append(buf, sizeof(buf), p, "M");
                hud_fb_text(work_fb, 12, 128, buf, 1, t->accent);
                hud_fb_draw_auto_graph(work_fb, 10, 152, 300, 64, st->f_prs, NULL, NULL, 0.3f, "BARO", "HPA", t);
            } else if (st->detail_id == SENS_RADAR) {
                if (!st->radar_stream_ok) {
                    hud_fb_text(work_fb, 16, 164, "RADAR TARGET: OFFLINE", 1, t->warn);
                } else {
                    /* Left: 2D Range-Time Waterfall (24 time cols x 16 range bins = 0.3M..5.2M) */
                    hud_fb_text(work_fb, 12, 128, "2D RANGE-TIME (M)", 1, t->accent);
                    hud_fb_text(work_fb, 10, 144, "5.2", 1, t->text_muted);
                    hud_fb_text(work_fb, 10, 173, "2.6", 1, t->text_muted);
                    hud_fb_text(work_fb, 10, 202, "0.3", 1, t->text_muted);
                    hud_fb_box(work_fb, 34, 142, 148, 68, t->dim);
                    for (int col = 0; col < 24; col++) {
                        uint8_t hi = (uint8_t)((st->radar_hist_head + (uint8_t)col) % 24U);
                        int cx = 36 + col * 6;
                        for (int b = 0; b < 16; b++) {
                            uint8_t val = st->radar_hist[hi][b];
                            int ry = 204 - b * 4;
                            uint16_t cc = (val > 65U) ? t->warn :
                                          (val > 35U) ? t->accent :
                                          (val > 12U) ? hud_rgb565_scale_pct(t->primary, (uint8_t)(25U + val)) :
                                                        hud_rgb565_scale_pct(t->bg, 75U);
                            hud_fb_fill(work_fb, cx, ry, 5, 3, cc);
                        }
                    }
                    /* Right: raw IF peak-to-peak history; SNR stays in readout */
                    size_t p = 0U;
                    p = hud_str_append(buf, sizeof(buf), p, "SNR:");
                    p = hud_fmt_fixed_append(buf, sizeof(buf), p, st->radar_snr_db, 1U);
                    (void)hud_str_append(buf, sizeof(buf), p, "DB");
                    hud_fb_text(work_fb, 190, 128, buf, 1, st->radar_target_active ? t->warn : t->primary);
                    hud_fb_draw_auto_graph(work_fb, 190, 152, 118, 64, st->f_rdr_raw, NULL, NULL, 1.0f, "RAW", "IF PP", t);
                }
            } else if (st->detail_id == SENS_MAG) {
                if (st->path_map_mode == 0U) {
                    hud_fb_draw_path_map(work_fb, st, t);
                } else if (!st->mag_ok) {
                    hud_fb_text(work_fb, 16, 164, "FIELD MAGNITUDE: OFFLINE", 1, t->warn);
                } else {
                    size_t p = 0U;
                    p = hud_str_append(buf, sizeof(buf), p, "FIELD:");
                    p = hud_fmt_fixed_append(buf, sizeof(buf), p, st->mag_tot, 1U);
                    (void)hud_str_append(buf, sizeof(buf), p, "UT 3-AXIS");
                    hud_fb_text(work_fb, 12, 128, buf, 1, t->warn);
                    hud_fb_draw_auto_graph(work_fb, 10, 152, 300, 64, st->f_mag[0], st->f_mag[1], st->f_mag[2], 2.0f, "MAG", "XYZ", t);
                }
            } else if (st->detail_id == SENS_MIC) {
                hud_fb_text(work_fb, 12, 128, "STEREO AUDIO AMPLITUDE", 1, t->accent);
                hud_fb_draw_auto_graph(work_fb, 10, 152, 300, 64, st->f_mic[0], st->f_mic[1], NULL, 100.0f, "ENV", "L/R", t);
            } else if (st->detail_id == SENS_WIFI) {
                if (!st->wifi_init_ok) {
                    hud_fb_text(work_fb, 16, 164, "WIFI RSSI: OFFLINE", 1, t->warn);
                } else {
                    size_t p = 0U;
                    p = hud_str_append(buf, sizeof(buf), p, "PEAK RSSI: ");
                    p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)st->wifi_best_rssi, 1U, ' ');
                    (void)hud_str_append(buf, sizeof(buf), p, " DBM");
                    hud_fb_text(work_fb, 12, 128, buf, 1, t->accent);
                    hud_fb_draw_auto_graph(work_fb, 10, 152, 300, 64, st->f_wifi, NULL, NULL, 10.0f, "WIFI", "DBM", t);
                }
            } else {
                if (!st->ble_init_ok) {
                    hud_fb_text(work_fb, 16, 164, "BLE DISTANCE: OFFLINE", 1, t->warn);
                } else {
                    size_t p = 0U;
                    p = hud_str_append(buf, sizeof(buf), p, "PEAK:");
                    p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)st->ble_best_rssi, 1U, ' ');
                    p = hud_str_append(buf, sizeof(buf), p, "DBM DIST:");
                    p = hud_fmt_fixed_append(buf, sizeof(buf), p, st->ble_best_dist_m, 1U);
                    (void)hud_str_append(buf, sizeof(buf), p, "M");
                    hud_fb_text(work_fb, 12, 128, buf, 1, t->accent);
                    hud_fb_draw_auto_graph(work_fb, 10, 152, 300, 64, st->f_ble, NULL, NULL, 10.0f, "BLE", "DBM", t);
                }
            }
            if (!full) hud_dirty_add(dirty, 8U, 126U, 304U, 94U);
            }
        }
    } else if (st->screen == SCR_SETTINGS) {
        if (full || (c->tick_div % 4U) == 0U) {
            if (!full) hud_fb_copy_rect(static_fb, work_fb, 174U, 2U, 144U, 21U);
            bool t0 = (st->settings_tab == 0U);
            hud_fb_cyber_panel(work_fb, 176, 3, 66, 19, 3, t0 ? t->warn : t->dim,
                               t0 ? hud_rgb565_scale_pct(t->primary, 28U) : t->panel, t0 ? t->text_hi : t->dim);
            hud_fb_text(work_fb, 189, 9, "SYS/AI", 1, t0 ? t->text_hi : t->text_muted);
            hud_fb_cyber_panel(work_fb, 246, 3, 70, 19, 3, !t0 ? t->warn : t->dim,
                               !t0 ? hud_rgb565_scale_pct(t->primary, 28U) : t->panel, !t0 ? t->text_hi : t->dim);
            hud_fb_text(work_fb, 257, 9, "SENS/RF", 1, !t0 ? t->text_hi : t->text_muted);
            if (!full) hud_dirty_add(dirty, 174U, 2U, 144U, 21U);

            if (!full) hud_fb_copy_rect(static_fb, work_fb, 4U, 26U, 312U, 192U);
            if (st->settings_tab == 0U) {
                static const char * const lay_n[3] = { "CYBER", "COMPACT", "TACTIC" };
                const char *lbl[8] = {
                    "ANOM", "VOICE", "SPEECH", "TACTIL",
                    "VOL",  "BRIGHT", "LAYOUT", "SCREEN"
                };
                const bool on[4] = { st->anom_en, st->va_en, !st->muted, st->tactile_en };
                for (int i = 0; i < 8; i++) {
                    int bx = (i & 1) ? 164 : 8;
                    int by = 28 + (i / 2) * 47;
                    bool act = (i < 4) ? on[i] : (i == 7 ? !st->screen_off : true);
                    hud_fb_cyber_panel(work_fb, bx, by, 148, 41, 4,
                                       act ? t->primary : t->dim,
                                       act ? hud_rgb565_scale_pct(t->primary, 16U) : t->panel,
                                       act ? t->accent : t->dim);
                    hud_fb_text(work_fb, bx + 8, by + 15, lbl[i], 1, t->text_hi);
                    if (i == 0) {
                        hud_fb_fill(work_fb, bx + 44, by + 12, 32, 16, act ? t->primary : t->dim);
                        hud_fb_text(work_fb, bx + 50, by + 16, act ? "ON" : "OF", 1, act ? t->bg : t->warn);
                        hud_fb_cyber_panel(work_fb, bx + 80, by + 10, 62, 20, 3, t->accent, t->panel, t->warn);
                        size_t tp = 0U;
                        tp = hud_str_append(buf, sizeof(buf), tp, "T:");
                        tp = hud_fmt_i32_append(buf, sizeof(buf), tp, (int32_t)st->anom_thresh, 2U, ' ');
                        (void)hud_str_append(buf, sizeof(buf), tp, "%");
                        hud_fb_text(work_fb, bx + 86, by + 16, buf, 1, t->warn);
                    } else if (i < 4) {
                        hud_fb_fill(work_fb, bx + 98, by + 12, 42, 16, act ? t->primary : t->dim);
                        hud_fb_text(work_fb, bx + 106, by + 16, act ? "ON" : "OFF", 1, act ? t->bg : t->warn);
                    } else if (i == 4 || i == 5) {
                        uint8_t val = (i == 4) ? st->vol_pct : st->bl_pct;
                        hud_fb_cyber_panel(work_fb, bx + 54, by + 10, 24, 20, 3, t->accent, t->panel, t->warn);
                        hud_fb_text(work_fb, bx + 63, by + 16, "-", 1, t->warn);
                        size_t p = 0U;
                        p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)val, 2U, ' ');
                        (void)hud_str_append(buf, sizeof(buf), p, "%");
                        hud_fb_text(work_fb, bx + 82, by + 16, buf, 1, t->accent);
                        hud_fb_cyber_panel(work_fb, bx + 118, by + 10, 24, 20, 3, t->accent, t->panel, t->warn);
                        hud_fb_text(work_fb, bx + 127, by + 16, "+", 1, t->warn);
                    } else if (i == 6) {
                        hud_fb_fill(work_fb, bx + 68, by + 12, 72, 16, t->accent);
                        hud_fb_text(work_fb, bx + 74, by + 16, lay_n[st->layout_id % 3U], 1, t->bg);
                    } else {
                        hud_fb_fill(work_fb, bx + 76, by + 12, 64, 16, t->warn);
                        hud_fb_text(work_fb, bx + 86, by + 16, "SLEEP", 1, t->bg);
                    }
                }
            } else {
                const char *sn[8] = {
                    "01 60G RDR", "02 BMI270", "03 SHT/DPS", "04 BMM350",
                    "05 PDM MIC", "06 WIFI",   "07 BLE",     "08 EXT LOG"
                };
                const bool sen[8] = {
                    st->en_radar, st->en_imu, st->en_env, st->en_mag,
                    st->en_mic, st->en_wifi, st->en_ble, st->en_log
                };
                for (int i = 0; i < 8; i++) {
                    int bx = (i & 1) ? 164 : 8;
                    int by = 28 + (i / 2) * 47;
                    bool act = sen[i];
                    hud_fb_cyber_panel(work_fb, bx, by, 148, 41, 4,
                                       act ? t->primary : t->dim,
                                       act ? hud_rgb565_scale_pct(t->primary, 16U) : t->panel,
                                       act ? t->accent : t->dim);
                    hud_fb_text(work_fb, bx + 8, by + 16, sn[i], 1, act ? t->text_hi : t->text_muted);
                    hud_fb_fill(work_fb, bx + 106, by + 12, 34, 16, act ? t->primary : t->dim);
                    hud_fb_text(work_fb, bx + 112, by + 16, act ? "ON" : "OFF", 1, act ? t->bg : t->warn);
                }
            }
            if (!full) hud_dirty_add(dirty, 4U, 26U, 312U, 192U);

            hud_fb_fill(work_fb, 6, 223, 308, 13, t->bg);
            size_t p = 0U;
            p = hud_str_append(buf, sizeof(buf), p, "LOG:");
            p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)st->log_used_pct, 2U, ' ');
            p = hud_str_append(buf, sizeof(buf), p, "%  ANOM:");
            p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)st->anom_score, 2U, ' ');
            p = hud_str_append(buf, sizeof(buf), p, "%  THR:");
            p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)st->anom_thresh, 2U, ' ');
            (void)hud_str_append(buf, sizeof(buf), p, "%");
            hud_fb_text(work_fb, 12, 226, buf, 1, t->accent);
            if (!full) hud_dirty_add(dirty, 6U, 223U, 308U, 13U);
        }
    }

    if (full) {
        dirty->count = 0U;
        hud_dirty_add(dirty, 0U, 0U, HUD_W, HUD_H);
        c->valid = true;
        c->prev_screen = (uint8_t)st->screen;
        c->prev_theme  = st->theme_id;
        c->prev_detail = (uint8_t)st->detail_id;
    }
    c->tick_div++;
}

#ifdef __cplusplus
}
#endif

#endif /* COMMON_UI_HUD_RENDER_H */
