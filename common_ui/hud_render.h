#ifndef COMMON_UI_HUD_RENDER_H
#define COMMON_UI_HUD_RENDER_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <string.h>
#include "../proj_cm33_ns/kepler_home.h"
#include "kepler_tuning.h"
#include "kepler_radio.h"

#ifdef __cplusplus
extern "C" {
#endif

#define HUD_W       320U
#define HUD_H       240U
#define HIST_LEN    48
#define ORB_W       88
#define ORB_H       84

typedef enum {
    SCR_MAIN = 0, SCR_SENSORS = 1, SCR_DETAIL = 2, SCR_SETTINGS = 3, SCR_FLASHLIGHT = 4,
    SCR_LAMP = 5, SCR_LOG = 6, SCR_WARNING = 7, SCR_CPU = 8, SCR_TUNE = 9, SCR_RADIO = 10
} hud_screen_t;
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

typedef struct { char ssid[20]; int16_t rssi; uint8_t mac[6]; } wifi_ap_info_t;
typedef struct { char name[20]; int16_t rssi; float dist_m; } ble_dev_info_t;

typedef struct {
    const char *tag;
    uint32_t time;
    uint16_t hits;
    uint8_t peak;
} hud_log_row_t;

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
    uint8_t sensor_menu_sel; /* 0..6 highlighted card in SCR_SENSORS */

    bool muted, imu_ok, radar_chip_ok, radar_stream_ok, mag_ok, amp_ok;
    bool wifi_init_ok, ble_init_ok;
    bool climate_valid, pressure_valid;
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
    uint8_t layout_id;     /* 0 = CYBER, 1 = COMPACT, 2 = CONTAINMENT */
    uint8_t anom_score;
    uint8_t anom_thresh;
    uint8_t log_used_pct;
    uint8_t bl_pct;        /* 20, 40, 60, 80, 100 */
    bool screen_off;
    bool anom_en, va_en, tactile_en;
    bool en_radar, en_imu, en_env, en_mag, en_mic, en_wifi, en_ble, en_log;

    /* Frozen M2/M4 Sci-Fi Containment, Flashlight & Return-Home extensions */
    uint8_t flashlight_mode;      /* 0=OFF, 1=LOW, 2=MED, 3=HIGH, 4=STROBE */
    uint8_t warn_level;           /* 0=NOMINAL, 1=CAUTION, 2=CRITICAL */
    uint8_t containment_risk_pct; /* 0..100 */
    bool    warn_ack_active;      /* true during 15 s ACK cooldown */
    uint8_t cell_status[3];       /* 0=NOMINAL, 1=CAUTION, 2=CRITICAL for CELL-1..3 */
    uint8_t servo_deg;            /* 0..180 current servo angle */
    float   home_dist_m;
    float   home_bearing_deg;
    bool    home_pose_valid;

    /* Codex watch-log and voice-state extensions */
    uint8_t incident_count;
    uint32_t incident_total;
    uint8_t log_page;
    uint8_t log_selected;
    uint8_t log_tab;       /* 0=WARN, 1=VOICE, 2=SYS, 3=SENS */
    uint8_t log_used_s, log_used_w, log_used_v, log_used_y;
    uint32_t log_revision;
    bool voice_listening;
    uint16_t warn_hits_3s;
    uint8_t warn_score_val;
    uint8_t ml_class;
    uint8_t ml_conf_pct;
    uint8_t ac_p[4];
    uint8_t ac_whits_3s, ac_dhits_3s;
    char warn_title[28];
    hud_log_row_t log_rows[5];
    kt_settings_t tuning;
    kh_ap_t picker[3];
    kh_home_t radio;
    int16_t radio_turn;
    bool radio_heading;
    uint32_t panel_revision;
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
    uint8_t prev_sensor_sel;
    uint8_t prev_flashlight_mode;
    uint8_t prev_warn_level;
    uint8_t prev_risk_pct;
    uint8_t prev_cell_mask;
    bool prev_muted;
    bool prev_warn_ack;
    bool prev_radar_ok;
    bool prev_toast_active;
    uint32_t prev_uptime_sec;
    uint32_t prev_orb_ack_seq;
    uint32_t prev_panel;
    uint32_t prev_log_total;
    uint32_t prev_revision;
    uint8_t prev_page;
    uint8_t prev_selected;
    uint8_t prev_log_tab;
    bool prev_listening;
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
        /* 1: Ultraviolet */
        0x1005U, 0x0803U, 0xB51FU, 0xD63FU, 0x99BFU,
        0x582FU, 0x2809U, 0xF7BFU, 0xBCD9U, 0xFEA0U, 0xF800U
    },
    {
        /* 2: Containment Amber */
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

static inline const char *hud_theme_name(uint8_t id)
{
    return id == 1U ? "VIOLET" : id == 2U ? "AMBER" : "MATRIX";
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
 * Field terminal font. One five-bit row per byte, 6 px pitch including
 * the gutter. A single pixel write per lit dot at native TFT resolution.
 * ========================================================================= */
static inline void hud_fb_vec_char(uint16_t *fb, int x, int y, char ch, int sc, uint16_t fg)
{
    static const uint8_t rows[][7] = {
        {0},                     /* space */
        {4,4,4,4,4,0,4},         /* ! */
        {10,10,10,0,0,0,0},      /* " */
        {10,10,31,10,31,10,10},  /* # */
        {4,15,20,14,5,30,4},
        {24,25,2,4,8,19,3},      /* % */
        {12,18,20,8,21,18,13},
        {4,4,8,0,0,0,0},
        {2,4,8,8,8,4,2},
        {8,4,2,2,2,4,8},
        {0,4,21,14,21,4,0},
        {0,4,4,31,4,4,0},
        {0,0,0,0,0,4,8},
        {0,0,0,31,0,0,0},
        {0,0,0,0,0,6,6},
        {1,1,2,4,8,16,16},       /* / */
        {14,17,19,21,25,17,14},  /* 0 */
        {4,12,4,4,4,4,14},
        {30,1,1,14,16,16,31},
        {30,1,1,14,1,1,30},
        {2,6,10,18,31,2,2},
        {31,16,16,30,1,1,30},
        {14,16,16,30,17,17,14},
        {31,1,2,4,8,8,8},
        {14,17,17,14,17,17,14},
        {14,17,17,15,1,1,14},
        {0,4,4,0,4,4,0},         /* : */
        {0,4,4,0,4,4,8},
        {1,2,4,8,4,2,1},
        {0,0,31,0,31,0,0},
        {16,8,4,2,4,8,16},
        {14,17,1,2,4,0,4},
        {14,17,23,21,23,16,15},
        {14,17,17,31,17,17,17},  /* A */
        {30,17,17,30,17,17,30},
        {15,16,16,16,16,16,15},
        {30,17,17,17,17,17,30},
        {31,16,16,30,16,16,31},
        {31,16,16,30,16,16,16},
        {15,16,16,23,17,17,15},
        {17,17,17,31,17,17,17},
        {14,4,4,4,4,4,14},
        {7,2,2,2,2,18,12},
        {17,18,20,24,20,18,17},
        {16,16,16,16,16,16,31},
        {17,27,21,21,17,17,17},
        {17,25,21,19,17,17,17},
        {14,17,17,17,17,17,14},
        {30,17,17,30,16,16,16},
        {14,17,17,17,21,18,13},
        {30,17,17,30,20,18,17},
        {15,16,16,14,1,1,30},
        {31,4,4,4,4,4,4},
        {17,17,17,17,17,17,14},
        {17,17,17,17,17,10,4},
        {17,17,17,21,21,21,10},
        {17,17,10,4,10,17,17},
        {17,17,10,4,4,4,4},
        {31,1,2,4,8,16,31},      /* Z */
        {14,8,8,8,8,8,14},
        {16,16,8,4,2,1,1},
        {14,2,2,2,2,2,14},
        {4,10,17,0,0,0,0},
        {0,0,0,0,0,0,31},
        {8,4,0,0,0,0,0},
        {2,4,4,8,4,4,2},         /* { */
        {4,4,4,4,4,4,4},
        {8,4,4,2,4,4,8},
        {0,0,9,21,18,0,0}
    };
    unsigned code = (unsigned char)ch;
    if (code < ' ' || code > '~') code = '?';
    if (code >= 'a' && code <= 'z') code -= 'a' - 'A';
    if (code >= '{') code -= 26U;
    const uint8_t *glyph = rows[code - ' '];
    for (int dy = 0; dy < 7; ++dy) {
        for (int dx = 0; dx < 5; ++dx) {
            if (!(glyph[dy] & (16U >> dx))) continue;
            if (sc == 1) hud_fb_px(fb, x + dx, y + dy, fg);
            else hud_fb_fill(fb, x + dx * sc, y + dy * sc, sc, sc, fg);
        }
    }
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

/* Compact silhouettes shared by the channel selector and instrument list.
 * Index 0..6 follows hud_sensor_id_t. 7 is the route shortcut. */
static inline void hud_instrument_icon(uint16_t *fb, int x, int y, unsigned id, uint16_t ink)
{
    static const uint16_t masks[][13] = {
        {0x1f0,0x60c,0x802,0x894,0x1129,0x1241,0x12e9,0x1249,0x1129,0x894,0x802,0x60c,0x1f0},
        {0x40,0x1f0,0x248,0x444,0x842,0x1445,0x1fff,0x1445,0x842,0x444,0x248,0x1f0,0x40},
        {0xe0,0x110,0x110,0x150,0x150,0x150,0x150,0x248,0x2e8,0x2e8,0x248,0x110,0xe0},
        {0x1f0,0x60c,0x802,0x81c,0x1071,0x10f1,0x11b1,0x11e1,0x11c1,0xe04,0x802,0x60c,0x1f0},
        {0xe0,0x110,0x110,0x110,0x110,0x514,0x514,0x4e4,0x208,0x1f0,0x40,0x40,0x1f0},
        {0,0x3f8,0xc06,0x1001,0x1f0,0x60c,0x802,0xe0,0x110,0x208,0,0x40,0xe0},
        {0x40,0x60,0x50,0x248,0x150,0xe0,0x40,0xe0,0x150,0x248,0x50,0x60,0x40},
        {0x1c00,0x1400,0x1dff,0x001,0x001,0x001,0x7ff,0x400,0x400,0x400,0x7f7,0x005,0x007}
    };
    if (id >= sizeof(masks) / sizeof(masks[0])) return;
    for (int j = 0; j < 13; ++j)
        for (int i = 0; i < 13; ++i)
            if (masks[id][j] & (4096U >> i)) hud_fb_px(fb, x + i, y + j, ink);
}

static inline int hud_signal_bars(int dbm)
{
    if (dbm >= 0 || dbm <= -100) return 0;
    return dbm >= -55 ? 4 : dbm >= -67 ? 3 : dbm >= -80 ? 2 : 1;
}

static inline bool hud_float_is_finite(float x)
{
    uint32_t bits = 0U;
    memcpy(&bits, &x, sizeof(bits));
    return (bits & 0x7F800000U) != 0x7F800000U;
}

static inline int hud_graph_y_px(float val, float lo, float inv_rng_norm, int gy0, int gh)
{
    if (!hud_float_is_finite(val) || !hud_float_is_finite(lo) || !hud_float_is_finite(inv_rng_norm)) {
        return gy0 + gh;
    }
    float norm = (val - lo) * inv_rng_norm;
    if (!(norm >= 0.0f)) {
        norm = 0.0f;
    } else if (norm > 1.0f) {
        norm = 1.0f;
    }
    int py = gy0 + gh - (int)(norm * (float)gh);
    if (py < gy0) py = gy0;
    if (py > gy0 + gh) py = gy0 + gh;
    return py;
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
            if (!hud_float_is_finite(v)) continue;
            if (v < -1e6f) v = -1e6f;
            if (v > 1e6f) v = 1e6f;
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

    float inv_rng_norm = 1.0f / rng;

    /* Smooth continuous per-row gradient fill under single-trace plots only
       (multi-trace plots omit solid fill so secondary lines stay crystal clear) */
    if (t0 && !multi) {
        int gy_bot = gy0 + gh;
        for (int i = 0; i < HIST_LEN - 1; i++) {
            int px0 = gx0 + (i * gw) / (HIST_LEN - 1);
            int px1 = gx0 + ((i + 1) * gw) / (HIST_LEN - 1);
            int py0 = hud_graph_y_px(t0[i], lo, inv_rng_norm, gy0, gh);
            int py1 = hud_graph_y_px(t0[i + 1], lo, inv_rng_norm, gy0, gh);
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
            int py0 = hud_graph_y_px(trs[k][i], lo, inv_rng_norm, gy0, gh);
            int py1 = hud_graph_y_px(trs[k][i + 1], lo, inv_rng_norm, gy0, gh);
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
#include "kepler_panels.h"

static inline void hud_render_chrome(uint16_t *static_fb, uint8_t screen, uint8_t theme_id, uint8_t detail_id)
{
    if (!static_fb) return;
    hud_render_init_theme(theme_id);
    const hud_theme_t *t = hud_get_theme(theme_id);

    hud_fb_fill(static_fb, 0, 0, (int)HUD_W, (int)HUD_H, t->bg);

    if (screen == SCR_MAIN) {
        /* Keep button artwork inside the firmware's existing touch regions. */
        hud_fb_fill(static_fb, 5, 19, 81, 1, t->dim);
        hud_fb_chamfer(static_fb,92,3,116,17,3,t->dim,t->panel);
        for (int j = 0; j < 3; ++j) {
            hud_fb_fill(static_fb,99,7+j*4,2,2,t->primary);
            hud_fb_fill(static_fb,103,7+j*4,7,1,t->primary);
        }
        hud_fb_fill(static_fb,178,6,1,11,t->dim);
        hud_fb_chamfer(static_fb,212,3,34,17,3,t->dim,t->panel);
        hud_fb_text(static_fb,220,8,"SET",1,t->text_hi);
        hud_fb_chamfer(static_fb,250,3,66,17,3,t->dim,t->panel);
        for (int j = 0; j < 3; ++j)
            hud_fb_fill(static_fb,256+j*3,8,2,7,hud_rgb565_scale_pct(t->primary,(uint8_t)(40+j*30)));
        hud_fb_text(static_fb,270,8,hud_theme_name(theme_id),1,t->text_hi);

        hud_fb_chamfer(static_fb,4,114,108,26,4,t->primary,t->primary);
        hud_fb_text(static_fb,12,120,"SENSORS",2,t->panel);
        hud_fb_text(static_fb,99,124,">",1,t->panel);
        for (int i = 0; i < 2; ++i) {
            int bx = 4 + i * 56;
            hud_fb_chamfer(static_fb,bx,166,52,50,5,t->dim,hud_rgb565_scale_pct(t->primary,10U));
            hud_instrument_icon(static_fb,bx+20,176,i ? 7U : 0U,t->primary);
            hud_fb_text(static_fb,bx+14,197,i ? "PATH" : "SCAN",1,t->text_hi);
        }

        /* Open center column: floating AI CORE orb + 3-Cell strip (124..131) + open IMU/ENV ring gauges */
        hud_fb_fill(static_fb, 122, 24, 84, 1, t->dim);
        hud_fb_text(static_fb, 129, 27, "KEPLER / E84", 1, t->text_hi);
        hud_fb_fill(static_fb,123,28,3,5,t->primary);
        hud_fb_fill(static_fb,200,28,3,5,t->primary);
        hud_fb_fill(static_fb, 118, 132, 42, 1, t->dim);
        hud_fb_text(static_fb, 121, 138, "STABLE", 1, t->accent);
        hud_fb_fill(static_fb, 168, 132, 42, 1, t->dim);
        hud_fb_text(static_fb, 171, 138, "HUM RH", 1, t->accent);

        /* Open right column: wave selector, Atmos/RF, CPU Load separated by thin rules */
        hud_fb_fill(static_fb, 218, 100, 96, 1, t->dim);
        hud_fb_fill(static_fb, 218, 150, 96, 1, t->dim);
        hud_fb_text(static_fb, 221, 154, "CORE LOAD", 1, t->text_hi);
        hud_fb_text(static_fb, 300, 154, ">>", 1, t->primary);
    } else if (screen == SCR_SENSORS) {
        hud_fb_cyber_panel(static_fb, 4, 3, 66, 19, 4, t->accent, t->panel, t->warn);
        hud_fb_text(static_fb, 12, 9, "< HOME", 1, t->warn);
        hud_fb_cyber_panel(static_fb, 76, 3, 184, 19, 5, t->primary, t->panel, t->accent);
        hud_fb_text(static_fb, 99, 9, "KEPLER / INSTRUMENTS", 1, t->text_hi);
        hud_fb_cyber_panel(static_fb, 264, 3, 52, 19, 4, t->accent, t->panel, t->warn);
        hud_fb_text(static_fb, 281, 9, "SET", 1, t->accent);

        static const char * const names[7] = {
            "60 GHZ RADAR", "INERTIAL / IMU", "ENVIRONMENT",
            "MAGNETOMETER", "STEREO AUDIO", "WI-FI SCANNER", "BLUETOOTH LE"
        };
        for (int i = 0; i < 7; i++) {
            int bx = (i < 4) ? 8 : 164;
            int by = 30 + (i % 4) * 48;
            hud_fb_chamfer(static_fb, bx, by, 148, 42, 4, t->dim, t->panel);
            hud_fb_fill(static_fb,bx+6,by+6,26,30,hud_rgb565_scale_pct(t->primary,14U));
            hud_instrument_icon(static_fb,bx+12,by+14,(unsigned)i,t->primary);
            hud_fb_text(static_fb, bx + 39, by + 9, names[i], 1, t->text_hi);
            hud_fb_text(static_fb, bx + 135, by + 9, ">", 1, t->primary);
        }
        hud_fb_cyber_panel(static_fb, 164, 174, 42, 42, 4, t->accent, t->panel, t->warn);
        hud_fb_text(static_fb, 179, 188, "-", 2, t->warn);
        hud_fb_cyber_panel(static_fb, 210, 174, 56, 42, 4, t->primary, t->panel, t->accent);
        hud_fb_cyber_panel(static_fb, 270, 174, 42, 42, 4, t->accent, t->panel, t->warn);
        hud_fb_text(static_fb, 285, 188, "+", 2, t->warn);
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
    } else if (screen==SCR_LAMP) {
        hud_fb_fill(static_fb,0,0,HUD_W,HUD_H,0xFFFFU);
        hud_fb_text(static_fb,70,221,"SCREEN LAMP // TAP TO RETURN",1,0x0000U);
    } else if (screen == SCR_LOG) {
        hud_fb_cyber_panel(static_fb,4,3,58,19,4,t->accent,t->panel,t->warn);
        hud_fb_text(static_fb,12,9,"< HOME",1,t->warn);
        hud_fb_text(static_fb,72,9,"KEPLER // DATA LOG",1,t->text_hi);
        hud_fb_cyber_panel(static_fb,244,3,72,19,3,t->primary,t->panel,t->accent);
        hud_fb_text(static_fb,253,9,"60/40 SET",1,t->accent);
        hud_fb_fill(static_fb,4,46,312,1,t->dim);
        hud_fb_cyber_panel(static_fb,4,197,76,22,4,t->primary,t->panel,t->accent);
        hud_fb_cyber_panel(static_fb,240,197,76,22,4,t->primary,t->panel,t->accent);
        hud_fb_text(static_fb,18,205,"< NEWER",1,t->primary);
        hud_fb_text(static_fb,258,205,"OLDER >",1,t->primary);
    } else if (screen == SCR_SETTINGS) {
        hud_fb_cyber_panel(static_fb, 4, 3, 62, 19, 4, t->accent, t->panel, t->warn);
        hud_fb_text(static_fb, 11, 9, "< HOME", 1, t->warn);
        kt_button(static_fb,72,3,96,19,"TUNE  /  25",t,true);
        hud_fb_fill(static_fb, 4, 220, 312, 1, t->dim);
    } else if (screen == SCR_FLASHLIGHT) {
        hud_fb_cyber_panel(static_fb, 4, 3, 62, 19, 4, t->accent, t->panel, t->warn);
        hud_fb_text(static_fb, 11, 9, "< BACK", 1, t->warn);
        hud_fb_text(static_fb, 76, 9, "SCREEN LAMP", 1, t->text_hi);
        hud_fb_cyber_panel(static_fb, 212, 3, 104, 19, 3, t->primary, t->panel, t->accent);
        hud_fb_text(static_fb, 224, 9, "TFT // STEADY", 1, t->accent);
        hud_fb_fill(static_fb, 4, 220, 312, 1, t->dim);
        hud_fb_text(static_fb, 14, 225, "EDGE CITY // FIELD LIGHT", 1, t->primary);
    } else if (screen == SCR_WARNING) {
        hud_fb_fill(static_fb, 0, 0, (int)HUD_W, (int)HUD_H, hud_rgb565_scale_pct(t->danger, 10U));
        for (int sy = 34; sy < 216; sy += 6) {
            hud_fb_fill(static_fb, 10, sy, 300, 1, hud_rgb565_scale_pct(t->danger, 18U));
        }
        hud_fb_cyber_panel(static_fb, 6, 4, 308, 214, 6, t->danger, hud_rgb565_scale_pct(t->bg, 85U), t->warn);
        /* Top hazard header with diagonal chevron ticks */
        hud_fb_fill(static_fb, 10, 8, 300, 20, hud_rgb565_scale_pct(t->danger, 55U));
        for (int cx = 14; cx < 54; cx += 10) {
            hud_fb_line(static_fb, cx, 26, cx + 8, 10, t->warn);
            hud_fb_line(static_fb, cx + 1, 26, cx + 9, 10, t->warn);
        }
        for (int cx = 258; cx < 298; cx += 10) {
            hud_fb_line(static_fb, cx, 26, cx + 8, 10, t->warn);
            hud_fb_line(static_fb, cx + 1, 26, cx + 9, 10, t->warn);
        }
        hud_fb_text(static_fb, 92, 14, "KEPLER // FIELD ALERT", 1, 0xFFFFU);
        /* Sci-fi diamond + hazard triangle emblem on left */
        hud_fb_line(static_fb, 54, 42, 88, 76, t->danger);
        hud_fb_line(static_fb, 88, 76, 54, 110, t->danger);
        hud_fb_line(static_fb, 54, 110, 20, 76, t->danger);
        hud_fb_line(static_fb, 20, 76, 54, 42, t->danger);
        hud_fb_line(static_fb, 54, 50, 30, 94, t->warn);
        hud_fb_line(static_fb, 54, 50, 78, 94, t->warn);
        hud_fb_line(static_fb, 30, 94, 78, 94, t->warn);
        hud_fb_fill(static_fb, 52, 62, 4, 18, t->warn);
        hud_fb_fill(static_fb, 52, 84, 4, 5, t->warn);
        /* Right-side telemetry panel frame */
        hud_fb_cyber_panel(static_fb, 98, 36, 208, 124, 5, t->warn, t->panel, t->danger);
        hud_fb_text(static_fb, 108, 44, "ANOMALY SOURCE", 1, t->accent);
        hud_fb_fill(static_fb, 108, 72, 188, 1, t->dim);
        hud_fb_text(static_fb, 108, 80, "DETECTION SCORE", 1, t->accent);
        hud_fb_text(static_fb, 108, 114, "3S DETECTIONS", 1, t->accent);
        /* Large Dismiss button above global bottom bar */
        hud_fb_cyber_panel(static_fb, 56, 170, 208, 38, 5, t->warn, hud_rgb565_scale_pct(t->danger, 32U), 0xFFFFU);
        hud_fb_text(static_fb, 96, 182, "ACKNOWLEDGE", 2, 0xFFFFU);
    } else if (screen == SCR_CPU) {
        hud_fb_cyber_panel(static_fb, 4, 3, 62, 19, 4, t->accent, t->panel, t->warn);
        hud_fb_text(static_fb, 11, 9, "< HOME", 1, t->warn);
        hud_fb_text(static_fb, 76, 9, "CORE LOAD / ESTIMATED TASK SPLIT", 1, t->text_hi);
        hud_fb_cyber_panel(static_fb, 6, 28, 150, 188, 4, t->primary, t->panel, t->accent);
        hud_fb_cyber_panel(static_fb, 164, 28, 150, 188, 4, t->accent, t->panel, t->primary);
        hud_fb_fill(static_fb, 4, 220, 312, 1, t->dim);
    }
}

static inline int hud_path_clamp_int(int v, int lo, int hi)
{
    return (v < lo) ? lo : (v > hi) ? hi : v;
}

/* Portable floor(v / 256), including negative values and INT32_MIN. */
static inline int32_t hud_path_div256_floor(int32_t v)
{
    if (v >= 0) return v / 256;
    return -1 - ((-1 - v) / 256);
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
    /* Containment corner brackets on the outer frame */
    hud_fb_line(fb, frame_x, frame_y, frame_x + 10, frame_y, t->primary);
    hud_fb_line(fb, frame_x, frame_y, frame_x, frame_y + 8, t->primary);
    hud_fb_line(fb, frame_x + frame_w - 11, frame_y, frame_x + frame_w - 1, frame_y, t->primary);
    hud_fb_line(fb, frame_x + frame_w - 1, frame_y, frame_x + frame_w - 1, frame_y + 8, t->primary);
    hud_fb_line(fb, frame_x, frame_y + frame_h - 1, frame_x + 10, frame_y + frame_h - 1, t->primary);
    hud_fb_line(fb, frame_x, frame_y + frame_h - 9, frame_x, frame_y + frame_h - 1, t->primary);
    hud_fb_line(fb, frame_x + frame_w - 11, frame_y + frame_h - 1, frame_x + frame_w - 1, frame_y + frame_h - 1, t->primary);
    hud_fb_line(fb, frame_x + frame_w - 1, frame_y + frame_h - 9, frame_x + frame_w - 1, frame_y + frame_h - 1, t->primary);

    const bool yaw_ok = st->home_pose_valid && (st->path_yaw_deg >= 0.0f && st->path_yaw_deg < 360.0f);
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

    int ox = mx + mw / 2 + (int)hud_path_div256_floor((0 - cx_w) * sc);
    int oy = my + mh / 2 - (int)hud_path_div256_floor((0 - cy_w) * sc);
    if (ox >= mx + 3 && ox < mx + mw - 3 && oy >= my + 3 && oy < my + mh - 3) {
        hud_fb_line(fb, ox - 3, oy, ox + 3, oy, t->warn);
        hud_fb_line(fb, ox, oy - 3, ox, oy + 3, t->warn);
    }

    int cur_sx = mx + mw / 2, cur_sy = my + mh / 2;
    int prev_sx = cur_sx, prev_sy = cur_sy;
    for (uint8_t i = 0U; i < n; i++) {
        uint8_t idx = (n < 64U) ? i : (uint8_t)((st->path_head + i) & 63U);
        int sx = mx + mw / 2 + (int)hud_path_div256_floor((st->path_x[idx] - cx_w) * sc);
        int sy = my + mh / 2 - (int)hud_path_div256_floor((st->path_y[idx] - cy_w) * sc);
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
        if (cur_sx >= mx + 3 && cur_sx <= mx + mw - 4 &&
            cur_sy >= my + 3 && cur_sy <= my + mh - 4) {
            hud_fb_fill(fb, cur_sx - 3, cur_sy - 3, 6, 6, node_halo_c);
        }
        if (yaw_ok) {
            /* Heading vector arrow (clamped inside map). */
            int hdeg = (int)st->path_yaw_deg - 90;
            int ax = cur_sx + ((10 * hud_q15_cos(hdeg)) / 32768);
            int ay = cur_sy + ((10 * hud_q15_sin(hdeg)) / 32768);
            ax = hud_path_clamp_int(ax, mx + 2, mx + mw - 3);
            ay = hud_path_clamp_int(ay, my + 2, my + mh - 3);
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
        }
        hud_fb_fill(fb, cur_sx - 2, cur_sy - 2, 4, 4, t->text_hi);
    } else {
        hud_fb_text(fb, mx + 8, my + mh / 2 - 4, "NO PATH DATA", 1, t->text_muted);
    }

    /* Right-side containment telemetry */
    char pbuf[32];
    const int rx = 220;
    hud_fb_fill(fb, rx, 132, 3, 8, t->accent);
    hud_fb_text(fb, rx + 6, 132, compact ? "NAV//HOLO" : "2D PATH MAP", 1, t->accent);
    hud_fb_fill(fb, rx + 86, 132, 4, 4,
                ((uint32_t)((int)st->anim_phase) & 1U) ? t->warn : scan_c);
    hud_fb_line(fb, rx, 141, 311, 141, grid_c);
    size_t p = 0U;
    p = hud_str_append(pbuf, sizeof(pbuf), p, "TRIP:");
    p = hud_fmt_fixed_append(pbuf, sizeof(pbuf), p, st->path_dist_m, 2U);
    (void)hud_str_append(pbuf, sizeof(pbuf), p, "M");
    hud_fb_text(fb, rx, 146, pbuf, 1, t->primary);

    p = 0U;
    p = hud_str_append(pbuf, sizeof(pbuf), p, "YAW:");
    if (yaw_ok) {
        p = hud_fmt_i32_append(pbuf, sizeof(pbuf), p, (int32_t)st->path_yaw_deg, 1U, ' ');
        (void)hud_str_append(pbuf, sizeof(pbuf), p, "D");
    } else {
        (void)hud_str_append(pbuf, sizeof(pbuf), p, "--");
    }
    hud_fb_text(fb, rx, 160, pbuf, 1, t->warn);

    p = 0U;
    p = hud_str_append(pbuf, sizeof(pbuf), p, "HOME:");
    p = hud_fmt_fixed_append(pbuf, sizeof(pbuf), p, st->home_dist_m, 2U);
    (void)hud_str_append(pbuf, sizeof(pbuf), p, "M");
    hud_fb_text(fb, rx, 174, pbuf, 1, t->text_hi);

    uint16_t status_c = st->mag_ok ? t->accent : t->warn;
    hud_fb_fill(fb, rx, 186, 92, 12, hud_rgb565_scale_pct(status_c, 25U));
    hud_fb_fill(fb, rx, 186, 2, 12, status_c);
    hud_fb_text(fb, rx + 6, 188, yaw_ok ? "MAG LOCK" : "IMU ONLY", 1, status_c);
    hud_fb_line(fb, rx + 80, 188, rx + 88, 196, hud_rgb565_scale_pct(status_c, 45U));
    hud_fb_line(fb, rx, 201, 311, 201, grid_c);
    home_result_t cue = kepler_pointer(st->home_dist_m, st->home_bearing_deg,
                                       st->path_yaw_deg, st->home_pose_valid);
    if (cue.state == HOME_INVALID || cue.state == HOME_NEAR) {
        hud_fb_text(fb, rx, 204, cue.state == HOME_NEAR ? "AT ORIGIN" : "NO NAV FIX", 1, t->text_muted);
    } else {
        p = hud_fmt_fixed_append(pbuf, sizeof(pbuf), 0U, st->home_dist_m, 1U);
        p = hud_str_append(pbuf, sizeof(pbuf), p, cue.state == HOME_TURN ? "M TURN " : "M ");
        p = hud_str_append(pbuf, sizeof(pbuf), p, fabsf(cue.relative_deg) < 3 ? "FWD" :
                           (cue.relative_deg < 0 ? "L" : "R"));
        if (fabsf(cue.relative_deg) >= 3)
            p = hud_fmt_i32_append(pbuf, sizeof(pbuf), p, (int32_t)(fabsf(cue.relative_deg)+0.5f), 1U, ' ');
        hud_fb_text(fb, rx, 204, pbuf, 1, t->accent);
    }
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
        /* Uptime is hours:minutes:seconds. The small meter follows microphone activity. */
        if (full || st->uptime_sec != c->prev_uptime_sec || st->warn_level != c->prev_warn_level || (c->tick_div & 1U) == 0U) {
            if (!full) hud_fb_copy_rect(static_fb, work_fb, 5U, 4U, 82U, 14U);
            size_t p = hud_fmt_i32_append(buf,sizeof(buf),0U,(int32_t)(st->uptime_sec/3600U%100U),2U,'0');
            p = hud_str_append(buf,sizeof(buf),p,":");
            p = hud_fmt_i32_append(buf,sizeof(buf),p,(int32_t)(st->uptime_sec/60U%60U),2U,'0');
            p = hud_str_append(buf,sizeof(buf),p,":");
            (void)hud_fmt_i32_append(buf,sizeof(buf),p,(int32_t)(st->uptime_sec%60U),2U,'0');
            hud_fb_text(work_fb, 6, 8, buf, 1, t->text_hi);
            for (int hb = 0; hb < 7; hb++) {
                int hh = st->en_mic ? (int)(st->audio_mesh[1 + hb*10/6][7] + 1) / 2 : 0;
                if (hh > 6) hh = 6;
                hud_fb_fill(work_fb, 59 + hb * 4, 11 - hh, 2, 2 * hh + 1,
                    st->warn_level ? t->warn : hh ? t->primary : t->dim);
            }
            if (!full) hud_dirty_add(dirty,5U,4U,82U,14U);
            c->prev_uptime_sec = st->uptime_sec;
        }

        /* The stored record count belongs to the currently selected log tab. */
        if (full || st->incident_total != c->prev_log_total || st->log_tab != c->prev_log_tab) {
            static const char * const labels[] = {"ALERT LOG","VOICE LOG","SYSTEM LOG","SENSOR LOG"};
            if (!full) hud_fb_copy_rect(static_fb,work_fb,115,6,90,11);
            hud_fb_text(work_fb,115,8,labels[st->log_tab & 3U],1,t->text_hi);
            if (st->incident_total > 999U) hud_str_append(buf,sizeof(buf),0U,"999+");
            else hud_fmt_i32_append(buf,sizeof(buf),0U,(int32_t)st->incident_total,2U,'0');
            hud_fb_text(work_fb,205-(int)strlen(buf)*6,8,buf,1,st->incident_total?t->primary:t->text_muted);
            if (!full) hud_dirty_add(dirty,115,6,90,11);
            c->prev_log_total = st->incident_total;
            c->prev_log_tab = st->log_tab;
        }
        if (full || st->flashlight_mode != c->prev_flashlight_mode || st->muted != c->prev_muted) {
            bool lamp = st->flashlight_mode != 0U;
            hud_fb_chamfer(work_fb,4,142,52,20,3,lamp?t->warn:t->dim,lamp?t->warn:t->panel);
            hud_fb_text(work_fb,lamp?9:6,149,lamp?"LAMP ON":"LAMP OFF",1,lamp?t->panel:t->text_hi);
            hud_fb_chamfer(work_fb,60,142,52,20,3,st->muted?t->warn:t->dim,st->muted?t->warn:t->panel);
            hud_fb_text(work_fb,65,149,st->muted?"SPK OFF":"SPK  ON",1,st->muted?t->panel:t->text_hi);
            if (!full) hud_dirty_add(dirty,4U,142U,108U,20U);
            c->prev_flashlight_mode = st->flashlight_mode;
            c->prev_muted = st->muted;
        }

        if (full || st->wave_src != c->prev_wave_src) {
            static const char * const tl[4] = { "RADAR", "IMU", "ENV", "MIC" };
            if (!full) hud_fb_copy_rect(static_fb,work_fb,220,26,92,70);
            for (uint8_t i = 0U; i < 4U; i++) {
                int tx = 220 + (i % 2) * 47;
                int ty = 26 + (i / 2) * 36;
                bool active = st->wave_src == i;
                hud_fb_chamfer(work_fb,tx,ty,45,34,4,active?t->primary:t->dim,active?t->primary:t->panel);
                hud_instrument_icon(work_fb,tx+16,ty+5,i==3U?SENS_MIC:i,active?t->panel:t->primary);
                hud_fb_text(work_fb,tx+23-(int)strlen(tl[i])*3,ty+22,tl[i],1,active?t->panel:t->text_hi);
            }
            if (!full) hud_dirty_add(dirty,220,26,92,70);
        }

        /* 4. Center Core: Layout 0=CYBER Orb, 1=COMPACT Orb+Telemetry, 2=CONTAINMENT Scope */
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
                uint8_t risk_v = (st->containment_risk_pct > 0U) ? st->containment_risk_pct : st->anom_score;
                size_t p = 0U;
                p = hud_str_append(buf, sizeof(buf), p, "FLX:");
                p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)risk_v, 2U, ' ');
                (void)hud_str_append(buf, sizeof(buf), p, "%");
                hud_fb_text(work_fb, 134, 114, buf, 1, (risk_v >= 45U) ? t->warn : t->primary);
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

        /* 4b. 3-Containment-Cell Status Strip (x=118..210, y=124..131, clear of gutters/orb/gauges) */
        {
            uint8_t cmask = (uint8_t)((st->cell_status[0] & 3U) |
                                      ((st->cell_status[1] & 3U) << 2) |
                                      ((st->cell_status[2] & 3U) << 4));
            if (full || cmask != c->prev_cell_mask || st->warn_level != c->prev_warn_level ||
                (st->warn_level > 0U && (c->tick_div & 1U) == 0U)) {
                static const char * const c_lbl[3] = { "C1", "C2", "C3" };
                static const uint16_t c_nom[3] = { 0x981FU, 0x04BFU, 0x07E0U };
                hud_fb_fill(work_fb, 118, 124, 92, 8, t->bg);
                for (int ci = 0; ci < 3; ci++) {
                    int cx = 119 + ci * 31;
                    uint8_t cs = st->cell_status[ci];
                    if (cs == 0U && st->warn_level > 0U) {
                        cs = st->warn_level;
                    }
                    uint16_t pip = (cs >= 2U) ? (((st->anim_phase & 2U) != 0U) ? 0xF800U : 0xF81FU) :
                                   (cs == 1U) ? 0xFD20U :
                                   c_nom[ci];
                    uint16_t brd = (cs > 0U) ? pip : t->dim;
                    hud_fb_fill(work_fb, cx, 124, 1, 8, brd);
                    hud_fb_fill(work_fb, cx + 27, 124, 1, 8, brd);
                    hud_fb_text(work_fb, cx + 2, 125, c_lbl[ci], 1, (cs > 0U) ? pip : t->text_hi);
                    hud_fb_fill(work_fb, cx + 15, 126, 11, 4, pip);
                    if (ci == 0 && cs == 0U) {
                        hud_fb_fill(work_fb, cx + 15, 126, 5, 4, 0x07E0U); /* Green+Violet LED */
                    }
                }
                if (!full) hud_dirty_add(dirty, 118U, 124U, 92U, 8U);
                c->prev_cell_mask = cmask;
            }
        }

        /* 5. Staggered Element-by-Element Updates (lively, never full-screen at once) */
        bool wave_due = full || ((c->tick_div & 1U) == 0U) ||
                        (st->wave_src != c->prev_wave_src) ||
                        (st->radar_stream_ok != c->prev_radar_ok);
        if (wave_due) {
            static const char * const wlbl[4] = { "60G RAW", "IMU ACC", "ENV TMP", "PDM MIC" };
            if (!full) hud_fb_copy_rect(static_fb, work_fb, 8U, 27U, 100U, 78U);
            hud_fb_line(work_fb, 106, 104, 96, 104, t->dim);
            hud_fb_line(work_fb, 106, 104, 106, 94, t->dim);
            const bool enabled[4] = {st->en_radar, st->en_imu, st->en_env, st->en_mic};
            bool paused = !enabled[st->wave_src % 4U];
            if (paused || (st->wave_src == 0U && !st->radar_stream_ok) ||
                (st->wave_src == 1U && !st->imu_ok) || (st->wave_src == 2U && !st->climate_valid)) {
                hud_fb_text(work_fb, 10, 29, wlbl[st->wave_src % 4U], 1, t->warn);
                hud_fb_box(work_fb, 8, 39, 100, 64, t->dim);
                hud_fb_line(work_fb, 10, 71, 105, 71, t->dim);
                hud_fb_fill(work_fb, 20, 62, 76, 16, t->dim);
                hud_fb_text(work_fb, 30, 66, paused ? "DISABLED" : "NO SIGNAL", 1, t->warn);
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
            if (st->en_imu && st->imu_ok) {
                hud_fb_arc_gauge(work_fb, 139, 172, 18, (int)st->imu_pct, (int)st->anim_phase, t->primary, t->dim);
                size_t p = 0U;
                p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)st->imu_pct, 2U, ' ');
                (void)hud_str_append(buf, sizeof(buf), p, "%");
                hud_fb_text(work_fb, 139 - (int)strlen(buf)*3, 169, buf, 1, t->text_hi);
                p = 0U;
                p = hud_fmt_fixed_append(buf, sizeof(buf), p, st->accel_g, 1U);
                (void)hud_str_append(buf, sizeof(buf), p, "G");
                hud_fb_text(work_fb, 127, 198, buf, 1, t->accent);
            } else {
                hud_fb_text(work_fb,133,169,"--",1,t->text_muted);
            }
            if (!full) hud_dirty_add(dirty, 118U, 150U, 42U, 62U);
        }

        /* 5c. ENV Gauge: ~7.3 Hz (phase 2 of 3) */
        if (full || (c->tick_div % 3U) == 2U) {
            if (!full) hud_fb_copy_rect(static_fb, work_fb, 168U, 150U, 42U, 62U);
            hud_fb_line(work_fb, 168, 150, 176, 150, t->accent);
            hud_fb_line(work_fb, 168, 150, 168, 158, t->accent);
            hud_fb_line(work_fb, 208, 211, 200, 211, t->dim);
            hud_fb_line(work_fb, 208, 211, 208, 203, t->dim);
            if (st->en_env && st->climate_valid) {
                hud_fb_arc_gauge(work_fb, 189, 172, 18, (int)st->hum_pct, (int)st->anim_phase + 8, t->accent, t->dim);
                size_t p = 0U;
                p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)st->hum_pct, 2U, ' ');
                (void)hud_str_append(buf, sizeof(buf), p, "%");
                hud_fb_text(work_fb, 189 - (int)strlen(buf)*3, 169, buf, 1, t->text_hi);
                p = 0U;
                p = hud_fmt_fixed_append(buf, sizeof(buf), p, st->temp_c, 1U);
                (void)hud_str_append(buf, sizeof(buf), p, "C");
                hud_fb_text(work_fb, 173, 198, buf, 1, t->primary);
            } else {
                hud_fb_text(work_fb,183,169,"--",1,t->text_muted);
            }
            if (!full) hud_dirty_add(dirty, 168U, 150U, 42U, 62U);
        }

        /* 5d. Atmos / RF: ~5.5 Hz (phase 1 of 4) */
        if (full || (c->tick_div % 4U) == 1U) {
            if (!full) hud_fb_copy_rect(static_fb, work_fb, 220U, 103U, 92U, 40U);
            size_t p = 0U;
            if (st->en_env && st->pressure_valid) {
                p = hud_fmt_i32_append(buf,sizeof(buf),0U,(int32_t)(st->press_hpa+0.5f),1U,' ');
                (void)hud_str_append(buf,sizeof(buf),p," HPA");
                hud_fb_text(work_fb,221,105,buf,1,t->text_hi);
            } else hud_fb_text(work_fb,221,105,"-- HPA",1,t->text_muted);
            hud_fb_text(work_fb,275,105,"HOME >",1,t->primary);
            for (int i = 0; i < 2; ++i) {
                bool on = i ? st->en_ble : st->en_wifi;
                bool ready = i ? st->ble_init_ok : st->wifi_init_ok;
                int count = i ? st->ble_dev_count : st->wifi_ap_count;
                int dbm = i ? st->ble_best_rssi : st->wifi_best_rssi;
                int bars = on && ready && count ? hud_signal_bars(dbm) : 0;
                int y = 119 + i * 14;
                hud_fb_text(work_fb,221,y,i ? "BLE" : "WIFI",1,t->primary);
                const char *value = !on ? "OFF" : !ready ? "WAIT" : !count ? "SCAN" : "--";
                if (bars) {
                    p = hud_fmt_i32_append(buf,sizeof(buf),0U,dbm,1U,' ');
                    (void)hud_str_append(buf,sizeof(buf),p,"DBM");
                    value = buf;
                }
                hud_fb_text(work_fb,290-(int)strlen(value)*6,y,value,1,t->text_hi);
                hud_fb_rssi_bars(work_fb,297,y-2,bars,t->primary,t->dim);
            }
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

        /* 7. Footer: multi-tier warning severity + [ACK]/ACK'D, toast, or nominal online bar */
        bool toast_active = (st->toast_ticks > 0U);
        bool toast_changed = (toast_active != c->prev_toast_active) ||
                             (toast_active && strncmp(c->prev_toast_msg, st->toast_msg, sizeof(c->prev_toast_msg)) != 0);
        bool warn_changed = (st->warn_level != c->prev_warn_level) ||
                            (st->warn_ack_active != c->prev_warn_ack) ||
                            (st->containment_risk_pct != c->prev_risk_pct);
        if (full || warn_changed || toast_changed || st->voice_listening != c->prev_listening || (st->warn_level > 0U && (c->tick_div & 1U) == 0U) ||
            (!toast_active && st->warn_level == 0U && (c->tick_div % 5U) == 0U)) {
            if (st->warn_level > 0U) {
                bool crit = (st->warn_level >= 2U);
                uint16_t w_bg = crit ? 0x3004U : 0x3060U;
                uint16_t w_brd = crit ? (((st->anim_phase & 2U) != 0U) ? 0xF800U : 0xF81FU) : 0xFFE0U;
                uint16_t w_fg = crit ? 0xFBDFU : 0xFFE0U;
                hud_fb_fill(work_fb, 6, 222, 308, 15, w_bg);
                hud_fb_box(work_fb, 6, 222, 308, 15, w_brd);
                hud_fb_fill(work_fb, 9, 226, 4, 7, w_brd);
                size_t wp = 0U;
                if (toast_active) {
                    wp = hud_str_append_n(buf, sizeof(buf), wp, st->toast_msg, 22U);
                    memcpy(c->prev_toast_msg, st->toast_msg, sizeof(c->prev_toast_msg));
                } else {
                    wp = hud_str_append(buf, sizeof(buf), wp, crit ? "ALERT SCORE " : "WATCH SCORE ");
                    wp = hud_fmt_i32_append(buf, sizeof(buf), wp, (int32_t)st->containment_risk_pct, 2U, ' ');
                    (void)hud_str_append(buf, sizeof(buf), wp, "%");
                    c->prev_toast_msg[0] = '\0';
                }
                hud_fb_text(work_fb, 17, 226, buf, 1, w_fg);
                if (!st->warn_ack_active) {
                    hud_fb_fill(work_fb, 256, 224, 55, 11, w_brd);
                    hud_fb_text(work_fb, 268, 226, "[ACK]", 1, 0x0000U);
                } else {
                    hud_fb_box(work_fb, 256, 224, 55, 11, t->dim);
                    hud_fb_text(work_fb, 268, 226, "ACK'D", 1, t->text_hi);
                }
            } else if (toast_active) {
                hud_fb_fill(work_fb, 6, 222, 308, 15, t->dim);
                hud_fb_box(work_fb, 6, 222, 308, 15, (st->anim_phase & 2U) ? t->warn : t->accent);
                hud_fb_fill(work_fb, 9, 226, 4, 7, t->warn);
                hud_fb_text(work_fb, 17, 226, st->toast_msg, 1, t->text_hi);
                memcpy(c->prev_toast_msg, st->toast_msg, sizeof(c->prev_toast_msg));
            } else {
                hud_fb_fill(work_fb, 6, 222, 308, 15, t->bg);
                hud_fb_fill(work_fb, 6, 222, 308, 1, t->dim);
                hud_fb_fill(work_fb, 8, 227, 3, 5, (st->anim_phase & 4U) ? t->accent : t->primary);
                hud_fb_text(work_fb, 14, 226,
                            st->voice_listening ? "KEPLER // LISTENING" :
                            !st->anom_en ? "WATCH // OFFLINE" :
                            st->warn_ack_active ? "WATCH // ACKNOWLEDGED" :
                            ((st->uptime_sec / 6U) & 1U) ? "EDGE CITY // ON WATCH" :
                            (st->en_log ? "KEPLER // LOGGING" : "KEPLER // RAW LOG OFF"),
                            1, t->primary);
                bool ready = st->va_en && st->en_mic;
                const char *status = st->voice_listening ? "SPEAK NOW" : ready ? "VOICE READY" : "VOICE OFF";
                uint16_t ink = st->voice_listening ? t->primary : t->dim;
                hud_fb_fill(work_fb,224,223,90,14,ink);
                hud_fb_text(work_fb,269-(int)strlen(status)*3,226,status,1,st->voice_listening?t->panel:t->text_hi);
                c->prev_toast_msg[0] = '\0';
            }
            if (!full) hud_dirty_add(dirty, 6U, 222U, 308U, 15U);
            c->prev_listening = st->voice_listening;
            c->prev_toast_active = toast_active;
            c->prev_warn_level = st->warn_level;
            c->prev_warn_ack = st->warn_ack_active;
            c->prev_risk_pct = st->containment_risk_pct;
        }
    } else if (st->screen == SCR_SENSORS) {
        const bool enabled[7] = {st->en_radar, st->en_imu, st->en_env, st->en_mag,
                                 st->en_mic, st->en_wifi, st->en_ble};
        const bool available[7] = {st->radar_stream_ok, st->imu_ok, st->climate_valid,
                                   st->mag_ok, true, st->wifi_init_ok, st->ble_init_ok};
        uint8_t sens_mask = 0U;
        for (int i=0; i<7; ++i)
            if (enabled[i] && available[i]) sens_mask |= (uint8_t)(1U << i);

        uint8_t sel = (st->sensor_menu_sel < 7U) ? st->sensor_menu_sel : 0U;
        if (full || sel != c->prev_sensor_sel) {
            for (int i = 0; i < 7; i++) {
                int bx = (i < 4) ? 8 : 164;
                int by = 30 + (i % 4) * 48;
                if (!full && i != sel && i != c->prev_sensor_sel) continue;
                uint16_t col = (i == (int)sel) ? t->primary : t->panel;
                hud_fb_fill(work_fb, bx + 2, by + 6, 3, 30, col);
                if (!full) hud_dirty_add(dirty, (uint16_t)(bx+2), (uint16_t)(by+6), 3U, 30U);
            }
            c->prev_sensor_sel = sel;
        }

        if (full || sens_mask != c->prev_sens_mask || (c->tick_div % 5U) == 0U) {
            for (int i = 0; i < 7; i++) {
                int bx = (i < 4) ? 8 : 164;
                int by = 30 + (i % 4) * 48;
                bool ok = (((sens_mask >> i) & 1U) != 0U);
                if (!full) hud_fb_copy_rect(static_fb, work_fb, (uint16_t)(bx + 38), (uint16_t)(by + 21), 104U, 15U);
                /* Status dot + badge on left */
                hud_fb_fill(work_fb, bx + 39, by + 26, 4, 4, ok ? t->accent : t->warn);
                const char *badge = !enabled[i] ? "OFF" : !ok ? "WAIT" :
                    i == SENS_MIC ? "PDM" : i >= SENS_WIFI ? "SCAN" : i == SENS_RADAR ? "SNR" : "LIVE";
                hud_fb_text(work_fb,bx+48,by+25,badge,1,ok?t->primary:t->warn);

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
                    mp = hud_str_append(buf, sizeof(buf), mp, "UT");
                } else if (i == 4) {
                    mp = hud_fmt_i32_append(buf, sizeof(buf), mp, (int32_t)st->mic_l, 1U, ' ');
                } else if (i == 5 && st->wifi_init_ok) {
                    mp = hud_fmt_i32_append(buf, sizeof(buf), mp, (int32_t)st->wifi_ap_count, 1U, ' ');
                    mp = hud_str_append(buf, sizeof(buf), mp, " AP");
                } else if (i == 6 && st->ble_init_ok) {
                    mp = hud_fmt_i32_append(buf, sizeof(buf), mp, (int32_t)st->ble_dev_count, 1U, ' ');
                    mp = hud_str_append(buf, sizeof(buf), mp, " DEV");
                }
                if (ok && mp > 0U && mp <= 10U) {
                    hud_fb_text(work_fb, bx + 140 - (int)mp * 6, by + 25, buf, 1, t->text_hi);
                }
                if (!full) hud_dirty_add(dirty, (uint16_t)(bx + 38), (uint16_t)(by + 21), 104U, 15U);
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
                hud_fb_text(work_fb, 18, 35, "TEMPERATURE", 1, t->accent);
                size_t p = 0U;
                p = hud_fmt_fixed_append(buf, sizeof(buf), p, st->temp_c, 1U);
                (void)hud_str_append(buf, sizeof(buf), p, "C");
                hud_fb_text(work_fb, 18, 54, buf, 2, t->text_hi);
                hud_fb_text(work_fb,18,88,"SHT40",1,t->primary);

                hud_fb_cyber_panel(work_fb, 112, 30, 96, 82, 4, t->dim, t->bg, t->accent);
                hud_fb_text(work_fb, 120, 35, "HUMIDITY", 1, t->primary);
                p = 0U;
                p = hud_fmt_fixed_append(buf, sizeof(buf), p, st->hum_pct, 1U);
                (void)hud_str_append(buf, sizeof(buf), p, "%");
                hud_fb_text(work_fb, 120, 54, buf, 2, t->accent);
                hud_fb_seg_bar(work_fb, 120, 92, 80, 10, (int)st->hum_pct, t->accent, t->dim);

                hud_fb_cyber_panel(work_fb, 214, 30, 96, 82, 4, t->dim, t->bg, t->warn);
                hud_fb_text(work_fb, 222, 35, "PRESSURE HPA", 1, t->warn);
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
                for (int i = 0; i < 3; ++i) {
                    if (st->en_env && (i==2 ? st->pressure_valid : st->climate_valid)) continue;
                    hud_fb_fill(work_fb,14+102*i,50,88,56,t->bg);
                    hud_fb_text(work_fb,18+102*i,58,st->en_env ? "WAIT" : "OFF",2,t->text_muted);
                }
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
                        int by = rcy - (bin * 84) / 16;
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
                    int hdg_val = (int)(st->home_pose_valid ? st->path_yaw_deg : st->heading_deg);
                    int hdeg = hdg_val - 90;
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
                    p = hud_str_append(buf, sizeof(buf), p, st->home_pose_valid ? "FUSED: " : "HDG: ");
                    p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)hdg_val, 1U, ' ');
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
                if (!st->en_env || !st->pressure_valid) {
                    hud_fb_text(work_fb,18,140,st->en_env ? "AWAITING PRESSURE SAMPLE" : "ENVIRONMENT DISABLED",1,t->text_muted);
                } else {
                    size_t p = 0U;
                    p = hud_str_append(buf, sizeof(buf), p, "BARO P:");
                    p = hud_fmt_fixed_append(buf, sizeof(buf), p, st->press_hpa, 2U);
                    p = hud_str_append(buf, sizeof(buf), p, "HPA ALT:");
                    p = hud_fmt_fixed_append(buf, sizeof(buf), p, st->alt_m, 1U);
                    (void)hud_str_append(buf, sizeof(buf), p, "M");
                    hud_fb_text(work_fb, 12, 128, buf, 1, t->accent);
                    hud_fb_draw_auto_graph(work_fb, 10, 152, 300, 64, st->f_prs, NULL, NULL, 0.3f, "BARO", "HPA", t);
                }
            } else if (st->detail_id == SENS_RADAR) {
                if (!st->radar_stream_ok) {
                    hud_fb_text(work_fb, 16, 164, "RADAR RETURN: OFFLINE", 1, t->warn);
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
                static const char * const ml_lbl[4] = { "UNL", "DRONE", "SAFE", "WATER" };
                static const char * const cls_ch[4] = { "U", "D", "S", "W" };
                uint8_t mlc = (uint8_t)(st->ml_class & 3U);
                uint16_t ml_col = (mlc == 1U) ? t->danger : ((mlc == 3U) ? t->accent : t->primary);
                size_t p = 0U;
                p = hud_str_append(buf, sizeof(buf), p, "U55:");
                p = hud_str_append(buf, sizeof(buf), p, ml_lbl[mlc]);
                p = hud_str_append(buf, sizeof(buf), p, " ");
                p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)st->ml_conf_pct, 1U, ' ');
                p = hud_str_append(buf, sizeof(buf), p, "% W:");
                p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)st->ac_whits_3s, 1U, ' ');
                p = hud_str_append(buf, sizeof(buf), p, "/");
                p = hud_fmt_i32_append(buf,sizeof(buf),p,st->tuning.v[KT_WHITS],1,' ');
                p = hud_str_append(buf,sizeof(buf),p," D:");
                p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)st->ac_dhits_3s, 1U, ' ');
                p = hud_str_append(buf,sizeof(buf),p,"/");
                (void)hud_fmt_i32_append(buf,sizeof(buf),p,st->tuning.v[KT_DHITS],1,' ');
                hud_fb_text(work_fb, 12, 127, buf, 1, ml_col);
                for (int ci = 0; ci < 4; ci++) {
                    int bx = 12 + ci * 76;
                    uint8_t pv = (st->ac_p[ci] > 100U) ? 100U : st->ac_p[ci];
                    uint16_t bc = (ci == 1) ? t->danger : ((ci == 3) ? t->accent : ((ci == 2) ? t->primary : t->dim));
                    hud_fb_text(work_fb, bx, 139, cls_ch[ci], 1, bc);
                    hud_fb_seg_bar(work_fb, bx + 9, 139, 54, 7, (int)pv, bc, t->dim);
                }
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
    } else if (st->screen==SCR_LAMP) {
        if (full) {
            static const uint16_t lamp[5]={0xFFFF,0xFC00,0x07FF,0xFFFF,0xF800};
            hud_fb_fill(work_fb,0,0,HUD_W,HUD_H,lamp[st->flashlight_mode%5U]);
            hud_fb_text(work_fb,70,221,"SCREEN LAMP // TAP TO RETURN",1,0x0000U);
        }
    } else if (st->screen == SCR_LOG) {
        if (full || c->prev_revision != st->log_revision || c->prev_page != st->log_page ||
            c->prev_selected != st->log_selected ||
            c->prev_log_tab != (uint8_t)(st->log_tab & 3U) ||
            c->prev_listening != st->voice_listening) {
            static const char * const tab_lbl[4] = { "WARN", "VOICE", "SYS", "SENS" };
            static const int tab_x[4] = { 4, 82, 160, 238 };
            static const int tab_w[4] = { 74, 74, 74, 78 };
            uint8_t tab_pct[4] = { st->log_used_w, st->log_used_v, st->log_used_y, st->log_used_s };
            uint8_t cur_tab = (uint8_t)(st->log_tab & 3U);
            if (!full) {
                hud_fb_copy_rect(static_fb, work_fb, 4, 25, 312, 20);
                hud_fb_copy_rect(static_fb, work_fb, 4, 48, 312, 147);
                hud_fb_copy_rect(static_fb, work_fb, 84, 198, 152, 20);
            }
            for (int tb = 0; tb < 4; tb++) {
                bool act = (cur_tab == (uint8_t)tb);
                hud_fb_cyber_panel(work_fb, tab_x[tb], 26, tab_w[tb], 18, 3,
                                   act ? t->warn : t->dim,
                                   act ? hud_rgb565_scale_pct(t->primary, 24U) : t->panel,
                                   act ? t->text_hi : t->dim);
                size_t tp = hud_str_append(buf, sizeof(buf), 0U, tab_lbl[tb]);
                tp = hud_str_append(buf, sizeof(buf), tp, " ");
                tp = hud_fmt_i32_append(buf, sizeof(buf), tp, (int32_t)tab_pct[tb], 1U, ' ');
                (void)hud_str_append(buf, sizeof(buf), tp, "%");
                hud_fb_text(work_fb, tab_x[tb] + 7, 32, buf, 1, act ? t->text_hi : t->text_muted);
            }
            if (!st->incident_count) {
                hud_fb_text(work_fb, 76, 102, "NO RECORDS IN THIS SET", 1, t->primary);
                hud_fb_text(work_fb, 68, 120, st->en_log ? "DATA LOGS AUTOMATICALLY" : "RAW SENSOR LOG DISABLED", 1, t->text_muted);
            }
            for (unsigned i = 0U; i < 5U && st->log_page * 5U + i < st->incident_count; ++i) {
                int y = 48 + (int)i * 29;
                uint16_t ink = (st->log_rows[i].peak >= 80U) ? t->warn : t->primary;
                bool selected = (st->log_selected == (uint8_t)(i + 1U));
                hud_fb_cyber_panel(work_fb, 4, y, 312, 27, 3, selected ? t->accent : t->dim,
                    selected ? hud_rgb565_scale_pct(t->accent, 20U) : t->panel, ink);
                hud_fb_fill(work_fb, 8, y + 6, 2, 15, ink);
                if (cur_tab == 3U) {
                    size_t p = hud_str_append(buf, sizeof(buf), 0U, "#");
                    (void)hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)(st->log_rows[i].time % 100000U), 1U, ' ');
                } else {
                    uint32_t sec = st->log_rows[i].time;
                    size_t p = hud_fmt_i32_append(buf, sizeof(buf), 0U, (int)((sec / 3600U) % 100U), 2, '0');
                    p = hud_str_append(buf, sizeof(buf), p, ":");
                    p = hud_fmt_i32_append(buf, sizeof(buf), p, (int)((sec / 60U) % 60U), 2, '0');
                    p = hud_str_append(buf, sizeof(buf), p, ":");
                    (void)hud_fmt_i32_append(buf, sizeof(buf), p, (int)(sec % 60U), 2, '0');
                }
                hud_fb_text(work_fb, 14, y + 10, buf, 1, t->accent);
                hud_fb_text(work_fb, 76, y + 10, st->log_rows[i].tag ? st->log_rows[i].tag : "--", 1, t->text_hi);
                hud_fmt_i32_append(buf, sizeof(buf), 0U, st->log_rows[i].hits, 1, ' ');
                hud_fb_text(work_fb, 192, y + 10, buf, 1, t->text_hi);
                hud_fmt_i32_append(buf, sizeof(buf), 0U, st->log_rows[i].peak, 3, ' ');
                hud_fb_text(work_fb, 228, y + 10, buf, 1, ink);
                for (unsigned j = 0U; j < 10U; j++) {
                    hud_fb_fill(work_fb, 253 + (int)j * 5, y + 10, 3, 8,
                                (j * 10U < st->log_rows[i].peak) ? ink : t->dim);
                }
            }
            size_t p = hud_str_append(buf, sizeof(buf), 0U, "PG ");
            p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)(st->log_page + 1U), 1, ' ');
            p = hud_str_append(buf, sizeof(buf), p, "/");
            p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)(st->incident_count ? (st->incident_count + 4U) / 5U : 1U), 1, ' ');
            p = hud_str_append(buf, sizeof(buf), p, "  N=");
            (void)hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)(st->incident_total % 100000U), 1, ' ');
            hud_fb_text(work_fb, 94, 204, buf, 1, t->accent);
            c->prev_revision = st->log_revision;
            c->prev_page = st->log_page;
            c->prev_selected = st->log_selected;
            c->prev_log_tab = cur_tab;
            c->prev_listening = st->voice_listening;
            if (!full) {
                hud_dirty_add(dirty, 4U, 25U, 312U, 20U);
                hud_dirty_add(dirty, 4U, 48U, 312U, 147U);
                hud_dirty_add(dirty, 84U, 198U, 152U, 20U);
            }
        }
    } else if (st->screen == SCR_TUNE || st->screen == SCR_RADIO) {
        if (full || c->prev_panel != st->panel_revision) {
            if (!full) hud_fb_copy_rect(static_fb,work_fb,0,0,320,220);
            if (st->screen==SCR_TUNE) kt_draw(work_fb,st,t);
            else kh_draw(work_fb,st,t);
            if (!full) hud_dirty_add(dirty,0,0,320,220);
            c->prev_panel=st->panel_revision;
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
                static const char * const lay_n[3] = { "CYBER", "COMPACT", "CONTAIN" };
                const char *lbl[8] = {
                    "ALERT", "VOICE INPUT", "SPEAKER", "TACTILE",
                    "VOLUME", "BRIGHT", "LAYOUT", "SCREEN"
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
                        hud_fb_text(work_fb, bx + 50, by + 16, act ? "ON" : "OFF", 1, act ? t->bg : t->warn);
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
        }
    } else if (st->screen == SCR_FLASHLIGHT) {
        if (full || st->flashlight_mode != c->prev_flashlight_mode) {
            if (!full) hud_fb_copy_rect(static_fb, work_fb, 4U, 28U, 312U, 188U);
            static const char * const m_names[5] = {
                "OFF", "AMBER", "CYAN", "WHITE", "RED"
            };
            static const uint16_t bx[5] = { 8U, 112U, 216U, 8U, 164U };
            static const uint16_t by[5] = { 30U, 30U, 30U, 94U, 94U };
            static const uint16_t bw[5] = { 96U, 96U, 96U, 148U, 148U };
            const uint16_t bh = 56U;
            uint8_t cur_fl = st->flashlight_mode % 5U;

            for (uint8_t m = 0U; m < 5U; m++) {
                bool act = (cur_fl == m);
                static const uint16_t palette[5]={0,0xFC00,0x07FF,0xFFFF,0xF800};
                uint16_t brd = m ? palette[m] : t->dim;
                uint16_t fill = m ? hud_rgb565_scale_pct(brd,18U) : t->panel;
                uint16_t fg = act ? ((m == 0U) ? t->warn : 0xFFFFU) : t->primary;
                hud_fb_cyber_panel(work_fb, (int)bx[m], (int)by[m], (int)bw[m], (int)bh, 5, brd, fill,
                                   act ? t->warn : t->accent);
                int tx = (int)bx[m] + ((int)bw[m] - (int)strlen(m_names[m]) * 6) / 2;
                hud_fb_text(work_fb, tx, (int)by[m] + 24, m_names[m], 1, fg);
                if (act) {
                    hud_fb_fill(work_fb, (int)bx[m] + 8, (int)by[m] + 44, (int)bw[m] - 16, 4, brd);
                }
            }

            hud_fb_cyber_panel(work_fb,8,158,304,56,4,t->primary,t->panel,t->accent);
            hud_fb_text(work_fb,22,172,"SELECT A STEADY LIGHT",1,t->text_hi);
            hud_fb_text(work_fb,22,190,"TAP THE LIT SCREEN TO RETURN",1,t->primary);
            if (!full) hud_dirty_add(dirty, 4U, 28U, 312U, 188U);
            c->prev_flashlight_mode = st->flashlight_mode;
            c->prev_warn_level = st->warn_level;
            c->prev_risk_pct = st->containment_risk_pct;
        }
    } else if (st->screen == SCR_WARNING) {
        if (full || (c->tick_div % 3U) == 0U) {
            if (!full) {
                hud_fb_copy_rect(static_fb, work_fb, 104U, 54U, 196U, 102U);
                hud_fb_copy_rect(static_fb, work_fb, 14U, 120U, 80U, 34U);
            }
            bool blink = ((st->anim_phase & 4U) != 0U);
            uint16_t brd = blink ? t->danger : t->warn;
            /* Animated scan bar under emblem */
            int sweep_x = 18 + (int)((st->anim_phase * 5U) % 52U);
            hud_fb_fill(work_fb, 18, 122, 72, 4, t->dim);
            hud_fb_fill(work_fb, sweep_x, 122, 20, 4, brd);
            hud_fb_text(work_fb, 20, 132, st->warn_level >= 2U ? "  CRITICAL" : "ALERT ACTIVE", 1, brd);

            const char *wt = st->warn_title[0] ? st->warn_title : "ANOMALY DETECTED";
            hud_fb_text(work_fb,108,55,wt,strlen(wt)<=16U?2:1,0xFFFFU);

            size_t p = 0U;
            p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)st->warn_score_val, 2U, ' ');
            (void)hud_str_append(buf, sizeof(buf), p, "%");
            hud_fb_text(work_fb, 266, 80, buf, 1, t->warn);
            hud_fb_seg_bar(work_fb, 108, 93, 184, 10, (int)st->warn_score_val, brd, t->dim);

            p = 0U;
            p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)(st->warn_hits_3s), 2U, ' ');
            (void)hud_str_append(buf, sizeof(buf), p, st->warn_hits_3s==1U ? " HIT / 3 SEC" : " HITS / 3 SEC");
            hud_fb_text(work_fb, 108, 128, buf, 1, 0xFFFFU);
            hud_fb_text(work_fb,108,144,"OK / TAP TO ACKNOWLEDGE",1,t->text_hi);
            bool radar = strcmp(wt,"RADAR MOTION")==0;
            bool water = strcmp(wt,"WATER AUDIO")==0;
            bool drone = strcmp(wt,"DRONE AUDIO")==0;
            bool field = strcmp(wt,"MAGNETIC SPIKE")==0;
            const char *code = radar ? "RED / X2" : water ? "BLUE / LONG" :
                drone ? "PURPLE / X3" : field ? "CYAN SPLIT" :
                strcmp(wt,"SUDDEN MOTION")==0 ? "AMBER / X1" : "WHITE / X2";
            uint16_t hue = radar ? 0xF924U : water ? 0x34FFU : drone ? 0xC31FU :
                           field ? 0x07FFU : strcmp(wt,"SUDDEN MOTION")==0 ? 0xFD60U : 0xFFFFU;
            hud_fb_fill(work_fb,18,144,5,7,hue);
            hud_fb_text(work_fb,26,144,code,1,hue);
            if (!full) {
                hud_dirty_add(dirty, 104U, 54U, 196U, 102U);
                hud_dirty_add(dirty, 14U, 120U, 80U, 34U);
            }
        }
    } else if (st->screen == SCR_CPU) {
        if (full || (c->tick_div % 5U) == 0U) {
            if (!full) hud_fb_copy_rect(static_fb, work_fb, 8U, 30U, 304U, 184U);
            uint8_t m33 = (st->m33_load_pct > 100U) ? 100U : st->m33_load_pct;
            uint8_t m55 = (st->m55_load_pct > 100U) ? 100U : st->m55_load_pct;

            size_t p = 0U;
            p = hud_str_append(buf, sizeof(buf), p, "CM33_NS: ");
            p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)m33, 2U, ' ');
            (void)hud_str_append(buf, sizeof(buf), p, "%");
            hud_fb_text(work_fb, 14, 38, buf, 1, t->text_hi);

            static const char * const m33_lbl[4] = { "TFT SPI/HUD", "60G RADAR", "WIFI/BLE", "PDM/I2C/IO" };
            int m33_sub[4] = {
                st->screen_off ? 2 : (int)(m33 * 55 / 100),
                st->en_radar ? (int)(m33 * 22 / 100) : 0,
                (st->en_wifi || st->en_ble) ? (int)(m33 * 13 / 100) : 0,
                (int)(m33 * 10 / 100)
            };
            for (int i = 0; i < 4; i++) {
                int y = 60 + i * 36;
                p = 0U;
                p = hud_str_append(buf, sizeof(buf), p, m33_lbl[i]);
                p = hud_str_append(buf, sizeof(buf), p, " ");
                p = hud_fmt_i32_append(buf, sizeof(buf), p, m33_sub[i], 2U, ' ');
                (void)hud_str_append(buf, sizeof(buf), p, "%");
                hud_fb_text(work_fb, 14, y, buf, 1, t->primary);
                hud_fb_seg_bar(work_fb, 14, y + 12, 134, 8, (m33_sub[i] * 100) / (m33 > 0 ? m33 : 1), t->primary, t->dim);
            }

            p = 0U;
            p = hud_str_append(buf, sizeof(buf), p, "CM55+U55: ");
            p = hud_fmt_i32_append(buf, sizeof(buf), p, (int32_t)m55, 2U, ' ');
            (void)hud_str_append(buf, sizeof(buf), p, "%");
            hud_fb_text(work_fb, 172, 38, buf, 1, t->text_hi);

            static const char * const m55_lbl[4] = { "VOICE AI", "ACOUSTIC ML", "ESPEAK TTS", "ORB+FUSION" };
            int m55_sub[4] = {
                st->va_en ? (int)(m55 * 40 / 100) : 0,
                st->en_mic ? (int)(m55 * 28 / 100) : 0,
                st->muted ? 0 : (int)(m55 * 12 / 100),
                (int)(m55 * 20 / 100)
            };
            for (int i = 0; i < 4; i++) {
                int y = 60 + i * 36;
                p = 0U;
                p = hud_str_append(buf, sizeof(buf), p, m55_lbl[i]);
                p = hud_str_append(buf, sizeof(buf), p, " ");
                p = hud_fmt_i32_append(buf, sizeof(buf), p, m55_sub[i], 2U, ' ');
                (void)hud_str_append(buf, sizeof(buf), p, "%");
                hud_fb_text(work_fb, 172, y, buf, 1, t->accent);
                hud_fb_seg_bar(work_fb, 172, y + 12, 134, 8, (m55_sub[i] * 100) / (m55 > 0 ? m55 : 1), t->accent, t->dim);
            }
            if (!full) hud_dirty_add(dirty, 8U, 30U, 304U, 184U);
        }
    }

    /* Persistent Global Voice Assistant / Toast notification bar across ALL secondary screens */
    if (st->screen != SCR_MAIN && st->screen != SCR_LAMP) {
        bool g_toast = (st->toast_ticks > 0U) || st->voice_listening;
        const char *g_msg = st->voice_listening ? "KEPLER: LISTENING..." :
                            (st->toast_ticks > 0U) ? st->toast_msg :
                            (st->va_en && st->en_mic ? "KEPLER // VOICE READY" : "KEPLER // VOICE OFF");
        bool g_changed = full || (g_toast != c->prev_toast_active) ||
                         (strncmp(c->prev_toast_msg, g_msg, sizeof(c->prev_toast_msg)) != 0);
        if (g_changed) {
            uint16_t brd = st->voice_listening ? t->accent : (g_toast ? t->warn : t->dim);
            uint16_t bgc = st->voice_listening ? hud_rgb565_scale_pct(t->accent, 22U) :
                           (g_toast ? hud_rgb565_scale_pct(t->warn, 16U) : t->panel);
            hud_fb_fill(work_fb, 6, 223, 308, 14, bgc);
            hud_fb_box(work_fb, 6, 223, 308, 14, brd);
            hud_fb_fill(work_fb, 10, 227, 4, 6, st->voice_listening ? t->accent : (g_toast ? t->warn : t->primary));
            hud_fb_text(work_fb, 18, 226, g_msg, 1, g_toast ? 0xFFFFU : t->text_muted);
            (void)hud_str_append(c->prev_toast_msg, sizeof(c->prev_toast_msg), 0U, g_msg);
            if (!full) hud_dirty_add(dirty, 6U, 223U, 308U, 14U);
            c->prev_toast_active = g_toast;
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
