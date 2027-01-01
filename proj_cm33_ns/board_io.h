#ifndef BOARD_IO_H
#define BOARD_IO_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    FL_OFF = 0, FL_LOW = 1, FL_MED = 2, FL_HIGH = 3, FL_STROBE = 4, FL_COUNT
} flashlight_mode_t;

typedef enum {
    WARN_NOMINAL = 0, WARN_CAUTION = 1, WARN_CRITICAL = 2
} warn_level_t;

/* Per-channel alert strobe mask passed to board_io_tick_20ms(). */
#define BOARD_ALERT_LED_VIOLET  (1U << 0) /* Radar & Drone */
#define BOARD_ALERT_LED_BLUE    (1U << 1) /* Water */
#define BOARD_ALERT_LED_GREEN   (1U << 2) /* Other alerts (mag/IMU/env fallback) */

typedef enum {
    BTN_UP = 0, BTN_DOWN = 1, BTN_PB1 = 2, BTN_PB2 = 3, BTN_COUNT = 4
} board_btn_id_t;

typedef struct {
    uint8_t short_press_mask; /* bit i = BTN_i short press event */
    uint8_t long_press_mask;  /* bit i = BTN_i long press event (>=800ms) */
    uint8_t raw_pressed_mask; /* bit i = debounced held state */
} board_btn_events_t;

void board_io_init(void); /* Must run at start of proj_cm33_ns main(); disables CNT7, clears P17_2 IRQ, sets 1MHz div_16_5[1] & LED div_8[3] */
void board_io_tune(uint8_t tempo, uint8_t level, uint8_t step);
void board_io_set_theme(uint8_t theme_id); /* 0=Green, 1=Purple, 2=Amber (RGB LED) */
/* Silent watch overrides every indicator, including alerts and the torch. */
void board_io_set_dark(bool dark);
void board_io_spark(void);
void board_io_boot_light(uint8_t progress);
void board_io_status(warn_level_t warn, bool fresh, bool listening,
                     bool speaking, bool scanning, bool power_save, uint8_t speech_level, uint8_t sources);
void board_io_tick_20ms(warn_level_t warn, uint8_t containment_load_pct,
                        bool scan_active, bool power_save, flashlight_mode_t fl_mode,
                        int16_t home_servo_deg_override); /* <0 = containment load servo, 0..180 = kepler_home servo when nominal */
board_btn_events_t board_io_poll_buttons(void);
void board_io_tick_hook_1ms_pwm(void); /* 1 kHz user LED PWM hook */
uint8_t board_io_get_servo_deg(void);

#ifdef __cplusplus
}
#endif

#endif /* BOARD_IO_H */
