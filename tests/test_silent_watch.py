"""Compile-time regression checks with GCC. No board or emulator needed."""
import pathlib
import subprocess
import sys

src = pathlib.Path(__file__).resolve().parents[1] / "proj_cm33_ns"
board = (src / "board_io.c").read_text(encoding="utf-8")
main = (src / "main.c").read_text(encoding="utf-8")


def function(source, name):
    start = source.index("void " + name + "(")
    return source[start:source.index("\n}", start) + 2]


code = r"""
#include <stdbool.h>
#include <stdint.h>
extern void fail(void) __attribute__((error("check did not fold to true")));
#define CHECK(x) do { if (!(x)) fail(); } while (0)
static unsigned led[5], route[2][8], pwm[280], mock_ms, resets;
static bool asleep, s_silent_watch, s_inited=true, s_dark;
static unsigned s_scan_active_ticks;
static struct { bool mute,tactile,mic,va,monitor; } s_before_watch;
static struct { bool muted,tactile_en,en_mic,va_en,anom_en,screen_off;
                unsigned toast_ticks; } g_st;
static unsigned torch, s_theme_id, s_spark, s_voice_level, s_wave_level, s_user_levels;
static bool s_espeak_playing;
static unsigned s_alert_start, s_last_sources, s_flask_mask;
typedef struct { unsigned magic, cmd_seq, ack_seq, rd_idx, wr_idx, cancel_seq; } aegis_tts_ipc_t;
static aegis_tts_ipc_t ipc_model;
#define AEGIS_TTS_IPC (&ipc_model)
#define AEGIS_TTS_MAGIC 42U
#define __DSB() ((void)0)
#define uxQueueMessagesWaiting(q) 0U
#define CYBSP_USER_LED1_PIN 0
#define CYBSP_USER_LED2_PIN 1
#define CYBSP_LED_RGB_RED_PIN 2
#define CYBSP_LED_RGB_GREEN_PIN 3
#define CYBSP_LED_RGB_BLUE_PIN 4
#define GPIO_PRT16 0
#define GPIO_PRT17 1
#define HSIOM_SEL_GPIO 0
#define P17_2_TCPWM0_LINE_COMPL258 1
#define P17_0_TCPWM0_LINE_COMPL256 2
#define P17_4_TCPWM0_LINE_COMPL260 3
#define P16_7_TCPWM0_LINE279 4
#define P17_7_TCPWM0_LINE_COMPL7 5
#define Cy_GPIO_Write(port,pin,value) (led[pin]=(value))
#define Cy_GPIO_Pin_FastInit(port,pin,mode,val,mux) (route[port][pin]=(mux))
#define board_now_ms() mock_ms
#define board_set_led_pwm_duty(cnt,val) (pwm[cnt]=(val))
#define g_tts_queue 1
#define xQueueReset(q) (++resets)
#define set_flashlight_mode(mode,announce) (torch=(mode))
#define hud_tft_sleep(on) (asleep=(on))
#define hud_draw_chrome(s) ((void)0)
#define hud_show_toast(s,msg) ((void)0)
#define printf(...) ((void)0)
"""
header = (src / "board_io.h").read_text(encoding="utf-8")
code += header[header.index("typedef enum"):header.index("void board_io_init")]
code += board[board.index("#define BOARD_PWM_SERVO_CNT"):board.index("/* PWM Parameters")]
code += board[board.index("static uint16_t board_wave_0_1000"):board.index("static uint32_t board_servo_deg_to_us")]
code += main[main.index("static bool interrupt_speech"):main.index("static bool tts_speak")]
code += (src / "kepler_lights.h").read_text().replace("static inline", "static inline __attribute__((always_inline))")
code += "static unsigned s_tempo=100U,s_glow=100U;\n"
code += board[board.index("static uint32_t board_dim_levels"):board.index("void board_io_status")]
for name in ("board_io_boot_light", "board_user_leds", "board_io_spark", "board_io_status", "board_route_lights", "board_io_set_dark", "set_silent_watch"):
    code += "\nstatic inline __attribute__((always_inline)) " + function(main if name=="set_silent_watch" else board, name)
code += r"""
void test(void) {
    g_st.tactile_en=true; torch=FL_STROBE; s_scan_active_ticks=100;
    s_inited=true; s_dark=false; s_silent_watch=false; resets=0;
    g_st.screen_off=g_st.muted=g_st.va_en=g_st.en_mic=g_st.anom_en=false;
    mock_ms=0; s_theme_id=0; s_spark=0; s_last_sources=0;
    board_io_boot_light(0);
    CHECK(s_user_levels & 0xF0000U);
    board_io_boot_light(100);
    CHECK((s_user_levels & 0xF000U) && !(s_user_levels & 0xF0F00U));
    board_io_status(WARN_NOMINAL,true,false,false,false,false,0,0);
    CHECK((s_user_levels & 0xF0FF0U)==0 && (s_user_levels & 0xF000U));
    unsigned idle=s_wave_level;
    board_io_spark();
    board_io_status(WARN_NOMINAL,true,true,false,false,false,0,0);
    CHECK(s_wave_level > idle && (s_user_levels & 0xF0U));
    board_io_status(WARN_CAUTION,false,false,true,true,false,10,KL_IMU);
    CHECK((s_user_levels & 0xF00U) && (s_user_levels & 0xF000U) && !(s_user_levels & 0xF0000U));
    board_io_status(WARN_CRITICAL,true,true,true,true,false,255,KL_RADAR);
    CHECK((s_user_levels & 0xF00U) && !(s_user_levels & 0xFF0FFU));
    ipc_model=(aegis_tts_ipc_t){42,4,3,10,11,0};
    board_route_lights(false); route[1][7]=5;
    pwm[256]=pwm[258]=pwm[260]=pwm[279]=1000;
    set_silent_watch(true); set_silent_watch(true);
    CHECK(s_dark && s_silent_watch && asleep && g_st.screen_off && g_st.muted);
    CHECK(g_st.en_mic && g_st.va_en && g_st.anom_en && !g_st.tactile_en);
    CHECK(ipc_model.cancel_seq==4 && ipc_model.rd_idx==10);
    CHECK(resets==1 && torch==FL_OFF && s_scan_active_ticks==0);
    mock_ms=0;
    board_io_status(WARN_CRITICAL,true,true,true,true,false,255,0);
    board_io_boot_light(25);
    CHECK(!s_user_levels && !(led[0]|led[1]|led[2]|led[3]|led[4]));
    CHECK(!(pwm[256]|pwm[258]|pwm[260]|pwm[279]));
    CHECK(!(route[1][2]|route[1][0]|route[1][4]|route[0][7]|route[1][7]));
    set_silent_watch(false);
    CHECK(!s_dark && !asleep && !g_st.screen_off && g_st.tactile_en && !g_st.muted);
    CHECK(!g_st.va_en && !g_st.en_mic && !g_st.anom_en && torch==FL_OFF);
    CHECK(route[1][2]==1 && route[1][0]==2 && route[1][4]==3 && route[0][7]==4 && route[1][7]==5);
    mock_ms=1600;
    board_io_status(WARN_NOMINAL,true,false,false,false,false,0,0);
    CHECK(s_wave_level > idle && (s_user_levels & 0xF0FF0U)==0);
    s_theme_id=1;
    board_io_status(WARN_NOMINAL,false,false,false,false,false,0,0);
    CHECK((s_user_levels & 0xF0000U) && (s_user_levels & 0xF00U) && !(s_user_levels & 0xF0FFU));
    mock_ms=5900;
    board_io_status(WARN_NOMINAL,false,false,false,false,false,0,0);
    CHECK((s_user_levels & 0xF0000U) && (s_user_levels & 0xF00U) && !(s_user_levels & 0xF0FFU));
    CHECK(kl_warning(KL_RADAR,600)==kl_rgb(8,0,0) && kl_warning(KL_RADAR,440)==0);
    CHECK(kl_warning(KL_DRONE,1200)==kl_rgb(6,0,8));
    CHECK(kl_warning(KL_WATER,1200)==0x60U && kl_warning(KL_FIELD,1200)==6U);
    CHECK(kl_warning(KL_IMU,600)==6U && kl_warning(KL_CLIMATE,600)==kl_rgb(6,6,0));
    CHECK(kl_source(KL_RADAR|KL_DRONE,0)==KL_RADAR && kl_source(KL_RADAR|KL_DRONE,1)==KL_DRONE);
    CHECK(kl_flasks(KL_WATER)==BOARD_ALERT_LED_BLUE);
    s_theme_id=2;
    board_io_status(WARN_NOMINAL,false,false,false,false,false,0,0);
    CHECK((s_user_levels & 0xF00U) && (s_user_levels & 0xF000U) && !(s_user_levels & 0xF0000U));
    ipc_model=(aegis_tts_ipc_t){42,5,5,1,6,4};
    CHECK(interrupt_speech() && ipc_model.cancel_seq==5);
}
"""
tick = function(board, "board_io_tick_20ms")
assert tick.index("!s_inited || s_dark") < tick.index("s_tick_20ms_cnt++")
alerts = function(main, "receive_alerts")
assert alerts.index("kepler_record(") < alerts.index("if (s_silent_watch")
handler = function(main, "handle_va_command")
assert handler.index("intent != KEPLER_ASSITANT_INTENT_NormalMode") < handler.index("switch (intent)")
subprocess.run([sys.argv[1] if len(sys.argv)>1 else "gcc", "-std=c11", "-O3",
                "-I", str(src), "-x", "c", "-S", "-o", "-", "-"],
               input=code, text=True, stdout=subprocess.DEVNULL, check=True)
print("PASS: silent entry, alert suppression, LED priorities, PWM routing, restore, logging order")
