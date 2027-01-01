"""Check actual radar zone C logic with constant traces, no device required."""
from pathlib import Path
import subprocess
import sys

root = Path(__file__).resolve().parents[1]
src = root / "proj_cm33_ns"
code = r"""
#include "kepler_radar_zone.h"
extern void fail(void) __attribute__((error("zone trace failed")));
#define EXPECT(x) do { if (!(x)) fail(); } while(0)
#define FRAME(ms,m,db) kepler_zone_update(&z,ms,1,(float[]){m},(float[]){db})
#define CLEAR(ms) kepler_zone_update(&z,ms,0,0,0)
void zone_trace(void) {
    kepler_zone_t z={0};
    EXPECT(!FRAME(0,0.45f,44) && !FRAME(100,1.5f,35) && !FRAME(200,2.99f,25));
    EXPECT(!FRAME(300,4.01f,30) && !FRAME(400,4.2f,30) && !FRAME(500,5.1f,36));
    EXPECT(!FRAME(600,3.5f,8) && !FRAME(700,3.5f,8) && !FRAME(800,3.5f,8));
    EXPECT(!FRAME(900,3,9) && !FRAME(1000,3.1f,9));
    EXPECT(!FRAME(1700,3.2f,9)); /* stale frame resets persistence */
    EXPECT(!FRAME(1800,3.4f,9));
    EXPECT(kepler_zone_update(&z,1900,2,(float[]){0.5f,3.5f},(float[]){55,14}));
    EXPECT(!FRAME(2000,3.2f,18) && !FRAME(2200,4,18));
    EXPECT(!FRAME(16000,3.8f,20)); /* time alone cannot rearm */
"""
def clear(start, count):
    return "".join(f"    EXPECT(!CLEAR({start+i*100}));\n" for i in range(count))

code += clear(16100,24)
code += r"""
    EXPECT(z.latched);
    EXPECT(!FRAME(18500,3.5f,12));
"""
code += clear(18600,25)
code += r"""
    EXPECT(!z.latched);
    EXPECT(!FRAME(21100,4,9) && !FRAME(21200,4,9) && FRAME(21300,4,9));
"""
code += clear(21400,25)
code += r"""
    EXPECT(!FRAME(23900,3,20) && !FRAME(24000,3,20) && !FRAME(24100,3,20));
    EXPECT(z.latched && z.last_alert==21300);
}
"""
# Ensure every inline call is visible to the compiler's constant propagation pass.
code = code.replace('#include "kepler_radar_zone.h"',
    (src / "kepler_radar_zone.h").read_text().replace("static inline", "static inline __attribute__((always_inline))"))
m55 = (root / "proj_cm55/main.c").read_text(encoding="utf-8")
code += r"""
#include <math.h>
#include "aegis_tts_ipc.h"
static struct { unsigned cfg_anom_thresh, anom_score; } ipc;
#define g_ipc (&ipc)
static kt_shared_t s_limits=KT_DEFAULT_SHARED;
static unsigned s_anom_cd, reports;
static bool s_mag_ema_init;
static float s_mag_ema;
#define publish_alert(flags,score) (++reports)
"""
start = m55.index("static void cm55_anomaly_detect(")
code += m55[start:m55.index("\n}",start)+2].replace(
    "static void", "static inline __attribute__((always_inline)) void")
code += r"""
void score_trace(void) {
    aegis_sens_sample_t sample={0};
    uint8_t score, flags;
    reports=0; s_anom_cd=0; ipc.cfg_anom_thresh=60;
    sample.radar_motion=30000.0f;
    cm55_anomaly_detect(&sample,&score,&flags);
    EXPECT(!reports && !flags && !score);
    sample.radar_event=1;
    cm55_anomaly_detect(&sample,&score,&flags);
    EXPECT(reports==1 && flags==4 && score==60 && !ipc.anom_score);
    sample.radar_event=0;
    cm55_anomaly_detect(&sample,&score,&flags);
    EXPECT(reports==1 && !flags && !score);
    sample.imu_ok=1; sample.az=2.0f;
    cm55_anomaly_detect(&sample,&score,&flags);
    EXPECT(reports==2 && flags==1 && score==90);
}
"""
subprocess.run([sys.argv[1] if len(sys.argv)>1 else "gcc", "-std=c11", "-O3",
                "-I", str(src), "-x", "c", "-S", "-o", "-", "-"], input=code, text=True,
               stdout=subprocess.DEVNULL, check=True)
main = (src / "main.c").read_text(encoding="utf-8")
assert "s->radar_motion >" not in m55 and "if (s->radar_event)" in m55
start = main.index("static void acknowledge_warning(void)\n{")
ack = main[start:main.index("\n}", start)]
assert ack.count('tts_speak("Acknowledged.");') == ack.count("tts_speak(") == 2
assert "interrupt_speech();" in ack and "TAC_ACK" not in ack
assert "ipc->cancel_seq != ipc->cmd_seq" in main
assert "if (g_ipc->cancel_seq == g_ipc->cmd_seq) return 1;" in m55
print("PASS: 3-4 m gate, weak/near/far, stale, secondary, hold, rearm, cooldown and ACK wiring")
