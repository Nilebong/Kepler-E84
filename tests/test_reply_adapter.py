"""Exercise the actual M33 speech adapter with host stubs."""
from pathlib import Path
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[1]
src = (root / "proj_cm33_ns/main.c").read_text(encoding="utf8")

def extract(start, end):
    i = src.index(start)
    return src[i:src.index(end, i)]

test = r"""
#include "kepler_reply.h"
#include "aegis_tts_ipc.h"
#include "hud_render.h"
#include <assert.h>
#undef AEGIS_TTS_IPC
static aegis_tts_ipc_t ipc_data;
#define AEGIS_TTS_IPC (&ipc_data)
static hud_state_t g_st;
static kepler_brief_t brief;
typedef uint32_t TickType_t;
#define pdMS_TO_TICKS(x) (x)
#define xTaskGetTickCount() 1000U
#define pdTRUE 1
#define hud_show_toast(a,b) ((void)(b))
static bool mag_valid,imu_valid,env_valid,pressure_valid,ble_recent;
static uint32_t ble_seen;
static int ble_signal;
static int g_tts_queue=1,accept=1;
static char spoken[KR_CAP];
static int xQueueSend(int q,const char *msg,int timeout) {
    assert(q && timeout==0);
    if(accept) memcpy(spoken,msg,sizeof(spoken));
    return accept;
}
""" + extract("static char s_last_tts_msg", "static kepler_brief_t brief;") + extract(
    "static volatile uint32_t s_rdr_frames;", "static void set_flashlight_mode(") + r"""
int main(void) {
    assert(reply_voice_frames==0 && !reply_voice_seen);
    g_st.amp_ok=true; g_st.muted=true;
    speak_reply(KR_MISSION);
    assert(!reply_memory.reported && !spoken[0]);
    g_st.muted=false; accept=0;
    speak_reply(KR_MISSION);
    assert(!reply_memory.reported && !spoken[0]);
    accept=1; speak_reply(KR_MISSION);
    assert(reply_memory.reported && strstr(spoken,"this session"));
    kepler_record(&brief,0,16,91);
    accept=0; speak_reply(KR_MISSION);
    assert(!reply_memory.incidents);
    accept=1; speak_reply(KR_MISSION);
    assert(reply_memory.incidents==1 && strstr(spoken,"1 new incident"));
    assert(tts_speak(s_last_tts_msg) && strstr(spoken,"1 new incident"));
    speak_reply(KR_MISSION);
    assert(strstr(spoken,"No new incidents"));
    g_st.en_radar=true;g_st.radar_stream_ok=true;
    s_rdr_frames=4; g_st.radar_tgt_count=1;g_st.radar_range_m=1.5f;
    s_rdr_valid_tick=499;
    speak_reply(KR_RADAR);assert(strstr(spoken,"No fresh"));
    s_rdr_valid_tick=500;
    speak_reply(KR_RADAR);assert(strstr(spoken,"1.5 meters"));
    puts("PASS: mute, queue rejection, repeat, checkpoints and radar timeout.");
    return 0;
}
"""
with tempfile.TemporaryDirectory() as td:
    c = Path(td)/"reply_adapter.c"
    c.write_text(test, encoding="utf8")
    exe = c.with_suffix(".exe")
    subprocess.run([*(sys.argv[1:] or ["cc"]), "-Wall","-Wextra","-Werror","-std=c11",
                    "-Iproj_cm33_ns","-Icommon_ui",str(c),"-lm","-o",str(exe)],check=True,cwd=root)
    subprocess.run([str(exe)],check=True)
