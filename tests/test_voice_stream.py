"""Host test of the actual CM55 audio loop with synthetic PCM and VA events.
Run with python tests/test_voice_stream.py [compiler ...], e.g. zig cc.
No board, generated weights or microphone needed.
"""
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

root = Path(__file__).resolve().parents[1]
source = (root / "proj_cm55/main.c").read_text(encoding="utf8")
def section(start, end):
    i = source.index(start)
    return source[i:source.index(end, i)]

# Compile the production stream logic, omitting only the separate acoustic model.
loop = section("        if (g_ipc->va_ready) {", "                if (ac_ml_ok && g_ipc->cfg_mic_en) {")
loop += section("                {\n                    uint32_t now_cyc", "        dcache_inval(&g_ipc->orb_req_seq, 32U);\n        uint32_t oreq")

mock = r"""
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "aegis_tts_ipc.h"
#include "kepler_audio_gate.h"
#include "kepler_voice_stream.h"
#include "va/Kepler_assitant/app_Kepler_assitant.h"
static aegis_tts_ipc_t ipc, *g_ipc=&ipc;
static struct { uint32_t CYCCNT; } clock_stub, *DWT=&clock_stub;
static const unsigned SystemCoreClock=400000000, s_va_sod_cnt=0;
enum { VA_NO_EVENT, VA_EVENT_WW_DETECTED, VA_EVENT_WW_NOT_DETECTED,
       VA_EVENT_CMD_DETECTED, VA_EVENT_CMD_TIMEOUT, VA_EVENT_CMD_SILENCE_TIMEOUT };
typedef int va_rslt_t;
#define VA_RSLT_SUCCESS 0
typedef struct { int intent_index,num_var; struct { int value,unit_idx; } variable[4]; } va_data_t;
static int injected, injected_intent = 7, injected_var_val = 50;
static const char *injected_cmd_str = "volume 50";
static int resets, calls, late_overrun, invalidations;
static int16_t expected[160];
static void dcache_clean(const volatile void *addr, unsigned size) {(void)addr;(void)size;}
static void dcache_inval(const volatile void *addr, unsigned size) {
    (void)size;
    if (addr==&ipc.va_wr_idx && late_overrun && ++invalidations==2)
        ipc.va_wr_idx+=AEGIS_VA_RING_LEN;
}
static void voice_assistant_reset(void) { resets++; }
static int voice_assistant_process(int16_t *pcm,int *evt,va_data_t *d) {
    calls++;
    assert(!memcmp(pcm,expected,sizeof(expected)));
    *evt=injected;
    d->intent_index=injected_intent; d->num_var=1; d->variable[0].value=injected_var_val;
    return injected<0;
}
static int voice_assistant_get_command(char *out) {strcpy(out,injected_cmd_str);return 0;}
static void tick(bool va_enabled) {
    static bool voice_paused;
    static kepler_audio_ema_t s_ac_gate;
    static uint32_t s_va_prev_cyc;
    bool did_work=false;
    int16_t va_frame[160];
    int va_evt;
    va_data_t va_data;
    DWT->CYCCNT+=4000000;
    do {
"""
checks = r"""
    } while(0);
    (void)did_work;
    (void)s_ac_gate;
}
static void send(int event,int volume) {
    for(unsigned i=0;i<160;i++) {
        expected[i]=(int16_t)((i%2 ? 1:-1)*volume);
        ipc.va_pcm[ipc.va_wr_idx++ % AEGIS_VA_RING_LEN]=expected[i];
    }
    injected=event;
    tick(true);
}
int main(void) {
    ipc.va_ready=1;
    ipc.va_wr_idx=ipc.va_rd_idx=UINT32_MAX-79;
    tick(true); assert(!calls);
    send(VA_EVENT_WW_DETECTED,120);
    assert(ipc.va_listening && ipc.va_cmd_seq==1 && ipc.va_diag_ww_det==1);
    for(int i=0;i<150;i++) send(VA_NO_EVENT,0);
    send(VA_EVENT_CMD_SILENCE_TIMEOUT,0);
    assert(!ipc.va_listening && ipc.va_diag_cmd_to==1 && calls==152);
    send(VA_EVENT_WW_DETECTED,99);
    send(VA_EVENT_CMD_DETECTED,450);
    assert(!ipc.va_listening && ipc.va_diag_cmd_det==1 && ipc.va_cmd_seq==4);
    assert(ipc.va_intent==7 && ipc.va_var_val[0]==50 && !strcmp(ipc.va_cmd_text,"volume 50"));
    ipc.va_mute=1; send(VA_EVENT_WW_DETECTED,3000);
    ipc.va_mute=0; tick(true);
    assert(resets==1 && calls==154 && ipc.va_rd_idx==ipc.va_wr_idx);
    tick(false); ipc.va_wr_idx+=10000; tick(true);
    assert(resets==2 && calls==154);
    ipc.va_wr_idx+=AEGIS_VA_RING_LEN+1; tick(true);
    assert(resets==3 && ipc.va_overruns==1 && calls==154);
    late_overrun=1;send(VA_EVENT_WW_DETECTED,2000);late_overrun=0;tick(true);
    assert(resets==4 && ipc.va_overruns==2 && calls==154);
    send(-1,1100);
    assert(ipc.va_errors==1 && ipc.va_diag_calls==155 && ipc.va_diag_frames==155);
    /* Verify lights_on_or_off strict scoping: valid "lights on" publishes, invalid value suppressed */
    uint32_t seq_before = ipc.va_cmd_seq;
    injected_intent = KEPLER_ASSITANT_INTENT_lights_on_or_off;
    injected_var_val = 999;
    injected_cmd_str = "lights unknown";
    send(VA_EVENT_CMD_DETECTED, 200);
    assert(ipc.va_cmd_seq == seq_before);
    injected_var_val = KEPLER_ASSITANT_VARIABLE_onoroff_on;
    injected_cmd_str = "lights on";
    send(VA_EVENT_CMD_DETECTED, 200);
    assert(ipc.va_cmd_seq == seq_before + 1U);
    puts("PASS: wrap, quiet wake, silence, timeout, command, echo mute, disable, overruns, error counters, lights scope");
}
"""
with tempfile.TemporaryDirectory() as tmp:
    c = Path(tmp) / "stream.c"
    c.write_text(mock + loop + checks, encoding="utf8")
    if sys.argv[1:]:
        exe = c.with_suffix(".exe")
        subprocess.run([*sys.argv[1:], "-std=c11", "-Wall", "-Wextra",
                        "-Werror", "-Iproj_cm33_ns", "-Iproj_cm55", str(c), "-o", str(exe),
                        "-lm"], cwd=root, check=True)
        subprocess.run([str(exe)], check=True)
    elif shutil.which("cc") or shutil.which("gcc"):
        cc = "cc" if shutil.which("cc") else "gcc"
        exe = c.with_suffix(".exe")
        subprocess.run([cc, "-std=c11", "-Wall", "-Wextra",
                        "-Werror", "-Iproj_cm33_ns", "-Iproj_cm55", str(c), "-o", str(exe),
                        "-lm"], cwd=root, check=True)
        subprocess.run([str(exe)], check=True)
    elif shutil.which("wsl"):
        wsl_root = "/mnt/" + root.drive[0].lower() + root.as_posix()[2:]
        wsl_c = "/mnt/" + c.drive[0].lower() + c.as_posix()[2:]
        subprocess.run(["wsl", "gcc", "-std=c11", "-Wall", "-Wextra", "-Werror",
                        f"-I{wsl_root}/proj_cm33_ns", f"-I{wsl_root}/proj_cm55",
                        wsl_c, "-o", "/tmp/kepler_voice_stream_test", "-lm"], check=True)
        subprocess.run(["wsl", "/tmp/kepler_voice_stream_test"], check=True)
    else:
        raise RuntimeError("No C compiler (cc/gcc/wsl) found")

