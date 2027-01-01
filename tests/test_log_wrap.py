"""Run the production HyperRAM writer against simulated 8 MiB storage."""
from pathlib import Path
import sys, subprocess, tempfile
root=Path(__file__).resolve().parents[1]
main=(root/"proj_cm55/main.c").read_text(encoding="utf8")
log=main[main.index("static uint32_t s_sens_head"):main.index("/* =====",main.index("static void cm55_log_sample"))]
src=r"""
#include <assert.h>
#include <stdio.h>
#include <stdbool.h>
#include <string.h>
#include "aegis_tts_ipc.h"
#include "kepler_ext_log.h"
static aegis_tts_ipc_t ipc,*g_ipc=&ipc;
static struct { uint32_t CYCCNT; } counter;
#define DWT (&counter)
#define SystemCoreClock 400000000U
static void dcache_clean(const void *ptr,unsigned len) {(void)ptr;(void)len;}
static void dcache_inval(void *ptr,unsigned len) {(void)ptr;(void)len;}
static _Alignas(64) unsigned char memory[KLOG_TOTAL_BYTES];
enum { ORIGINAL_BASE = KLOG_BASE_ADDR };
#undef KLOG_HDR
#undef KLOG_WARN
#undef KLOG_VOICE
#undef KLOG_SYS
#undef KLOG_SENS
#undef KLOG_BASE_ADDR
#define KLOG_BASE_ADDR memory
#define AT(addr,type) ((volatile type *)(memory + ((addr) - ORIGINAL_BASE)))
#define KLOG_HDR AT(KLOG_HDR_ADDR,klog_hdr_t)
#define KLOG_WARN AT(KLOG_WARN_BASE_ADDR,klog_evt_rec_t)
#define KLOG_VOICE AT(KLOG_VOICE_BASE_ADDR,klog_evt_rec_t)
#define KLOG_SYS AT(KLOG_SYS_BASE_ADDR,klog_evt_rec_t)
#define KLOG_SENS ((volatile klog_sens_rec_t *)memory)
""" + log + r"""
int main(void) {
    cm55_storage_init();
    assert(ipc.storage_ok && KLOG_HDR->magic==KLOG_MAGIC);
    assert(KLOG_SYS[0].type==KLOG_TYPE_BOOT);
    for (unsigned i=1;i<=120;++i) {
        counter.CYCCNT += SystemCoreClock/2;
        assert(cm55_log_uptime_ms()==i*500);
    }
    cm55_log_warn(KLOG_TYPE_ANOM,4,70,3,0,0,"alert");
    cm55_log_warn(KLOG_TYPE_VA_CMD,0,0,1,0,0,"home");
    aegis_sens_sample_t sample={0};
    ipc.ml_class=3; ipc.ml_conf_pct=87;
    const unsigned n=KLOG_SENS_MAX_RECS;
    for (unsigned i=0;i<2*n+11;i++) {
        sample.temp_c=(float)i;
        cm55_log_sample(&sample,70,4);
        assert(KLOG_SENS[i%n].seq==i+1);
        assert(ipc.log_used_pct<=100);
    }
    assert(ipc.log_records==n && ipc.log_prunes==n+11 && KLOG_HDR->sens_head==11);
    assert(KLOG_SENS[11].seq==n+12 && KLOG_SENS[10].seq==2*n+11);
    assert(KLOG_SENS[10].ml_class==3 && KLOG_SENS[10].ml_conf_pct==87);
    assert(KLOG_HDR->warn_count==1 && KLOG_HDR->voice_count==1 && KLOG_HDR->sys_count==2);
    assert(KLOG_WARN[0].uptime_ms==60000 && KLOG_WARN[0].score==70);
    assert(!strcmp((const char*)KLOG_VOICE[0].text,"home"));
    for(unsigned i=0;i<KLOG_WARN_MAX_RECS;++i)
        cm55_log_warn(KLOG_TYPE_ANOM,4,70,3,0,0,"next");
    assert(KLOG_HDR->warn_prunes==1 && KLOG_WARN[0].seq==KLOG_WARN_MAX_RECS+1);
    assert(KLOG_VOICE[0].seq==1 && KLOG_SYS[0].type==KLOG_TYPE_BOOT);
    puts("PASS: two sensor wraps, warning wrap, isolated voice/system logs and 60s clock.");
}
"""
with tempfile.TemporaryDirectory() as tmp:
    f=Path(tmp)/"wrap.c"
    f.write_text(src)
    exe=f.with_suffix(".exe")
    subprocess.run([*(sys.argv[1:] or ["cc"]),"-std=c11","-Werror","-Wall","-Wextra",
        "-Iproj_cm33_ns",str(f),"-o",str(exe)],cwd=root,check=True)
    subprocess.run([str(exe)],check=True)


