"""Exercise all generated KEPLER intents against the production handler and HUD.
Run from the firmware root with python tests/test_deck.py zig cc.
Optional KEPLER_PREVIEW is a directory for RGB565 framebuffer captures.
"""
from pathlib import Path
import subprocess,sys,tempfile
root=Path(__file__).resolve().parents[1]
m=(root/"proj_cm33_ns/main.c").read_text()
speech=m[m.index("static char s_last_tts_msg"):m.index("static volatile int16_t s_pdm_latest")]
src=r"""
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <assert.h>
#include "hud_render.h"
#include "aegis_tts_ipc.h"
#include "app_Kepler_assitant.h"
#include "kepler_home.h"
#undef AEGIS_TTS_IPC
static aegis_tts_ipc_t mock_ipc;
#define AEGIS_TTS_IPC (&mock_ipc)
static hud_state_t g_st;
static uint32_t s_prev_anom_seq;
static bool s_path_reset_req;
static int g_tts_queue=1;
static char heard[156];
static unsigned spoke;
#define pdTRUE 1
#define TAC_ALERT 3
#define BTM_BLE_SCAN_TYPE_LOW_DUTY 1
#define BTM_BLE_SCAN_TYPE_NONE 0
#define WICED_TRUE 1
#define __DMB() ((void)0)
#define wiced_bt_ble_scan(a,b,c) (0)
static int xQueueSend(int q, const char *msg,int unused) {
    (void)q; (void)unused;
    assert(strlen(msg)>0 && strlen(msg)<155);
    strcpy(heard,msg); spoke++; return 1;
}
static uint16_t bg[320*240],fb[320*240];
static void hud_draw_chrome(hud_state_t *s) {
    hud_render_chrome(bg,s->screen,s->theme_id,s->detail_id);
    hud_render_reset_cache();
}
static void render(const char *name) {
    hud_dirty_list_t dirty;
    hud_render_dynamic(&g_st,bg,fb,NULL,&dirty);
    const char *folder=getenv("KEPLER_PREVIEW");
    if(folder) {
        char fn[512]; snprintf(fn,sizeof(fn),"%s/%s.rgb565",folder,name);
        FILE *file=fopen(fn,"wb"); assert(file);
        assert(fwrite(fb,sizeof(fb),1,file)==1); fclose(file);
    }
}
static void hud_tft_sleep(bool v) {(void)v;}
static void amp_set_volume(unsigned v) {assert(v>=10 && v<=100);}
static void tactile_feedback(hud_state_t *s,int k) {(void)s;(void)k;}
static bool ensure_radar_stream(void) {return true;}
static void hud_show_toast(hud_state_t *s,const char *text) {snprintf(s->toast_msg,28,"%.27s",text);}
""" +speech+r"""
#include "kepler_commands.h"
static void setup(void) {
    g_st.en_imu=g_st.en_radar=g_st.en_mag=g_st.en_env=g_st.en_mic=true;
    g_st.amp_ok=g_st.mag_ok=g_st.imu_ok=g_st.radar_stream_ok=true;
    g_st.wifi_init_ok=g_st.ble_init_ok=g_st.en_wifi=g_st.en_ble=g_st.en_log=true;
    imu_valid=mag_valid=env_valid=pressure_valid=true;
    g_st.anom_en=true; g_st.anom_thresh=60; g_st.muted=false;
    g_st.path_count=2; g_st.path_y[1]=-300; g_st.path_dist_m=3;
    g_st.temp_c=26; g_st.press_hpa=1000; g_st.hum_pct=55;
    g_st.uptime_sec=300; mock_ipc.audio_enabled=1; mock_ipc.storage_ok=1;
    kepler_observe(&brief,1,300,true);
}
int main(void) {
    setup();
    for(unsigned n=1;n<=10;n++) {
        const unsigned flags[]={1,4,8,2,32,16};
        mock_ipc.alert_ring[(n-1)%8]=(n<<16)|((50+n*4)<<8)|flags[(n-1)%6];
    }
    mock_ipc.anom_seq=10; receive_alerts();
    assert(brief.lost==2 && brief.total==8);
    for(unsigned i=0;i<8;i++) {
        brief.event[i].when=(i+1)*36;
        brief.event[i].first=brief.event[i].when;
        brief.event[i].hits=i+1;
    }
    for(int id=0;id<KEPLER_ASSITANT_NUM_INTENTS;id++) {
        setup();
        unsigned before=spoke;
        deck_command(id,1,id==16 ? 50 : id==15 ? 9 : 0);
        if(id==11) assert(g_st.muted && g_st.screen_off);
        else {
            assert(spoke>before);
            printf("intent %02d %s\n",id,heard);
        }
        if(id==4) { assert(g_st.screen==SCR_LOG); render("watch"); }
        if(id==7) assert(strstr(heard,"ahead"));
        if(id==15) assert(g_st.screen==SCR_LAMP);
        if(id==16) assert(g_st.vol_pct==50);
        if(id==24) assert(strstr(heard,"Watch time"));
        if(id==26) assert(s_path_reset_req);
    }
    for(int v=0;v<9;v++) {deck_command(1,1,v); assert(g_st.screen==SCR_DETAIL);}
    deck_command(16,1,0); assert(g_st.muted);
    deck_command(16,1,80); assert(!g_st.muted && g_st.vol_pct==80);
    deck_command(1,0,0); assert(strstr(heard,"missed"));
    deck_command(15,1,10); assert(g_st.screen!=SCR_LAMP);
    g_st.anom_en=false; deck_command(0,0,0); assert(strstr(heard,"disabled"));
    mag_valid=false; deck_command(10,0,0); assert(strstr(heard,"unavailable"));
    deck_command(KEPLER_ASSITANT_INTENT_MainScreen,0,0); assert(g_st.screen==SCR_MAIN);render("main");
    deck_view(SCR_FLASHLIGHT,SENS_RADAR); render("lamp");
    puts("PASS all 28 commands, 9 sensor aliases, IPC backlog, mode transitions and repeat");
}
"""
with tempfile.TemporaryDirectory() as tmp:
    c=Path(tmp)/"deck.c"
    c.write_text(src)
    exe=c.with_suffix(".exe")
    subprocess.run([*(sys.argv[1:] or ["cc"]),"-std=c11","-Wall","-Wextra","-Werror",
        "-Icommon_ui","-Iproj_cm33_ns","-Iproj_cm55/va/Kepler_assitant",str(c),
        "-o",str(exe),"-lm"],cwd=root,check=True)
    subprocess.run([str(exe)],check=True)
