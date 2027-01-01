#ifndef KEPLER_SURVEY_H
#define KEPLER_SURVEY_H
/* UI owns the survey and sampling state. Wi-Fi owns its scan scratch data.
 * Discard scans already in flight when the operator taps SAMPLE. */
static volatile bool kh_fast;
static uint32_t kh_epoch, kh_scan_epoch, kh_rx_epoch, kh_seq, kh_consumed;
static uint8_t kh_target[6], kh_scanning[6];
static int kh_best, kh_rx;
static bool kh_new_scan(void)
{
    taskENTER_CRITICAL();
    kh_scan_epoch=kh_epoch;
    memcpy(kh_scanning,kh_target,6);
    taskEXIT_CRITICAL();
    kh_best=-100;
    return kh_fast;
}
static void kh_publish(void)
{
    taskENTER_CRITICAL();
    kh_rx_epoch=kh_scan_epoch;
    kh_rx=kh_best;
    ++kh_seq;
    taskEXIT_CRITICAL();
}
static void kh_snapshot(void)
{
    if (xSemaphoreTake(g_hud_mtx,pdMS_TO_TICKS(10))==pdTRUE) {
        memset(g_st.picker,0,sizeof(g_st.picker));
        for (unsigned i=0;i<3 && i<g_st.wifi_ap_count;++i) {
            const wifi_ap_info_t *ap=&g_st.wifi_aps[i];
            memcpy(g_st.picker[i].name,ap->ssid,20);
            memcpy(g_st.picker[i].mac,ap->mac,6);
            g_st.picker[i].dbm=ap->rssi;
        }
        xSemaphoreGive(g_hud_mtx);
    }
    ++g_st.panel_revision;
}
static void kh_open(void)
{
    if (!g_st.radio.selected) kh_snapshot();
    g_st.screen=SCR_RADIO;
    hud_draw_chrome(&g_st);
}
static void kh_touch(unsigned x,unsigned y)
{
    kh_home_t *h=&g_st.radio;
    if (y<=26 && x<=68) {
        if (h->collecting) { h->collecting=false; h->n=0; }
        g_st.screen=SCR_MAIN; hud_draw_chrome(&g_st);
    } else if (y<=26 && x>=235) {
        *h=(kh_home_t){0};
        kh_snapshot();
    } else if (!h->selected && y>=53 && y<185 && g_st.en_wifi && g_st.wifi_init_ok) {
        const kh_ap_t *ap=&g_st.picker[(y-53)/44];
        if (ap->name[0]) {
            h->selected=true;
            h->ap=*ap;
        }
    } else if (h->selected && y>=178 && y<=218) {
        if (x<121) kh_reset(h,KH_OK);
        else if (h->stage==KH_GUIDE) {
            g_st.screen=SCR_MAIN; hud_draw_chrome(&g_st);
        } else kh_begin(h,xTaskGetTickCount()*portTICK_PERIOD_MS,g_st.path_yaw_deg,g_st.radio_heading);
    }
    taskENTER_CRITICAL();
    memcpy(kh_target,h->ap.mac,6);
    ++kh_epoch;
    taskEXIT_CRITICAL();
    ++g_st.panel_revision;
}
static void kh_update(uint32_t ms)
{
    kh_home_t *h=&g_st.radio;
    bool valid=g_st.home_pose_valid && mag_valid && !s_magcal.active &&
               isfinite(g_st.path_yaw_deg) && g_st.path_yaw_deg>=0 && g_st.path_yaw_deg<360;
    bool changed=g_st.radio_heading!=valid;
    g_st.radio_heading=valid;
    if (h->selected) {
        uint8_t stage=h->stage,error=h->error;
        bool online=g_st.en_wifi && g_st.wifi_init_ok;
        if (h->collecting && g_st.screen!=SCR_RADIO) {
            h->collecting=false; h->n=0;
        }
        kh_tick(h,ms,online);
        taskENTER_CRITICAL();
        bool fresh=kh_seq!=kh_consumed && kh_epoch==kh_rx_epoch;
        kh_consumed=kh_seq;
        int rssi=kh_rx;
        taskEXIT_CRITICAL();
        if (fresh && online) kh_sample(h,ms,rssi,g_st.path_yaw_deg,valid);
        if (valid && h->stage==KH_GUIDE) {
            int turn=(int)kh_delta(h->bearing,g_st.path_yaw_deg);
            if (turn!=g_st.radio_turn) {
                g_st.radio_turn=(int16_t)turn;
                changed=true;
            }
        }
        changed=changed || fresh || stage!=h->stage || error!=h->error;
        if (stage!=KH_GUIDE && h->stage==KH_GUIDE)
            hud_show_toast(&g_st,"ESTIMATE / 30 SEC");
    }
    kh_fast=g_st.screen==SCR_RADIO || h->stage==KH_GUIDE;
    if (changed && g_st.screen==SCR_RADIO) ++g_st.panel_revision;
}
static void kh_tell(void)
{
    const kh_home_t *h=&g_st.radio;
    if (!h->selected) tts_speak("Select your home network on the display. Keep the transmitter fixed.");
    else if (!h->seen) tts_speak("Waiting for the selected network. No direction yet.");
    else if (!g_st.radio_heading) tts_speak("Waiting for a stable heading. The pointer is parked.");
    else if (h->stage!=KH_GUIDE) tts_speak("Home signal detected. Complete the four readings on screen to estimate a direction.");
    else if (g_st.warn_level) tts_speak("Guidance suspended during this warning.");
    else {
        char text[132];
        int a=g_st.radio_turn;
        if (a>=-8 && a<=8) tts_speak("Signal grows stronger ahead. Recheck after moving.");
        else {
            snprintf(text,sizeof(text),"Estimated signal direction. Turn %s %d degrees. Recheck after moving.",
                     a<0?"left":"right",a<0?-a:a);
            tts_speak(text);
        }
    }
}
#endif
