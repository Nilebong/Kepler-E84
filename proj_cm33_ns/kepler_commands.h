/* Included by main.c after the HUD, radio and speech services. HUD task owns
 * the incident log and all navigation commands. */
#ifndef KEPLER_COMMANDS_H
#define KEPLER_COMMANDS_H

static void deck_view(hud_screen_t screen, hud_sensor_id_t sensor)
{
    if (g_st.screen_off) {
        g_st.screen_off=false;
        hud_tft_sleep(false);
    }
    if (screen!=SCR_LAMP) g_st.flashlight_mode=0U;
    g_st.screen=screen;
    g_st.detail_id=sensor;
    hud_draw_chrome(&g_st);
}

static void watch_page(unsigned page)
{
    if (page*5U >= brief.count) page=0U;
    g_st.log_page=(uint8_t)page;
    g_st.log_selected=0;
    g_st.incident_count=(uint8_t)brief.count;
    g_st.incident_total=brief.total;
    g_st.log_revision=brief.reports;
    for (unsigned i=0;i<5;i++) {
        const kepler_event_t *e=kepler_recent(&brief,page*5U+i);
        if (!e) break;
        g_st.log_rows[i].tag=kepler_tag(e->flags);
        g_st.log_rows[i].time=e->when;
        g_st.log_rows[i].peak=e->peak;
        g_st.log_rows[i].hits=e->hits;
    }
}

static void archive_line(unsigned rank)
{
    const kepler_event_t *e=kepler_recent(&brief,rank);
    if (e) printf("KLOG,%lu,%lu,%lu,%u,%u,%u,%s\r\n",
        (unsigned long)(brief.total-rank),(unsigned long)e->first,(unsigned long)e->when,
        (unsigned)e->flags,(unsigned)e->hits,(unsigned)e->peak,kepler_tag(e->flags));
}

static void receive_alerts(void)
{
    aegis_tts_ipc_t *ipc=AEGIS_TTS_IPC;
    uint32_t last=ipc->anom_seq;
    __DMB();
    uint32_t pending=last-s_prev_anom_seq;
    if (!pending) return;
    if (pending>8U) {
        brief.lost+=pending-8U;
        s_prev_anom_seq=last-8U;
        printf("KLOG_GAP,%lu\r\n",(unsigned long)brief.lost);
    }
    bool announce=false;
    while (s_prev_anom_seq!=last) {
        uint32_t seq=s_prev_anom_seq+1U;
        uint32_t word=ipc->alert_ring[(seq-1U)&7U];
        if ((word>>16)!=(seq&65535U)) break; /* newer publication, retry next pass */
        s_prev_anom_seq=seq;
        bool fresh=kepler_record(&brief,g_st.uptime_sec,(uint8_t)word,(uint8_t)(word>>8));
        announce |= fresh;
        archive_line(0);
    }
    watch_page(g_st.log_page);
    const kepler_event_t *e=kepler_recent(&brief,0);
    if (!e) return;
    if ((announce || (!brief.ack && e->hits%10U==0U)) && !ipc->va_listening) {
        hud_show_toast(&g_st,kepler_tag(e->flags));
        if (!g_st.muted && g_st.tactile_en) tactile_feedback(&g_st,TAC_ALERT);
        char line[156];
        snprintf(line,sizeof(line),"Watch alert. I picked up %s. Entry %lu saved.",
            kepler_label(e->flags),(unsigned long)brief.total);
        tts_speak(line);
    }
}

static void watch_ack(void)
{
    const kepler_event_t *e=kepler_recent(&brief,0);
    if (!e || g_st.uptime_sec-e->when>6U) {
        tts_speak("No recent alert to acknowledge. The watch log is available.");
        return;
    }
    brief.ack=true;
    brief.ack_at=g_st.uptime_sec;
    AEGIS_TTS_IPC->alert_ack_seq++;
    hud_show_toast(&g_st,"ACK // 15 SEC");
    tts_speak("Copy. This alert is acknowledged. I will still call out a new signal.");
}

static void deck_ble(bool enabled)
{
    if (!enabled) ble_recent=false;
    if (g_st.ble_init_ok && g_st.en_ble!=enabled)
        (void)wiced_bt_ble_scan(enabled ? BTM_BLE_SCAN_TYPE_LOW_DUTY : BTM_BLE_SCAN_TYPE_NONE,
                                WICED_TRUE,aegis_ble_scan_cback);
    g_st.en_ble=enabled;
}

static void deck_scan(void)
{
    g_st.en_radar=true;
    g_st.radar_stream_ok=ensure_radar_stream();
    g_st.en_wifi=true;
    deck_ble(true);
    deck_view(SCR_DETAIL,SENS_RADAR);
    tts_speak(g_st.radar_stream_ok ?
        "Perimeter sweep. Radar is live. I have requested a radio scan." :
        "Radio scan requested. Radar is offline. I cannot verify the perimeter.");
}

static void deck_command(int32_t intent, uint32_t nvar, int32_t value)
{
    char say[156]={0};
    bool imu=g_st.en_imu && imu_valid;
    bool mag=g_st.en_mag && mag_valid && isfinite(g_st.heading_deg);
    bool radar=g_st.en_radar && g_st.radar_stream_ok;
    bool route=imu && g_st.path_count && isfinite(g_st.path_dist_m) && !s_path_reset_req;
    const kepler_event_t *latest=kepler_recent(&brief,0);
    switch (intent) {
    case KEPLER_ASSITANT_INTENT_SystemStatus:
        speak_brief(false); return;
    case KEPLER_ASSITANT_INTENT_target_screen: {
        static const hud_sensor_id_t ids[]={SENS_RADAR,SENS_MIC,SENS_IMU,SENS_WIFI,
            SENS_ENV,SENS_BLE,SENS_MAG,SENS_IMU,SENS_IMU};
        if (!nvar || (unsigned)value>=sizeof(ids)/sizeof(ids[0])) {
            tts_speak("I missed the channel. Say show radar, or show audio."); return;
        }
        if (ids[value]==SENS_MAG) g_st.path_map_mode=1U;
        deck_view(SCR_DETAIL,ids[value]);
        speak_sensor_status(ids[value]); return;
    }
    case KEPLER_ASSITANT_INTENT_LastEvent:
        speak_brief(true); return;
    case KEPLER_ASSITANT_INTENT_ThreatReport:
        if (!g_st.anom_en || !brief.fresh_sample || g_st.uptime_sec-brief.last_update>=2U) {
            speak_brief(false); return;
        }
        if (!latest || g_st.uptime_sec-latest->when>6U) snprintf(say,sizeof(say),"Perimeter report. %s %s",
            !radar ? "Radar offline." : g_st.radar_tgt_count ? "Motion tracked on radar." : "No radar tracks.",
            g_st.anom_score>=g_st.anom_thresh ? "Sensor threshold exceeded." :
            !AEGIS_TTS_IPC->audio_enabled ? "Acoustic classification offline." : "No recent alert.");
        else snprintf(say,sizeof(say),"Perimeter report. Recent %s. %s",kepler_label(latest->flags),
                !radar ? "Radar offline." : g_st.radar_tgt_count ? "Radar is tracking motion." : "No current radar track.");
        break;
    case KEPLER_ASSITANT_INTENT_EventHistory:
        watch_page(0);
        deck_view(SCR_LOG,SENS_RADAR);
        kepler_history(&brief,say); break;
    case KEPLER_ASSITANT_INTENT_Environment:
        deck_view(SCR_DETAIL,SENS_ENV);
        speak_sensor_status(SENS_ENV); return;
    case KEPLER_ASSITANT_INTENT_SensorHealth:
        snprintf(say,sizeof(say),"Deck diagnostics. Radar %s. Inertial tracking %s. Compass %s. Acoustic model %s.",
            radar?"online":"offline",imu?"online":"offline",mag?"online":"offline",
            AEGIS_TTS_IPC->audio_enabled?"online":"offline"); break;
    case KEPLER_ASSITANT_INTENT_FindHome: {
        home_result_t r=kepler_home(g_st.path_x,g_st.path_y,g_st.path_count,g_st.path_head,
            g_st.path_yaw_deg,route && mag,90,80,false,25);
        if (r.state==HOME_INVALID) { tts_speak("Return vector unavailable. Check the compass and inertial link."); return; }
        if (r.state==HOME_NEAR) { tts_speak("You are near the route origin. Position is an estimate."); return; }
        unsigned i=g_st.path_count<64U ? g_st.path_count-1U : (g_st.path_head+63U)%64U;
        unsigned dm=(unsigned)(hypotf(g_st.path_x[i],g_st.path_y[i])*0.1f+0.5f);
        unsigned turn=(unsigned)(fabsf(r.relative_deg)+0.5f);
        if (turn<=5U) snprintf(say,sizeof(say),"Home vector ahead. Estimated range %u point %u meters.",dm/10,dm%10);
        else snprintf(say,sizeof(say),"Home vector. Turn %s %u degrees. Estimated range %u point %u meters.",
            r.relative_deg<0?"left":"right",turn,dm/10,dm%10);
        break;
    }
    case KEPLER_ASSITANT_INTENT_ShowMap:
        g_st.path_map_mode=0;
        deck_view(SCR_DETAIL,SENS_MAG);
        tts_speak(route ? "Route trace on screen. The trail starts at your last origin." :
            "Map open. Waiting for an inertial position fix."); return;
    case KEPLER_ASSITANT_INTENT_DistanceTravelled: {
        if (!route) { tts_speak("No current route estimate. Check the inertial link."); return; }
        unsigned long dm=(unsigned long)(g_st.path_dist_m*10.0f+0.5f);
        snprintf(say,sizeof(say),"Route trace. Estimated travel since origin, %lu point %lu meters.",dm/10,dm%10);
        break;
    }
    case KEPLER_ASSITANT_INTENT_Heading:
        if (!mag) { tts_speak("Compass unavailable. I cannot verify your heading."); return; }
        snprintf(say,sizeof(say),"Compass link. Magnetic heading %u degrees.",(unsigned)(g_st.heading_deg+360.5f)%360U);
        break;
    case KEPLER_ASSITANT_INTENT_StealthMode:
        g_st.tactile_en=false; g_st.muted=true;
        g_st.screen_off=true; hud_tft_sleep(true);
        hud_show_toast(&g_st,"SILENT WATCH"); return;
    case KEPLER_ASSITANT_INTENT_GuardianMode:
        g_st.anom_en=true; g_st.anom_thresh=45U;
        g_st.en_radar=true; g_st.en_mic=true; g_st.muted=false;
        g_st.radar_stream_ok=ensure_radar_stream();
        hud_show_toast(&g_st,"GUARDIAN // 45");
        tts_speak(g_st.radar_stream_ok ? "Guardian watch. Threshold set to forty five. I will log new signals." :
            "Guardian watch. Radar offline. I will log signals from the remaining sensors."); return;
    case KEPLER_ASSITANT_INTENT_PowerSave:
        g_st.bl_pct=20; g_st.en_wifi=false; deck_ble(false);
        hud_show_toast(&g_st,"RESERVE // 20%");
        tts_speak("Reserve power. Backlight at twenty percent. Radio scans suspended."); return;
    case KEPLER_ASSITANT_INTENT_NormalMode:
        g_st.bl_pct=80; g_st.tactile_en=true; g_st.muted=false;
        g_st.anom_en=true; g_st.anom_thresh=60;
        g_st.en_wifi=true; deck_ble(true);
        deck_view(SCR_MAIN,SENS_RADAR);
        tts_speak("Standard watch restored. Display and voice online. Alert threshold sixty."); return;
    case KEPLER_ASSITANT_INTENT_lights_on_or_off:
        if (!nvar) { tts_speak("Specify lights on or lights off."); return; }
        if (value==KEPLER_ASSITANT_VARIABLE_onoroff_on || value==0) {
            g_st.flashlight_mode=3U;
            deck_view(SCR_LAMP,SENS_RADAR);
            tts_speak("Screen lamp on. Tap the display to return to the deck.");
        } else if (value==KEPLER_ASSITANT_VARIABLE_onoroff_off || value==1) {
            if (g_st.screen==SCR_LAMP || g_st.screen==SCR_FLASHLIGHT) deck_view(SCR_MAIN,SENS_RADAR);
            tts_speak("Screen lamp off. Returning to the watch.");
        } else tts_speak("Lamp command unclear. Say lights on or lights off.");
        return;
    case KEPLER_ASSITANT_INTENT_volume_percent:
        if (!nvar || value<0 || value>100) { tts_speak("Give me a volume from zero to one hundred percent."); return; }
        if (!value) { g_st.muted=true; hud_show_toast(&g_st,"VOICE MUTED"); return; }
        g_st.vol_pct=(uint8_t)(value<10 ? 10 : value); g_st.muted=false;
        amp_set_volume(g_st.vol_pct);
        snprintf(say,sizeof(say),"Voice channel set to %u percent.",(unsigned)g_st.vol_pct); break;
    case KEPLER_ASSITANT_INTENT_DisplayOff:
        g_st.screen_off=true; hud_tft_sleep(true);
        tts_speak("Display dark. Voice control remains online."); return;
    case KEPLER_ASSITANT_INTENT_DisplayOn:
        deck_view(g_st.screen,g_st.detail_id);
        tts_speak("Display restored. Your last panel is back on screen."); return;
    case KEPLER_ASSITANT_INTENT_MainScreen:
        deck_view(SCR_MAIN,SENS_RADAR);
        tts_speak("Back on the main deck. Tap log to review the watch."); return;
    case KEPLER_ASSITANT_INTENT_Acknowledge:
        watch_ack(); return;
    case KEPLER_ASSITANT_INTENT_Identity:
        tts_speak("I am Kepler, your field recorder for P S O C Edge City. I keep the watch when the grid goes dark."); return;
    case KEPLER_ASSITANT_INTENT_Capabilities:
        tts_speak("I can track your route, scan for motion, and replay incidents. Ask what happened, or say, take me home."); return;
    case KEPLER_ASSITANT_INTENT_MissionReport: {
        char range[42]="Route unavailable.";
        if (route) snprintf(range,sizeof(range),"Route estimate %lu meters.",(unsigned long)(g_st.path_dist_m+0.5f));
        snprintf(say,sizeof(say),"Watch time %lu minutes. %.35s %lu incident%s. %s%s.",
            (unsigned long)(g_st.uptime_sec/60U),range,(unsigned long)brief.total,brief.total==1U?"":"s",
            latest?"Latest, ":"",latest?kepler_label(latest->flags):"No entries yet"); break;
    }
    case KEPLER_ASSITANT_INTENT_Repeat:
        tts_speak(s_last_tts_msg); return;
    case KEPLER_ASSITANT_INTENT_FindBeacon:
        deck_ble(true);
        deck_view(SCR_DETAIL,SENS_BLE);
        speak_sensor_status(SENS_BLE); return;
    case KEPLER_ASSITANT_INTENT_SetHome:
        if (!imu || !mag) { tts_speak("Home mark rejected. I need the inertial link and compass."); return; }
        s_path_reset_req=true;
        hud_show_toast(&g_st,"MARKING ORIGIN");
        tts_speak("Marking this position as home. Starting a fresh route trace."); return;
    case KEPLER_ASSITANT_INTENT_ActiveScan:
        deck_scan(); return;
    default: tts_speak("Command unclear. Ask what I can do."); return;
    }
    tts_speak(say);
}
#endif
