"""Cross-compiler trace checks for the handheld settings and Wi-Fi survey."""
from pathlib import Path
import subprocess,sys
root=Path(__file__).resolve().parents[1]
parts=['#include <math.h>\n']
for f in ("common_ui/kepler_tuning.h","common_ui/kepler_radio.h","proj_cm33_ns/kepler_home.h",
          "proj_cm33_ns/kepler_radar_zone.h"):
    parts.append((root/f).read_text().replace('static inline','static inline __attribute__((always_inline))'))
parts.append(r"""
extern void fail(void) __attribute__((error("unexpected survey, servo or tuning state")));
#define E(x) do { if (!(x)) fail(); } while(0)
#define POINT(t,db) do { kh_begin(&h,t,350,true); \
    kh_sample(&h,t+100,db,350,true); kh_sample(&h,t+200,db-1,351,true); \
    kh_sample(&h,t+300,db+1,349,true); } while(0)
void gradient(void) {
    kh_home_t h={.selected=true};
    POINT(0,-70); E(h.stage==KH_FORWARD && !h.collecting);
    POINT(1000,-64); POINT(2000,-64); POINT(3000,-70);
    E(h.stage==KH_GUIDE && h.bearing>34 && h.bearing<36);
    home_result_t a=kepler_pointer(1.0f,h.bearing,350,true);
    E(a.state==HOME_POINT && a.servo_deg>134 && a.servo_deg<136);
    kh_sample(&h,5000,0,350,true); kh_sample(&h,6000,0,350,true);
    E(!h.seen && h.stage==KH_START && h.error==KH_NO_SIGNAL);
}
void rejection(void) {
    kh_home_t h={.selected=true};
    POINT(0,-60); POINT(1000,-58); POINT(2000,-61); POINT(3000,-60);
    E(h.stage==KH_START && h.error==KH_WEAK);
    kh_begin(&h,4000,350,false); E(!h.collecting && h.error==KH_HEADING);
    kh_begin(&h,4500,350,true); kh_sample(&h,4600,-60,80,true);
    E(h.error==KH_HEADING && !h.collecting);
    POINT(5000,-55); POINT(6000,-63); POINT(7000,-55); POINT(8000,-63);
    E(h.error==KH_NOISY && h.stage==KH_START);
    POINT(9000,-55); POINT(10000,-55); POINT(11000,-46); POINT(12000,-55);
    E(h.stage==KH_GUIDE && h.bearing>79 && h.bearing<81);
    kh_tick(&h,29000,true); E(h.stage==KH_START && !h.seen);
}
void settings(void) {
    kt_settings_t s={0};
    kt_reset(&s);
    E(s.v[KT_NEAR]==30 && s.v[KT_FAR]==40 && s.v[KT_WPM]==148);
    s.v[KT_NEAR]=38; E(!kt_change(&s,KT_NEAR,1));
    s.v[KT_CAUTION]=65; E(!kt_change(&s,KT_CRITICAL,-1));
    E(kt_change(&s,KT_WATER,1) && kt_export(&s).water==57);
    E(!kt_change(&s,KT_SLEW,1) && !kt_change(&s,KT_GLOW,1));
    kepler_zone_t z={0}; float metres[]={2.5f},snr[]={11};
    E(!kepler_zone_tuned(&z,10,1,metres,snr,2,3,10,2,5000));
    E(kepler_zone_tuned(&z,110,1,metres,snr,2,3,10,2,5000));
}
""")
parts.append(r"""
#include "kepler_audio_gate.h"
extern void fail_audio(void) __attribute__((error("threshold did not match")));
void check_audio(void) {
    kt_shared_t t=KT_DEFAULT_SHARED;
    kepler_audio_ema_t a={0}, b={0};
    const float p[]={0.0f,0.90f,0.10f,0.0f};
    const float w[]={0.0f,0.0f,0.30f,0.70f};
    t.drone=93; t.water=75;
    kepler_audio_tuned(&t,&a,p,NULL,100,30);
    kepler_audio_tuned(&t,&b,w,NULL,100,30);
    if (a.drone_hits[0]!=0 || b.water_hits[0]!=0) fail_audio();
    t.drone=85; t.water=55;
    kepler_audio_tuned(&t,&a,p,NULL,110,30);
    kepler_audio_tuned(&t,&b,w,NULL,110,30);
    if (a.drone_hits[0]!=1 || b.water_hits[0]!=1) fail_audio();
    kepler_episode_t e={0};
    E(kepler_episode(&e,&t,5000,3,92,K_AUDIO_WATER));
    E(!kepler_episode(&e,&t,10000,3,95,K_AUDIO_WATER));
    E(!kepler_episode(&e,&t,12000,2,91,K_AUDIO_UNKNOWN));
    E(!kepler_episode(&e,&t,12010,3,93,K_AUDIO_WATER));
    E(!kepler_episode(&e,&t,15011,2,95,K_AUDIO_UNKNOWN));
    E(kepler_episode(&e,&t,18000,3,91,K_AUDIO_WATER));
    E(!kepler_episode(&e,&t,19000,1,94,K_AUDIO_DRONE));
    E(kepler_episode(&e,&t,22500,1,94,K_AUDIO_DRONE));
}
""")
subprocess.run([sys.argv[1] if len(sys.argv)>1 else 'gcc','-std=c11','-O3','-fno-math-errno',
                '-I',str(root/'proj_cm55'),'-S','-x','c','-','-o','-'],input='\n'.join(parts),text=True,stdout=subprocess.DEVNULL,check=True)
print("PASS: survey geometry, compass wrap, noisy/weak/stale/missing samples, servo, settings, class thresholds, repeat suppression, rearm and adjustable radar")

