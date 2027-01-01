/* Trace tests for the published firmware headers. Run with assertions enabled. */
#include <stdio.h>
#include <assert.h>
#include "proj_cm55/kepler_audio_gate.h"
#include "proj_cm55/kepler_voice_stream.h"
#include "proj_cm33_ns/kepler_radar_zone.h"
#include "common_ui/kepler_radio.h"

static unsigned window(int continuous) {
    const kt_shared_t limits=KT_DEFAULT_SHARED;
    kepler_audio_ema_t state={0};
    const float water[]={0,0,0.03f,0.97f};
    float mel[20]={0};
    for (unsigned i=0;i<300;++i) {
        for(int k=0;k<20;++k) mel[k]=(float)(i%2);
        kepler_audio_t r=kepler_audio_tuned(&limits,&state,water,mel,5000+10*i,30);
        if(r==K_AUDIO_WATER) return i*10;
        if(!continuous && i==99) break;
    }
    return 0;
}
int main(void) {
    unsigned first=window(1);
    printf("Water gate only, sustained input, first match +%u ms\n",first);
    assert(first==1700 && window(0)==0);
    bool paused=false;
    assert(voice_step(159,0,4096,false,&paused)==VOICE_WAIT);
    assert(voice_step(160,0,4096,false,&paused)==VOICE_FRAME);
    assert(voice_step(4097,0,4096,false,&paused)==VOICE_OVERRUN);
    assert(voice_step(160,0,4096,true,&paused)==VOICE_FLUSH);
    assert(voice_step(160,0,4096,false,&paused)==VOICE_RESUME);
    puts("Voice stream passed five transitions.");
    const float m[]={0.7f,3.5f},db[]={28,10};
    kepler_zone_t zone={0};
    for (int j=1;j<=50;j++){
        int seen=kepler_zone_tuned(&zone,j*100,j>10?2:1,m,db,3,4,9,3,12000);
        assert(seen==(j==13));
    }
    puts("Radar zone passed 10 near-only and 40 mixed frames, one report at frame 13.");
    kh_home_t h={.selected=true};
    int stops[]={-70,-64,-62,-70};
    for(int i=0;i<4;i++){
        kh_begin(&h,1000+i*5000,0,true);
        for(int j=0;j<3;j++) kh_sample(&h,1000+i*5000+j*1000,stops[i]+j-1,0,true);
    }
    printf("Synthetic gradient bearing %.2f deg\n",h.bearing);
    assert(h.stage==KH_GUIDE && fabsf(h.bearing-53.1301f)<0.01f);
    puts("Trace checks passed.");
}

