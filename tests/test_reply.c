#include "../proj_cm33_ns/kepler_reply.h"
#include <assert.h>
#include <limits.h>

static void check(kr_request_t request,kr_state_t *s,kepler_brief_t *b,
                  const char *expected,const char *forbidden)
{
    struct { unsigned char a; char text[KR_CAP]; unsigned char z; } guard;
    memset(&guard,0x5a,sizeof(guard));
    kr_render(request,s,b,guard.text);
    assert(guard.a==0x5a && guard.z==0x5a);
    assert(memchr(guard.text,0,sizeof(guard.text)));
    size_t len=strlen(guard.text);
    assert(len>0 && len<KR_CAP && guard.text[len-1]=='.');
    if (expected || forbidden) {
        printf("%3u %s\n",(unsigned)len,guard.text);
        if (expected) assert(strstr(guard.text,expected));
        if (forbidden) assert(!strstr(guard.text,forbidden));
    }
}

static void check_conversation(void)
{
    kr_memory_t m={0};
    kr_state_t s={.memory=&m,.now=120,.monitoring=true,.fresh=true,
        .radar=true,.audio=true,.storage=true,.logging=true,.audio_class=2,
        .confidence=96,.pressure=true,.pressure_hpa=986,.humidity=50,
        .climate=true,.temp_c=23.5f};
    kepler_brief_t b={0};
    check(KR_MISSION,&s,&b,"0 incidents this session","since");
    kr_commit(&m,KR_MISSION,&s,&b);
    check(KR_MISSION,&s,&b,"No new incidents","1 new");
    kepler_record(&b,121,32,90);
    s.now=124;
    check(KR_MISSION,&s,&b,"1 new incident since","incidents since");
    /* Rendering or rejecting a message must not move the checkpoint. */
    check(KR_MISSION,&s,&b,"1 new incident since",NULL);
    kr_commit(&m,KR_MISSION,&s,&b);
    kepler_record(&b,125,32,94);
    s.now=126;
    check(KR_MISSION,&s,&b,"1 more detection of running water","new incident");
    kr_commit(&m,KR_MISSION,&s,&b);
    b.lost=1;
    check(KR_MISSION,&s,&b,"incomplete","No new");
    kr_commit(&m,KR_MISSION,&s,&b);
    kepler_record(&b,127,4,52);
    s.now=128;
    check(KR_LAST,&s,&b,"missed","followed");
    check(KR_ENVIRONMENT,&s,&b,"23.5","since");
    kr_commit(&m,KR_ENVIRONMENT,&s,&b);
    s.now+=15; s.temp_c+=1.2f;
    check(KR_ENVIRONMENT,&s,&b,"rose 1.2 degrees","fell");
    kr_commit(&m,KR_ENVIRONMENT,&s,&b);
    s.now+=15; s.humidity-=8;
    check(KR_ENVIRONMENT,&s,&b,"Humidity fell 8 points","rose");
    s.now+=1801;
    check(KR_ENVIRONMENT,&s,&b,"24.7", "since");
    s.temp_c=NAN;
    kr_commit(&m,KR_ENVIRONMENT,&s,&b);
    assert(!m.climate_valid);
    s.temp_c=22.0f;
    s.now=UINT32_MAX-3;
    kr_commit(&m,KR_ENVIRONMENT,&s,&b);
    s.now=3; s.temp_c=20;
    check(KR_ENVIRONMENT,&s,&b,"fell 2.0 degrees",NULL);
    s.warning=2; s.risk=79; s.range_m=1.8f;s.targets=1;
    s.source=kr_source(40,12,7,5,0,15);
    assert(s.source==KR_RADAR_SOURCE);
    check(KR_WARNING,&s,&b,"Main contributor, Radar motion","Audio");
    check(KR_STATUS,&s,&b,"Main factor, Radar motion",NULL);
    s.radar=false;
    check(KR_WARNING,&s,&b,NULL,"Main contributor");
    assert(kr_source(40,12,7,5,0,75)==KR_NONE);
    assert(kr_source(20,20,0,0,0,15)==KR_NONE);
    assert(kr_source(0,0,0,20,5,15)==KR_CLIMATE_SOURCE);
    assert(kr_source(0,0,0,0,0,0)==KR_NONE);
    assert(kr_source(NAN,0,0,0,0,0)==KR_NONE);
    s.radar=true;s.confidence=100;s.audio_class=3;s.warning=1;
    check(KR_SCAN,&s,&b,"100 percent confidence",NULL);
    b=(kepler_brief_t){0};
    kepler_record(&b,1,16,85);kepler_record(&b,31,6,87);
    s.now=UINT32_MAX; s.warning=2;
    check(KR_LAST,&s,&b,"Critical alert active",NULL);
    puts("PASS: mission checkpoints, time windows, risk attribution and warning priority.");
}

int main(void)
{
    setvbuf(stdout,NULL,_IONBF,0);
    check_conversation();
    {
        kr_memory_t mem={0};
        kr_state_t live={.memory=&mem,.now=12,.monitoring=true,.fresh=true};
        kepler_brief_t history={0};
        kepler_record(&history,12,16,89);
        kr_commit(&mem,KR_LAST,&live,&history);
        live.now=15;
        check(KR_LAST,&live,&history,"No new incidents since you asked",NULL);
        kepler_record(&history,15,16,91);
        check(KR_LAST,&live,&history,"1 more detection","1 more detections");
        live.now=28;
        kepler_record(&history,28,16,92);
        check(KR_ALERT,&live,&history,"returned after 13 seconds",NULL);
        check(KR_HISTORY,&live,&history,"appeared 2 times","3 times");
        history.lost=1;
        check(KR_HISTORY,&live,&history,"incomplete","appeared");
    }
    kepler_brief_t b={0};
    kr_state_t s={0};
    check(KR_LAST,&s,&b,"No incidents","nominal");
    check(KR_HEALTH,&s,&b,"0 of eight","8 of eight");
    check(KR_SCAN,&s,&b,"unavailable","meters");
    s=(kr_state_t){.now=280,.monitoring=true,.fresh=true,.logging=true,.storage=true,
        .radar=true,.audio=true,.imu=true,.compass=true,.climate=true,.pressure=true,
        .wifi=true,.bluetooth=true,.temp_c=26.4f,.humidity=68,.pressure_hpa=982,
        .audio_class=2,.confidence=89};
    check(KR_STATUS,&s,&b,"All eight channels","1 incident");
    s.pending=true;
    check(KR_STATUS,&s,&b,"awaits review","No active");
    s.pending=false;
    check(KR_ENVIRONMENT,&s,&b,"26.4","unavailable");
    s.temp_c=NAN; s.pressure_hpa=INFINITY;
    check(KR_ENVIRONMENT,&s,&b,"unavailable","nan");
    kepler_record(&b,100,16,81);
    check(KR_LAST,&s,&b,"3 minutes ago","drone detected");
    kepler_record(&b,103,16,92);
    check(KR_LAST,&s,&b,"2 detections","2 incidents");
    kepler_record(&b,109,4,72);
    check(KR_LAST,&s,&b,"Radar motion followed 6 seconds later.","clear");
    check(KR_HISTORY,&s,&b,"2 incidents","3 incidents");
    check(KR_MISSION,&s,&b,"Latest was radar motion","3 incidents");
    s.targets=2; s.range_m=2.35f;
    check(KR_SCAN,&s,&b,"Strongest motion","nearest");
    s.radar=false;
    check(KR_LAST,&s,&b,"No fresh radar data","meters");
    s.audio_class=3; s.confidence=56;
    check(KR_AUDIO,&s,&b,"No clear","water");
    s.confidence=98; s.radar=true; s.range_m=1.4f;
    check(KR_SCAN,&s,&b,"running water","flood");
    kepler_record(&b,280,32,94);
    check(KR_ALERT,&s,&b,"running water sounds","FLOOD");
    s.warning=2; s.acknowledged=true; s.risk=81;
    check(KR_WARNING,&s,&b,"Critical warning","No active");
    check(KR_STATUS,&s,&b,"acknowledged","No active");
    check(KR_LAST,&s,&b,"Critical alert active","clear");
    s.fresh=false;
    check(KR_STATUS,&s,&b,"Waiting","No active");
    s.beacon_recent=true;s.signal_dbm=-66;
    check(KR_BEACON,&s,&b,"unverified","meters");
    s.beacon_recent=false;
    check(KR_BEACON,&s,&b,"No recent","66");
    b.lost=3;
    check(KR_HISTORY,&s,&b,"incomplete",NULL);
    b=(kepler_brief_t){0};
    kepler_record(&b,UINT32_MAX,6,90); s.now=2;
    check(KR_LAST,&s,&b,"3 seconds ago","minutes");
    check(KR_ALERT,&s,&b,"radar motion and magnetic interference",NULL);
    char msg[KR_CAP]="First sentence.";
    assert(!kr_add(msg,"%200u",1U) && !strcmp(msg,"First sentence."));
    b.total=UINT32_MAX; s.now=UINT32_MAX; s.confidence=100;
    for (unsigned bits=0;bits<256;bits++) {
        s.climate=bits&1; s.pressure=bits&2; s.audio=bits&4; s.radar=bits&8;
        s.compass=bits&16; s.wifi=bits&32; s.bluetooth=bits&64; s.imu=bits&128;
        s.warning=bits%3; s.monitoring=bits&2; s.fresh=bits&1;
        for (int k=KR_STATUS;k<=KR_ONLINE;k++) check((kr_request_t)k,&s,&b,NULL,NULL);
    }
    puts("PASS: all reply types across 256 channel combinations.");
}
