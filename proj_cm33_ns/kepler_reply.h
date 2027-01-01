#ifndef KEPLER_REPLY_H
#define KEPLER_REPLY_H
/* Offline speech planner. No device access, dynamic allocation or persistent
 * state. Compose complete sentences in one eSpeak IPC message. */
#include "kepler_brief.h"
#include <math.h>
#include <stdarg.h>
#include <string.h>

#define KR_CAP 156U
typedef enum {
    KR_STATUS, KR_LAST, KR_HISTORY, KR_MISSION, KR_SCAN, KR_HEALTH,
    KR_ENVIRONMENT, KR_RADAR, KR_AUDIO, KR_BEACON, KR_ALERT,
    KR_IDENTITY, KR_HELP, KR_WARNING, KR_ONLINE
} kr_request_t;

/* Per-device checkpoints, advanced only after successful enqueue. */
typedef struct {
    uint32_t incidents, detections, lost, climate_time;
    float temp_c, humidity;
    bool reported, climate_valid, recalled;
    uint32_t recall_total, recall_reports, recall_time, recall_lost;
    uint8_t recall_warning;
} kr_memory_t;

typedef enum {
    KR_NONE, KR_RADAR_SOURCE, KR_AUDIO_SOURCE, KR_MOTION_SOURCE,
    KR_CLIMATE_SOURCE, KR_FIELD_SOURCE
} kr_source_t;

typedef struct {
    const kr_memory_t *memory;
    kr_source_t source;
    uint32_t now;
    bool monitoring, fresh, acknowledged, pending, storage, logging;
    bool radar, audio, imu, compass, climate, pressure, wifi, bluetooth;
    bool beacon_recent;
    int signal_dbm;
    uint8_t warning, risk, targets, audio_class, confidence;
    float range_m, temp_c, humidity, pressure_hpa;
} kr_state_t;

/* If an optional detail cannot fit, keep the previous complete sentence.
 * The caller passes the same 156-byte capacity as the queue and IPC. */
static inline bool kr_add(char *s, const char *format, ...)
{
    size_t n = strlen(s), start = n + (n != 0U);
    if (start >= KR_CAP) return false;
    va_list ap;
    va_start(ap,format);
    int written = vsnprintf(s+start, KR_CAP-start, format, ap);
    va_end(ap);
    if (written <= 0 || (size_t)written >= KR_CAP-start) {
        s[n] = 0;
        return false;
    }
    if (n) s[n] = ' ';
    return true;
}

static inline bool kr_climate_valid(const kr_state_t *s)
{
    return s->climate && isfinite(s->temp_c) && s->temp_c>=-50 && s->temp_c<=130 &&
           isfinite(s->humidity) && s->humidity>=0 && s->humidity<=100;
}

static inline void kr_commit(kr_memory_t *m, kr_request_t request,
                             const kr_state_t *s, const kepler_brief_t *b)
{
    if (request==KR_LAST) {
        m->recalled=true;
        m->recall_total=b->total;
        m->recall_reports=b->reports;
        m->recall_time=s->now;
        m->recall_lost=b->lost;
        m->recall_warning=s->warning;
    } else if (request==KR_MISSION) {
        m->reported=true;
        m->incidents=b->total;
        m->detections=b->reports;
        m->lost=b->lost;
    } else if (request==KR_ENVIRONMENT) {
        m->climate_valid=kr_climate_valid(s);
        if (m->climate_valid) {
            m->temp_c=s->temp_c;
            m->humidity=s->humidity;
            m->climate_time=s->now;
        }
    }
}

/* A dominant contributor is not a physical diagnosis. Suppress weak terms
 * and cases where the independent CM55 anomaly score overrides the sum. */
static inline kr_source_t kr_source(float radar, float audio, float motion,
                                    float climate, float field, float override_score)
{
    float sum=radar+audio+motion+climate+field;
    if (!isfinite(sum) || sum<10 || override_score>sum) return KR_NONE;
    float v[]={radar,audio,motion,climate,field};
    for (unsigned i=0;i<5;i++) if (v[i]>sum*0.5f) return (kr_source_t)(i+1);
    return KR_NONE;
}

static inline const char *kr_driver(const kr_state_t *s)
{
    if (!s->fresh || !s->monitoring || !s->warning) return NULL;
    switch (s->source) {
    case KR_RADAR_SOURCE: return s->radar && s->targets ? "Radar motion" : NULL;
    case KR_AUDIO_SOURCE: return s->audio ? "Sound activity" : NULL;
    case KR_MOTION_SOURCE: return s->imu ? "Device motion" : NULL;
    case KR_CLIMATE_SOURCE: return kr_climate_valid(s) ? "Atmospheric changes" : NULL;
    case KR_FIELD_SOURCE: return s->compass ? "Magnetic changes" : NULL;
    default: return NULL;
    }
}

static inline unsigned kr_online(const kr_state_t *s)
{
    return (unsigned)s->radar + s->audio + s->imu + s->compass +
           s->climate + s->pressure + s->wifi + s->bluetooth;
}

static inline const char *kr_condition(const kr_state_t *s)
{
    if (!s->monitoring) return "Alert monitoring paused.";
    if (!s->fresh) return "Waiting for live sensor data.";
    if (s->warning >= 2) return "Critical alert active.";
    if (s->warning == 1) return "Caution. Elevated sensor readings.";
    if (s->pending) return "An alert awaits review.";
    if (!s->radar || !s->audio) return "Monitoring coverage is limited.";
    return "No active warnings.";
}

static inline void kr_radar(const kr_state_t *s, char *out)
{
    if (!s->radar) kr_add(out,"No fresh radar data.");
    else if (!s->targets) kr_add(out,"Radar shows no motion.");
    else if (isfinite(s->range_m) && s->range_m >= 0.3f && s->range_m <= 5.3f)
        kr_add(out,"Strongest motion return at %.1f meters.",(double)s->range_m);
    else kr_add(out,"Radar detects motion. Range uncertain.");
}

static inline void kr_audio(const kr_state_t *s, char *out)
{
    if (!s->audio) kr_add(out,"Audio analysis unavailable.");
    else if (s->confidence < 70U || s->confidence > 100U ||
             s->audio_class == 0U || s->audio_class > 3U)
        kr_add(out,"No clear sound match.");
    else if (s->audio_class == 2U) kr_add(out,"Audio matches background noise.");
    else kr_add(out,"Audio matches %s at %u percent confidence.",
                s->audio_class == 1U ? "a drone" : "running water",
                (unsigned)s->confidence);
}

/* Preserve simultaneous evidence without implying that one sensor caused
 * another. Audio class flags denote sound signatures, never a confirmed flood. */
static inline void kr_evidence(uint8_t flags, char text[80])
{
    static const char * const labels[] = {"sudden motion","magnetic interference",
        "radar motion","loud audio","drone-like audio","running water sounds"};
    text[0]=0;
    for (int i=5; i>=0; --i) {
        if (!(flags & (1U<<i))) continue;
        size_t n=strlen(text);
        if (n) {
            snprintf(text+n,80-n," and %s",labels[i]);
            return;
        }
        snprintf(text,80,"%s",labels[i]);
    }
    if (!*text) snprintf(text,80,"an unidentified signal");
}

static inline void kr_recall(const kepler_brief_t *b, const kr_state_t *s, char *out)
{
    const kepler_event_t *last=kepler_recent(b,0), *prev=kepler_recent(b,1);
    if (!last) {
        kr_add(out,"No incidents in session memory.");
        kr_add(out,"%s",kr_condition(s));
        return;
    }
    const kr_memory_t *m=s->memory;
    if (m && m->recalled && s->now-m->recall_time<=45U &&
        m->recall_total==b->total && m->recall_lost==b->lost && !b->lost) {
        uint32_t extra=b->reports-m->recall_reports;
        kr_add(out,"%s",kr_condition(s));
        if (extra)
            kr_add(out,"%lu more detection%s of %s in the same incident.",
                   (unsigned long)extra,extra==1?"":"s",kepler_label(last->flags));
        else {
            if (m->recall_warning && !s->warning && s->fresh && !s->pending && s->monitoring)
                kr_add(out,"The previous warning has cleared.");
            kr_add(out,"No new incidents since you asked.");
            char age[28];
            kepler_age(age,s->now-last->when);
            kr_add(out,"Last log, %s %s.",kepler_label(last->flags),age);
        }
        return;
    }
    char age[28], what[80];
    kepler_age(age,s->now-last->when);
    kr_evidence(last->flags,what);
    uint32_t gap=prev ? last->first-prev->when : 0;
    bool pair=prev && !b->lost && gap>0U && gap<=30U && prev->flags!=last->flags;
    if (pair) {
        kepler_age(age,s->now-prev->when);
        const char *label=prev->flags==16 ? "a drone-like sound" :
                          prev->flags==32 ? "the sound of running water" : kepler_label(prev->flags);
        kr_add(out,"I logged %s %s.",label,age);
        if (what[0]>='a' && what[0]<='z') what[0]-='a'-'A';
        kr_add(out,"%s followed %lu second%s later.",what,(unsigned long)gap,gap==1U?"":"s");
    } else {
        if (last->flags==16 || last->flags==32)
            kr_add(out,"I heard %s %s.",last->flags==16 ? "a drone-like sound" : "running water sounds",age);
        else kr_add(out,"I logged %s %s.",what,age);
    }
    /* Current warnings take precedence over optional history details. */
    if (!s->monitoring || !s->fresh || s->warning || s->pending) {
        if (!kr_add(out,"%s",kr_condition(s))) {
            out[0]=0;
            kr_add(out,"%s",kr_condition(s));
            kepler_age(age,s->now-last->when);
            kr_add(out,"Last recorded %s %s.",what,age);
        }
    } else if (last->flags & 4U) kr_radar(s,out);
    else if (last->flags & 48U) {
        if (s->audio && s->audio_class==2 && s->confidence>=70 && s->confidence<=100)
            kr_add(out,"Audio now matches background noise.");
        else kr_audio(s,out);
    } else kr_add(out,"%s",kr_condition(s));
    if (b->lost) kr_add(out,"Some reports were missed.");
    else if (!pair && last->hits>1U) {
        uint32_t duration=last->when-last->first;
        if (!duration || !kr_add(out,"%u detections over %lu second%s.",
                (unsigned)last->hits,(unsigned long)duration,duration==1U?"":"s"))
            kr_add(out,"%u detections in that incident.",(unsigned)last->hits);
    } else if (!pair && (last->flags==16U || last->flags==32U) && last->peak && last->peak<=100U) {
        kr_add(out,"Model confidence was %u percent.",(unsigned)last->peak);
    }
}

static inline void kr_health(const kr_state_t *s, char *out)
{
    unsigned n=kr_online(s);
    kr_add(out,"Diagnostics. %u of eight channels online.",n);
    if (n<8U) {
        const bool up[]={s->radar,s->audio,s->imu,s->compass,s->climate,s->pressure,s->wifi,s->bluetooth};
        static const char * const name[]={"radar","audio","motion","compass","climate","pressure","Wi-Fi","Bluetooth"};
        char missing[80]="";
        for (unsigned i=0;i<8;i++) if (!up[i]) {
            size_t len=strlen(missing);
            snprintf(missing+len,sizeof(missing)-len,"%s%s",len?", ":"",name[i]);
        }
        kr_add(out,"Unavailable or paused. %s.",missing);
    }
    if (!s->storage) kr_add(out,"Recorder offline.");
    else if (!s->logging) kr_add(out,"Sensor logging paused.");
    else if (n==8U) kr_add(out,"Session recorder online.");
}

static inline void kr_mission(const kr_state_t *s, const kepler_brief_t *b, char *out)
{
    const kr_memory_t *m=s->memory;
    const kepler_event_t *e=kepler_recent(b,0);
    bool follow=m && m->reported;
    uint32_t delta=b->total-(follow?m->incidents:0U);
    if (!follow) {
        if (s->now<60U) kr_add(out,"Field report. First minute.");
        else kr_add(out,"Field report. %lu minute%s online.",
                    (unsigned long)(s->now/60U),s->now<120U?"":"s");
    }
    kr_add(out,"%s",kr_condition(s));
    if (b->lost!=(follow?m->lost:0U)) {
        kr_add(out,"Some reports were missed. History is incomplete.");
    } else if (follow && !delta) {
        if (e && m->detections!=b->reports) {
            uint32_t n=b->reports-m->detections;
            kr_add(out,"Since my last report, %lu more detection%s of %s.",
                   (unsigned long)n,n==1U?"":"s",kepler_label(e->flags));
        } else {
            kr_add(out,"No new incidents logged since my last report.");
            if (s->radar && s->targets) kr_radar(s,out);
        }
        return;
    } else {
        kr_add(out,"%lu %sincident%s %s.",(unsigned long)delta,follow?"new ":"",
               delta==1U?"":"s",follow?"since my last report":"this session");
    }
    if (e) {
        char age[28];
        kepler_age(age,s->now-e->when);
        kr_add(out,"Latest was %s %s.",kepler_label(e->flags),age);
    }
}

static inline void kr_environment(const kr_state_t *s, char *out)
{
    const kr_memory_t *m=s->memory;
    if (kr_climate_valid(s)) {
        kr_add(out,"%.1f degrees Celsius. Humidity %.0f percent.",
               (double)s->temp_c,(double)s->humidity);
        if (m && m->climate_valid && s->now-m->climate_time>=5U &&
            s->now-m->climate_time<=1800U) {
            float dt=s->temp_c-m->temp_c, dh=s->humidity-m->humidity;
            if (fabsf(dt)>=0.5f)
                kr_add(out,"Temperature %s %.1f degrees since my last reading.",
                       dt>0?"rose":"fell",(double)fabsf(dt));
            else if (fabsf(dh)>=3)
                kr_add(out,"Humidity %s %.0f points since my last reading.",
                       dh>0?"rose":"fell",(double)fabsf(dh));
        }
    } else kr_add(out,"Temperature and humidity unavailable.");
    if (s->pressure && isfinite(s->pressure_hpa) && s->pressure_hpa>=250 && s->pressure_hpa<=1300)
        kr_add(out,"Pressure %.0f hectopascals.",(double)s->pressure_hpa);
    else kr_add(out,"Pressure reading unavailable.");
}

static inline void kr_render(kr_request_t request, const kr_state_t *s,
                             const kepler_brief_t *b, char out[KR_CAP])
{
    out[0]=0;
    const kepler_event_t *last=kepler_recent(b,0);
    const char *plural=b->total==1U?"":"s";
    switch (request) {
    case KR_LAST: kr_recall(b,s,out); break;
    case KR_HISTORY:
        kr_add(out,"Field log. %lu incident%s this session.",(unsigned long)b->total,plural);
        if (b->lost) kr_add(out,"History is incomplete.");
        /* Count distinct grouped incidents, never the classifier frame count. */
        if (!b->lost && last && b->count>1U && s->now-last->when<=300U) {
            unsigned n=0;
            for (unsigned i=0;i<b->count;i++) {
                const kepler_event_t *e=kepler_recent(b,i);
                if (s->now-e->when>300U) break;
                if (e->flags==last->flags) ++n;
            }
            if (n>1U) kr_add(out,"Recent log. %s appeared %u times in five minutes.",
                            kepler_label(last->flags),n);
        }
        for (unsigned i=0;i<3 && i<b->count;i++) {
            const kepler_event_t *e=kepler_recent(b,i);
            char age[28];
            kepler_age(age,s->now-e->when);
            char label[32];
            snprintf(label,sizeof(label),"%s",kepler_label(e->flags));
            if (label[0]>='a' && label[0]<='z') label[0]-='a'-'A';
            if (!kr_add(out,"%s %s.",label,age)) break;
        }
        break;
    case KR_MISSION: kr_mission(s,b,out); break;
    case KR_STATUS: {
        const char *driver=kr_driver(s);
        kr_add(out,"Kepler online. %s",kr_condition(s));
        if (s->acknowledged && s->warning) kr_add(out,"Warning acknowledged.");
        if (!s->storage) kr_add(out,"Recorder offline.");
        else if (!s->logging) kr_add(out,"Sensor logging paused.");
        if (driver && s->risk<=100U)
            kr_add(out,"Main factor, %s. Risk index %u.",driver,(unsigned)s->risk);
        else if (s->fresh && s->monitoring && s->warning && s->risk<=100U)
            kr_add(out,"Risk index %u out of one hundred.",(unsigned)s->risk);
        else if (s->radar && s->targets) kr_radar(s,out);
        else if (kr_online(s)==8U) kr_add(out,"All eight channels responding.");
        else kr_add(out,"%u of eight channels online.",kr_online(s));
        if (b->total) kr_add(out,"%lu incident%s recorded.",(unsigned long)b->total,plural);
        else kr_add(out,"No incidents this session.");
        break;
    }
    case KR_HEALTH: kr_health(s,out); break;
    case KR_SCAN:
        kr_add(out,"Scan. %s",kr_condition(s));
        kr_radar(s,out);
        kr_audio(s,out);
        break;
    case KR_RADAR: kr_radar(s,out); break;
    case KR_AUDIO: kr_audio(s,out); break;
    case KR_ENVIRONMENT: kr_environment(s,out); break;
    case KR_BEACON:
        if (!s->bluetooth) kr_add(out,"Bluetooth receiver offline.");
        else if (!s->beacon_recent || s->signal_dbm>=0 || s->signal_dbm< -110)
            kr_add(out,"Listening for Bluetooth broadcasts. No recent signal.");
        else kr_add(out,"Bluetooth transmission received at minus %d D B M. Settlement identity unverified.",-s->signal_dbm);
        break;
    case KR_ALERT:
        if (last) {
            char what[80];
            kr_evidence(last->flags,what);
            kr_add(out,"Field alert. I detected %s.",what);
            if (last->flags&4U) kr_add(out,"Motion inside the configured range.");
            if (!b->lost && b->count>1U) {
                const kepler_event_t *earlier=kepler_recent(b,1U);
                uint32_t gap=last->first-earlier->when;
                if (earlier->flags==last->flags && gap>=7U && gap<=120U)
                    kr_add(out,"Same pattern returned after %lu seconds.",(unsigned long)gap);
            }
        } else kr_add(out,"%s",kr_condition(s));
        break;
    case KR_IDENTITY:
        kr_add(out,"I am Kepler E eighty four. Your offline field recorder for Edge City. I keep watch and remember incidents during this session.");
        break;
    case KR_HELP:
        kr_add(out,"Say, what happened, scan the area, or mission report. I can also check sensors, open the field log and control the lights.");
        break;
    case KR_WARNING: {
        const char *driver=kr_driver(s);
        kr_add(out,s->warning>=2U ? "Critical warning." : "Caution.");
        if (s->risk<=100U) kr_add(out,"Risk index %u out of one hundred.",(unsigned)s->risk);
        if (driver) {
            kr_add(out,"Main contributor, %s.",driver);
            if (s->source==KR_RADAR_SOURCE) kr_radar(s,out);
        } else if (last && s->now-last->when<=8U) kr_add(out,"Recent detection, %s.",kepler_label(last->flags));
        else kr_add(out,"Check the sensor panel.");
        break;
    }
    case KR_ONLINE:
        kr_add(out,"Kepler online. Edge City field terminal initialized.");
        kr_add(out,s->storage?"Session memory online.":"Session memory unavailable.");
        break;
    default: kr_add(out,"Command unclear. Say, what can you do."); break;
    }
}
#endif
