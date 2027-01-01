#ifndef KEPLER_TUNING_H
#define KEPLER_TUNING_H
#include <stdint.h>
#include <stdbool.h>
enum {
    KT_SCORE, KT_CAUTION, KT_CRITICAL, KT_HOLD, KT_TEMP,
    KT_MAG, KT_JUMP, KT_ACCEL, KT_GYRO, KT_PRESS,
    KT_NEAR, KT_FAR, KT_SNR, KT_HITS, KT_COOL,
    KT_DRONE, KT_WATER, KT_DHITS, KT_WHITS, KT_PAUSE,
    KT_WPM, KT_BLINK, KT_GLOW, KT_SLEW, KT_REVERSE, KT_COUNT
};
typedef struct { uint8_t v[KT_COUNT], page; } kt_settings_t;
typedef struct { const char *name, *unit; uint8_t low, high, step, initial; } kt_item_t;
/* Store all endpoints as bounded bytes. Gyro uses tens of degrees/s. */
static const kt_item_t kt_items[KT_COUNT] = {
    {"EVENT SCORE","%",30,95,5,60}, {"CAUTION","%",25,80,5,45},
    {"CRITICAL","%",35,95,5,75}, {"CLEAR HOLD","SEC",1,10,1,3},
    {"TEMP CHANGE","C",5,80,5,15},
    {"FIELD LIMIT","UT",60,250,5,190}, {"FIELD JUMP","UT",10,150,5,60},
    {"ACCEL DELTA","G",15,200,5,65}, {"GYRO SUM","DPS",5,80,1,26},
    {"PRESS CHANGE","HPA",2,60,2,12},
    {"INNER EDGE","M",5,50,1,30}, {"OUTER EDGE","M",7,52,1,40},
    {"MIN SIGNAL","DB",6,30,1,9}, {"CONFIRM","FRM",2,12,1,3},
    {"COOLDOWN","SEC",4,60,2,12},
    {"DRONE SCORE","%",55,99,2,85}, {"WATER SCORE","%",35,99,2,55},
    {"DRONE HITS","/3S",10,60,1,15}, {"WATER HITS","/3S",7,60,1,10},
    {"REPEAT GAP","SEC",4,30,1,4},
    {"VOICE RATE","WPM",108,200,4,148}, {"LED TEMPO","%",50,125,5,100},
    {"LED LEVEL","%",10,100,5,100}, {"SERVO STEP","DEG",1,6,1,6},
    {"REVERSE ARM","",0,1,1,0}
};
static inline void kt_reset(kt_settings_t *s)
{
    for (unsigned i=0; i<KT_COUNT; ++i) s->v[i]=kt_items[i].initial;
}
static inline bool kt_change(kt_settings_t *s,unsigned i,int delta)
{
    if (i>=KT_COUNT || (delta!=-1 && delta!=1)) return false;
    int n=s->v[i]+kt_items[i].step*delta;
    if (n<kt_items[i].low || n>kt_items[i].high ||
        (i==KT_NEAR && n+2>s->v[KT_FAR]) || (i==KT_FAR && n<s->v[KT_NEAR]+2) ||
        (i==KT_CAUTION && n+10>s->v[KT_CRITICAL]) ||
        (i==KT_CRITICAL && n<s->v[KT_CAUTION]+10)) return false;
    s->v[i]=(uint8_t)n;
    return true;
}
/* Fits the existing M33-owned I/O cache line. */
typedef struct {
    uint8_t mag, jump, accel, gyro, drone, water, dhits, whits, pause, wpm, score;
} kt_shared_t;
#define KT_DEFAULT_SHARED {190,60,65,26,85,55,15,10,4,148,60}
static inline kt_shared_t kt_export(const kt_settings_t *s)
{
    const uint8_t *v=s->v;
    return (kt_shared_t){v[KT_MAG],v[KT_JUMP],v[KT_ACCEL],v[KT_GYRO],
        v[KT_DRONE],v[KT_WATER],v[KT_DHITS],v[KT_WHITS],v[KT_PAUSE],v[KT_WPM],v[KT_SCORE]};
}
#endif
