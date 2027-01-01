#ifndef KEPLER_RADIO_H
#define KEPLER_RADIO_H
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include <math.h>

/* Survey a local RSSI gradient using equal offsets from a marked origin.
 * No range or position is inferred from a single RSSI or from rotating. */
typedef struct { char name[20]; uint8_t mac[6]; int16_t dbm; } kh_ap_t;
typedef struct {
    kh_ap_t ap;
    uint32_t last_seen, started, fix_time;
    float axis, bearing;
    int16_t dbm, sample[3], median[4];
    uint8_t stage, n, misses, error;
    bool selected, collecting, seen;
} kh_home_t;
enum { KH_START, KH_FORWARD, KH_RIGHT, KH_RETURN, KH_GUIDE };
enum { KH_OK, KH_NO_SIGNAL, KH_HEADING, KH_NOISY, KH_WEAK, KH_EXPIRED };
static inline float kh_delta(float a,float b)
{
    float d=a-b;
    if (d>=180) d-=360;
    if (d< -180) d+=360;
    return d;
}
static inline void kh_reset(kh_home_t *h, uint8_t reason)
{
    h->stage=KH_START; h->collecting=false; h->n=0; h->error=reason;
}
static inline void kh_begin(kh_home_t *h,uint32_t now,float yaw,bool valid)
{
    if (!h->selected || h->collecting || h->stage>=KH_GUIDE) return;
    if (!valid || !isfinite(yaw) || yaw<0 || yaw>=360 ||
        (h->stage && fabsf(kh_delta(yaw,h->axis))>20)) {
        h->error=KH_HEADING; return;
    }
    if (!h->stage) { h->axis=yaw; h->started=now; }
    h->collecting=true; h->n=0; h->error=KH_OK;
}
static inline void kh_tick(kh_home_t *h,uint32_t now,bool online)
{
    if (!h->selected) return;
    if (!online || (h->seen && now-h->last_seen>15000U)) {
        h->seen=false;
        kh_reset(h,KH_NO_SIGNAL);
    } else if ((h->stage==KH_GUIDE && now-h->fix_time>=30000U) ||
               (h->stage!=KH_GUIDE && (h->stage || h->collecting) && now-h->started>=150000U))
        kh_reset(h,KH_EXPIRED);
}
static inline void kh_sample(kh_home_t *h,uint32_t now,int dbm,float yaw,bool valid)
{
    if (!h->selected) return;
    kh_tick(h,now,true);
    if (dbm>=0 || dbm<=-100) {
        if (h->misses<2) ++h->misses;
        if (h->misses>=2) { h->seen=false; kh_reset(h,KH_NO_SIGNAL); }
        return;
    }
    h->seen=true; h->misses=0; h->last_seen=now; h->dbm=(int16_t)dbm;
    if (!h->collecting || h->stage>=KH_GUIDE) return;
    if (!valid || !isfinite(yaw) || yaw<0 || yaw>=360 || fabsf(kh_delta(yaw,h->axis))>20) {
        h->error=KH_HEADING; h->collecting=false; h->n=0; return;
    }
    h->sample[h->n++]=(int16_t)dbm;
    if (h->n<3) return;
    h->n=0; h->collecting=false;
    int a=h->sample[0],b=h->sample[1],c=h->sample[2];
    int lo=a<b?a:b,hi=a>b?a:b;
    if (c<lo) lo=c;
    if (c>hi) hi=c;
    if (hi-lo>6) { h->error=KH_NOISY; return; }
    h->median[h->stage++]=(int16_t)(a+b+c-lo-hi);
    if (h->stage!=KH_GUIDE) return;
    int drift=h->median[3]-h->median[0];
    if (drift>3 || drift< -3) { kh_reset(h,KH_NOISY); return; }
    int base=h->median[0]+h->median[3];
    int x=2*h->median[2]-base, y=2*h->median[1]-base;
    if (x*x+y*y<100) { kh_reset(h,KH_WEAK); return; }
    h->bearing=h->axis+atan2f((float)x,(float)y)*57.2957795f;
    if (h->bearing<0) h->bearing+=360;
    if (h->bearing>=360) h->bearing-=360;
    h->fix_time=now;
}
#endif
