#ifndef KEPLER_MAG_CAL_H
#define KEPLER_MAG_CAL_H
#include <math.h>
#include <stdbool.h>
#include <stdint.h>

/* Explicit level sweep only. Freeze offsets between sweeps so translation
 * and partial turns cannot silently change the magnetic reference. */
typedef struct {
    float bx,by,sx,sy;
    float xlo,xhi,ylo,yhi,turn,elapsed,settle;
    float samples[24][2];
    uint32_t sectors;
    bool active, calibrated;
} k_magcal_t;

static inline void km_start(k_magcal_t *c)
{
    c->xlo=c->ylo=1e6f;
    c->xhi=c->yhi=-1e6f;
    c->turn=c->elapsed=c->settle=0;
    c->sectors=0;
    c->active=true;
}

/* +1 accepted, -1 aborted (retain preceding coefficients), 0 collecting */
static inline int km_feed(k_magcal_t *c,float x,float y,float z,float gz,float dt,bool level)
{
    if (!c->active) return 0;
    c->elapsed+=dt;
    if (c->elapsed>30 || !level || !isfinite(x+y+z+gz+dt) || dt>0.2f ||
        dt<=0 || fabsf(gz)>160 || fabsf(x)>120 || fabsf(y)>120 || fabsf(z)>90)
        goto reject;
    if (fabsf(gz)>1.5f) c->turn+=gz*dt;
    int sector=(int)(fabsf(c->turn)/15.0f)%24;
    c->sectors |= 1U<<sector;
    c->samples[sector][0]=x; c->samples[sector][1]=y;
    c->xlo=fminf(x,c->xlo); c->xhi=fmaxf(x,c->xhi);
    c->ylo=fminf(y,c->ylo); c->yhi=fmaxf(y,c->yhi);
    c->settle = fabsf(gz)<1.5f ? c->settle+dt : 0;
    if (fabsf(c->turn)<350 || c->settle<0.45f) return 0;
    float ax=(c->xhi-c->xlo)*0.5f, ay=(c->yhi-c->ylo)*0.5f;
    float bx=c->xlo+ax, by=c->ylo+ay, radius=(ax+ay)*0.5f;
    if (c->sectors!=0xffffffU || ax<8 || ay<8 || ax>1.5f*ay || ay>1.5f*ax ||
        hypotf(radius,z)<19 || hypotf(radius,z)>83) goto reject;
    float winding=0;
    for(int i=0;i<24;i++) {
        int j=(i+1)%24;
        float u=(c->samples[i][0]-bx)/ax, v=(c->samples[i][1]-by)/ay;
        if (fabsf(u*u+v*v-1)>0.40f) goto reject;
        winding+=u*(c->samples[j][1]-by)/ay-v*(c->samples[j][0]-bx)/ax;
    }
    if (winding*(c->turn>0 ? -1 : 1)<5.0f) goto reject;
    c->bx=bx; c->by=by; c->sx=radius/ax; c->sy=radius/ay;
    c->active=false; c->calibrated=true;
    return 1;
reject:
    c->active=false;
    return -1;
}
#endif
