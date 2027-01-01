#ifndef KEPLER_INTRO_H
#define KEPLER_INTRO_H
#include "hud_render.h"

/* A 34 x 36 cut-corner wordmark, drawn in scanlines in the existing TFT
 * work buffer. The slash through the E and P stems is the same on every size. */
static inline void kepler_mark(uint16_t *fb, int y0, int letters)
{
    const char *name = "KEPLER";
    for (int i=0; i<letters && i<6; ++i) {
        char c = name[i];
        for (int y=0; y<36; ++y) {
            int x0 = 31 + 44*i + (35-y)/6;
            for (int x=0; x<34; ++x) {
                bool ink=x<7;
                if (c=='K') {
                    int d=y<18 ? 17-y : y-18;
                    ink |= (x >= 6+d && x < 16+d);
                } else if (c=='E') {
                    ink |= y<6 || y>=30 || (y>=15 && y<21 && x<28);
                    if (x<10 && y>=15 && y<21) ink=false;
                } else if (c=='L') {
                    ink |= y>=30;
                } else {
                    int cut = y<5 ? 5-y : y>16 ? y-16 : 0;
                    ink |= y<6 && x<34-cut;
                    ink |= y>=6 && y<16 && x>=27;
                    ink |= y>=16 && y<22 && x>=10 && x<34-cut;
                    if (c=='R' && y>=21 && x>=y-3 && x<y+5) ink=true;
                }
                if (!ink) continue;
                hud_fb_px(fb,x0+x+1,y0+y+2,0x12CBU);
                hud_fb_px(fb,x0+x,y0+y,y<17 ? 0xEFFFU : y<31 ? 0x87F8U : 0x37F3U);
            }
        }
    }
}

static inline void kepler_intro_frame(uint16_t *fb, unsigned stage)
{
    const uint16_t mint=0x47F6U, dim=0x126BU, ice=0xEFFFU;
    hud_fb_fill(fb,0,0,320,240,0x0023U);
    for (int y=8;y<240;y+=12)
        for (int x=10;x<320;x+=12) hud_fb_px(fb,x,y,0x10E6U);
    for (int i=0;i<4;i++) {
        int x=(i&1) ? 309 : 10, y=(i&2) ? 229 : 10;
        hud_fb_line(fb,x,y,x+((i&1)?-16:16),y,mint);
        hud_fb_line(fb,x,y,x,y+((i&2)?-12:12),mint);
    }
    hud_fb_text(fb,21,18,"EDGE CITY",1,mint);
    hud_fb_text(fb,228,18,"FIELD UNIT 07",1,mint);
    /* Inclined orbital trace, occluded behind the core. */
    for (int i=0;i<64;i++) {
        int x=0, y=0;
        /* Fold a quarter ellipse into the four quadrants. */
        int k=i&15, a=(i&16) ? 15-k : k;
        int u=15-a;
        x=32*(225-u*u)/225;
        y=10*(225-a*a)/225;
        if (i&32) x=-x;
        if ((i+16)&32) y=-y;
        y-=x/4;
        hud_fb_fill(fb,160+x,43+y,2,2,i<32 ? mint : 0x747FU);
    }
    for (int y=-7;y<=7;y++) {
        int a=y<0 ? -y : y;
        hud_fb_fill(fb,153+a,43+y,15-2*a,1,y<0 ? ice : mint);
    }
    for (int j=0;j<2;j++) {
        int x=25+192*j;
        hud_fb_fill(fb,x,43,78,1,dim);
        for (int k=0;k<5;k++) hud_fb_fill(fb,x+28+k*6,41,2,5,mint);
    }
    kepler_mark(fb,69,6);
    if (stage>=1U) {
        hud_fb_text(fb,89,120,"I REMEMBER WHAT YOU MISS",1,ice);
        hud_fb_fill(fb,31,123,47,1,dim);
        hud_fb_fill(fb,242,123,47,1,dim);
    }
    if (stage>=2U) {
        hud_fb_text(fb,131,151,"POWERED BY",1,0x9DDDU);
        hud_fb_text(fb,113,168,"INFINEON",2,ice);
        hud_fb_text(fb,113,192,"PSOC EDGE AI E84",1,mint);
    }
    for (unsigned i=0;i<3;i++) {
        hud_fb_fill(fb,112+33*(int)i,218,29,2,i<=stage ? mint : dim);
    }
}
#endif
