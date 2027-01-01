#ifndef KEPLER_PANELS_H
#define KEPLER_PANELS_H
/* Included by hud_render.h after the framebuffer primitives. */
static inline void kt_button(uint16_t *fb,int x,int y,int w,int h,const char *text,
                             const hud_theme_t *t,bool active)
{
    hud_fb_chamfer(fb,x,y,w,h,3,active?t->primary:t->dim,active?t->primary:t->panel);
    hud_fb_text(fb,x+w/2-(int)strlen(text)*3,y+(h-7)/2,text,1,active?t->panel:t->text_hi);
}
static inline void kt_draw(uint16_t *fb,const hud_state_t *s,const hud_theme_t *t)
{
    static const char * const names[]={"01 / FUSION","02 / MOTION","03 / RADAR","04 / AUDIO","05 / OUTPUT"};
    unsigned page=s->tuning.page%5U;
    kt_button(fb,4,3,61,22,"< SET",t,false);
    kt_button(fb,69,3,35,22,"<",t,false);
    hud_fb_text(fb,117,11,names[page],1,t->text_hi);
    kt_button(fb,204,3,35,22,">",t,false);
    kt_button(fb,243,3,73,22,"WIFI HOME",t,false);
    for (unsigned row=0;row<5;++row) {
        unsigned i=page*5U+row;
        const kt_item_t *it=kt_items+i;
        int y=30+row*32;
        char b[18]={0};
        unsigned v=s->tuning.v[i];
        size_t p=0;
        if (i==KT_REVERSE) p=hud_str_append(b,sizeof(b),0,v?"YES":"NO");
        else if (i==KT_ACCEL || i==KT_TEMP || i==KT_PRESS || i==KT_NEAR || i==KT_FAR)
            p=hud_fmt_fixed_append(b,sizeof(b),0,v/(i==KT_ACCEL?100.0f:10.0f),i==KT_ACCEL?2:1);
        else p=hud_fmt_i32_append(b,sizeof(b),0,(int)(i==KT_GYRO?v*10U:v),1,' ');
        p=hud_str_append(b,sizeof(b),p," ");
        hud_str_append(b,sizeof(b),p,it->unit);
        hud_fb_fill(fb,5,y+1,3,25,v==it->initial?t->dim:t->warn);
        hud_fb_text(fb,14,y+10,it->name,1,t->text_hi);
        kt_button(fb,112,y,46,28,"-",t,false);
        hud_fb_text(fb,211-(int)strlen(b)*3,y+10,b,1,v==it->initial?t->primary:t->warn);
        kt_button(fb,268,y,46,28,"+",t,false);
    }
    hud_fb_text(fb,8,201,"SESSION ONLY",1,t->text_muted);
    kt_button(fb,134,192,91,26,"RESET PAGE",t,false);
    kt_button(fb,230,192,86,26,"DONE",t,true);
}

static inline void kh_draw(uint16_t *fb,const hud_state_t *s,const hud_theme_t *t)
{
    const kh_home_t *h=&s->radio;
    kt_button(fb,4,3,61,22,"< MAIN",t,false);
    hud_fb_text(fb,81,11,"WIFI / HOME SURVEY",1,t->text_hi);
    kt_button(fb,237,3,79,22,h->selected?"UNLINK":"REFRESH",t,false);
    if (!h->selected) {
        hud_fb_text(fb,8,35,"CHOOSE A STATIONARY ACCESS POINT",1,t->primary);
        for (int i=0;i<3;++i) {
            int y=53+44*i;
            hud_fb_chamfer(fb,5,y,310,39,4,t->dim,t->panel);
            const kh_ap_t *ap=s->picker+i;
            if (ap->name[0]) {
                char b[18];
                hud_fb_text(fb,14,y+8,ap->name,1,t->text_hi);
                size_t p=hud_str_append(b,sizeof(b),0,"ID ");
                p=hud_fmt_hex_append(b,sizeof(b),p,ap->mac[4],2);
                hud_fmt_hex_append(b,sizeof(b),p,ap->mac[5],2);
                hud_fb_text(fb,14,y+23,b,1,t->text_muted);
                p=hud_fmt_i32_append(b,sizeof(b),0,ap->dbm,1,' ');
                hud_str_append(b,sizeof(b),p," DBM");
                hud_fb_text(fb,205,y+15,b,1,t->primary);
                hud_fb_text(fb,294,y+15,">",1,t->text_hi);
            } else hud_fb_text(fb,14,y+15,"--",1,t->dim);
        }
        hud_fb_text(fb,8,199,!s->en_wifi?"ENABLE WIFI IN SET / SENS":!s->wifi_init_ok?"WAITING FOR WIFI":"SCAN ONLY / NO PASSWORD",1,t->accent);
        return;
    }
    hud_fb_text(fb,9,34,h->ap.name,1,t->text_hi);
    char b[32];
    if (h->seen) {
        size_t p=hud_fmt_i32_append(b,sizeof(b),0,h->dbm,1,' ');
        hud_str_append(b,sizeof(b),p," DBM");
        hud_fb_text(fb,245,34,b,1,t->primary);
    } else hud_fb_text(fb,242,34,"SEARCHING",1,t->warn);
    for (int k=0;k<4;++k) hud_fb_fill(fb,8+k*77,50,72,4,k<h->stage?t->primary:t->dim);
    if (h->stage==KH_GUIDE) {
        const char *dir=!s->radio_heading?"NO HEADING":s->warn_level?"ALERT HOLD":
            s->radio_turn < -8?"TURN LEFT":s->radio_turn > 8?"TURN RIGHT":"AHEAD";
        hud_fb_text(fb,160-(int)strlen(dir)*6,80,dir,2,t->text_hi);
        if (s->radio_heading && !s->warn_level) {
            int d=s->radio_turn;
            size_t p=hud_fmt_i32_append(b,sizeof(b),0,d<0?-d:d,1,' ');
            hud_str_append(b,sizeof(b),p," DEG / ESTIMATE");
            hud_fb_text(fb,160-(int)strlen(b)*3,110,b,1,t->primary);
        }
        hud_fb_text(fb,33,148,"SIGNAL GRADIENT / RECHECK AFTER MOVING",1,t->warn);
    } else {
        static const char * const label[]={"1 / MARK START","2 / FORWARD","3 / RIGHT","4 / RETURN"};
        static const char * const hint[]={"MARK THIS SPOT. FACE FORWARD.","MOVE 2 M FORWARD FROM START.","MOVE 2 M RIGHT OF START.","RETURN TO YOUR MARK."};
        static const char * const err[]={"","SIGNAL LOST / RETRY","FACE ORIGINAL HEADING","UNSTABLE / RETRY","WEAK GRADIENT / RETRY","SURVEY EXPIRED"};
        hud_fb_text(fb,12,69,label[h->stage],2,t->text_hi);
        hud_fb_text(fb,12,102,hint[h->stage],1,t->primary);
        hud_fb_text(fb,12,120,"KEEP SAME FACING. TAP SAMPLE AND HOLD.",1,t->accent);
        const char *msg=!s->radio_heading?"WAIT FOR COMPASS":h->error?err[h->error]:
            h->collecting?"HOLD STILL / SCANNING":"READY FOR SAMPLE";
        hud_fb_text(fb,12,149,msg,1,t->warn);
        for (int j=0;j<3;++j) hud_fb_fill(fb,246+20*j,145,16,12,j<h->n?t->primary:t->dim);
    }
    kt_button(fb,6,178,112,38,"RESTART",t,false);
    kt_button(fb,124,178,190,38,h->stage==KH_GUIDE?"FINISH":h->collecting?"SAMPLING...":"SAMPLE",t,true);
}
#endif
