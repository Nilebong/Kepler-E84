#define KEPLER_FUNCTIONAL_ONLY
#define main radar_original_cases
#include "test_radar_dsp.c"
#undef main
#include "../proj_cm55/kepler_sensor_fusion.h"
#include "../proj_cm33_ns/kepler_mag_cal.h"

int main(void)
{
    setvbuf(stdout,NULL,_IONBF,0);
    rdr_dsp_work_t w;
    uint16_t raw[2048];
    rdr_dsp_result_t r;
    float max_v=0,max_d=0;
    int missing=0;
    const float velocities[]={0.25f,0.50f,1,1.5f,2,3,-0.6f};
    const float distances[]={0.5f,0.75f,1.0f,1.2f,2.7f,3.5f,4.8f};
    for (int t=0;t<7;t++) {
        float v=velocities[t];
        for (int d=0;d<7;d++) {
            float m=distances[d];
            rdr_dsp_init(&w);
            for (int frame=0;frame<10;frame++) {
                for(int i=0;i<2048;i++) {
                    double beat = 2.0*m*459804000.0/299792458.0;
                    double doppler = 2*v*61250002000.0/299792458.0;
                    double phase = beat*(i%128)/128 + doppler*(i/128)*0.00006945;
                    int noise = ((i*313 + frame*7 + i/71)%13)-6;
                    raw[i]=(uint16_t)(2048+noise+300*cos(6.283185307*phase+frame*0.4)
                                      +350*cos(6.283185307*4*(i%128)/128.0));
                }
                rdr_dsp_process(raw,&w,&r);
            }
            if(!r.active){ ++missing; continue; }
            if(t==2 || d==4) printf("m %.2f -> %.3f, speed %.2f -> %.3f\n",m,r.range_m[0],v,r.speed_mps[0]);
            max_v=fmaxf(max_v,fabsf(r.speed_mps[0]-fabsf(v)));
            max_d=fmaxf(max_d,fabsf(r.range_m[0]-m));
        }
    }
    printf("49 cases missing %d, worst m %.3f, m/s %.3f\n",missing,max_d,max_v);
    kepler_fusion_t k;
    kepler_fusion_input_t in={.imu_ok=true,.mag_ok=true,.mag_y=32,.mag_z=-22,.az=1,.dt_s=0.04f};
    kepler_fusion_reset(&k,&in);
    /* 0.2s acceleration, 0.6s coast, 0.2s braking, 1s still. */
    for(int i=0;i<50;i++) {
        in.ay=(i<5?3.125f:i>=20 && i<25?-3.125f:0)/9.80665f;
        kepler_fusion_step(&k,&in);
    }
    printf("0.50 m coast: north %.3f m, path %.3f m\n",k.py,k.path_dist_m);
    assert(fabsf(k.py-.5f)<.03f && fabsf(k.path_dist_m-.5f)<.03f);
    for(int i=0;i<50;i++) {
        in.ay=(i<5?-3.125f:i>=20 && i<25?3.125f:0)/9.80665f;
        kepler_fusion_step(&k,&in);
    }
    printf("return: home %.3fm, trip %.3fm\n",k.home_dist_m,k.path_dist_m);
    assert(k.home_dist_m<0.02f && fabsf(k.path_dist_m-1)<0.04f);
    float total=k.path_dist_m;
    for(int i=0;i<1500;i++) {
        in.gx=-.4f; in.gz=.1f;
        in.ax=.005f*sinf(i*.33f);
        in.ay=.003f*cosf(i*.45f);
        kepler_fusion_step(&k,&in);
    }
    assert(k.path_dist_m==total);
    k_magcal_t c={0};
    km_start(&c);
    for(int i=0;i<360;i++) {
        float a=i*0.017453293f;
        assert(!km_feed(&c,10+30*sinf(a),-5+28*cosf(a),-20,50,0.02f,true));
    }
    for(int i=0;i<30;i++) km_feed(&c,10,23,-20,0,.02f,true);
    assert(c.calibrated && fabsf(c.bx-10)<.1f && fabsf(c.by+5)<.1f);
    km_start(&c);
    assert(km_feed(&c,10,15,-20,0,.02f,false)==-1 && c.calibrated && c.bx==10);
    puts("60s stillness and compass sweep passed");
    assert(!missing && max_v<0.10f && max_d<0.08f);
    return 0;
}
