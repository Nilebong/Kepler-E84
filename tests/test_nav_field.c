#include "../proj_cm55/kepler_sensor_fusion.h"
#include "../proj_cm33_ns/kepler_home.h"
#include <assert.h>
#include <stdio.h>

int main(void)
{
    setvbuf(stdout, NULL, _IONBF, 0);
    for (int hz=20; hz<=100; hz+=10) {
        kepler_fusion_input_t in = {.az=1, .mag_y=22, .mag_z=-42, .dt_s=1.0f/hz, .imu_ok=true, .mag_ok=true};
        kepler_fusion_t k;
        kepler_fusion_reset(&k, &in);
        for (int j=0; j<6; ++j) {
            for (int i=0; i<2*hz; ++i) {
                /* From rest, a*t^2=0.5 m, equal braking, one second still. */
                in.ay = (i<hz/2 ? 2.0f : i<hz ? -2.0f : 0.0f)/KEPLER_FUSION_G_MPS2;
                kepler_fusion_step(&k,&in);
            }
            if (!j) printf("%d Hz: first %.3fm ",hz,k.py);
            assert(fabsf(k.py - 0.5f*(j+1)) < 0.05f*(j+1));
            assert(k.stationary && k.vy==0);
        }
        printf("six %.3fm path %.3fm\n",k.py,k.path_dist_m);
        assert(fabsf(k.path_dist_m-3.0f)<0.3f);
        in.mag_ok=false;
        in.gz=-90;
        float prev=k.path_dist_m;
        for (int i=0;i<hz;++i) kepler_fusion_step(&k,&in);
        assert(!k.home_pose_valid && k.path_dist_m==prev && fabsf(k.yaw_deg-90)<1);
        in.mag_ok=true; in.mag_x=-22; in.mag_y=0; in.gz=0;
        kepler_fusion_step(&k,&in);
        assert(k.home_pose_valid);
        in.dt_s=0.3f; in.ay=0.3f;
        kepler_fusion_step(&k,&in);
        assert(!k.home_pose_valid && k.path_dist_m==prev && k.vy==0);
        in.mag_ok=false;
        kepler_fusion_reset(&k,&in);
        assert(!k.home_pose_valid);
    }
    assert(kepler_pointer(1,10,350,true).servo_deg==110);
    assert(kepler_pointer(1,350,10,true).servo_deg==70);
    assert(kepler_pointer(1,180,0,true).state==HOME_TURN);
    assert(kepler_pointer(1,180,0,true).servo_deg==90);
    assert(kepler_pointer(1,2,0,true).servo_deg==90);
    assert(kepler_pointer(0.3f,0,0,true).state==HOME_NEAR);
    assert(kepler_pointer(1,0,0,false).state==HOME_INVALID);
    assert(kepler_pointer(1,NAN,0,true).state==HOME_INVALID);
    puts("NAV FIELD PROFILES PASS");
}
