#include "../proj_cm33_ns/kepler_home.h"
#include <assert.h>
#include <stdio.h>
int main(void) {
    int16_t x[64]={0}, y[64]={0};
#define H(n,h,yaw,rev) kepler_home(x,y,n,h,yaw,true,90,80,rev,30)
    assert(H(0,0,0,0).state==HOME_INVALID);
    assert(H(1,0,0,0).state==HOME_NEAR);
    y[1]=-100;
    assert(H(2,0,0,0).servo_deg==90);
    assert(H(2,0,350,0).servo_deg==100);
    assert(H(2,0,350,1).servo_deg==80);
    assert(H(2,0,180,0).state==HOME_TURN);
    assert(H(2,0,NAN,0).state==HOME_INVALID);
    x[63]=-100;
    assert(fabsf(H(64,0,90,0).servo_deg-90)<0.01f);
    x[6]=100;
    assert(fabsf(H(64,7,270,0).servo_deg-90)<0.01f);
    x[6]=32000;
    assert(H(64,7,270,0).state==HOME_INVALID);

    /* Containment servo linkage check: centre=90, travel=60 -> [30..150] deg */
    x[2]=0; y[2]=-200;
    home_result_t hr = kepler_home(x,y,3,0,30.0f,true,90.0f,60.0f,false,30U);
    assert(hr.state==HOME_POINT && fabsf(hr.servo_deg-60.0f)<0.05f);
    assert(kepler_home(x,y,3,0,30.0f,false,90.0f,60.0f,false,30U).state==HOME_INVALID);
    puts("Home tests passed");
}
