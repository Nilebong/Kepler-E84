#ifndef KEPLER_HOME_H
#define KEPLER_HOME_H
#include <math.h>
#include <stdint.h>
#include <stdbool.h>
typedef enum { HOME_INVALID, HOME_NEAR, HOME_TURN, HOME_POINT } home_state_t;
typedef struct {
    home_state_t state;
    float relative_deg;
    float servo_deg;
} home_result_t;

/* Caller supplies a coherent CM55 path snapshot. X east, Y north in cm,
 * yaw clockwise from north. valid requires fresh calibrated heading and
 * a path reset at home. No pulses should be sent unless state is HOME_POINT.
 * centre and travel must be measured with the actual linkage installed. */
static inline home_result_t kepler_home(const int16_t *x, const int16_t *y,
    unsigned count, unsigned head, float yaw, bool valid, float centre,
    float travel, bool reverse, unsigned near_cm)
{
    home_result_t r = { HOME_INVALID, 0, 0 };
    if (!valid || !x || !y || !count || count>64 || head>=64 ||
        !isfinite(yaw) || yaw<0 || yaw>=360 ||
        !(travel>0 && centre>=travel && centre+travel<=180)) return r;
    unsigned i = count<64 ? count-1 : (head+63)%64;
    if (x[i]>=32000 || x[i]<=-32000 || y[i]>=32000 || y[i]<=-32000) return r;
    float east=-(float)x[i], north=-(float)y[i];
    if (hypotf(east,north)<=near_cm) {
        r.state=HOME_NEAR;
        return r;
    }
    float a=atan2f(east,north)*57.2957795f - yaw;
    while (a < -180) a+=360;
    while (a >= 180) a-=360;
    r.relative_deg=a;
    if (fabsf(a)>travel) {
        r.state=HOME_TURN;
        return r;
    }
    r.state=HOME_POINT;
    r.servo_deg=centre+(reverse ? -a : a);
    return r;
}
#endif
