#include "../proj_cm33_ns/kepler_brief.h"
#include <assert.h>
#include <string.h>
int main(void) {
    kepler_brief_t b = {0};
    char msg[64];
#define CHECK(now,h,en,c,s,expected) do { \
    kepler_report(&b,msg,now,h,en,c,s,60); assert(!strcmp(msg,expected)); \
} while (0)
    CHECK(0,1,1,1,0,"No alerts since startup");
    CHECK(0,0,1,1,0,"Awaiting fresh sensor data");
    kepler_observe(&b,1,1,true);
    CHECK(1,0,1,1,59,"Below alert threshold");
    CHECK(1,0,1,1,60,"Alert threshold reached");
    CHECK(1,0,1,0,0,"Limited sensor coverage");
    kepler_observe(&b,1,3,true);
    CHECK(3,0,1,1,0,"Awaiting fresh sensor data");
    kepler_observe(&b,2,4,false);
    CHECK(4,0,0,1,0,"Monitoring off");
    for (unsigned i=0;i<18;i++) kepler_record(&b,i,8);
    assert(b.count==16 && b.next==2 && b.event[b.next].when==2);
    CHECK(20,1,0,1,0,"Loud sound, 3 seconds ago");
    kepler_record(&b,UINT32_MAX,4);
    CHECK(2,1,1,1,0,"Radar motion, 3 seconds ago");
    puts("KEPLER brief tests passed");
}
