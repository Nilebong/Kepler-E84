#include "../proj_cm33_ns/kepler_brief.h"
#include <assert.h>
#include <string.h>
int main(void)
{
    kepler_brief_t b={0};
    char msg[156];
    kepler_history(&b,msg);
    assert(strstr(msg,"No incidents"));
    assert(!kepler_record(&b,1,0,0));
    assert(kepler_record(&b,1,16,61));
    assert(!kepler_record(&b,7,16,92));
    const kepler_event_t *e=kepler_recent(&b,0);
    assert(e->peak==92 && e->hits==2 && e->first==1 && e->when==7);
    assert(kepler_record(&b,8,32,77));
    assert(kepler_record(&b,15,32,80));
    assert(b.total==3 && b.reports==4 && !kepler_recent(&b,3));
    kepler_recall(&b,16,0,msg);
    assert(strstr(msg,"running water 1 second ago"));
    kepler_recall(&b,67,2,msg);
    assert(strstr(msg,"drone-like sound 1 minute ago"));
    kepler_history(&b,msg);
    assert(strstr(msg,"3 incidents") && strstr(msg,"drone-like"));
    b.ack=true; b.ack_at=15;
    kepler_observe(&b,1,29,true); assert(b.ack && b.fresh_sample);
    kepler_observe(&b,2,30,true); assert(!b.ack);
    kepler_observe(&b,3,31,false); assert(!b.fresh_sample);
    for (unsigned i=0;i<200;i++) kepler_record(&b,50+i*10,2,99);
    assert(b.count==64 && b.total==203 && kepler_recent(&b,63)->first==1410);
    assert(kepler_recent(&b,0)->when==2040);
    kepler_record(&b,UINT32_MAX,4,60);
    kepler_recall(&b,2,0,msg);
    assert(strstr(msg,"radar motion 3 seconds ago"));
    puts("PASS incident memory, peak, duration, rollover, ack and recall");
}
