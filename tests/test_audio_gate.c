#include "../proj_cm55/kepler_audio_gate.h"
#include <stdio.h>
#include <assert.h>
int main(void) {
    kepler_gate_t g = {0};
    for (unsigned i=0;i<=250;i++) {
        assert(kepler_gate_step(&g,K_AUDIO_DRONE,10*i,15)==
               (i==100 ? K_AUDIO_DRONE : K_AUDIO_UNKNOWN));
    }
    for (unsigned i=0;i<=100;i++)
        assert(!kepler_gate_step(&g,K_AUDIO_AMBIENT,2510+10*i,15));
    assert(!kepler_gate_step(&g,K_AUDIO_DRONE,3520,15));
    assert(!kepler_gate_step(&g,K_AUDIO_DRONE,6000,15));
    for (unsigned i=1;i<=100;i++)
        assert(kepler_gate_step(&g,K_AUDIO_DRONE,6000+10*i,15)==
               (i==100 ? K_AUDIO_DRONE : K_AUDIO_UNKNOWN));
    g=(kepler_gate_t){0};
    unsigned ms, label;
    while (scanf("%u%u",&ms,&label)==2) {
        kepler_audio_t hit=kepler_gate_step(&g,(kepler_audio_t)label,ms,15);
        if (hit) printf("%u %u\n",ms,(unsigned)hit);
    }
    return 0;
}
