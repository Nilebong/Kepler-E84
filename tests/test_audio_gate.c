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

    /* Verify EMA + margin classifier rejects single-frame spikes and low-margin ambiguity */
    kepler_audio_ema_t eg = {0};
    const float p_amb[4]   = {0.02f, 0.03f, 0.93f, 0.02f};
    const float p_drone[4] = {0.03f, 0.92f, 0.03f, 0.02f};
    const float p_water[4] = {0.02f, 0.03f, 0.05f, 0.90f};
    const float p_ambig[4] = {0.00f, 0.50f, 0.45f, 0.05f};

    /* Single-frame spike amidst ambient */
    for (unsigned i = 0; i < 150; i++) {
        const float *p = (i == 50) ? p_drone : p_amb;
        assert(kepler_audio_ema_step(&eg, p, 10U * i, 15U) == K_AUDIO_UNKNOWN);
    }

    /* Low-margin ambiguous stream for 2s must not trigger */
    kepler_audio_ema_reset(&eg);
    for (unsigned i = 0; i < 200; i++) {
        assert(kepler_audio_ema_step(&eg, p_ambig, 10U * i, 15U) == K_AUDIO_UNKNOWN);
    }

    /* Sustained water triggers once within ~1.05s, latches, and rearms after >=1s ambient */
    kepler_audio_ema_reset(&eg);
    unsigned water_hits = 0U, hit_ms = 0U;
    for (unsigned i = 0; i < 200; i++) {
        kepler_audio_t h = kepler_audio_ema_step(&eg, p_water, 10U * i, 15U);
        if (h != K_AUDIO_UNKNOWN) {
            assert(h == K_AUDIO_WATER);
            water_hits++;
            hit_ms = 10U * i;
        }
    }
    assert(water_hits == 1U && hit_ms >= 1700U && hit_ms <= 1790U);

    for (unsigned i = 0; i < 400; i++) {
        assert(kepler_audio_ema_step(&eg, p_amb, 2000U + 10U * i, 15U) == K_AUDIO_UNKNOWN);
    }
    unsigned rearm_hits = 0U;
    for (unsigned i = 0; i < 200; i++) {
        kepler_audio_t h = kepler_audio_ema_step(&eg, p_water, 6000U + 10U * i, 15U);
        if (h == K_AUDIO_WATER) rearm_hits++;
    }
    assert(rearm_hits == 1U);

    g=(kepler_gate_t){0};
    unsigned ms, label;
    while (scanf("%u%u",&ms,&label)==2) {
        kepler_audio_t hit=kepler_gate_step(&g,(kepler_audio_t)label,ms,15);
        if (hit) printf("%u %u\n",ms,(unsigned)hit);
    }
    return 0;
}
