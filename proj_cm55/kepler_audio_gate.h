#ifndef KEPLER_AUDIO_GATE_H
#define KEPLER_AUDIO_GATE_H
#include <stdint.h>
#include <stdbool.h>

/* Map the exported labels explicitly. These are not model output indices.
 * Feed PCM window start times, not wall time spent processing a batch. */
typedef enum {
    K_AUDIO_UNKNOWN, K_AUDIO_AMBIENT, K_AUDIO_DRONE, K_AUDIO_WATER
} kepler_audio_t;
typedef struct {
    kepler_audio_t candidate, latched;
    uint32_t start_ms, last_ms;
} kepler_gate_t;

/* Zero-init per session. Return one event per confirmed class change.
 * A full second of ambient audio rearms the same class after a warning. */
static inline kepler_audio_t kepler_gate_step(kepler_gate_t *g, kepler_audio_t label,
                                              uint32_t ms, uint32_t max_gap_ms)
{
    if (label != g->candidate || ms - g->last_ms > max_gap_ms) {
        g->candidate = label;
        g->start_ms = ms;
    }
    g->last_ms = ms;
    if (label == K_AUDIO_UNKNOWN || ms - g->start_ms < 1000U) return K_AUDIO_UNKNOWN;
    if (label == K_AUDIO_AMBIENT) {
        g->latched = K_AUDIO_UNKNOWN;
    } else if (g->latched != label) {
        g->latched = label;
        return label;
    }
    return K_AUDIO_UNKNOWN;
}
#endif
