#ifndef KEPLER_VOICE_STREAM_H
#define KEPLER_VOICE_STREAM_H
#include <stdbool.h>
#include <stdint.h>

typedef enum { VOICE_WAIT, VOICE_FRAME, VOICE_FLUSH, VOICE_RESUME, VOICE_OVERRUN } voice_step_t;

/* Producer and consumer use monotonic sample counters, including across wrap.
 * Never splice stale frames into a fresh wake phrase after playback or a gap. */
static inline voice_step_t voice_step(uint32_t wr, uint32_t rd, uint32_t capacity,
                                      bool blocked, bool *paused)
{
    if (blocked) {
        *paused = true;
        return VOICE_FLUSH;
    }
    if (*paused) {
        *paused = false;
        return VOICE_RESUME;
    }
    uint32_t pending = wr - rd;
    if (pending > capacity) return VOICE_OVERRUN;
    return pending >= 160U ? VOICE_FRAME : VOICE_WAIT;
}
#endif
