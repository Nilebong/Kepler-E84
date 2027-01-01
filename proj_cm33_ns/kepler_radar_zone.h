#ifndef KEPLER_RADAR_ZONE_H
#define KEPLER_RADAR_ZONE_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint32_t last_frame, last_alert;
    uint8_t hits, misses;
    bool latched, alerted;
} kepler_zone_t;

/* Called once per P2 radar frame (~100 ms), never per HUD redraw.
 * Use all tracked returns. Near objects may be stronger than an in-zone one. */
static inline bool kepler_zone_tuned(kepler_zone_t *z, uint32_t ms, unsigned count,
                                      const float *metres, const float *snr_db,
                                      float inner, float outer, float snr, unsigned hits,
                                      uint32_t cooldown_ms)
{
    if (ms - z->last_frame > 500U) {
        z->hits = 0U;
        z->misses = 0U;
    }
    z->last_frame = ms;
    bool present = false;
    for (unsigned i = 0; i < count; ++i) {
        if (metres[i] >= inner && metres[i] <= outer && snr_db[i] >= snr) {
            present = true;
            break;
        }
    }
    if (!present) {
        z->hits = 0U;
        if (z->misses < 25U) ++z->misses;
        if (z->misses >= 25U) z->latched = false;
        return false;
    }
    z->misses = 0U;
    if (z->hits < hits) ++z->hits;
    if (z->hits < hits || z->latched) return false;
    z->latched = true;
    /* A return inside cooldown stays quiet for the whole encounter. */
    if (z->alerted && ms - z->last_alert < cooldown_ms) return false;
    z->alerted = true;
    z->last_alert = ms;
    return true;
}
static inline bool kepler_zone_update(kepler_zone_t *z, uint32_t ms, unsigned count,
                                      const float *metres, const float *snr_db)
{
    return kepler_zone_tuned(z,ms,count,metres,snr_db,3.0f,4.0f,9.0f,3U,12000U);
}
#endif
