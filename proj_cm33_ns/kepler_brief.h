#ifndef KEPLER_BRIEF_H
#define KEPLER_BRIEF_H
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>

#define KEPLER_EVENTS 16U
typedef struct {
    uint32_t when;
    uint8_t flags;
} kepler_event_t;

typedef struct {
    kepler_event_t event[KEPLER_EVENTS];
    unsigned next, count;
    uint32_t last_read, last_update;
    bool fresh_sample;
} kepler_brief_t;

static inline void kepler_observe(kepler_brief_t *b, uint32_t read_idx,
                                  uint32_t now, bool enabled)
{
    if (!enabled) b->fresh_sample = false;
    else if (read_idx != b->last_read) {
        b->last_update = now;
        b->fresh_sample = true;
    }
    b->last_read = read_idx;
}

static inline void kepler_record(kepler_brief_t *b, uint32_t now, uint8_t flags)
{
    b->event[b->next] = (kepler_event_t){now, flags};
    b->next = (b->next + 1U) % KEPLER_EVENTS;
    if (b->count < KEPLER_EVENTS) ++b->count;
}

static inline const char *kepler_label(uint8_t flags)
{
    if (flags & 2U) return "Magnetic spike";
    if (flags & 1U) return "Sudden motion";
    if (flags & 4U) return "Radar motion";
    if (flags & 8U) return "Loud sound";
    return "Unclassified alert";
}

static inline void kepler_report(const kepler_brief_t *b, char out[64],
                                 uint32_t now, bool history, bool enabled,
                                 bool coverage, uint8_t score, uint8_t threshold)
{
    if (history && b->count) {
        kepler_event_t e = b->event[(b->next + KEPLER_EVENTS - 1U) % KEPLER_EVENTS];
        snprintf(out, 64, "%s, %lu seconds ago", kepler_label(e.flags),
                 (unsigned long)(now - e.when));
        return;
    }
    const char *msg;
    if (history) msg = "No alerts since startup";
    else if (!enabled) msg = "Monitoring off";
    else if (!b->fresh_sample || now - b->last_update >= 2U) msg = "Awaiting fresh sensor data";
    else if (score >= threshold) msg = "Alert threshold reached";
    else if (!coverage) msg = "Limited sensor coverage";
    else msg = "Below alert threshold";
    snprintf(out, 64, "%s", msg);
}
#endif
