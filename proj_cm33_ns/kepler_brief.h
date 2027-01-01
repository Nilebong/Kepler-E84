#ifndef KEPLER_BRIEF_H
#define KEPLER_BRIEF_H
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>

#define KEPLER_EVENTS 64U
typedef struct {
    uint32_t first, when;
    uint16_t hits;
    uint8_t flags, peak;
} kepler_event_t;

typedef struct {
    kepler_event_t event[KEPLER_EVENTS];
    uint32_t next, count, total, reports, lost;
    uint32_t last_read, last_update, ack_at;
    bool fresh_sample, ack;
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
    if (now - b->ack_at >= 15U) b->ack = false;
}

static inline const kepler_event_t *kepler_recent(const kepler_brief_t *b, unsigned age)
{
    if (age >= b->count) return NULL;
    return &b->event[(b->next + KEPLER_EVENTS - 1U - age) % KEPLER_EVENTS];
}

/* One incident per uninterrupted run of identical flags. Preserve the first
 * timestamp and highest score while the detector repeats an alert. */
static inline bool kepler_record(kepler_brief_t *b, uint32_t now, uint8_t flags, uint8_t score)
{
    if (!flags) return false;
    ++b->reports;
    kepler_event_t *e = &b->event[(b->next + KEPLER_EVENTS - 1U) % KEPLER_EVENTS];
    if (b->count && e->flags == flags && now - e->when <= 6U) {
        e->when = now;
        if (score > e->peak) e->peak = score;
        if (e->hits < UINT16_MAX) ++e->hits;
        return false;
    }
    b->event[b->next] = (kepler_event_t){now,now,1U,flags,score};
    b->next = (b->next + 1U) % KEPLER_EVENTS;
    if (b->count < KEPLER_EVENTS) ++b->count;
    ++b->total;
    b->ack = false;
    return true;
}

static inline const char *kepler_label(unsigned flags)
{
    if (flags & 32U) return "running water";
    if (flags & 16U) return "drone-like sound";
    if (flags & 2U) return "magnetic interference";
    if (flags & 1U) return "sudden motion";
    if (flags & 4U) return "radar motion";
    if (flags & 8U) return "loud sound";
    return "unknown signal";
}
static inline const char *kepler_tag(unsigned flags)
{
    if (flags & 32U) return "WATER AUDIO";
    if (flags & 16U) return "DRONE AUDIO";
    if (flags & 2U) return "MAG SPIKE";
    if (flags & 1U) return "IMPACT";
    if (flags & 4U) return "RADAR MOTION";
    if (flags & 8U) return "LOUD AUDIO";
    return "UNCLASSIFIED";
}
static inline void kepler_age(char out[28], uint32_t seconds)
{
    unsigned long value = seconds;
    const char *unit = "second";
    if (seconds >= 3600U) { value /= 3600U; unit = "hour"; }
    else if (seconds >= 60U) { value /= 60U; unit = "minute"; }
    if (seconds == 0U) snprintf(out,28,"just now");
    else snprintf(out,28,"%lu %s%s ago",value,unit,value==1U ? "" : "s");
}
static inline void kepler_recall(const kepler_brief_t *b, uint32_t now, unsigned rank, char out[156])
{
    const kepler_event_t *e = kepler_recent(b,rank);
    if (!e) { snprintf(out,156,"Containment brief. No incidents recorded."); return; }
    char age[28];
    kepler_age(age, now - e->when);
    snprintf(out,156,"Containment log entry %lu. Detected %s %s. %u detection%s. Peak risk %u out of one hundred.",
        (unsigned long)(b->total-rank),kepler_label(e->flags),age,(unsigned)e->hits,
        e->hits==1U ? "" : "s",(unsigned)e->peak);
}
static inline void kepler_history(const kepler_brief_t *b, char out[156])
{
    if (!b->count) { kepler_recall(b,0,0,out); return; }
    int n=snprintf(out,156,"Containment log. %lu incident%s. Latest first. ",
        (unsigned long)b->total,b->total==1U ? "" : "s");
    for (unsigned i=0; i<b->count && i<3U && n>0 && n<156; ++i)
        n+=snprintf(out+n,156U-(unsigned)n,"%s. ",kepler_label(kepler_recent(b,i)->flags));
}
#endif
