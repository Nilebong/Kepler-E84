#ifndef KEPLER_LIGHTS_H
#define KEPLER_LIGHTS_H
#include <stdint.h>
#include <stdbool.h>

/* The low six bits match the incident log. Climate and aggregate risk
 * are presentation-only codes and never enter the incident history. */
enum {
    KL_IMU=1, KL_FIELD=2, KL_RADAR=4, KL_SOUND=8, KL_DRONE=16, KL_WATER=32,
    KL_CLIMATE=64, KL_RISK=128
};

static inline uint32_t kl_rgb(unsigned r, unsigned g, unsigned b)
{
    return (r << 8) | (g << 12) | (b << 16);
}

static inline uint32_t kl_idle(unsigned theme, unsigned level)
{
    if (theme == 1U) return kl_rgb((level + 1U)/2U, 0, level); /* deep purple */
    if (theme == 2U) return kl_rgb(level, (level + 2U)/3U, 0);
    return kl_rgb(0, level, 0);
}

/* One 2.4 s cycle. Accent flashes use the discrete user LEDs in the gaps.
 * Simultaneous sources rotate each cycle, preserving their individual codes. */
static inline uint8_t kl_source(uint8_t flags, uint32_t cycle)
{
    unsigned count=0U;
    for (unsigned v=flags; v; v>>=1) count += v & 1U;
    if (!count) return KL_RISK;
    unsigned index=cycle%count;
    for (unsigned bit=1; bit<=128; bit<<=1)
        if ((flags & bit) && index-- == 0U) return (uint8_t)bit;
    return KL_RISK;
}

static inline uint32_t kl_warning(uint8_t src, unsigned ms)
{
    unsigned phase=ms % 2400U;
    bool first=phase<320U, second=phase>=560U && phase<880U;
    bool third=phase>=1120U && phase<1440U;
    switch (src) {
    case KL_RADAR: return (first || second) ? kl_rgb(8,0,0) : third ? 0x60U : 0;
    case KL_DRONE: return (first || second || third) ? kl_rgb(6,0,8) : 0;
    case KL_WATER: return phase<1100U ? kl_rgb(0,3,8) : phase<1640U ? 0x60U : 0;
    case KL_IMU: return first ? kl_rgb(8,3,0) : second ? 0x06U : 0;
    case KL_FIELD: return first ? kl_rgb(0,7,6) : second ? 0x60U : third ? 0x06U : 0;
    case KL_SOUND: return (first || third) ? kl_rgb(5,5,5) : 0;
    case KL_CLIMATE: return phase<1000U ? kl_rgb(6,6,0) : third ? 0x06U : 0;
    default: return first ? kl_rgb(8,0,0) : second ? kl_rgb(8,3,0) : 0;
    }
}

static inline uint8_t kl_flasks(uint8_t src)
{
    if (src == KL_RADAR || src == KL_DRONE) return BOARD_ALERT_LED_VIOLET;
    if (src == KL_WATER || src == KL_SOUND) return BOARD_ALERT_LED_BLUE;
    if (src == KL_FIELD) return BOARD_ALERT_LED_BLUE | BOARD_ALERT_LED_GREEN;
    return BOARD_ALERT_LED_GREEN;
}
#endif
