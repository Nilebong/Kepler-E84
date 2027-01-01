#ifndef KEPLER_EXT_LOG_H
#define KEPLER_EXT_LOG_H

#include <stddef.h>
#include <stdint.h>

/*
 * ============================================================================
 * 1) Target Persistent NOR Flash Geometry (S25HS512T 64 MiB on SMIF0)
 *    Firmware (CM33_S/NS + CM55 + trailers): 0x60100000 .. 0x6087FFFF
 *    Free persistent region (48 MiB = 192 x 256 KiB sectors):
 *      - 60% Sensor Data:    0x61000000 .. 0x62CBFFFF (115 sectors = 28.75 MiB)
 *      - SET 1 WARN:         0x62CC0000 .. 0x634BFFFF ( 32 sectors =  8.00 MiB)
 *      - SET 2 VOICE:        0x634C0000 .. 0x63ABFFFF ( 24 sectors =  6.00 MiB)
 *      - SET 3 SYS/META:     0x63AC0000 .. 0x63FBFFFF ( 20 sectors =  5.00 MiB)
 *      - Superblock Header:  0x63FC0000 .. 0x63FFFFFF (  1 sector  =  0.25 MiB)
 *
 * NOTE: SMIF0 executes XIP code for both CM33_NS and CM55. Direct non-RAM
 * writes/erases stall XIP fetches. Pending dual-core XIP-safe .cy_ramfunc
 * commit sequence (see agent_sync.txt [26]), active live staging runs in the
 * 8 MiB external HyperRAM partition below with identical 60/40 typed sets.
 * ============================================================================
 */
#define KLOG_NOR_TOTAL_BYTES     (0x04000000UL) /* 64 MiB S25HS512T */
#define KLOG_NOR_SECTOR_BYTES    (0x00040000UL) /* 256 KiB uniform sector */
#define KLOG_NOR_PAGE_BYTES      (0x00000100UL) /* 256 B page program */
#define KLOG_NOR_FREE_BASE       (0x61000000UL) /* 48 MiB safe region above m55_trailer */
#define KLOG_NOR_FREE_BYTES      (0x03000000UL)
#define KLOG_NOR_SENS_BASE       (0x61000000UL) /* 115 sectors */
#define KLOG_NOR_WARN_BASE       (0x62CC0000UL) /*  32 sectors */
#define KLOG_NOR_VOICE_BASE      (0x634C0000UL) /*  24 sectors */
#define KLOG_NOR_SYS_BASE        (0x63AC0000UL) /*  20 sectors */
#define KLOG_NOR_SUPER_BASE      (0x63FC0000UL) /*   1 sector  */

/*
 * ============================================================================
 * 2) Active External Serial Memory Staging (S70KS1283 HyperRAM @ 0x64800000, 8 MiB)
 *    60% Sensor Data ring:     0x64800000 .. 0x64CCCCBF (78,643 x 64 B = 60.00%)
 *    40% Isolated Typed Sets:
 *      - SET 1 WARN  (20%):    0x64CCD000 .. 0x64E66FFF (26,200 x 64 B)
 *      - SET 2 VOICE (12%):    0x64E67000 .. 0x64F5AC00 (15,600 x 64 B)
 *      - SET 3 SYS    (8%):    0x64F5B000 .. 0x64FFFF00 (10,540 x 64 B)
 *    Shared Index Header:      0x64FFFFC0 .. 0x64FFFFFF (64 B)
 * ============================================================================
 */
#define KLOG_BASE_ADDR           (0x64800000UL)
#define KLOG_TOTAL_BYTES         (0x00800000UL) /* 8 MiB */
#define KLOG_END_ADDR            (KLOG_BASE_ADDR + KLOG_TOTAL_BYTES)

#define KLOG_SENS_BASE_ADDR      (KLOG_BASE_ADDR)
#define KLOG_SENS_MAX_RECS       (78643U) /* 60.00% */

#define KLOG_WARN_BASE_ADDR      (0x64CCD000UL)
#define KLOG_WARN_MAX_RECS       (26200U) /* 20.00% — warnings & anomalies */

#define KLOG_VOICE_BASE_ADDR     (0x64E67000UL)
#define KLOG_VOICE_MAX_RECS      (15600U) /* 11.90% — wake words & commands */

#define KLOG_SYS_BASE_ADDR       (0x64F5B000UL)
#define KLOG_SYS_MAX_RECS        (10540U) /*  8.04% — boot, rollover, sensor status */

#define KLOG_HDR_ADDR            (0x64FFFFC0UL)
#define KLOG_MAGIC               (0x4B4C4732UL) /* "KLG2" (v2: 4 isolated sets) */

/* Event types */
#define KLOG_TYPE_ANOM           (1U)
#define KLOG_TYPE_VA_WW          (2U)
#define KLOG_TYPE_VA_CMD         (3U)
#define KLOG_TYPE_BOOT           (4U)
#define KLOG_TYPE_SYS            (5U)

/* Set selectors for UI & Report queries */
#define KLOG_SET_WARN            (0U)
#define KLOG_SET_VOICE           (1U)
#define KLOG_SET_SYS             (2U)
#define KLOG_SET_SENS            (3U)

typedef struct {
    uint32_t seq;
    float    ax, ay, az;
    float    gx, gy, gz;
    float    mag_x, mag_y, mag_z;
    float    temp_c, press_hpa, radar_motion; /* Linear motion-qualified SNR ratio, not m/s. */
    float    mic_l, mic_r;
    uint8_t  anom_score, anom_flags, ml_class, ml_conf_pct;
} klog_sens_rec_t; /* 64 bytes */

typedef struct {
    uint32_t seq;
    uint32_t uptime_ms;
    uint8_t  type;        /* KLOG_TYPE_* */
    uint8_t  flags;       /* detector mask (0x01..0x20) or subcode */
    uint8_t  score;       /* 0..100 */
    uint8_t  ml_class;    /* 0=UNL, 1=DRONE, 2=SAFE, 3=WATER */
    uint16_t hits;        /* e.g. 3s detection count */
    uint8_t  ml_conf_pct; /* 0..100 */
    uint8_t  rsv;
    int32_t  val0;
    int32_t  val1;
    char     text[40];
} klog_evt_rec_t; /* 64 bytes */

typedef struct {
    uint32_t magic;
    uint32_t sens_head,  sens_count,  sens_seq,  sens_prunes;
    uint32_t warn_head,  warn_count,  warn_seq,  warn_prunes;
    uint32_t voice_head, voice_count, voice_seq, voice_prunes;
    uint32_t sys_head,   sys_count,   sys_seq;
} klog_hdr_t; /* 64 bytes */

_Static_assert(sizeof(klog_sens_rec_t) == 64U, "Sensor log record must be 64 B");
_Static_assert(sizeof(klog_evt_rec_t)  == 64U, "Event log record must be 64 B");
_Static_assert(sizeof(klog_hdr_t)      == 64U, "Log header must be 64 B");
_Static_assert((KLOG_SENS_BASE_ADDR  + (uint32_t)KLOG_SENS_MAX_RECS  * 64UL) <= KLOG_WARN_BASE_ADDR,  "SENS overlaps WARN");
_Static_assert((KLOG_WARN_BASE_ADDR  + (uint32_t)KLOG_WARN_MAX_RECS  * 64UL) <= KLOG_VOICE_BASE_ADDR, "WARN overlaps VOICE");
_Static_assert((KLOG_VOICE_BASE_ADDR + (uint32_t)KLOG_VOICE_MAX_RECS * 64UL) <= KLOG_SYS_BASE_ADDR,   "VOICE overlaps SYS");
_Static_assert((KLOG_SYS_BASE_ADDR   + (uint32_t)KLOG_SYS_MAX_RECS   * 64UL) <= KLOG_HDR_ADDR,        "SYS overlaps HDR");
_Static_assert((KLOG_HDR_ADDR + 64UL) <= KLOG_END_ADDR, "HDR exceeds 8 MiB window");
_Static_assert((KLOG_NOR_SUPER_BASE + KLOG_NOR_SECTOR_BYTES) <= (KLOG_NOR_FREE_BASE + KLOG_NOR_FREE_BYTES),
               "NOR superblock exceeds 48 MiB free S25HS512T region");

#define KLOG_HDR    ((volatile klog_hdr_t *)KLOG_HDR_ADDR)
#define KLOG_SENS   ((volatile klog_sens_rec_t *)KLOG_SENS_BASE_ADDR)
#define KLOG_WARN   ((volatile klog_evt_rec_t *)KLOG_WARN_BASE_ADDR)
#define KLOG_VOICE  ((volatile klog_evt_rec_t *)KLOG_VOICE_BASE_ADDR)
#define KLOG_SYS    ((volatile klog_evt_rec_t *)KLOG_SYS_BASE_ADDR)

static inline void klog_dcache_clean(const volatile void *addr, uint32_t bytes)
{
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    uintptr_t start = (uintptr_t)addr & ~((uintptr_t)31U);
    uintptr_t end   = ((uintptr_t)addr + bytes + 31U) & ~((uintptr_t)31U);
    SCB_CleanDCache_by_Addr((void *)start, (int32_t)(end - start));
#else
    (void)addr; (void)bytes;
#endif
}

static inline void klog_dcache_inval(volatile void *addr, uint32_t bytes)
{
#if defined(__DCACHE_PRESENT) && (__DCACHE_PRESENT == 1U)
    uintptr_t start = (uintptr_t)addr & ~((uintptr_t)31U);
    uintptr_t end   = ((uintptr_t)addr + bytes + 31U) & ~((uintptr_t)31U);
    SCB_InvalidateDCache_by_Addr((void *)start, (int32_t)(end - start));
#else
    (void)addr; (void)bytes;
#endif
}

#endif /* KEPLER_EXT_LOG_H */
