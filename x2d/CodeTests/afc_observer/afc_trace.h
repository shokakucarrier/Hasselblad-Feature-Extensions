/* X2D 4.2.0: Rev 27 2-Second Micro Frame-by-Frame AF-C Blackbox Ring Buffer.
 *
 * Captures the most recent 128 frames (~2.13s @ 60Hz) in ~5 KB static RAM with zero heap
 * allocation and zero hot-path I/O. Exported asynchronously to /tmp/x2d-afc-trace.csv by
 * the low-priority startup thread when an AF-C session ends.
 *
 * Pure freestanding C11 (zero stdio/libm dependency for -nostdlib libx2d_afc_phase.so). */
#ifndef X2D_AFC_TRACE_H
#define X2D_AFC_TRACE_H

#include <stdint.h>
#include <stddef.h>

#define X2D_AFC_TRACE_CAP 128u

enum X2dAfcTraceEvent {
    X2D_TRC_EV_TICK        = 0,
    X2D_TRC_EV_PROMO       = 1,
    X2D_TRC_EV_RETARGET    = 2,
    X2D_TRC_EV_SILENT_HOLD = 3,
    X2D_TRC_EV_BG_SUPPRESS = 4,
    X2D_TRC_EV_CDAF_FB     = 5,
    X2D_TRC_EV_LAG_GUARD   = 6,
    X2D_TRC_EV_OOR_JUMP    = 7
};

#define X2D_TRC_FLG_PERIODIC     (1u << 0)
#define X2D_TRC_FLG_MULTI_DEPTH  (1u << 1)
#define X2D_TRC_FLG_HAF_IDLE     (1u << 2)
#define X2D_TRC_FLG_Z_PURSUIT    (1u << 3)
#define X2D_TRC_FLG_BUS_ROI      (1u << 4)
#define X2D_TRC_FLG_ROI_BREATH   (1u << 5)
#define X2D_TRC_FLG_CDAF_RESCUE  (1u << 6)
#define X2D_TRC_FLG_TRUE_Z_MOT   (1u << 7)

struct AfcTraceEntry {
    uint64_t ts_us;
    int32_t  lens_pos;
    int32_t  defocus;
    int32_t  fdelta_centi;
    int32_t  raw_conf;
    int32_t  target_pos;
    int16_t  roi_x;        /* 0..10000 (-1 if unavailable) */
    int16_t  roi_y;        /* 0..10000 (-1 if unavailable) */
    uint8_t  rlt;
    uint8_t  af_state;
    uint8_t  pan;
    uint8_t  flags;
    uint8_t  event;        /* enum X2dAfcTraceEvent */
    uint8_t  pad[3];
};

struct AfcTraceRing {
    struct AfcTraceEntry entries[X2D_AFC_TRACE_CAP];
    uint32_t write_idx;    /* Monotonic frame count written (wraps mod 128) */
    uint32_t dirty;        /* 1 when new session frames exist pending CSV dump */
    uint64_t last_ts_us;   /* Timestamp of latest recorded frame */
    uint32_t dumps_written;/* Total CSV dumps completed */
};

static inline void afc_trace_push(struct AfcTraceRing *r, const struct AfcTraceEntry *e) {
    if (!r || !e) return;
    uint32_t idx = __atomic_load_n(&r->write_idx, __ATOMIC_RELAXED);
    r->entries[idx & (X2D_AFC_TRACE_CAP - 1u)] = *e;
    __atomic_store_n(&r->write_idx, idx + 1u, __ATOMIC_RELEASE);
    __atomic_store_n(&r->last_ts_us, e->ts_us, __ATOMIC_RELEASE);
    __atomic_store_n(&r->dirty, 1u, __ATOMIC_RELEASE);
}

static inline void afc_trace_annotate_latest(struct AfcTraceRing *r, uint64_t now_us,
                                             int32_t target_pos, uint8_t event) {
    if (!r) return;
    uint32_t widx = __atomic_load_n(&r->write_idx, __ATOMIC_ACQUIRE);
    if (widx == 0u) return;
    struct AfcTraceEntry *e = &r->entries[(widx - 1u) & (X2D_AFC_TRACE_CAP - 1u)];
    if (now_us >= e->ts_us && (now_us - e->ts_us) <= 25000ULL) {
        e->target_pos = target_pos;
        if (event != X2D_TRC_EV_TICK) {
            e->event = event;
        }
    }
}

static inline const char *afc_trace_event_name(uint8_t ev) {
    switch (ev) {
        case X2D_TRC_EV_PROMO:       return "PROMO";
        case X2D_TRC_EV_RETARGET:    return "RETARGET";
        case X2D_TRC_EV_SILENT_HOLD: return "HOLD";
        case X2D_TRC_EV_BG_SUPPRESS: return "BG_SUPP";
        case X2D_TRC_EV_CDAF_FB:     return "CDAF_FB";
        case X2D_TRC_EV_LAG_GUARD:   return "LAG_GRD";
        case X2D_TRC_EV_OOR_JUMP:    return "OOR_JMP";
        default:                     return "TICK";
    }
}

static inline size_t x2d_trc_append_str(char *buf, size_t cap, size_t pos, const char *s) {
    while (*s && pos + 1u < cap) {
        buf[pos++] = *s++;
    }
    return pos;
}

static inline size_t x2d_trc_append_char(char *buf, size_t cap, size_t pos, char c) {
    if (pos + 1u < cap) buf[pos++] = c;
    return pos;
}

static inline size_t x2d_trc_append_u64(char *buf, size_t cap, size_t pos, uint64_t v) {
    char tmp[24];
    size_t n = 0;
    do {
        tmp[n++] = (char)('0' + (v % 10ULL));
        v /= 10ULL;
    } while (v > 0ULL && n < sizeof(tmp));
    while (n > 0 && pos + 1u < cap) {
        buf[pos++] = tmp[--n];
    }
    return pos;
}

static inline size_t x2d_trc_append_i32(char *buf, size_t cap, size_t pos, int32_t v) {
    uint64_t u;
    if (v < 0) {
        pos = x2d_trc_append_char(buf, cap, pos, '-');
        u = (uint64_t)(-(int64_t)v);
    } else {
        u = (uint64_t)v;
    }
    return x2d_trc_append_u64(buf, cap, pos, u);
}

/* Format chronological CSV (oldest -> newest) into caller-provided buffer.
 * Returns number of bytes written (excluding NUL terminator). */
static inline size_t afc_trace_format_csv(const struct AfcTraceRing *r, char *buf, size_t cap) {
    if (!r || !buf || cap < 128u) return 0u;
    uint32_t end_idx = __atomic_load_n(&r->write_idx, __ATOMIC_ACQUIRE);
    if (end_idx == 0u) return 0u;
    uint32_t count = end_idx < X2D_AFC_TRACE_CAP ? end_idx : X2D_AFC_TRACE_CAP;
    uint32_t start_idx = end_idx - count;

    size_t pos = 0u;
    pos = x2d_trc_append_str(buf, cap, pos,
        "ts_ms,lens_pos,defocus,fdelta_c,raw_conf,rlt,af_state,target_pos,pan,flags,roi_x,roi_y,event\n");

    for (uint32_t i = 0u; i < count; ++i) {
        if (pos + 96u >= cap) break;
        struct AfcTraceEntry e = r->entries[(start_idx + i) & (X2D_AFC_TRACE_CAP - 1u)];
        pos = x2d_trc_append_u64(buf, cap, pos, e.ts_us / 1000ULL);
        pos = x2d_trc_append_char(buf, cap, pos, ',');
        pos = x2d_trc_append_i32(buf, cap, pos, e.lens_pos);
        pos = x2d_trc_append_char(buf, cap, pos, ',');
        pos = x2d_trc_append_i32(buf, cap, pos, e.defocus);
        pos = x2d_trc_append_char(buf, cap, pos, ',');
        pos = x2d_trc_append_i32(buf, cap, pos, e.fdelta_centi);
        pos = x2d_trc_append_char(buf, cap, pos, ',');
        pos = x2d_trc_append_i32(buf, cap, pos, e.raw_conf);
        pos = x2d_trc_append_char(buf, cap, pos, ',');
        pos = x2d_trc_append_u64(buf, cap, pos, (uint64_t)e.rlt);
        pos = x2d_trc_append_char(buf, cap, pos, ',');
        pos = x2d_trc_append_u64(buf, cap, pos, (uint64_t)e.af_state);
        pos = x2d_trc_append_char(buf, cap, pos, ',');
        pos = x2d_trc_append_i32(buf, cap, pos, e.target_pos);
        pos = x2d_trc_append_char(buf, cap, pos, ',');
        pos = x2d_trc_append_u64(buf, cap, pos, (uint64_t)e.pan);
        pos = x2d_trc_append_char(buf, cap, pos, ',');
        pos = x2d_trc_append_u64(buf, cap, pos, (uint64_t)e.flags);
        pos = x2d_trc_append_char(buf, cap, pos, ',');
        pos = x2d_trc_append_i32(buf, cap, pos, (int32_t)e.roi_x);
        pos = x2d_trc_append_char(buf, cap, pos, ',');
        pos = x2d_trc_append_i32(buf, cap, pos, (int32_t)e.roi_y);
        pos = x2d_trc_append_char(buf, cap, pos, ',');
        pos = x2d_trc_append_str(buf, cap, pos, afc_trace_event_name(e.event));
        pos = x2d_trc_append_char(buf, cap, pos, '\n');
    }
    buf[pos] = '\0';
    return pos;
}

#endif
