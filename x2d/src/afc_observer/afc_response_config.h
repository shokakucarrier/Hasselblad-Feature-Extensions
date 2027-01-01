/* X2D 4.2.0: Shared AF-C response preference reader (/blackbox/x2d-afc-response.txt).
 * Mode 0 = Fast (快速), Mode 1 = Medium (中等, default), Mode 2 = Steady (稳健).
 * Lock-free bounded cached read so AF hot paths never block on I/O. */
#ifndef X2D_AFC_RESPONSE_CONFIG_H
#define X2D_AFC_RESPONSE_CONFIG_H

#include <stdint.h>

#define X2D_AFC_MODE_FAST    0
#define X2D_AFC_MODE_MEDIUM  1
#define X2D_AFC_MODE_STEADY  2
#define X2D_AFC_MODE_DEFAULT X2D_AFC_MODE_MEDIUM

#define X2D_AFC_RESPONSE_PATH "/blackbox/x2d-afc-response.txt"

static inline int afc_response_parse(const char *buf, unsigned len) {
    if (!buf || len != 10) return -1;
    if (buf[0] != 'X' || buf[1] != '2' || buf[2] != 'D' || buf[3] != 'A' ||
        buf[4] != 'F' || buf[5] != 'C' || buf[6] != '1' || buf[7] != ' ' ||
        buf[9] != '\n') {
        return -1;
    }
    if (buf[8] < '0' || buf[8] > '2') return -1;
    return (int)(buf[8] - '0');
}

#ifndef X2D_AFC_HOST_ONLY
/* AArch64 O_RDONLY | O_CLOEXEC | O_NOFOLLOW = 0x88000 */
#define X2D_AFC_O_RDONLY_SAFE 0x88000

struct AfcResponseCache {
    uint64_t last_check_ms;
    int mode;
    int initialized;
};

static inline int afc_response_read_direct(void) {
    int fd = open(X2D_AFC_RESPONSE_PATH, X2D_AFC_O_RDONLY_SAFE);
    if (fd < 0) return X2D_AFC_MODE_DEFAULT;
    char buf[16];
    long n = read(fd, buf, sizeof(buf));
    close(fd);
    if (n <= 0 || n > (long)sizeof(buf)) return X2D_AFC_MODE_DEFAULT;
    int parsed = afc_response_parse(buf, (unsigned)n);
    return parsed >= 0 ? parsed : X2D_AFC_MODE_DEFAULT;
}

static inline int afc_response_read_cached(struct AfcResponseCache *c, uint64_t now_ms) {
    if (!c) return X2D_AFC_MODE_DEFAULT;
    if (!c->initialized || now_ms < c->last_check_ms || (now_ms - c->last_check_ms) >= 250ULL) {
        int m = afc_response_read_direct();
        __atomic_store_n(&c->mode, m, __ATOMIC_RELEASE);
        c->last_check_ms = now_ms;
        c->initialized = 1;
        return m;
    }
    return __atomic_load_n(&c->mode, __ATOMIC_ACQUIRE);
}
#endif

#endif
