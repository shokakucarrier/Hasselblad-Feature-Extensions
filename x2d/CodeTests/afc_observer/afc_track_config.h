/* X2D 4.2.0: Shared AF-C 3D-Tracking preference reader (/blackbox/x2d-afc-tracking.txt).
 * Value 1 = On (开启, default in AF-C), Value 0 = Off (关闭, optional manual override). */
#ifndef X2D_AFC_TRACK_CONFIG_H
#define X2D_AFC_TRACK_CONFIG_H

#include <stdint.h>

#define X2D_AFC_TRACK_OFF     0
#define X2D_AFC_TRACK_ON      1
#define X2D_AFC_TRACK_DEFAULT X2D_AFC_TRACK_ON

#define X2D_AFC_TRACK_PATH "/blackbox/x2d-afc-tracking.txt"

static inline int afc_track_parse(const char *buf, unsigned len) {
    if (!buf || len != 10) return -1;
    if (buf[0] != 'X' || buf[1] != '2' || buf[2] != 'D' || buf[3] != 'T' ||
        buf[4] != 'R' || buf[5] != 'K' || buf[6] != '1' || buf[7] != ' ' ||
        buf[9] != '\n') {
        return -1;
    }
    if (buf[8] != '0' && buf[8] != '1') return -1;
    return (int)(buf[8] - '0');
}

#ifndef X2D_AFC_HOST_ONLY
/* AArch64 O_RDONLY | O_CLOEXEC | O_NOFOLLOW = 0x88000 */
#define X2D_AFC_TRACK_O_RDONLY_SAFE 0x88000

static inline int afc_track_read_direct(void) {
    int fd = open(X2D_AFC_TRACK_PATH, X2D_AFC_TRACK_O_RDONLY_SAFE);
    if (fd < 0) return X2D_AFC_TRACK_DEFAULT;
    char buf[16];
    long n = read(fd, buf, sizeof(buf));
    close(fd);
    if (n <= 0 || n > (long)sizeof(buf)) return X2D_AFC_TRACK_DEFAULT;
    int parsed = afc_track_parse(buf, (unsigned)n);
    return parsed >= 0 ? parsed : X2D_AFC_TRACK_DEFAULT;
}
#endif

#endif
