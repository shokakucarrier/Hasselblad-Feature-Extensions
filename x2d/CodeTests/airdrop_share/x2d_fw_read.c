/*
 * x2d_fw_read.c — Read BCM43752A2 chip ROM/RAM via patched chan_info_list iovar
 * Uses WLC_GET_VAR (cmd=262) over SIOCDEVPRIVATE on wlan0.
 */
#include <errno.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>
#include <net/if.h>

#define SIOCDEVPRIVATE 0x89F0
#define WLC_GET_VAR    262
#define RD2X_MAGIC     0x58324452U /* "RD2X" */
#define CHUNK_SIZE     1024U

typedef struct {
    uint32_t cmd;
    void    *buf;
    uint32_t len;
    uint8_t  set;
    uint32_t used;
    uint32_t needed;
} wl_ioctl_t;

static int read_chip_chunk(int fd, const char *ifname, uint32_t addr, uint32_t len, uint8_t *out) {
    uint8_t buf[2048];
    if (len > sizeof(buf)) return -EINVAL;
    memset(buf, 0, sizeof(buf));
    /* "chan_info_list\0" = 15 bytes, + 1 pad byte = offset 16 (4-byte aligned) */
    memcpy(buf, "chan_info_list", 15);
    buf[15] = 0;
    uint32_t magic = RD2X_MAGIC;
    memcpy(buf + 16, &magic, 4);
    memcpy(buf + 20, &addr, 4);
    memcpy(buf + 24, &len, 4);

    wl_ioctl_t ioc;
    memset(&ioc, 0, sizeof(ioc));
    ioc.cmd = WLC_GET_VAR;
    ioc.buf = buf;
    ioc.len = sizeof(buf);
    ioc.set = 0;

    struct ifreq ifr;
    memset(&ifr, 0, sizeof(ifr));
    strncpy(ifr.ifr_name, ifname, IFNAMSIZ - 1);
    ifr.ifr_data = (caddr_t)&ioc;

    if (ioctl(fd, SIOCDEVPRIVATE, &ifr) < 0) {
        return -errno;
    }
    memcpy(out, buf, len);
    return 0;
}

int main(int argc, char **argv) {
    if (argc < 4) {
        fprintf(stderr, "Usage: %s <ifname> <start_hex> <len_hex> [out_file]\n", argv[0]);
        return 1;
    }
    const char *ifname = argv[1];
    uint32_t start = (uint32_t)strtoul(argv[2], NULL, 0);
    uint32_t total = (uint32_t)strtoul(argv[3], NULL, 0);
    const char *out_path = argc >= 5 ? argv[4] : NULL;

    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        perror("socket");
        return 2;
    }

    FILE *fp = NULL;
    if (out_path) {
        fp = fopen(out_path, "wb");
        if (!fp) {
            perror("fopen");
            close(fd);
            return 3;
        }
    }

    uint8_t chunk[CHUNK_SIZE];
    uint32_t done = 0;
    while (done < total) {
        uint32_t n = total - done;
        if (n > CHUNK_SIZE) n = CHUNK_SIZE;
        int rc = read_chip_chunk(fd, ifname, start + done, n, chunk);
        if (rc < 0) {
            fprintf(stderr, "ioctl failed at 0x%08x: %d (%s)\n", start + done, rc, strerror(-rc));
            if (fp) fclose(fp);
            close(fd);
            return 4;
        }
        if (fp) {
            fwrite(chunk, 1, n, fp);
        } else {
            for (uint32_t i = 0; i < n; i++) {
                if ((i % 16) == 0) printf("%08x:", start + done + i);
                printf(" %02x", chunk[i]);
                if ((i % 16) == 15 || i + 1 == n) printf("\n");
            }
        }
        done += n;
        if (fp && (done % (128 * 1024) == 0 || done == total)) {
            fprintf(stderr, "dumped %u / %u bytes (0x%08x)\n", done, total, start + done);
        }
    }

    if (fp) fclose(fp);
    close(fd);
    return 0;
}
