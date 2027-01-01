/* X2D 100C: BCM43752A2 ROM/RAM Dumper via bcmdhd_awdl.ko ioctl 0x58 (DHD_X2D_READ_MEM).
 *
 * Usage:
 *   x2d_bcm_romdump <iface> <hex_addr> <hex_size> <out_file>
 * Example:
 *   x2d_bcm_romdump wlan0 0x0 0x170000 /data/local/tmp/bcm43752a2_rom.bin
 */
#include <errno.h>
#include <net/if.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#define DHD_IOCTL_MAGIC     0x00444944u
#define DHD_X2D_READ_MEM    0x58u
#define CHUNK_SIZE          1024u

struct dhd_ioctl_req {
    uint32_t cmd;
    void    *buf;
    uint32_t len;
    uint8_t  set;
    uint32_t used;
    uint32_t needed;
    uint32_t driver;
};

int main(int argc, char **argv) {
    if (argc < 5) {
        fprintf(stderr, "Usage: %s <iface> <hex_addr> <hex_size> <out_file>\n", argv[0]);
        return 2;
    }
    const char *ifname = argv[1];
    uint32_t addr = (uint32_t)strtoul(argv[2], NULL, 0);
    uint32_t total = (uint32_t)strtoul(argv[3], NULL, 0);
    const char *out_path = argv[4];

    int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        perror("socket");
        return 1;
    }
    FILE *fp = fopen(out_path, "wb");
    if (!fp) {
        perror("fopen");
        close(fd);
        return 1;
    }

    uint8_t buf[CHUNK_SIZE];
    uint32_t done = 0;
    while (done < total) {
        uint32_t chunk = (total - done > CHUNK_SIZE) ? CHUNK_SIZE : (total - done);
        if (chunk < 4u) chunk = 4u;
        uint32_t cur_addr = addr + done;
        memset(buf, 0, sizeof(buf));
        buf[0] = (uint8_t)(cur_addr & 0xFFu);
        buf[1] = (uint8_t)((cur_addr >> 8) & 0xFFu);
        buf[2] = (uint8_t)((cur_addr >> 16) & 0xFFu);
        buf[3] = (uint8_t)((cur_addr >> 24) & 0xFFu);

        struct dhd_ioctl_req ioc;
        memset(&ioc, 0, sizeof(ioc));
        ioc.cmd = DHD_X2D_READ_MEM;
        ioc.buf = buf;
        ioc.len = chunk;
        ioc.set = 0;
        ioc.driver = DHD_IOCTL_MAGIC;

        struct ifreq ifr;
        memset(&ifr, 0, sizeof(ifr));
        snprintf(ifr.ifr_name, sizeof(ifr.ifr_name), "%s", ifname);
        ifr.ifr_data = (char *)&ioc;

        if (ioctl(fd, SIOCDEVPRIVATE, &ifr) < 0) {
            fprintf(stderr, "ioctl failed at 0x%08x: %s (errno=%d)\n",
                    cur_addr, strerror(errno), errno);
            fclose(fp);
            close(fd);
            return 3;
        }
        uint32_t write_n = (total - done < chunk) ? (total - done) : chunk;
        fwrite(buf, 1u, write_n, fp);
        done += write_n;
    }

    fclose(fp);
    close(fd);
    printf("[OK] Dumped %u bytes from 0x%08x to %s\n", total, addr, out_path);
    return 0;
}
