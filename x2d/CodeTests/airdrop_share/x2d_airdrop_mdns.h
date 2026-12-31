/* X2D 100C: Lightweight mDNS (_airdrop._tcp.local) Query Builder & Response Parser.
 *
 * Implements RFC 6762 / DNS-SD parsing for Apple AirDrop peer discovery:
 *   - Builds PTR query for "_airdrop._tcp.local."
 *   - Parses mDNS responses with full DNS label compression (0xC0 pointers)
 *   - Extracts:
 *       * PTR  -> instance name (e.g. "a1b2c3d4e5f6._airdrop._tcp.local")
 *       * SRV  -> TCP port (typically 8770) & target host ("Mac-mini.local")
 *       * TXT  -> "flags=<uint>" capability bitmask
 *       * AAAA -> 16-byte IPv6 address (fe80::...)
 *       * A    -> 4-byte IPv4 address (optional / local lab testing)
 *
 * Pure freestanding C11 header (zero Avahi / Bonjour dependency). */
#ifndef X2D_AIRDROP_MDNS_H
#define X2D_AIRDROP_MDNS_H

#include <arpa/inet.h>
#include <net/if.h>
#include <netinet/in.h>
#include <poll.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#define X2D_MDNS_PORT           5353u
#define X2D_MDNS_TYPE_A         1u
#define X2D_MDNS_TYPE_PTR       12u
#define X2D_MDNS_TYPE_TXT       16u
#define X2D_MDNS_TYPE_AAAA      28u
#define X2D_MDNS_TYPE_SRV       33u
#define X2D_MDNS_CLASS_IN       1u

/* AirDrop TXT flags bitmask (from OpenDrop / sharingd reverse engineering) */
#define X2D_AIRDROP_FLAG_SUPPORTS_URL       (1u << 0)
#define X2D_AIRDROP_FLAG_SUPPORTS_DVZIP     (1u << 1)
#define X2D_AIRDROP_FLAG_SUPPORTS_MIXED     (1u << 2)
#define X2D_AIRDROP_FLAG_SUPPORTS_UNKNOWN   (1u << 3)
#define X2D_AIRDROP_FLAG_SUPPORTS_PIPELINE  (1u << 4)
#define X2D_AIRDROP_FLAG_SUPPORTS_DISCOVER  (1u << 5)

struct X2dAirDropPeer {
    char     instance[128]; /* e.g. "a1b2c3d4e5f6._airdrop._tcp.local" */
    char     target[128];   /* e.g. "Mac-mini.local" */
    uint16_t port;          /* e.g. 8770 */
    uint32_t flags;         /* TXT flags=<n> */
    uint8_t  has_flags;
    uint8_t  has_ipv6;
    uint8_t  ipv6[16];
    uint8_t  has_ipv4;
    uint8_t  ipv4[4];
};

static inline uint16_t x2d_mdns_get16(const uint8_t *p) {
    return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

static inline void x2d_mdns_put16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)(v & 0xFFu);
}

/* Build a standard mDNS PTR query for "_airdrop._tcp.local." (unicast-response bit optional).
 * Returns packet length in bytes, or -1 on error. */
static inline int x2d_airdrop_mdns_build_query(uint8_t *out, size_t cap, int request_unicast) {
    static const uint8_t qname[] = {
        8, '_', 'a', 'i', 'r', 'd', 'r', 'o', 'p',
        4, '_', 't', 'c', 'p',
        5, 'l', 'o', 'c', 'a', 'l',
        0
    };
    size_t needed = 12u + sizeof(qname) + 4u;
    if (!out || cap < needed) return -1;
    memset(out, 0, needed);
    x2d_mdns_put16(out + 4, 1u); /* QDCOUNT = 1 */
    memcpy(out + 12, qname, sizeof(qname));
    size_t off = 12u + sizeof(qname);
    x2d_mdns_put16(out + off, X2D_MDNS_TYPE_PTR);
    x2d_mdns_put16(out + off + 2, (uint16_t)(X2D_MDNS_CLASS_IN | (request_unicast ? 0x8000u : 0u)));
    return (int)needed;
}

/* Decode a DNS name at pkt[pos] with RFC 1035 compression pointer support.
 * Writes dot-separated name (without trailing dot) into out[out_cap].
 * Returns next byte offset in pkt after the name field, or -1 on malformed input. */
static inline int x2d_mdns_decode_name(const uint8_t *pkt, size_t pkt_len, size_t pos,
                                       char *out, size_t out_cap) {
    if (!pkt || !out || out_cap == 0u || pos >= pkt_len) return -1;
    size_t o = 0;
    size_t cur = pos;
    int jumped = 0;
    int next_pos = -1;
    int hops = 0;

    while (cur < pkt_len) {
        uint8_t len = pkt[cur];
        if (len == 0u) {
            if (!jumped) next_pos = (int)(cur + 1u);
            break;
        }
        if ((len & 0xC0u) == 0xC0u) {
            if (cur + 1u >= pkt_len || ++hops > 16) return -1;
            uint16_t ptr = (uint16_t)(((uint16_t)(len & 0x3Fu) << 8) | pkt[cur + 1u]);
            if (ptr >= pkt_len) return -1;
            if (!jumped) {
                next_pos = (int)(cur + 2u);
                jumped = 1;
            }
            cur = ptr;
            continue;
        }
        if ((len & 0xC0u) != 0u) return -1; /* invalid label */
        if (cur + 1u + len > pkt_len) return -1;
        if (o > 0u && o + 1u < out_cap) out[o++] = '.';
        for (uint8_t i = 0; i < len && o + 1u < out_cap; ++i) {
            out[o++] = (char)pkt[cur + 1u + i];
        }
        cur += 1u + len;
    }
    out[o] = '\0';
    return next_pos;
}

static inline struct X2dAirDropPeer *x2d_mdns_find_or_add_peer(
    struct X2dAirDropPeer *peers, size_t *count, size_t max_peers,
    const char *instance) {
    for (size_t i = 0; i < *count; ++i) {
        if (strcasecmp(peers[i].instance, instance) == 0) return &peers[i];
    }
    if (*count >= max_peers) return NULL;
    struct X2dAirDropPeer *p = &peers[(*count)++];
    memset(p, 0, sizeof(*p));
    snprintf(p->instance, sizeof(p->instance), "%.127s", instance);
    return p;
}

/* Parse an mDNS response packet and merge discovered AirDrop peers into peers[0..max_peers-1].
 * Returns 0 on success, -1 if packet header is invalid. */
static inline int x2d_airdrop_mdns_parse_packet(const uint8_t *pkt, size_t pkt_len,
                                                struct X2dAirDropPeer *peers,
                                                size_t *peer_count, size_t max_peers) {
    if (!pkt || pkt_len < 12u || !peers || !peer_count) return -1;
    uint16_t flags = x2d_mdns_get16(pkt + 2);
    if ((flags & 0x8000u) == 0u) return 0; /* ignore queries (QR == 0) */

    uint16_t qd = x2d_mdns_get16(pkt + 4);
    uint16_t an = x2d_mdns_get16(pkt + 6);
    uint16_t ns = x2d_mdns_get16(pkt + 8);
    uint16_t ar = x2d_mdns_get16(pkt + 10);

    size_t pos = 12u;
    char name[256];

    /* Skip Question section */
    for (uint16_t i = 0; i < qd; ++i) {
        int np = x2d_mdns_decode_name(pkt, pkt_len, pos, name, sizeof(name));
        if (np < 0 || (size_t)np + 4u > pkt_len) return -1;
        pos = (size_t)np + 4u;
    }

    /* Two-pass over RR records so PTR/SRV arrive before AAAA/A matching target hostname */
    size_t rr_start = pos;
    uint32_t total_rr = (uint32_t)an + (uint32_t)ns + (uint32_t)ar;

    for (int pass = 0; pass < 2; ++pass) {
        pos = rr_start;
        for (uint32_t i = 0; i < total_rr; ++i) {
            int np = x2d_mdns_decode_name(pkt, pkt_len, pos, name, sizeof(name));
            if (np < 0 || (size_t)np + 10u > pkt_len) return -1;
            uint16_t rtype = x2d_mdns_get16(pkt + np);
            uint16_t rdlen = x2d_mdns_get16(pkt + np + 8);
            size_t rdata = (size_t)np + 10u;
            if (rdata + rdlen > pkt_len) return -1;

            if (pass == 0) {
                if (rtype == X2D_MDNS_TYPE_PTR && strcasecmp(name, "_airdrop._tcp.local") == 0) {
                    char inst[128];
                    if (x2d_mdns_decode_name(pkt, pkt_len, rdata, inst, sizeof(inst)) > 0) {
                        x2d_mdns_find_or_add_peer(peers, peer_count, max_peers, inst);
                    }
                } else if (rtype == X2D_MDNS_TYPE_SRV && rdlen >= 6u &&
                           strstr(name, "._airdrop._tcp.local") != NULL) {
                    struct X2dAirDropPeer *p = x2d_mdns_find_or_add_peer(peers, peer_count, max_peers, name);
                    if (p) {
                        p->port = x2d_mdns_get16(pkt + rdata + 4);
                        x2d_mdns_decode_name(pkt, pkt_len, rdata + 6u, p->target, sizeof(p->target));
                    }
                } else if (rtype == X2D_MDNS_TYPE_TXT &&
                           strstr(name, "._airdrop._tcp.local") != NULL) {
                    struct X2dAirDropPeer *p = x2d_mdns_find_or_add_peer(peers, peer_count, max_peers, name);
                    if (p) {
                        size_t tp = rdata;
                        while (tp < rdata + rdlen) {
                            uint8_t slen = pkt[tp++];
                            if (tp + slen > rdata + rdlen) break;
                            if (slen > 6u && strncasecmp((const char *)(pkt + tp), "flags=", 6u) == 0) {
                                char fbuf[32];
                                size_t fl = slen - 6u;
                                if (fl >= sizeof(fbuf)) fl = sizeof(fbuf) - 1u;
                                memcpy(fbuf, pkt + tp + 6u, fl);
                                fbuf[fl] = '\0';
                                p->flags = (uint32_t)strtoul(fbuf, NULL, 10);
                                p->has_flags = 1u;
                            }
                            tp += slen;
                        }
                    }
                }
            } else {
                if (rtype == X2D_MDNS_TYPE_AAAA && rdlen == 16u) {
                    for (size_t k = 0; k < *peer_count; ++k) {
                        if (peers[k].target[0] && strcasecmp(peers[k].target, name) == 0) {
                            memcpy(peers[k].ipv6, pkt + rdata, 16u);
                            peers[k].has_ipv6 = 1u;
                        }
                    }
                } else if (rtype == X2D_MDNS_TYPE_A && rdlen == 4u) {
                    for (size_t k = 0; k < *peer_count; ++k) {
                        if (peers[k].target[0] && strcasecmp(peers[k].target, name) == 0) {
                            memcpy(peers[k].ipv4, pkt + rdata, 4u);
                            peers[k].has_ipv4 = 1u;
                        }
                    }
                }
            }
            pos = rdata + rdlen;
        }
    }
    return 0;
}

/* Active mDNS discovery over IPv6 multicast ff02::fb:5353 (for AWDL / host IPv6 interfaces).
 * Returns number of peers found, or <0 on socket error. */
static inline int x2d_airdrop_mdns_discover_ipv6(const char *ifname, int timeout_ms,
                                                 struct X2dAirDropPeer *peers, size_t max_peers) {
    int fd = socket(AF_INET6, SOCK_DGRAM, 0);
    if (fd < 0) return -1;

    int one = 1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
#ifdef SO_REUSEPORT
    setsockopt(fd, SOL_SOCKET, SO_REUSEPORT, &one, sizeof(one));
#endif

    unsigned int ifidx = ifname ? if_nametoindex(ifname) : 0u;
    if (ifidx > 0u) {
        setsockopt(fd, IPPROTO_IPV6, IPV6_MULTICAST_IF, &ifidx, sizeof(ifidx));
    }

    struct sockaddr_in6 mcast;
    memset(&mcast, 0, sizeof(mcast));
    mcast.sin6_family = AF_INET6;
    mcast.sin6_port = htons(X2D_MDNS_PORT);
    inet_pton(AF_INET6, "ff02::fb", &mcast.sin6_addr);
    mcast.sin6_scope_id = ifidx;

    uint8_t qpkt[64];
    int qlen = x2d_airdrop_mdns_build_query(qpkt, sizeof(qpkt), 1);
    if (qlen < 0) {
        close(fd);
        return -2;
    }

    sendto(fd, qpkt, (size_t)qlen, 0, (struct sockaddr *)&mcast, sizeof(mcast));

    size_t count = 0;
    uint8_t rx[2048];
    int elapsed = 0;
    int step = 200;
    int max_ms = timeout_ms > 0 ? timeout_ms : 3000;

    while (elapsed < max_ms) {
        struct pollfd pfd;
        pfd.fd = fd;
        pfd.events = POLLIN;
        pfd.revents = 0;
        int pr = poll(&pfd, 1, step);
        if (pr > 0 && (pfd.revents & POLLIN)) {
            ssize_t r = recv(fd, rx, sizeof(rx), 0);
            if (r > 12) {
                x2d_airdrop_mdns_parse_packet(rx, (size_t)r, peers, &count, max_peers);
            }
        }
        elapsed += step;
        if (elapsed == 1000) {
            sendto(fd, qpkt, (size_t)qlen, 0, (struct sockaddr *)&mcast, sizeof(mcast));
        }
    }

    close(fd);
    return (int)count;
}

#endif /* X2D_AIRDROP_MDNS_H */
