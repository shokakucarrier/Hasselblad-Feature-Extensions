/*
 * x2d_airdrop_net6.h — Minimal Pure-C11 Userspace IPv6 + ICMPv6 + UDP + Client TCP Stack
 * for Hasselblad X2D 100C (kernel has CONFIG_IPV6=n, CONFIG_TUN=n)
 *
 * Operates directly over AWDL Data frames (x2d_airdrop_awdl.h) so X2D can run:
 *   - Link-local IPv6 (fe80::eui64(mac))
 *   - ICMPv6 Neighbor Solicitation / Neighbor Advertisement & Echo Reply
 *   - UDP/IPv6 (mDNS on [ff02::fb]:5353 and unicast responses)
 *   - Single-connection Client TCP/IPv6 (for AirDrop HTTPS/TLS to [fe80::...]:8770)
 */
#ifndef X2D_AIRDROP_NET6_H
#define X2D_AIRDROP_NET6_H

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include <string.h>
#include <time.h>

static inline uint64_t x2d_net6_now_ms(void) {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000ULL + (uint64_t)(ts.tv_nsec / 1000000L);
}

#define X2D_IPV6_PROTO_TCP    6U
#define X2D_IPV6_PROTO_UDP    17U
#define X2D_IPV6_PROTO_ICMPV6 58U

#define X2D_ICMPV6_ECHO_REQ   128U
#define X2D_ICMPV6_ECHO_REP   129U
#define X2D_ICMPV6_NS         135U
#define X2D_ICMPV6_NA         136U

#define X2D_TCP_FIN           0x01U
#define X2D_TCP_SYN           0x02U
#define X2D_TCP_RST           0x04U
#define X2D_TCP_PSH           0x08U
#define X2D_TCP_ACK           0x10U

#define X2D_NET6_TCP_MSS      1380U
#define X2D_NET6_TCP_RX_MSS   1320U /* advertised in SYN so peer QoS+TS frames stay <= 1480B FW RX cap */
#define X2D_NET6_RX_CAP       65536U
#define X2D_NET6_TX_CAP       524288U

static const uint8_t X2D_IPV6_MDNS_MCAST[16] = {
    0xFF, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
    0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xFB
};

typedef enum {
    X2D_TCP_CLOSED = 0,
    X2D_TCP_LISTEN,
    X2D_TCP_SYN_RCVD,
    X2D_TCP_SYN_SENT,
    X2D_TCP_ESTABLISHED,
    X2D_TCP_FIN_WAIT,
    X2D_TCP_CLOSE_WAIT
} x2d_tcp_state_t;

typedef int (*x2d_net6_tx_fn)(void *user, const uint8_t dst_mac[6],
                              const uint8_t *ipv6_pkt, size_t ipv6_len);

typedef void (*x2d_net6_flush_fn)(void *user);

typedef void (*x2d_net6_udp_rx_fn)(void *user, const uint8_t src_ip[16],
                                   uint16_t src_port, uint16_t dst_port,
                                   const uint8_t *payload, size_t len);

typedef struct {
    x2d_tcp_state_t state;
    uint8_t  peer_ip[16];
    uint8_t  peer_mac[6];
    uint16_t local_port;
    uint16_t peer_port;
    uint32_t snd_nxt;
    uint32_t snd_una;
    uint32_t rcv_nxt;
    uint8_t  rx_buf[X2D_NET6_RX_CAP];
    size_t   rx_len;
    uint8_t  tx_buf[X2D_NET6_TX_CAP];
    size_t   tx_head;
    size_t   tx_len;
    uint32_t dup_ack_cnt;
    uint32_t rtx_cnt;
    uint64_t last_peer_rx_ms;
    uint64_t last_rtx_ms;
    uint32_t last_rtx_una;
    uint32_t last_rx_ack;
    uint32_t last_rx_win;
    uint16_t peer_mss;
    uint8_t  peer_wscale;
    uint8_t  last_rx_flags;
    uint32_t rx_tcp_cnt;
    uint32_t sack_left[4];
    uint32_t sack_right[4];
    uint8_t  sack_cnt;
    uint32_t synack_rx_cnt;
    uint32_t rst_tx_cnt;
} x2d_tcp6_conn_t;

typedef struct {
    uint8_t self_mac[6];
    uint8_t self_ip[16];
    x2d_net6_tx_fn     tx_cb;
    x2d_net6_flush_fn  tx_flush_cb;
    x2d_net6_flush_fn  pre_rtx_cb;
    x2d_net6_udp_rx_fn udp_cb;
    void              *user;
    x2d_tcp6_conn_t    tcp;
} x2d_net6_t;

static inline uint16_t x2d_n6_be16(const uint8_t *p) {
    return ((uint16_t)p[0] << 8) | p[1];
}

static inline uint32_t x2d_n6_be32(const uint8_t *p) {
    return ((uint32_t)p[0] << 24) | ((uint32_t)p[1] << 16) |
           ((uint32_t)p[2] << 8) | p[3];
}

static inline void x2d_n6_wr_be16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)(v & 0xFF);
}

static inline void x2d_n6_wr_be32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)((v >> 16) & 0xFF);
    p[2] = (uint8_t)((v >> 8) & 0xFF);
    p[3] = (uint8_t)(v & 0xFF);
}

/* Derive RFC 4291 EUI-64 link-local IPv6 address fe80::xx:xxff:fexx:xxxx from 6-byte MAC */
static inline void x2d_net6_mac_to_ll(const uint8_t mac[6], uint8_t ip6[16]) {
    memset(ip6, 0, 16);
    ip6[0]  = 0xFE;
    ip6[1]  = 0x80;
    ip6[8]  = mac[0] ^ 0x02U;
    ip6[9]  = mac[1];
    ip6[10] = mac[2];
    ip6[11] = 0xFF;
    ip6[12] = 0xFE;
    ip6[13] = mac[3];
    ip6[14] = mac[4];
    ip6[15] = mac[5];
}

/* Derive multicast MAC 33:33:xx:xx:xx:xx from IPv6 multicast address */
static inline void x2d_net6_mcast_mac(const uint8_t ip6[16], uint8_t mac[6]) {
    mac[0] = 0x33;
    mac[1] = 0x33;
    mac[2] = ip6[12];
    mac[3] = ip6[13];
    mac[4] = ip6[14];
    mac[5] = ip6[15];
}

/* RFC 2460 IPv6 upper-layer checksum (ICMPv6 / UDP / TCP) */
static inline uint16_t x2d_net6_checksum(const uint8_t src[16], const uint8_t dst[16],
                                         uint8_t next_hdr, const uint8_t *payload, size_t len) {
    uint32_t sum = 0;
    for (int i = 0; i < 16; i += 2) {
        sum += ((uint32_t)src[i] << 8) | src[i + 1];
        sum += ((uint32_t)dst[i] << 8) | dst[i + 1];
    }
    sum += (uint32_t)((len >> 16) & 0xFFFFU);
    sum += (uint32_t)(len & 0xFFFFU);
    sum += (uint32_t)next_hdr;

    size_t i = 0;
    while (i + 1 < len) {
        sum += ((uint32_t)payload[i] << 8) | payload[i + 1];
        i += 2;
    }
    if (i < len) {
        sum += ((uint32_t)payload[i] << 8);
    }
    while (sum >> 16) {
        sum = (sum & 0xFFFFU) + (sum >> 16);
    }
    uint16_t res = (uint16_t)(~sum & 0xFFFFU);
    if (next_hdr == X2D_IPV6_PROTO_UDP && res == 0) res = 0xFFFFU;
    return res;
}

static inline void x2d_net6_init(x2d_net6_t *n6, const uint8_t self_mac[6],
                                 x2d_net6_tx_fn tx_cb, x2d_net6_udp_rx_fn udp_cb, void *user) {
    memset(n6, 0, sizeof(*n6));
    memcpy(n6->self_mac, self_mac, 6);
    x2d_net6_mac_to_ll(self_mac, n6->self_ip);
    n6->tx_cb  = tx_cb;
    n6->udp_cb = udp_cb;
    n6->user   = user;
}

static inline void x2d_net6_write_hdr(uint8_t *pkt, const uint8_t src[16],
                                      const uint8_t dst[16], uint8_t next_hdr,
                                      uint16_t payload_len, uint8_t hop_limit) {
    pkt[0] = 0x60; pkt[1] = 0x00; pkt[2] = 0x00; pkt[3] = 0x00;
    x2d_n6_wr_be16(pkt + 4, payload_len);
    pkt[6] = next_hdr;
    pkt[7] = hop_limit;
    memcpy(pkt + 8,  src, 16);
    memcpy(pkt + 24, dst, 16);
}

/* Send UDP over IPv6 */
static inline int x2d_net6_send_udp(x2d_net6_t *n6, const uint8_t dst_mac[6],
                                    const uint8_t dst_ip[16], uint16_t src_port,
                                    uint16_t dst_port, const uint8_t *data, size_t len) {
    if (!n6 || !n6->tx_cb || len > 1350) return -1;
    uint8_t pkt[40 + 8 + 1350];
    uint16_t udp_len = (uint16_t)(8 + len);
    x2d_net6_write_hdr(pkt, n6->self_ip, dst_ip, X2D_IPV6_PROTO_UDP, udp_len, 255);

    uint8_t *u = pkt + 40;
    x2d_n6_wr_be16(u + 0, src_port);
    x2d_n6_wr_be16(u + 2, dst_port);
    x2d_n6_wr_be16(u + 4, udp_len);
    x2d_n6_wr_be16(u + 6, 0);
    if (len > 0 && data) memcpy(u + 8, data, len);
    uint16_t csum = x2d_net6_checksum(n6->self_ip, dst_ip, X2D_IPV6_PROTO_UDP, u, udp_len);
    x2d_n6_wr_be16(u + 6, csum);

    return n6->tx_cb(n6->user, dst_mac, pkt, 40U + udp_len);
}

/* Send ICMPv6 Echo Request (ping6) */
static inline int x2d_net6_send_echo_req(x2d_net6_t *n6, const uint8_t dst_mac[6],
                                         const uint8_t dst_ip[16], uint16_t id, uint16_t seq) {
    if (!n6 || !n6->tx_cb) return -1;
    uint8_t pkt[40 + 16];
    x2d_net6_write_hdr(pkt, n6->self_ip, dst_ip, X2D_IPV6_PROTO_ICMPV6, 16, 255);
    uint8_t *ic = pkt + 40;
    memset(ic, 0, 16);
    ic[0] = X2D_ICMPV6_ECHO_REQ;
    ic[1] = 0;
    x2d_n6_wr_be16(ic + 4, id);
    x2d_n6_wr_be16(ic + 6, seq);
    memcpy(ic + 8, "X2DAWDL!", 8);
    uint16_t csum = x2d_net6_checksum(n6->self_ip, dst_ip, X2D_IPV6_PROTO_ICMPV6, ic, 16);
    x2d_n6_wr_be16(ic + 2, csum);
    return n6->tx_cb(n6->user, dst_mac, pkt, sizeof(pkt));
}

/* Send a raw TCP segment over IPv6 */
static inline int x2d_net6_tcp_send_seg(x2d_net6_t *n6, uint8_t flags,
                                        const uint8_t *data, size_t len) {
    if (!n6 || !n6->tx_cb || len > X2D_NET6_TCP_MSS) return -1;
    x2d_tcp6_conn_t *t = &n6->tcp;
    uint8_t pkt[40 + 32 + X2D_NET6_TCP_MSS];
    size_t hdr_len = (flags & X2D_TCP_SYN) ? 32U : 20U;
    uint16_t tcp_len = (uint16_t)(hdr_len + len);

    x2d_net6_write_hdr(pkt, n6->self_ip, t->peer_ip, X2D_IPV6_PROTO_TCP, tcp_len, 64);

    uint8_t *th = pkt + 40;
    memset(th, 0, hdr_len);
    x2d_n6_wr_be16(th + 0, t->local_port);
    x2d_n6_wr_be16(th + 2, t->peer_port);
    x2d_n6_wr_be32(th + 4, t->snd_nxt);
    x2d_n6_wr_be32(th + 8, (flags & X2D_TCP_ACK) ? t->rcv_nxt : 0U);
    th[12] = (uint8_t)((hdr_len / 4U) << 4);
    th[13] = flags;
    size_t win_avail = (t->rx_len < X2D_NET6_RX_CAP) ? (X2D_NET6_RX_CAP - t->rx_len) : 0U;
    uint16_t win = (win_avail > 65535U) ? 65535U : (uint16_t)win_avail;
    x2d_n6_wr_be16(th + 14, win);
    if (flags & X2D_TCP_SYN) {
        /* MSS (4B) + SACK-Permitted (2B) + NOP (1B) + Window Scale shift=0 (3B) + NOP (2B) = 12B */
        th[20] = 2; th[21] = 4;
        x2d_n6_wr_be16(th + 22, X2D_NET6_TCP_RX_MSS);
        th[24] = 4; th[25] = 2;
        th[26] = 1;
        th[27] = 3; th[28] = 3; th[29] = 0;
        th[30] = 1; th[31] = 1;
    }
    if (len > 0 && data) memcpy(th + hdr_len, data, len);
    uint16_t csum = x2d_net6_checksum(n6->self_ip, t->peer_ip, X2D_IPV6_PROTO_TCP, th, tcp_len);
    x2d_n6_wr_be16(th + 16, csum);

    if (flags & (X2D_TCP_SYN | X2D_TCP_FIN)) t->snd_nxt += 1;
    t->snd_nxt += (uint32_t)len;

    return n6->tx_cb(n6->user, t->peer_mac, pkt, 40U + tcp_len);
}

static inline int x2d_net6_tcp_connect(x2d_net6_t *n6, const uint8_t peer_mac[6],
                                       const uint8_t peer_ip[16], uint16_t local_port,
                                       uint16_t peer_port, uint32_t isn) {
    x2d_tcp6_conn_t *t = &n6->tcp;
    memset(t, 0, sizeof(*t));
    memcpy(t->peer_mac, peer_mac, 6);
    memcpy(t->peer_ip,  peer_ip, 16);
    t->local_port = local_port;
    t->peer_port  = peer_port;
    t->peer_mss   = X2D_NET6_TCP_MSS;
    t->snd_nxt    = isn;
    t->snd_una    = isn;
    t->state      = X2D_TCP_SYN_SENT;
    return x2d_net6_tcp_send_seg(n6, X2D_TCP_SYN, NULL, 0);
}

static inline void x2d_net6_tcp_listen(x2d_net6_t *n6, uint16_t local_port, uint32_t isn) {
    x2d_tcp6_conn_t *t = &n6->tcp;
    memset(t, 0, sizeof(*t));
    t->local_port = local_port;
    t->snd_nxt    = isn;
    t->snd_una    = isn;
    t->state      = X2D_TCP_LISTEN;
}

static inline int x2d_net6_tcp_send_raw_seq(x2d_net6_t *n6, uint32_t seq, uint8_t flags,
                                            const uint8_t *data, size_t len) {
    uint32_t saved_nxt = n6->tcp.snd_nxt;
    n6->tcp.snd_nxt = seq;
    int rc = x2d_net6_tcp_send_seg(n6, flags, data, len);
    n6->tcp.snd_nxt = saved_nxt;
    return rc;
}

static inline bool x2d_net6_is_sacked(const x2d_tcp6_conn_t *t, uint32_t seg_start, uint32_t seg_end) {
    for (uint8_t i = 0; i < t->sack_cnt && i < 4U; ++i) {
        if ((int32_t)(seg_start - t->sack_left[i]) >= 0 &&
            (int32_t)(t->sack_right[i] - seg_end) >= 0) {
            return true;
        }
    }
    return false;
}

static inline size_t x2d_net6_eff_mss(const x2d_tcp6_conn_t *t) {
    size_t m = (t && t->peer_mss >= 536U && t->peer_mss <= X2D_NET6_TCP_MSS) ? (size_t)t->peer_mss : X2D_NET6_TCP_MSS;
    return m;
}

static inline int x2d_net6_tcp_retransmit_n(x2d_net6_t *n6, size_t max_segs) {
    if (!n6 || n6->tcp.state != X2D_TCP_ESTABLISHED || n6->tcp.tx_len == 0) return 0;
    if (n6->pre_rtx_cb) n6->pre_rtx_cb(n6->user);
    size_t eff_mss = x2d_net6_eff_mss(&n6->tcp);
    size_t off = 0, segs = 0;
    while (off < n6->tcp.tx_len && segs < max_segs) {
        size_t chunk = n6->tcp.tx_len - off;
        if (chunk > eff_mss) chunk = eff_mss;
        uint32_t s_start = n6->tcp.snd_una + (uint32_t)off;
        uint32_t s_end   = s_start + (uint32_t)chunk;
        if (x2d_net6_is_sacked(&n6->tcp, s_start, s_end)) {
            off += chunk;
            continue;
        }
        int rc = x2d_net6_tcp_send_raw_seq(n6, s_start,
                                           X2D_TCP_ACK | X2D_TCP_PSH,
                                           n6->tcp.tx_buf + n6->tcp.tx_head + off, chunk);
        if (rc < 0) { if (n6->tx_flush_cb) n6->tx_flush_cb(n6->user); return rc; }
        off += chunk;
        segs++;
        n6->tcp.rtx_cnt++;
    }
    if (n6->tx_flush_cb) n6->tx_flush_cb(n6->user);
    return (int)off;
}
/* RFC 6675 SACK-bounded fast retransmit: only retransmit unsacked holes below max SACK edge */
static inline int x2d_net6_tcp_retransmit_sack(x2d_net6_t *n6, size_t max_segs) {
    if (!n6 || n6->tcp.state != X2D_TCP_ESTABLISHED || n6->tcp.tx_len == 0) return 0;
    x2d_tcp6_conn_t *t = &n6->tcp;
    size_t limit_bytes = 0;
    if (t->sack_cnt > 0) {
        uint32_t max_right = t->snd_una;
        for (uint8_t i = 0; i < t->sack_cnt && i < 4U; ++i) {
            if ((int32_t)(t->sack_right[i] - max_right) > 0) max_right = t->sack_right[i];
        }
        int32_t span = (int32_t)(max_right - t->snd_una);
        if (span > 0) {
            limit_bytes = (size_t)span;
            if (limit_bytes > t->tx_len) limit_bytes = t->tx_len;
        }
    }
    size_t eff_mss = x2d_net6_eff_mss(t);
    if (limit_bytes == 0) {
        /* No SACK info: conservatively retransmit only the single oldest segment */
        limit_bytes = eff_mss < t->tx_len ? eff_mss : t->tx_len;
        if (max_segs > 1U) max_segs = 1U;
    }
    size_t off = 0, segs = 0;
    int did_bar = 0;
    while (off < limit_bytes && segs < max_segs) {
        size_t chunk = limit_bytes - off;
        if (chunk > eff_mss) chunk = eff_mss;
        uint32_t s_start = t->snd_una + (uint32_t)off;
        uint32_t s_end   = s_start + (uint32_t)chunk;
        if (x2d_net6_is_sacked(t, s_start, s_end)) {
            off += chunk;
            continue;
        }
        if (!did_bar) {
            if (n6->pre_rtx_cb) n6->pre_rtx_cb(n6->user);
            did_bar = 1;
        }
        int rc = x2d_net6_tcp_send_raw_seq(n6, s_start,
                                           X2D_TCP_ACK | X2D_TCP_PSH,
                                           t->tx_buf + t->tx_head + off, chunk);
        if (rc < 0) { if (n6->tx_flush_cb) n6->tx_flush_cb(n6->user); return rc; }
        off += chunk;
        segs++;
        t->rtx_cnt++;
    }
    if (segs > 0 && n6->tx_flush_cb) n6->tx_flush_cb(n6->user);
    return (int)segs;
}
static inline int x2d_net6_tcp_retransmit(x2d_net6_t *n6) {
    return x2d_net6_tcp_retransmit_n(n6, 1U);
}

/* Send a stateless TCP RST to silence stale connections on earlier ephemeral ports */
static inline void x2d_net6_send_rst(x2d_net6_t *n6, const uint8_t dst_mac[6],
                                     const uint8_t dst_ip[16], uint16_t src_port,
                                     uint16_t dst_port, uint32_t rst_seq) {
    if (!n6 || !n6->tx_cb) return;
    uint8_t pkt[40 + 20];
    x2d_net6_write_hdr(pkt, n6->self_ip, dst_ip, X2D_IPV6_PROTO_TCP, 20, 64);
    uint8_t *th = pkt + 40;
    memset(th, 0, 20);
    x2d_n6_wr_be16(th + 0, src_port);
    x2d_n6_wr_be16(th + 2, dst_port);
    x2d_n6_wr_be32(th + 4, rst_seq);
    th[12] = 0x50;
    th[13] = X2D_TCP_RST;
    uint16_t csum = x2d_net6_checksum(n6->self_ip, dst_ip, X2D_IPV6_PROTO_TCP, th, 20);
    x2d_n6_wr_be16(th + 16, csum);
    n6->tx_cb(n6->user, dst_mac, pkt, sizeof(pkt));
}

static inline int x2d_net6_tcp_send(x2d_net6_t *n6, const uint8_t *data, size_t len) {
    if (!n6 || n6->tcp.state != X2D_TCP_ESTABLISHED) return -1;
    x2d_tcp6_conn_t *t = &n6->tcp;
    size_t space = sizeof(t->tx_buf) - t->tx_len;
    if (len > space) len = space;
    if (len == 0) return 0;

    /* Lazy compaction: only memmove once tail reaches end of 512 KB tx_buf */
    if (t->tx_head > 0 && t->tx_head + t->tx_len + len > sizeof(t->tx_buf)) {
        if (t->tx_len > 0) memmove(t->tx_buf, t->tx_buf + t->tx_head, t->tx_len);
        t->tx_head = 0;
    }

    /* Atomically buffer ALL accepted bytes and advance snd_nxt so tx_buf invariant
     * (snd_nxt == snd_una + tx_len) always holds even if firmware TX ring returns NOMEM. */
    uint32_t base_seq = t->snd_nxt;
    memcpy(t->tx_buf + t->tx_head + t->tx_len, data, len);
    t->tx_len += len;
    t->snd_nxt += (uint32_t)len;

    size_t eff_mss = x2d_net6_eff_mss(t);
    size_t off = 0;
    while (off < len) {
        size_t chunk = len - off;
        if (chunk > eff_mss) chunk = eff_mss;
        int rc = x2d_net6_tcp_send_raw_seq(n6, base_seq + (uint32_t)off,
                                           X2D_TCP_ACK | X2D_TCP_PSH,
                                           data + off, chunk);
        if (rc < 0) break; /* Remaining bytes stay safely in tx_buf for retransmit */
        off += chunk;
    }
    if (n6->tx_flush_cb) n6->tx_flush_cb(n6->user);
    return (int)len;
}

static inline int x2d_net6_tcp_close(x2d_net6_t *n6) {
    if (!n6 || n6->tcp.state == X2D_TCP_CLOSED) return 0;
    n6->tcp.state = X2D_TCP_FIN_WAIT;
    return x2d_net6_tcp_send_seg(n6, X2D_TCP_FIN | X2D_TCP_ACK, NULL, 0);
}

static inline size_t x2d_net6_tcp_read(x2d_net6_t *n6, uint8_t *out, size_t max_len) {
    x2d_tcp6_conn_t *t = &n6->tcp;
    size_t n = t->rx_len < max_len ? t->rx_len : max_len;
    if (n > 0) {
        memcpy(out, t->rx_buf, n);
        if (n < t->rx_len) memmove(t->rx_buf, t->rx_buf + n, t->rx_len - n);
        t->rx_len -= n;
    }
    return n;
}

/* Handle incoming ICMPv6 (Neighbor Solicitation -> Neighbor Advertisement, Echo -> Reply) */
static inline void x2d_net6_handle_icmpv6(x2d_net6_t *n6, const uint8_t src_mac[6],
                                          const uint8_t src_ip[16],
                                          const uint8_t *icmp, size_t len) {
    if (len < 8 || !n6->tx_cb) return;
    uint8_t type = icmp[0];
    if (type == X2D_ICMPV6_NS && len >= 24) {
        const uint8_t *target = icmp + 8;
        if (memcmp(target, n6->self_ip, 16) != 0) return;

        /* Reply with Neighbor Advertisement (32 bytes: 24B NA + 8B Target Link-Layer Option) */
        uint8_t pkt[40 + 32];
        x2d_net6_write_hdr(pkt, n6->self_ip, src_ip, X2D_IPV6_PROTO_ICMPV6, 32, 255);
        uint8_t *na = pkt + 40;
        memset(na, 0, 32);
        na[0] = X2D_ICMPV6_NA;
        na[4] = 0x60; /* Solicited | Override */
        memcpy(na + 8, n6->self_ip, 16);
        na[24] = 2; /* Option: Target Link-Layer Address */
        na[25] = 1; /* Length = 1 (8 bytes) */
        memcpy(na + 26, n6->self_mac, 6);
        uint16_t csum = x2d_net6_checksum(n6->self_ip, src_ip, X2D_IPV6_PROTO_ICMPV6, na, 32);
        x2d_n6_wr_be16(na + 2, csum);
        n6->tx_cb(n6->user, src_mac, pkt, sizeof(pkt));
    } else if (type == X2D_ICMPV6_ECHO_REQ && len <= 1300) {
        uint8_t pkt[40 + 1300];
        x2d_net6_write_hdr(pkt, n6->self_ip, src_ip, X2D_IPV6_PROTO_ICMPV6, (uint16_t)len, 64);
        uint8_t *rep = pkt + 40;
        memcpy(rep, icmp, len);
        rep[0] = X2D_ICMPV6_ECHO_REP;
        rep[2] = 0; rep[3] = 0;
        uint16_t csum = x2d_net6_checksum(n6->self_ip, src_ip, X2D_IPV6_PROTO_ICMPV6, rep, len);
        x2d_n6_wr_be16(rep + 2, csum);
        n6->tx_cb(n6->user, src_mac, pkt, 40U + len);
    }
}

/* Handle incoming TCP/IPv6 segment */
static inline void x2d_net6_handle_tcp(x2d_net6_t *n6, const uint8_t src_mac[6],
                                       const uint8_t src_ip[16],
                                       const uint8_t *th, size_t len) {
    if (len < 20) return;
    x2d_tcp6_conn_t *t = &n6->tcp;
    if (t->state == X2D_TCP_CLOSED) return;

    uint16_t sport = x2d_n6_be16(th + 0);
    uint16_t dport = x2d_n6_be16(th + 2);
    uint32_t seq   = x2d_n6_be32(th + 4);
    uint32_t ack   = x2d_n6_be32(th + 8);
    size_t   doff  = (size_t)((th[12] >> 4) * 4U);
    uint8_t  flags = th[13];
    if (doff < 20 || doff > len) return;

    if (t->state == X2D_TCP_LISTEN) {
        if (dport == t->local_port && (flags & X2D_TCP_SYN) && !(flags & X2D_TCP_ACK)) {
            memcpy(t->peer_mac, src_mac, 6);
            memcpy(t->peer_ip, src_ip, 16);
            t->peer_port = sport;
            t->rcv_nxt   = seq + 1;
            t->state     = X2D_TCP_SYN_RCVD;
            x2d_net6_tcp_send_seg(n6, X2D_TCP_SYN | X2D_TCP_ACK, NULL, 0);
        }
        return;
    }

    if (memcmp(src_ip, t->peer_ip, 16) != 0) return;
    if (sport != t->peer_port || dport != t->local_port) {
        /* Tear down zombie peer sockets from earlier runs so they stop flooding the channel */
        if (!(flags & X2D_TCP_RST) && sport == t->peer_port && t->rst_tx_cnt < 8U) {
            t->rst_tx_cnt++;
            x2d_net6_send_rst(n6, src_mac, src_ip, dport, sport, (flags & X2D_TCP_ACK) ? ack : 0U);
        }
        return;
    }

    t->rx_tcp_cnt++;
    t->last_rx_ack   = ack;
    t->last_rx_flags = flags;

    /* Parse TCP options: Window Scale (Kind=3 on SYN) & SACK blocks (Kind=5 on ACK) */
    bool saw_sack = false;
    if (doff > 20U) {
        size_t op = 20U;
        while (op < doff) {
            uint8_t kind = th[op];
            if (kind == 0U) break;
            if (kind == 1U) { op++; continue; }
            if (op + 1U >= doff) break;
            uint8_t olen = th[op + 1U];
            if (olen < 2U || op + olen > doff) break;
            if (kind == 2U && olen == 4U && (flags & X2D_TCP_SYN)) {
                uint16_t mss = x2d_n6_be16(th + op + 2U);
                if (mss >= 536U && mss < t->peer_mss) t->peer_mss = mss;
            } else if (kind == 3U && olen == 3U && (flags & X2D_TCP_SYN)) {
                uint8_t ws = th[op + 2U];
                t->peer_wscale = (ws <= 14U) ? ws : 14U;
            } else if (kind == 5U && olen >= 10U && (flags & X2D_TCP_ACK)) {
                uint8_t nb = (uint8_t)((olen - 2U) / 8U);
                if (nb > 4U) nb = 4U;
                t->sack_cnt = nb;
                saw_sack = true;
                for (uint8_t bi = 0; bi < nb; ++bi) {
                    t->sack_left[bi]  = x2d_n6_be32(th + op + 2U + bi * 8U);
                    t->sack_right[bi] = x2d_n6_be32(th + op + 6U + bi * 8U);
                }
            }
            op += olen;
        }
    }
    /* Clear stale SACK blocks on any ACK that omits Kind=5 (including doff=32 with TCP Timestamps) */
    if ((flags & X2D_TCP_ACK) && !saw_sack) t->sack_cnt = 0;
    t->last_rx_win = (uint32_t)x2d_n6_be16(th + 14) << ((flags & X2D_TCP_SYN) ? 0U : t->peer_wscale);

    const uint8_t *data = th + doff;
    size_t dlen = len - doff;

    if (flags & X2D_TCP_RST) {
        fprintf(stderr, "[NET6] RX TCP RST sport=%u dport=%u seq=%u ack=%u (una=%u nxt=%u rcv=%u dlen=%zu)\n",
                (unsigned)sport, (unsigned)dport, seq, ack, t->snd_una, t->snd_nxt, t->rcv_nxt, dlen);
        t->state = X2D_TCP_CLOSED;
        return;
    }

    if (t->state == X2D_TCP_SYN_RCVD) {
        if ((flags & X2D_TCP_ACK) && ack == t->snd_nxt) {
            t->snd_una = ack;
            t->state   = X2D_TCP_ESTABLISHED;
        }
        if (dlen == 0) return;
    }

    if (t->state == X2D_TCP_SYN_SENT) {
        if ((flags & (X2D_TCP_SYN | X2D_TCP_ACK)) == (X2D_TCP_SYN | X2D_TCP_ACK) &&
            ack == t->snd_nxt) {
            t->snd_una = ack;
            t->rcv_nxt = seq + 1;
            t->state   = X2D_TCP_ESTABLISHED;
            x2d_net6_tcp_send_seg(n6, X2D_TCP_ACK, NULL, 0);
        }
        return;
    }

    if (t->state == X2D_TCP_ESTABLISHED && (flags & X2D_TCP_SYN) && (flags & X2D_TCP_ACK)) {
        /* Duplicate SYN+ACK: reply sparingly so we never trigger an ACK storm */
        if ((t->synack_rx_cnt++ % 4U) == 0U) {
            x2d_net6_tcp_send_seg(n6, X2D_TCP_ACK, NULL, 0);
        }
        return;
    }

    if (flags & X2D_TCP_ACK) {
        int32_t adv = (int32_t)(ack - t->snd_una);
        if (adv > 0) {
            size_t drop = (size_t)adv;
            if (drop >= t->tx_len) {
                t->tx_len = 0;
                t->tx_head = 0;
                t->sack_cnt = 0;
            } else {
                t->tx_head += drop;
                t->tx_len -= drop;
            }
            t->snd_una = ack;
            t->dup_ack_cnt = 0;
        } else if (adv == 0 && dlen == 0 && t->tx_len > 0) {
            t->dup_ack_cnt++;
            /* RFC 6675 SACK-bounded Fast Retransmit with cooldown to prevent spurious dupack storms */
            uint64_t now_r = x2d_net6_now_ms();
            int first_fr = (t->last_rtx_una != t->snd_una) &&
                           ((t->dup_ack_cnt == 2U && t->sack_cnt > 0) || t->dup_ack_cnt == 3U);
            int repeat_fr = (t->dup_ack_cnt >= 3U) &&
                            (now_r >= t->last_rtx_ms) &&
                            ((now_r - t->last_rtx_ms) >= 15ULL);
            if (first_fr || repeat_fr) {
                int sent_segs = x2d_net6_tcp_retransmit_sack(n6, 16U);
                if (sent_segs > 0) {
                    t->last_rtx_una = t->snd_una;
                    t->last_rtx_ms = now_r;
                }
            }
        }
    }

    if (dlen > 0) {
        if (seq == t->rcv_nxt) {
            size_t space = X2D_NET6_RX_CAP - t->rx_len;
            size_t cp = dlen < space ? dlen : space;
            if (cp > 0) {
                memcpy(t->rx_buf + t->rx_len, data, cp);
                t->rx_len += cp;
                t->rcv_nxt += (uint32_t)cp;
            }
        }
        x2d_net6_tcp_send_seg(n6, X2D_TCP_ACK, NULL, 0);
    }

    if (flags & X2D_TCP_FIN) {
        fprintf(stderr, "[NET6] RX TCP FIN sport=%u dport=%u seq=%u ack=%u (una=%u nxt=%u rcv=%u dlen=%zu)\n",
                (unsigned)sport, (unsigned)dport, seq, ack, t->snd_una, t->snd_nxt, t->rcv_nxt, dlen);
        if (seq + (uint32_t)dlen == t->rcv_nxt) {
            t->rcv_nxt += 1;
        }
        x2d_net6_tcp_send_seg(n6, X2D_TCP_ACK, NULL, 0);
        t->state = (t->state == X2D_TCP_FIN_WAIT) ? X2D_TCP_CLOSED : X2D_TCP_CLOSE_WAIT;
    }
}

/* Dispatch an incoming IPv6 packet received from AWDL Data frame */
static inline void x2d_net6_input(x2d_net6_t *n6, const uint8_t src_mac[6],
                                  const uint8_t *pkt, size_t len) {
    if (!n6 || !pkt || len < 40) return;
    if ((pkt[0] >> 4) != 6U) return;
    uint16_t plen = x2d_n6_be16(pkt + 4);
    if (40U + plen > len) return;

    uint8_t next_hdr = pkt[6];
    const uint8_t *src_ip = pkt + 8;
    const uint8_t *dst_ip = pkt + 24;
    const uint8_t *payload = pkt + 40;

    /* Accept packets addressed to us or link-local multicast (ff02::*) */
    bool for_us = (memcmp(dst_ip, n6->self_ip, 16) == 0) ||
                  (dst_ip[0] == 0xFF && (dst_ip[1] & 0x0FU) == 0x02U);
    if (!for_us) return;

    if (next_hdr == X2D_IPV6_PROTO_ICMPV6) {
        x2d_net6_handle_icmpv6(n6, src_mac, src_ip, payload, plen);
    } else if (next_hdr == X2D_IPV6_PROTO_UDP && plen >= 8) {
        uint16_t sport = x2d_n6_be16(payload + 0);
        uint16_t dport = x2d_n6_be16(payload + 2);
        uint16_t ulen  = x2d_n6_be16(payload + 4);
        if (ulen >= 8 && ulen <= plen && n6->udp_cb) {
            n6->udp_cb(n6->user, src_ip, sport, dport, payload + 8, ulen - 8);
        }
    } else if (next_hdr == X2D_IPV6_PROTO_TCP) {
        x2d_net6_handle_tcp(n6, src_mac, src_ip, payload, plen);
    }
}

#endif /* X2D_AIRDROP_NET6_H */
