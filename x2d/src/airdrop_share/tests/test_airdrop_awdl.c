/*
 * test_airdrop_awdl.c — Offline unit, golden-vector & loopback tests for
 * x2d_airdrop_awdl.h + x2d_airdrop_net6.h
 */
#define _GNU_SOURCE
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "../x2d_airdrop_awdl.h"
#include "../x2d_airdrop_net6.h"

typedef struct {
    uint8_t last_dst_mac[6];
    uint8_t last_pkt[1600];
    size_t  last_len;
    unsigned tx_count;

    uint8_t udp_src_ip[16];
    uint16_t udp_sport;
    uint16_t udp_dport;
    uint8_t udp_payload[512];
    size_t  udp_len;
    unsigned udp_count;
} mock_wire_t;

static int mock_tx(void *user, const uint8_t dst_mac[6], const uint8_t *pkt, size_t len) {
    mock_wire_t *w = (mock_wire_t *)user;
    memcpy(w->last_dst_mac, dst_mac, 6);
    assert(len <= sizeof(w->last_pkt));
    memcpy(w->last_pkt, pkt, len);
    w->last_len = len;
    w->tx_count++;
    return (int)len;
}

static void mock_udp_rx(void *user, const uint8_t src_ip[16], uint16_t sport,
                        uint16_t dport, const uint8_t *payload, size_t len) {
    mock_wire_t *w = (mock_wire_t *)user;
    memcpy(w->udp_src_ip, src_ip, 16);
    w->udp_sport = sport;
    w->udp_dport = dport;
    assert(len <= sizeof(w->udp_payload));
    memcpy(w->udp_payload, payload, len);
    w->udp_len = len;
    w->udp_count++;
}

static bool has_tlv(const uint8_t *dot11, size_t flen, uint8_t target_type, uint16_t *out_len) {
    size_t pos = 40;
    while (pos + 3 <= flen) {
        uint8_t t = dot11[pos];
        uint16_t l = x2d_awdl_rd16(dot11 + pos + 1);
        pos += 3;
        if (pos + l > flen) break;
        if (t == target_type) {
            if (out_len) *out_len = l;
            return true;
        }
        pos += l;
    }
    return false;
}

static void test_awdl_action_roundtrip(void) {
    const uint8_t x2d_mac[6] = { 0x00, 0x90, 0x4C, 0x12, 0xD0, 0x01 };
    const uint8_t mac_mini[6] = { 0x4E, 0x33, 0x35, 0x43, 0xFE, 0x87 };

    x2d_awdl_ctx_t tx_ctx, rx_ctx;
    x2d_awdl_init(&tx_ctx, mac_mini, "Mac-mini");
    x2d_awdl_init(&rx_ctx, x2d_mac, "Hasselblad-X2D");

    uint8_t frame[512];
    size_t flen = x2d_awdl_build_action(&tx_ctx, X2D_AWDL_SUBTYPE_PSF, 48313357U, frame, sizeof(frame));
    assert(flen > 250);

    /* Default profile (1): HT40 2SS + VHT80 2SS + AWDL v9.3 for iPadOS 27 / macOS 15 / iOS 16+ */
    uint16_t ht_len = 0, vht_len = 0;
    assert(has_tlv(frame, flen, X2D_AWDL_TLV_HT_CAPS, &ht_len) && ht_len == 9);
    assert(has_tlv(frame, flen, X2D_AWDL_TLV_VHT_CAPS, &vht_len) && vht_len == 14);

    /* Legacy 20MHz fallback profile (0): omits VHT Caps */
    tx_ctx.profile = 0;
    uint8_t leg_frame[512];
    size_t leg_len = x2d_awdl_build_action(&tx_ctx, X2D_AWDL_SUBTYPE_PSF, 48313357U, leg_frame, sizeof(leg_frame));
    assert(leg_len > 250);
    assert(!has_tlv(leg_frame, leg_len, X2D_AWDL_TLV_VHT_CAPS, &vht_len));
    tx_ctx.profile = 1;

    /* Wrap into simulated EtherType 0x88B5 packet from firmware */
    uint8_t eth[600];
    memset(eth, 0xFF, 6);
    memcpy(eth + 6, mac_mini, 6);
    eth[12] = 0x88; eth[13] = 0xB5;
    x2d_awdl_wr32(eth + 14, 233779U);
    x2d_awdl_wr32(eth + 18, 0U);
    x2d_awdl_wr16(eth + 22, X2D_AWDL_FLAG_MGMT);
    x2d_awdl_wr16(eth + 24, (uint16_t)flen);
    memcpy(eth + 26, frame, flen);

    x2d_awdl_rx_meta_t meta;
    assert(x2d_awdl_unpack_eth88b5(eth, 26 + flen, &meta));
    assert(meta.rx_tsf == 233779ULL);
    assert(meta.flags == X2D_AWDL_FLAG_MGMT);
    assert(meta.dot11_len == flen);

    uint8_t subtype = 0xFF;
    assert(x2d_awdl_parse_action(&rx_ctx, meta.rx_tsf, meta.dot11, meta.dot11_len, &subtype));
    assert(subtype == X2D_AWDL_SUBTYPE_PSF);
    assert(rx_ctx.peer.valid);
    assert(memcmp(rx_ctx.peer.mac, mac_mini, 6) == 0);
    assert(rx_ctx.peer.tsf_offset == (int64_t)(48313357LL - 233779LL));
    assert(rx_ctx.peer.next_ch == 6);
    assert(rx_ctx.peer.aw_period == 16);
    assert(rx_ctx.peer.ext_len == 110);
    assert(strcmp(rx_ctx.peer.hostname, "Mac-mini") == 0);
    printf("[PASS] test_awdl_action_roundtrip (flen=%zu, HT=9B, VHT=14B, peer=%s)\n",
           flen, rx_ctx.peer.hostname);
}

/* Golden Test Vector: Live Mac Mini Ch 6 PSF + TLV 2 Service Response + EAW 64-TU Slot Scheduler */
static void test_mac_mini_golden_and_eaw_scheduler(void) {
    /* Reconstruct exact live Mac Mini Ch 6 PSF structure captured on X2D (SA=92:c0:d0:90:89:86) */
    uint8_t psf[512];
    size_t pos = 40;
    static const uint8_t hdr40[40] = {
        0xd0, 0x00, 0x00, 0x00, 0xff, 0xff, 0xff, 0xff, 0xff, 0xff,
        0x92, 0xc0, 0xd0, 0x90, 0x89, 0x86, 0x00, 0x25, 0x00, 0xff,
        0x94, 0x73, 0xd0, 0xe5, 0x7f, 0x00, 0x17, 0xf2, 0x08, 0x10,
        0x00, 0x00, 0x74, 0x4f, 0x80, 0xb9, 0x06, 0x4f, 0x80, 0xb9
    };
    memcpy(psf, hdr40, 40);

    /* TLV 4 SyncParams (73 B) from live Mac Mini Ch 6 PSF */
    uint8_t tlv4[73];
    memset(tlv4, 0, sizeof(tlv4));
    tlv4[0] = 6;                    /* next_ch = 6 */
    x2d_awdl_wr16(tlv4 + 1, 42);    /* tx_ctr = 42 TU */
    tlv4[3] = 6;                    /* master_ch = 6 */
    x2d_awdl_wr16(tlv4 + 5, 16);    /* aw_period = 16 TU */
    x2d_awdl_wr16(tlv4 + 7, 110);   /* af_period = 110 TU */
    x2d_awdl_wr16(tlv4 + 9, 0x1800);
    x2d_awdl_wr16(tlv4 + 11, 16);
    x2d_awdl_wr16(tlv4 + 13, 16);
    x2d_awdl_wr16(tlv4 + 15, 0);
    memcpy(tlv4 + 21, hdr40 + 10, 6);
    tlv4[27] = 4;
    x2d_awdl_wr16(tlv4 + 29, 0x2a8d); /* next_aw_seq = 0x2a8d */
    tlv4[33] = 15; tlv4[34] = 1; tlv4[36] = 3;
    pos = x2d_awdl_append_tlv(psf, sizeof(psf), pos, X2D_AWDL_TLV_SYNCPARAMS, tlv4, sizeof(tlv4));

    /* TLV 18 ChanSeq v2 (41 B): slots [60, 0, 149, 0, 0, 0, 0, 0, 6, 0, 149, 0, 0, 0, 0, 0] */
    uint8_t tlv18[41];
    memset(tlv18, 0, sizeof(tlv18));
    tlv18[0] = 15; tlv18[1] = 3; tlv18[3] = 3;
    x2d_awdl_wr16(tlv18 + 4, 0xFFFF);
    tlv18[6 + 0 * 2] = 60;  tlv18[6 + 0 * 2 + 1] = 0x80;
    tlv18[6 + 2 * 2] = 149; tlv18[6 + 2 * 2 + 1] = 0x80;
    tlv18[6 + 8 * 2] = 6;   tlv18[6 + 8 * 2 + 1] = 0x51;
    tlv18[6 + 10 * 2] = 149; tlv18[6 + 10 * 2 + 1] = 0x80;
    pos = x2d_awdl_append_tlv(psf, sizeof(psf), pos, X2D_AWDL_TLV_CHANSEQ2, tlv18, sizeof(tlv18));

    /* TLV 24 Election v2 (40 B) */
    uint8_t tlv24[40];
    memset(tlv24, 0, sizeof(tlv24));
    memcpy(tlv24, hdr40 + 10, 6);
    x2d_awdl_wr32(tlv24 + 12, 0x0854);
    x2d_awdl_wr32(tlv24 + 20, 510);
    pos = x2d_awdl_append_tlv(psf, sizeof(psf), pos, X2D_AWDL_TLV_ELECTION2, tlv24, sizeof(tlv24));

    /* TLV 21 Version */
    const uint8_t tlv21[2] = { 0x93, 0x01 };
    pos = x2d_awdl_append_tlv(psf, sizeof(psf), pos, X2D_AWDL_TLV_VERSION, tlv21, 2);

    /* TLV 2 Service Response (SRV for a1b2c3d4e5f6._airdrop._tcp.local -> port 8770) */
    uint8_t srv_tlv[64];
    const uint8_t srv_name[] = {
        12, 'a','1','b','2','c','3','d','4','e','5','f','6',
        8, '_','a','i','r','d','r','o','p',
        0xC0, 0x0C /* _tcp.local */
    };
    x2d_awdl_wr16(srv_tlv, (uint16_t)sizeof(srv_name));
    memcpy(srv_tlv + 2, srv_name, sizeof(srv_name));
    size_t sp = 2 + sizeof(srv_name);
    srv_tlv[sp++] = 33; /* SRV */
    srv_tlv[sp++] = 0;
    x2d_awdl_wr16(srv_tlv + sp, 8); sp += 2;
    srv_tlv[sp++] = 0; srv_tlv[sp++] = 0; /* prio */
    srv_tlv[sp++] = 0; srv_tlv[sp++] = 0; /* weight */
    srv_tlv[sp++] = (8770 >> 8) & 0xFF; srv_tlv[sp++] = 8770 & 0xFF; /* port 8770 */
    srv_tlv[sp++] = 0xC0; srv_tlv[sp++] = 0x06;
    pos = x2d_awdl_append_tlv(psf, sizeof(psf), pos, X2D_AWDL_TLV_SVC_RESP, srv_tlv, (uint16_t)sp);

    /* TLV 2 Service Response (TXT with flags=1023) */
    uint8_t txt_tlv[64];
    x2d_awdl_wr16(txt_tlv, (uint16_t)sizeof(srv_name));
    memcpy(txt_tlv + 2, srv_name, sizeof(srv_name));
    size_t tp = 2 + sizeof(srv_name);
    txt_tlv[tp++] = 16; /* TXT */
    txt_tlv[tp++] = 0;
    const uint8_t txt_val[] = { 10, 'f','l','a','g','s','=','1','0','2','3' };
    x2d_awdl_wr16(txt_tlv + tp, (uint16_t)sizeof(txt_val)); tp += 2;
    memcpy(txt_tlv + tp, txt_val, sizeof(txt_val)); tp += sizeof(txt_val);
    pos = x2d_awdl_append_tlv(psf, sizeof(psf), pos, X2D_AWDL_TLV_SVC_RESP, txt_tlv, (uint16_t)tp);

    const uint8_t x2d_mac[6] = { 0x00, 0x90, 0x4C, 0x12, 0xD0, 0x01 };
    x2d_awdl_ctx_t ctx;
    x2d_awdl_init(&ctx, x2d_mac, "Hasselblad-X2D");

    uint8_t stype = 0xFF;
    uint64_t rx_tsf = 1000000ULL;
    assert(x2d_awdl_parse_action(&ctx, rx_tsf, psf, pos, &stype));
    assert(stype == X2D_AWDL_SUBTYPE_PSF);
    assert(ctx.peer.next_ch == 6 && ctx.peer.tx_ctr == 42 && ctx.peer.next_aw_seq == 0x2a8d);
    assert(ctx.peer.election_metric == 510 && ctx.peer.version == 0x93);
    assert(ctx.peer.chanseq_slots[0] == 60 && ctx.peer.chanseq_slots[2] == 149 &&
           ctx.peer.chanseq_slots[8] == 6 && ctx.peer.chanseq_slots[10] == 149);
    assert(ctx.peer.has_airdrop_svc);
    assert(ctx.peer.airdrop_port == 8770);
    assert(ctx.peer.airdrop_flags == 1023);
    assert(strcmp(ctx.peer.airdrop_instance, "a1b2c3d4e5f6") == 0);

    /* Verify EAW 64-TU slot scheduler hits Ch 149 within one 1.048s cycle */
    uint8_t slot = 0;
    uint32_t wait_us = 0xFFFFFFFFU;
    uint8_t ch_now = x2d_awdl_calc_slot(&ctx.peer, rx_tsf + 42ULL * 1024ULL, 149, &slot, &wait_us);
    assert(wait_us <= 1048576U);
    uint8_t ch_at_target = x2d_awdl_calc_slot(&ctx.peer, rx_tsf + 42ULL * 1024ULL + wait_us + 1000ULL,
                                              149, &slot, NULL);
    assert(ch_at_target == 149);
    printf("[PASS] test_mac_mini_golden_and_eaw_scheduler (ch_now=%u, wait_149=%u us -> slot=%u ch=149, port=%u flags=%u)\n",
           ch_now, wait_us, slot, ctx.peer.airdrop_port, ctx.peer.airdrop_flags);
}

static void test_awdl_data_and_udp_mdns(void) {
    const uint8_t x2d_mac[6] = { 0x00, 0x90, 0x4C, 0x12, 0xD0, 0x01 };
    const uint8_t mac_mini[6] = { 0x4E, 0x33, 0x35, 0x43, 0xFE, 0x87 };

    x2d_awdl_ctx_t awdl;
    x2d_awdl_init(&awdl, x2d_mac, "Hasselblad-X2D");

    mock_wire_t w_tx, w_rx;
    memset(&w_tx, 0, sizeof(w_tx));
    memset(&w_rx, 0, sizeof(w_rx));

    x2d_net6_t n_x2d, n_mac;
    x2d_net6_init(&n_x2d, x2d_mac, mock_tx, mock_udp_rx, &w_tx);
    x2d_net6_init(&n_mac, mac_mini, mock_tx, mock_udp_rx, &w_rx);

    assert(n_x2d.self_ip[0] == 0xFE && n_x2d.self_ip[1] == 0x80);
    assert(n_x2d.self_ip[8] == (0x00 ^ 0x02) && n_x2d.self_ip[11] == 0xFF && n_x2d.self_ip[12] == 0xFE);

    const uint8_t mdns_msg[] = "AIRDROP_MDNS_TEST_PAYLOAD";
    uint8_t mcast_mac[6];
    x2d_net6_mcast_mac(X2D_IPV6_MDNS_MCAST, mcast_mac);
    assert(memcmp(mcast_mac, X2D_AWDL_MDNS_MAC, 6) == 0);

    assert(x2d_net6_send_udp(&n_x2d, mcast_mac, X2D_IPV6_MDNS_MCAST, 5353, 5353,
                             mdns_msg, sizeof(mdns_msg)) > 0);
    assert(w_tx.tx_count == 1);

    uint8_t dot11[1600];
    size_t dlen = x2d_awdl_encap_ipv6(&awdl, mcast_mac, w_tx.last_pkt, w_tx.last_len,
                                      dot11, sizeof(dot11));
    assert(dlen == 42 + w_tx.last_len);
    assert(memcmp(dot11 + 16, X2D_AWDL_BSSID, 6) == 0);

    uint8_t src_mac[6];
    const uint8_t *rx_ip6 = NULL;
    size_t rx_ip6_len = 0;
    assert(x2d_awdl_decap_ipv6(dot11, dlen, src_mac, &rx_ip6, &rx_ip6_len));
    assert(memcmp(src_mac, x2d_mac, 6) == 0);
    assert(rx_ip6_len == w_tx.last_len);

    x2d_net6_input(&n_mac, src_mac, rx_ip6, rx_ip6_len);
    assert(w_rx.udp_count == 1);
    assert(w_rx.udp_sport == 5353 && w_rx.udp_dport == 5353);
    assert(w_rx.udp_len == sizeof(mdns_msg));
    assert(memcmp(w_rx.udp_payload, mdns_msg, sizeof(mdns_msg)) == 0);
    printf("[PASS] test_awdl_data_and_udp_mdns (802.11 len=%zu, udp=%zu B)\n", dlen, w_rx.udp_len);
}

static void test_icmpv6_ndp_and_tcp6(void) {
    const uint8_t x2d_mac[6] = { 0x00, 0x90, 0x4C, 0x12, 0xD0, 0x01 };
    const uint8_t mac_mini[6] = { 0x4E, 0x33, 0x35, 0x43, 0xFE, 0x87 };

    mock_wire_t w;
    memset(&w, 0, sizeof(w));
    x2d_net6_t n_x2d;
    x2d_net6_init(&n_x2d, x2d_mac, mock_tx, mock_udp_rx, &w);

    uint8_t mac_ip[16];
    x2d_net6_mac_to_ll(mac_mini, mac_ip);

    uint8_t ns_pkt[40 + 24];
    x2d_net6_write_hdr(ns_pkt, mac_ip, n_x2d.self_ip, X2D_IPV6_PROTO_ICMPV6, 24, 255);
    memset(ns_pkt + 40, 0, 24);
    ns_pkt[40] = X2D_ICMPV6_NS;
    memcpy(ns_pkt + 48, n_x2d.self_ip, 16);
    x2d_net6_input(&n_x2d, mac_mini, ns_pkt, sizeof(ns_pkt));
    assert(w.tx_count == 1);
    assert(w.last_pkt[6] == X2D_IPV6_PROTO_ICMPV6);
    assert(w.last_pkt[40] == X2D_ICMPV6_NA);
    assert(memcmp(w.last_pkt + 40 + 26, x2d_mac, 6) == 0);

    assert(x2d_net6_tcp_connect(&n_x2d, mac_mini, mac_ip, 40001, 8770, 1000) > 0);
    assert(n_x2d.tcp.state == X2D_TCP_SYN_SENT);
    assert(w.last_pkt[40 + 13] == X2D_TCP_SYN);

    uint8_t synack[40 + 20];
    x2d_net6_write_hdr(synack, mac_ip, n_x2d.self_ip, X2D_IPV6_PROTO_TCP, 20, 64);
    memset(synack + 40, 0, 20);
    x2d_n6_wr_be16(synack + 40, 8770);
    x2d_n6_wr_be16(synack + 42, 40001);
    x2d_n6_wr_be32(synack + 44, 5000);
    x2d_n6_wr_be32(synack + 48, 1001);
    synack[40 + 12] = 0x50;
    synack[40 + 13] = X2D_TCP_SYN | X2D_TCP_ACK;
    x2d_net6_input(&n_x2d, mac_mini, synack, sizeof(synack));
    assert(n_x2d.tcp.state == X2D_TCP_ESTABLISHED);
    assert(n_x2d.tcp.rcv_nxt == 5001);

    const uint8_t req[] = "POST /Discover HTTP/1.1\r\n\r\n";
    assert(x2d_net6_tcp_send(&n_x2d, req, sizeof(req) - 1) == (int)(sizeof(req) - 1));
    assert(n_x2d.tcp.snd_nxt == 1001 + (sizeof(req) - 1));

    const uint8_t resp[] = "HTTP/1.1 200 OK\r\n";
    uint8_t resp_pkt[40 + 20 + 64];
    size_t rlen = sizeof(resp) - 1;
    x2d_net6_write_hdr(resp_pkt, mac_ip, n_x2d.self_ip, X2D_IPV6_PROTO_TCP, (uint16_t)(20 + rlen), 64);
    memset(resp_pkt + 40, 0, 20);
    x2d_n6_wr_be16(resp_pkt + 40, 8770);
    x2d_n6_wr_be16(resp_pkt + 42, 40001);
    x2d_n6_wr_be32(resp_pkt + 44, 5001);
    x2d_n6_wr_be32(resp_pkt + 48, n_x2d.tcp.snd_nxt);
    resp_pkt[40 + 12] = 0x50;
    resp_pkt[40 + 13] = X2D_TCP_ACK | X2D_TCP_PSH;
    memcpy(resp_pkt + 60, resp, rlen);
    x2d_net6_input(&n_x2d, mac_mini, resp_pkt, 60 + rlen);

    uint8_t out[64];
    size_t got = x2d_net6_tcp_read(&n_x2d, out, sizeof(out));
    assert(got == rlen && memcmp(out, resp, rlen) == 0);

    assert(x2d_net6_tcp_close(&n_x2d) > 0);
    assert(n_x2d.tcp.state == X2D_TCP_FIN_WAIT);
    printf("[PASS] test_icmpv6_ndp_and_tcp6 (NA reply + TCP 3-way handshake + %zu B RX)\n", got);
}

static void test_ipados27_compat_and_tx88b6(void) {
    /* 1. Verify full-MSS (1380 B) 0x88B6 TX frame fits <= 1514 B Ethernet MTU */
    const uint8_t x2d_mac[6]  = { 0x00, 0x90, 0x4C, 0x12, 0xD0, 0x01 };
    const uint8_t ipad_mac[6] = { 0x7E, 0x60, 0x12, 0x56, 0xAD, 0x92 };
    uint8_t ipad_ip[16];
    x2d_net6_mac_to_ll(ipad_mac, ipad_ip);

    x2d_awdl_ctx_t awdl;
    x2d_awdl_init(&awdl, x2d_mac, "Hasselblad-X2D");
    uint8_t dummy_ip6[40 + 20 + X2D_NET6_TCP_MSS];
    memset(dummy_ip6, 0, sizeof(dummy_ip6));
    dummy_ip6[0] = 0x60;
    uint8_t dot11[1600];
    size_t flen = x2d_awdl_encap_ipv6(&awdl, ipad_mac, dummy_ip6, sizeof(dummy_ip6), dot11, sizeof(dot11));
    assert(flen == 42U + sizeof(dummy_ip6));
    uint8_t eth[1520];
    size_t elen = x2d_awdl_pack_tx88b6(x2d_mac, X2D_AWDL_RSPEC_VHT80_2S7, dot11, flen, eth, sizeof(eth));
    assert(elen == 20U + flen && elen <= 1514U);

    /* 2. Verify SYN advertises RX_MSS=1320 so iPadOS 27 QoS+Timestamp (42+40+32+1320=1434) <= 1480 B FW cap */
    mock_wire_t m;
    memset(&m, 0, sizeof(m));
    x2d_net6_t n_x2d;
    x2d_net6_init(&n_x2d, x2d_mac, mock_tx, mock_udp_rx, &m);
    assert(x2d_net6_tcp_connect(&n_x2d, ipad_mac, ipad_ip, 45001, 8770, 2000) > 0);
    assert(m.last_len >= 40 + 32);
    assert(m.last_pkt[40 + 20] == 2 && m.last_pkt[40 + 21] == 4);
    uint16_t adv_mss = x2d_n6_be16(m.last_pkt + 40 + 22);
    assert(adv_mss == X2D_NET6_TCP_RX_MSS);
    assert(42U + 40U + 32U + adv_mss <= 1480U);

    /* Complete handshake */
    uint8_t synack[40 + 20];
    x2d_net6_write_hdr(synack, ipad_ip, n_x2d.self_ip, X2D_IPV6_PROTO_TCP, 20, 64);
    memset(synack + 40, 0, 20);
    x2d_n6_wr_be16(synack + 40, 8770);
    x2d_n6_wr_be16(synack + 42, 45001);
    x2d_n6_wr_be32(synack + 44, 9000);
    x2d_n6_wr_be32(synack + 48, 2001);
    synack[40 + 12] = 0x50;
    synack[40 + 13] = X2D_TCP_SYN | X2D_TCP_ACK;
    x2d_net6_input(&n_x2d, ipad_mac, synack, sizeof(synack));
    assert(n_x2d.tcp.state == X2D_TCP_ESTABLISHED);

    /* 3. Verify ACK with TCP Timestamp (doff=32) + SACK sets sack_cnt=1, and subsequent
     *    Timestamp-only ACK (doff=32, no SACK) clears stale sack_cnt back to 0! */
    uint8_t payload[2 * X2D_NET6_TCP_MSS];
    memset(payload, 'X', sizeof(payload));
    assert(x2d_net6_tcp_send(&n_x2d, payload, sizeof(payload)) == (int)sizeof(payload));

    uint8_t ack_ts_sack[40 + 44];
    x2d_net6_write_hdr(ack_ts_sack, ipad_ip, n_x2d.self_ip, X2D_IPV6_PROTO_TCP, 44, 64);
    memset(ack_ts_sack + 40, 0, 44);
    x2d_n6_wr_be16(ack_ts_sack + 40, 8770);
    x2d_n6_wr_be16(ack_ts_sack + 42, 45001);
    x2d_n6_wr_be32(ack_ts_sack + 44, 9001);
    x2d_n6_wr_be32(ack_ts_sack + 48, 2001);
    ack_ts_sack[40 + 12] = (44 / 4) << 4;
    ack_ts_sack[40 + 13] = X2D_TCP_ACK;
    /* NOP, NOP, TS(10B), NOP, NOP, SACK(10B: 1 block) */
    ack_ts_sack[40 + 20] = 1; ack_ts_sack[40 + 21] = 1;
    ack_ts_sack[40 + 22] = 8; ack_ts_sack[40 + 23] = 10;
    ack_ts_sack[40 + 32] = 1; ack_ts_sack[40 + 33] = 1;
    ack_ts_sack[40 + 34] = 5; ack_ts_sack[40 + 35] = 10;
    x2d_n6_wr_be32(ack_ts_sack + 40 + 36, 2001 + X2D_NET6_TCP_MSS);
    x2d_n6_wr_be32(ack_ts_sack + 40 + 40, 2001 + 2 * X2D_NET6_TCP_MSS);
    x2d_net6_input(&n_x2d, ipad_mac, ack_ts_sack, sizeof(ack_ts_sack));
    assert(n_x2d.tcp.sack_cnt == 1);

    uint8_t ack_ts_only[40 + 32];
    x2d_net6_write_hdr(ack_ts_only, ipad_ip, n_x2d.self_ip, X2D_IPV6_PROTO_TCP, 32, 64);
    memset(ack_ts_only + 40, 0, 32);
    x2d_n6_wr_be16(ack_ts_only + 40, 8770);
    x2d_n6_wr_be16(ack_ts_only + 42, 45001);
    x2d_n6_wr_be32(ack_ts_only + 44, 9001);
    x2d_n6_wr_be32(ack_ts_only + 48, 2001 + X2D_NET6_TCP_MSS);
    ack_ts_only[40 + 12] = (32 / 4) << 4;
    ack_ts_only[40 + 13] = X2D_TCP_ACK;
    ack_ts_only[40 + 20] = 1; ack_ts_only[40 + 21] = 1;
    ack_ts_only[40 + 22] = 8; ack_ts_only[40 + 23] = 10;
    x2d_net6_input(&n_x2d, ipad_mac, ack_ts_only, sizeof(ack_ts_only));
    assert(n_x2d.tcp.sack_cnt == 0);
    assert(n_x2d.tcp.snd_una == 2001 + X2D_NET6_TCP_MSS);

    printf("[PASS] test_ipados27_compat_and_tx88b6 (tx88b6=%zu B, rx_mss=%u, ts-ack sack clear OK)\n",
           elen, (unsigned)adv_mss);
}

static void test_route_b_ampdu_and_addba(void) {
    uint8_t self_mac[6] = { 0x48, 0x1C, 0xB9, 0x70, 0x11, 0xD9 };
    uint8_t peer_mac[6] = { 0x1E, 0x22, 0xBA, 0xA9, 0xCC, 0x7F };
    x2d_awdl_ctx_t ctx;
    x2d_awdl_init(&ctx, self_mac, "Hasselblad-X2D");

    /* 1. Verify 0x88B6 AMPDU flag packing (flags = X2D_TX88B6_FLAG_AMPDU vs 0) */
    uint8_t dummy_dot11[42];
    memset(dummy_dot11, 0, sizeof(dummy_dot11));
    dummy_dot11[0] = 0x88;
    uint8_t eth[128];
    size_t elen = x2d_awdl_pack_tx88b6_flags(self_mac, X2D_TX88B6_FLAG_AMPDU,
                                             X2D_AWDL_RSPEC_VHT80_2S9_SGI,
                                             dummy_dot11, sizeof(dummy_dot11),
                                             eth, sizeof(eth));
    assert(elen == 20U + sizeof(dummy_dot11));
    assert(eth[12] == 0x88 && eth[13] == 0xB6);
    assert(x2d_awdl_rd16(eth + 14) == X2D_TX88B6_FLAG_AMPDU);
    assert(x2d_awdl_rd32(eth + 16) == X2D_AWDL_RSPEC_VHT80_2S9_SGI);

    /* 2. Verify AWDL ADDBA Request builder (33 B, AWDL BSSID, immediate BA, TID=0, win=64, ssn) */
    uint8_t addba_req[64];
    size_t rlen = x2d_awdl_build_addba_req(&ctx, peer_mac, 7U, 0U, 64U, 0x123U,
                                           addba_req, sizeof(addba_req));
    assert(rlen == 33U);
    assert(addba_req[0] == 0xD0 && addba_req[1] == 0x00);
    assert(memcmp(addba_req + 4, peer_mac, 6) == 0);
    assert(memcmp(addba_req + 10, self_mac, 6) == 0);
    assert(memcmp(addba_req + 16, X2D_AWDL_BSSID, 6) == 0);
    assert(addba_req[24] == 0x03 && addba_req[25] == 0x00 && addba_req[26] == 7U);
    uint16_t param = x2d_awdl_rd16(addba_req + 27);
    assert((param & 0x0002U) == 0x0002U);       /* Immediate BA */
    assert(((param >> 2) & 0x0FU) == 0U);       /* TID 0 */
    assert(((param >> 6) & 0x03FFU) == 64U);    /* Buffer size 64 */
    assert(x2d_awdl_rd16(addba_req + 29) == 0U);
    assert(x2d_awdl_rd16(addba_req + 31) == (uint16_t)(0x123U << 4));

    /* 3. Verify AWDL ADDBA Response parser (valid + rejection of wrong BSSID / action) */
    uint8_t addba_resp[33];
    memset(addba_resp, 0, sizeof(addba_resp));
    addba_resp[0] = 0xD0;
    memcpy(addba_resp + 4, self_mac, 6);
    memcpy(addba_resp + 10, peer_mac, 6);
    memcpy(addba_resp + 16, X2D_AWDL_BSSID, 6);
    addba_resp[24] = 0x03; /* BlockAck */
    addba_resp[25] = 0x01; /* ADDBA Response */
    addba_resp[26] = 7U;
    x2d_awdl_wr16(addba_resp + 27, 0U); /* status = SUCCESS */
    x2d_awdl_wr16(addba_resp + 29, (uint16_t)(0x0002U | (0U << 2) | (32U << 6)));

    uint8_t src[6] = {0};
    uint16_t st = 99, win = 0;
    uint8_t tid = 99;
    assert(x2d_awdl_parse_addba_resp(addba_resp, sizeof(addba_resp), src, &st, &tid, &win));
    assert(memcmp(src, peer_mac, 6) == 0 && st == 0 && tid == 0 && win == 32);

    /* Wrong BSSID must be rejected */
    addba_resp[16] = 0xAA;
    assert(!x2d_awdl_parse_addba_resp(addba_resp, sizeof(addba_resp), src, &st, &tid, &win));

    printf("[PASS] test_route_b_ampdu_and_addba (flags=0x%04x, addba_req=%zu B, resp win=%u)\n",
           (unsigned)X2D_TX88B6_FLAG_AMPDU, rlen, (unsigned)win);
}

int main(void) {
    test_awdl_action_roundtrip();
    test_mac_mini_golden_and_eaw_scheduler();
    test_awdl_data_and_udp_mdns();
    test_icmpv6_ndp_and_tcp6();
    test_ipados27_compat_and_tx88b6();
    test_route_b_ampdu_and_addba();
    printf("ALL AWDL + IPv6 STACK TESTS PASSED!\n");
    return 0;
}
