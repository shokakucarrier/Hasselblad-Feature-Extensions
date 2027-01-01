/* Host unit & loopback integration tests for x2d/src/airdrop_share. */
#define _GNU_SOURCE
#include <assert.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

#include "../x2d_airdrop_ble.h"
#include "../x2d_airdrop_bplist.h"
#include "../x2d_airdrop_client.h"
#include "../x2d_airdrop_dvzip.h"
#include "../x2d_airdrop_mdns.h"

static void test_ble_wake_payloads(void) {
    uint8_t manu[X2D_APPLE_AIRDROP_MANU_LEN];
    size_t mlen = x2d_airdrop_build_apple_wake_manu(manu, NULL);
    assert(mlen == 22u);
    assert(manu[0] == 0x4Cu && manu[1] == 0x00u); /* Apple Company ID */
    assert(manu[2] == 0x05u && manu[3] == 0x12u); /* AirDrop type + 18-byte len */
    assert(manu[12] == 0x01u);

    uint8_t cfg[X2D_AIRDROP_BSA_DM_SET_CONFIG_LEN];
    assert(x2d_airdrop_bsa_build_adv_start(cfg, manu, mlen, 0x0030u, 0x0060u) == 0);
    uint32_t mask = (uint32_t)cfg[0] | ((uint32_t)cfg[1] << 8) |
                    ((uint32_t)cfg[2] << 16) | ((uint32_t)cfg[3] << 24);
    assert((mask & X2D_BSA_DM_MASK_BLE_VISIBILITY) != 0u);
    assert((mask & X2D_BSA_DM_MASK_BLE_ADV_CONFIG) != 0u);
    assert((mask & X2D_BSA_DM_MASK_BLE_ADV_PARAM) != 0u);
    assert(cfg[0x004] == 1u); /* tBSA_DM_SET_CONFIG.enable = TRUE */
    assert(cfg[0x208] == 1u && cfg[0x209] == 0u && cfg[0x20A] == 1u);
    assert(cfg[0x220] == 22u);
    assert(cfg[0x221] == 0x06u); /* BLE General Discoverable | BR/EDR Not Supported */
    assert(memcmp(cfg + 0x222, manu, 22u) == 0);
    assert(cfg[0x244] == (X2D_BSA_BLE_AD_MASK_FLAGS | X2D_BSA_BLE_AD_MASK_MANU));
    assert(cfg[0x340] == 0x30u && cfg[0x342] == 0x60u);

    x2d_airdrop_bsa_build_adv_stop(cfg);
    assert(cfg[0x208] == 0u && cfg[0x209] == 0u);
    printf("[PASS] test_ble_wake_payloads\n");
}

static void test_bplist_roundtrip(void) {
    struct X2dBpBuf disc;
    assert(x2d_airdrop_build_discover_plist(&disc) == 0);
    assert(disc.len >= 40u && memcmp(disc.data, "bplist00", 8u) == 0);
    struct X2dBpReader rd;
    assert(x2d_bp_reader_init(&rd, disc.data, disc.len) == 0);
    x2d_bp_buf_free(&disc);

    struct X2dAirDropFileMeta meta = {
        .file_name = "B0000123.3FR",
        .uti_type = NULL,
        .bom_path = "./B0000123.3FR"
    };
    struct X2dBpBuf ask;
    assert(x2d_airdrop_build_ask_plist(&ask, "Hasselblad X2D 100C", "X2D 100C", "deadbeefcafe",
                                       &meta, 1u, NULL, 0u) == 0);
    assert(x2d_bp_reader_init(&rd, ask.data, ask.len) == 0);
    char sname[64] = {0}, smodel[64] = {0}, bundle[64] = {0};
    assert(x2d_bp_dict_get_string(&rd, "SenderComputerName", sname, sizeof(sname)) == 0);
    assert(strcmp(sname, "Hasselblad X2D 100C") == 0);
    assert(x2d_bp_dict_get_string(&rd, "SenderModelName", smodel, sizeof(smodel)) == 0);
    assert(strcmp(smodel, "X2D 100C") == 0);
    assert(x2d_bp_dict_get_string(&rd, "BundleID", bundle, sizeof(bundle)) == 0);
    assert(strcmp(bundle, "com.apple.finder") == 0);
    x2d_bp_buf_free(&ask);

    /* Non-ASCII UTF-16BE string roundtrip */
    struct X2dBpWriter w;
    x2d_bp_writer_init(&w);
    int k = x2d_bp_add_string(&w, "ReceiverComputerName");
    int v = x2d_bp_add_string(&w, "Kaine的Mac mini");
    int root = x2d_bp_add_dict(&w, &k, &v, 1u);
    assert(x2d_bp_finish(&w, root) == 0);
    assert(x2d_bp_reader_init(&rd, w.body.data, w.body.len) == 0);
    char rname[64] = {0};
    assert(x2d_bp_dict_get_string(&rd, "ReceiverComputerName", rname, sizeof(rname)) == 0);
    assert(strcmp(rname, "Kaine的Mac mini") == 0);
    x2d_bp_writer_free(&w);
    printf("[PASS] test_bplist_roundtrip\n");
}

static int collect_buf_cb(void *ctx, const uint8_t *data, size_t len) {
    struct X2dBpBuf *b = (struct X2dBpBuf *)ctx;
    x2d_bp_buf_put(b, data, len);
    return b->err ? -1 : 0;
}

static void test_dvzip_cpio_stream(void) {
    const char *tmp_path = "/tmp/x2d_airdrop_test_sample.jpg";
    const char payload[] = "HASSELBLAD-X2D-100C-TEST-JPEG-PAYLOAD-0123456789";
    FILE *fp = fopen(tmp_path, "wb");
    assert(fp != NULL);
    fwrite(payload, 1u, sizeof(payload) - 1u, fp);
    fclose(fp);

    struct X2dZlibApi z;
    assert(x2d_zlib_load(&z) == 0);

    struct X2dBpBuf wire;
    x2d_bp_buf_init(&wire);
    uint64_t total_wire = 0;
    const char *files[1] = {tmp_path};
    assert(x2d_airdrop_stream_files_dvzip(&z, files, 1u, collect_buf_cb, &wire, &total_wire) == 0);
    assert(total_wire == wire.len && wire.len > 8u);

    /* Unpack DVZip frame [u32 BE len][zlib] and verify ODC CPIO ("070707") + payload + TRAILER!!! */
    uint32_t clen = ((uint32_t)wire.data[0] << 24) | ((uint32_t)wire.data[1] << 16) |
                    ((uint32_t)wire.data[2] << 8) | wire.data[3];
    assert(clen + 4u == wire.len);

    uint8_t raw[4096];
    unsigned long raw_len = sizeof(raw);
    assert(z.uncompress(raw, &raw_len, wire.data + 4, clen) == 0);
    assert(memcmp(raw, "070707", 6u) == 0);
    assert(memmem(raw, raw_len, "./x2d_airdrop_test_sample.jpg", 29u) != NULL);
    assert(memmem(raw, raw_len, payload, sizeof(payload) - 1u) != NULL);
    assert(memmem(raw, raw_len, "TRAILER!!!", 10u) != NULL);

    x2d_bp_buf_free(&wire);
    x2d_zlib_close(&z);
    unlink(tmp_path);
    printf("[PASS] test_dvzip_cpio_stream (wire=%llu B -> cpio=%lu B)\n",
           (unsigned long long)total_wire, raw_len);
}

static void test_mdns_parser(void) {
    uint8_t q[64];
    int qlen = x2d_airdrop_mdns_build_query(q, sizeof(q), 1);
    assert(qlen == 37);

    /* Construct a synthetic mDNS response with PTR + SRV + TXT + AAAA */
    uint8_t pkt[512];
    memset(pkt, 0, sizeof(pkt));
    x2d_mdns_put16(pkt + 2, 0x8400u); /* QR=1, AA=1 */
    x2d_mdns_put16(pkt + 6, 4u);      /* ANCOUNT=4 */
    size_t p = 12u;

    /* 1. PTR: _airdrop._tcp.local -> aabbccddeeff._airdrop._tcp.local */
    size_t off_svc = p;
    static const uint8_t svc[] = {8,'_','a','i','r','d','r','o','p', 4,'_','t','c','p', 5,'l','o','c','a','l', 0};
    memcpy(pkt + p, svc, sizeof(svc)); p += sizeof(svc);
    x2d_mdns_put16(pkt + p, X2D_MDNS_TYPE_PTR); p += 2;
    x2d_mdns_put16(pkt + p, 1u); p += 2;
    p += 4; /* TTL */
    x2d_mdns_put16(pkt + p, 15u); p += 2;
    size_t off_inst = p;
    pkt[p++] = 12; memcpy(pkt + p, "aabbccddeeff", 12); p += 12;
    pkt[p++] = 0xC0u; pkt[p++] = (uint8_t)off_svc;

    /* 2. SRV: <inst> -> Mac-mini.local:8770 */
    pkt[p++] = 0xC0u; pkt[p++] = (uint8_t)off_inst;
    x2d_mdns_put16(pkt + p, X2D_MDNS_TYPE_SRV); p += 2;
    x2d_mdns_put16(pkt + p, 1u); p += 2;
    p += 4;
    x2d_mdns_put16(pkt + p, 6u + 16u); p += 2;
    p += 4; /* prio + weight */
    x2d_mdns_put16(pkt + p, 8770u); p += 2;
    size_t off_host = p;
    static const uint8_t host[] = {8,'M','a','c','-','m','i','n','i', 5,'l','o','c','a','l', 0};
    memcpy(pkt + p, host, sizeof(host)); p += sizeof(host);

    /* 3. TXT: <inst> -> "flags=979" */
    pkt[p++] = 0xC0u; pkt[p++] = (uint8_t)off_inst;
    x2d_mdns_put16(pkt + p, X2D_MDNS_TYPE_TXT); p += 2;
    x2d_mdns_put16(pkt + p, 1u); p += 2;
    p += 4;
    x2d_mdns_put16(pkt + p, 10u); p += 2;
    pkt[p++] = 9; memcpy(pkt + p, "flags=979", 9); p += 9;

    /* 4. AAAA: Mac-mini.local -> fe80::1234 */
    pkt[p++] = 0xC0u; pkt[p++] = (uint8_t)off_host;
    x2d_mdns_put16(pkt + p, X2D_MDNS_TYPE_AAAA); p += 2;
    x2d_mdns_put16(pkt + p, 1u); p += 2;
    p += 4;
    x2d_mdns_put16(pkt + p, 16u); p += 2;
    uint8_t ip6[16] = {0xfe,0x80,0,0,0,0,0,0,0,0,0,0,0,0,0x12,0x34};
    memcpy(pkt + p, ip6, 16u); p += 16u;

    struct X2dAirDropPeer peers[4];
    size_t n = 0;
    assert(x2d_airdrop_mdns_parse_packet(pkt, p, peers, &n, 4u) == 0);
    assert(n == 1u);
    assert(strcmp(peers[0].instance, "aabbccddeeff._airdrop._tcp.local") == 0);
    assert(strcmp(peers[0].target, "Mac-mini.local") == 0);
    assert(peers[0].port == 8770u);
    assert(peers[0].has_flags && peers[0].flags == 979u);
    assert(peers[0].has_ipv6 && memcmp(peers[0].ipv6, ip6, 16u) == 0);
    printf("[PASS] test_mdns_parser\n");
}

/* Mock loopback AirDrop server verifying /Discover -> /Ask -> /Upload */
struct MockSrvArg {
    int lfd;
    int upload_bytes;
};

static void *mock_airdrop_server(void *arg) {
    struct MockSrvArg *a = (struct MockSrvArg *)arg;
    /* Conn #1: /Discover (Connection: close); Conn #2: /Ask + /Upload (keep-alive) */
    for (int conn_idx = 0; conn_idx < 2; ++conn_idx) {
        int cfd = accept(a->lfd, NULL, NULL);
        if (cfd < 0) return NULL;
        for (int step = 0; step < 3; ++step) {
            char buf[8192];
            ssize_t n = recv(cfd, buf, sizeof(buf) - 1u, 0);
            if (n <= 0) break;
            buf[n] = '\0';

            if (strncmp(buf, "POST /Discover ", 15) == 0) {
                struct X2dBpWriter w;
                x2d_bp_writer_init(&w);
                int k[2] = {x2d_bp_add_string(&w, "ReceiverComputerName"), x2d_bp_add_string(&w, "ReceiverModelName")};
                int v[2] = {x2d_bp_add_string(&w, "Kaine Mac mini"), x2d_bp_add_string(&w, "Mac14,3")};
                int root = x2d_bp_add_dict(&w, k, v, 2u);
                x2d_bp_finish(&w, root);
                char hdr[256];
                int hl = snprintf(hdr, sizeof(hdr),
                                  "HTTP/1.1 200 OK\r\nContent-Length: %zu\r\nConnection: close\r\n\r\n",
                                  w.body.len);
                send(cfd, hdr, (size_t)hl, 0);
                send(cfd, w.body.data, w.body.len, 0);
                x2d_bp_writer_free(&w);
                break;
            } else if (strncmp(buf, "POST /Ask ", 10) == 0) {
                const char *ok = "HTTP/1.1 200 OK\r\nContent-Length: 0\r\nConnection: keep-alive\r\n\r\n";
                send(cfd, ok, strlen(ok), 0);
            } else if (strncmp(buf, "POST /Upload ", 13) == 0) {
                a->upload_bytes = (int)n;
                /* Drain until terminating "0\r\n\r\n" chunk */
                while (!memmem(buf, (size_t)n, "0\r\n\r\n", 5u)) {
                    ssize_t r = recv(cfd, buf, sizeof(buf) - 1u, 0);
                    if (r <= 0) break;
                    n = r;
                    a->upload_bytes += (int)r;
                }
                const char *ok = "HTTP/1.1 200 OK\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";
                send(cfd, ok, strlen(ok), 0);
                break;
            }
        }
        close(cfd);
    }
    return NULL;
}

static void test_loopback_protocol(void) {
    int lfd = socket(AF_INET, SOCK_STREAM, 0);
    assert(lfd >= 0);
    int one = 1;
    setsockopt(lfd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    struct sockaddr_in sa;
    memset(&sa, 0, sizeof(sa));
    sa.sin_family = AF_INET;
    sa.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    sa.sin_port = 0;
    assert(bind(lfd, (struct sockaddr *)&sa, sizeof(sa)) == 0);
    socklen_t slen = sizeof(sa);
    assert(getsockname(lfd, (struct sockaddr *)&sa, &slen) == 0);
    uint16_t port = ntohs(sa.sin_port);
    assert(listen(lfd, 4) == 0);

    struct MockSrvArg arg = {.lfd = lfd, .upload_bytes = 0};
    pthread_t th;
    assert(pthread_create(&th, NULL, mock_airdrop_server, &arg) == 0);

    const char *tmp = "/tmp/x2d_airdrop_loopback.jpg";
    FILE *fp = fopen(tmp, "wb");
    assert(fp != NULL);
    for (int i = 0; i < 2048; ++i) fputc((i * 37) & 0xFF, fp);
    fclose(fp);

    const char *files[1] = {tmp};
    struct X2dAirDropSendResult res;
    int rc = x2d_airdrop_send_files("127.0.0.1", port, NULL, "Hasselblad X2D 100C",
                                    files, 1u, 0, &res);
    pthread_join(th, NULL);
    close(lfd);
    unlink(tmp);

    assert(rc == 0);
    assert(res.discover_http == 200);
    assert(strcmp(res.receiver_name, "Kaine Mac mini") == 0);
    assert(res.ask_http == 200);
    assert(res.upload_http == 200);
    assert(res.uploaded_wire_bytes > 0u);
    printf("[PASS] test_loopback_protocol (peer=%s, wire=%llu B)\n",
           res.receiver_name, (unsigned long long)res.uploaded_wire_bytes);
}

int main(void) {
    test_ble_wake_payloads();
    test_bplist_roundtrip();
    test_dvzip_cpio_stream();
    test_mdns_parser();
    test_loopback_protocol();
    printf("ALL AIRDROP_SHARE TESTS PASSED!\n");
    return 0;
}
