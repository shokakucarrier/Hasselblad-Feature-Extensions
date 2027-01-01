/*
 * test_airdrop_e2e_awdl.c — Full End-to-End Encrypted AirDrop Loopback Test
 *
 * Proves the entire zero-kernel-IPv6 AirDrop stack end-to-end in userspace:
 *   x2d_airdrop_client.h (/Discover -> /Ask -> /Upload chunked DVZip/CPIO)
 *     <-> x2d_airdrop_tls6.h (real TLS 1.2+ over OpenSSL BIO pair)
 *     <-> x2d_airdrop_net6.h (userspace IPv6 + TCP 3-way handshake)
 *     <-> x2d_airdrop_awdl.h (802.11 QoS Data AWDL encap/decap)
 *     <-> In-memory AirWire (ZERO OS sockets!)
 *     <-> Mock Mac Mini AirDrop HTTPS Server (OpenSSL TLS_server_method + BIO pair + x2d_net6_t)
 *
 * Verifies:
 *   1. Real TLS 1.2+ handshake across raw 802.11 AWDL QoS Data frames (3 connections)
 *   2. /Discover bplist round-trip ("Mac mini", "Mac14,3")
 *   3. /Ask bplist round-trip (receives "X2D_TEST.JPG")
 *   4. /Upload chunked application/x-dvzip stream decompressed + ODC CPIO extracted
 *      matches the original test JPEG file byte-for-byte!
 */
#include <assert.h>
#include <dlfcn.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../x2d_airdrop_awdl.h"
#include "../x2d_airdrop_net6.h"
#include "../x2d_airdrop_tls6.h"

/* Extra server-side OpenSSL/libcrypto symbols loaded dynamically via dlopen */
typedef struct {
    const void *(*TLS_server_method)(void);
    int   (*SSL_CTX_use_certificate)(void *ctx, void *x509);
    int   (*SSL_CTX_use_PrivateKey)(void *ctx, void *pkey);
    int   (*SSL_accept)(void *ssl);
    void *(*EVP_PKEY_Q_keygen)(void *libctx, const char *propq, const char *type, ...);
    void  (*EVP_PKEY_free)(void *pkey);
    const void *(*EVP_sha256)(void);
    void *(*X509_new)(void);
    void  (*X509_free)(void *x);
    int   (*X509_set_version)(void *x, long version);
    void *(*X509_getm_notBefore)(const void *x);
    void *(*X509_getm_notAfter)(const void *x);
    void *(*X509_gmtime_adj)(void *s, long adj);
    int   (*X509_set_pubkey)(void *x, void *pkey);
    int   (*X509_sign)(void *x, void *pkey, const void *md);
} srv_ssl_api_t;

#define AIR_Q_CAP 256

typedef struct {
    uint8_t frames[AIR_Q_CAP][1600];
    size_t  lens[AIR_Q_CAP];
    size_t  head;
    size_t  tail;
} air_queue_t;

static void air_q_push(air_queue_t *q, const uint8_t *f, size_t len) {
    size_t next = (q->tail + 1) % AIR_Q_CAP;
    assert(next != q->head);
    assert(len <= sizeof(q->frames[0]));
    memcpy(q->frames[q->tail], f, len);
    q->lens[q->tail] = len;
    q->tail = next;
}

static bool air_q_pop(air_queue_t *q, uint8_t *out, size_t *out_len) {
    if (q->head == q->tail) return false;
    *out_len = q->lens[q->head];
    memcpy(out, q->frames[q->head], *out_len);
    q->head = (q->head + 1) % AIR_Q_CAP;
    return true;
}

typedef struct {
    x2d_awdl_ctx_t cli_awdl;
    x2d_awdl_ctx_t srv_awdl;
    x2d_net6_t     cli_n6;
    x2d_net6_t     srv_n6;
    air_queue_t    c2s; /* client -> server raw 802.11 AWDL QoS Data frames */
    air_queue_t    s2c; /* server -> client raw 802.11 AWDL QoS Data frames */
    unsigned       total_dot11_frames;

    /* Mock Mac Mini TLS server state */
    x2d_tls6_api_t *api;
    srv_ssl_api_t   sapi;
    void           *srv_ctx;
    void           *srv_ssl;
    void           *srv_net_bio;
    bool            srv_tls_ready;
    struct X2dBpBuf srv_rx;
    bool            srv_replied;
    int             phase; /* 0=/Discover, 1=/Ask, 2=/Upload */
    uint32_t        srv_isn;

    /* Captured upload payload for byte-for-byte verification */
    struct X2dBpBuf uploaded_dvzip;
} e2e_sim_t;

static int sim_cli_tx(void *user, const uint8_t dst_mac[6], const uint8_t *ip6, size_t len) {
    e2e_sim_t *s = (e2e_sim_t *)user;
    uint8_t dot11[1600];
    size_t flen = x2d_awdl_encap_ipv6(&s->cli_awdl, dst_mac, ip6, len, dot11, sizeof(dot11));
    assert(flen > 42);
    air_q_push(&s->c2s, dot11, flen);
    s->total_dot11_frames++;
    return (int)len;
}

static int sim_srv_tx(void *user, const uint8_t dst_mac[6], const uint8_t *ip6, size_t len) {
    e2e_sim_t *s = (e2e_sim_t *)user;
    uint8_t dot11[1600];
    size_t flen = x2d_awdl_encap_ipv6(&s->srv_awdl, dst_mac, ip6, len, dot11, sizeof(dot11));
    assert(flen > 42);
    air_q_push(&s->s2c, dot11, flen);
    s->total_dot11_frames++;
    return (int)len;
}

static void srv_reset_conn(e2e_sim_t *s) {
    if (s->srv_ssl) {
        s->api->SSL_free(s->srv_ssl);
        s->srv_ssl = NULL;
    }
    if (s->srv_net_bio) {
        s->api->BIO_free(s->srv_net_bio);
        s->srv_net_bio = NULL;
    }
    s->srv_tls_ready = false;
    s->srv_replied = false;
    s->srv_rx.len = 0;
    s->srv_isn += 0x20000U;
    x2d_net6_tcp_listen(&s->srv_n6, 8770, s->srv_isn);
}

static void srv_pump_tls(e2e_sim_t *s) {
    uint8_t tmp[4096];
    if (!s->srv_ssl || !s->srv_net_bio) return;

    /* Feed TCP RX -> server net_bio */
    while (s->srv_n6.tcp.rx_len > 0) {
        size_t got = x2d_net6_tcp_read(&s->srv_n6, tmp, sizeof(tmp));
        if (got == 0) break;
        s->api->BIO_write(s->srv_net_bio, tmp, (int)got);
    }

    if (!s->srv_tls_ready) {
        int r = s->sapi.SSL_accept(s->srv_ssl);
        if (r == 1) s->srv_tls_ready = true;
    }

    if (s->srv_tls_ready && !s->srv_replied) {
        for (;;) {
            int n = s->api->SSL_read(s->srv_ssl, tmp, (int)sizeof(tmp));
            if (n <= 0) break;
            x2d_bp_buf_put(&s->srv_rx, tmp, (size_t)n);
        }

        /* Check if full HTTP request has arrived */
        size_t hdr_end = 0;
        for (size_t i = 0; i + 3 < s->srv_rx.len; ++i) {
            if (s->srv_rx.data[i] == '\r' && s->srv_rx.data[i + 1] == '\n' &&
                s->srv_rx.data[i + 2] == '\r' && s->srv_rx.data[i + 3] == '\n') {
                hdr_end = i + 4;
                break;
            }
        }
        if (hdr_end > 0) {
            if (memcmp(s->srv_rx.data, "POST /Discover ", 15) == 0 ||
                memcmp(s->srv_rx.data, "POST /Ask ", 10) == 0) {
                char *hstr = (char *)malloc(hdr_end + 1);
                memcpy(hstr, s->srv_rx.data, hdr_end);
                hstr[hdr_end] = '\0';
                char *cl = strstr(hstr, "Content-Length:");
                long clen = cl ? strtol(cl + 15, NULL, 10) : 0;
                free(hstr);

                if ((long)(s->srv_rx.len - hdr_end) >= clen) {
                    struct X2dBpBuf resp_bp;
                    x2d_bp_buf_init(&resp_bp);
                    if (memcmp(s->srv_rx.data, "POST /Discover ", 15) == 0) {
                        /* Build valid bplist00 Discover response */
                        struct X2dBpWriter w;
                        x2d_bp_writer_init(&w);
                        int k1 = x2d_bp_add_string(&w, "ReceiverComputerName");
                        int v1 = x2d_bp_add_string(&w, "Mac mini");
                        int k2 = x2d_bp_add_string(&w, "ReceiverModelName");
                        int v2 = x2d_bp_add_string(&w, "Mac14,3");
                        int ks[2] = { k1, k2 };
                        int vs[2] = { v1, v2 };
                        int root = x2d_bp_add_dict(&w, ks, vs, 2);
                        assert(x2d_bp_finish(&w, root) == 0);
                        x2d_bp_buf_put(&resp_bp, w.body.data, w.body.len);
                        x2d_bp_writer_free(&w);
                    } else {
                        /* Verify /Ask bplist is parseable */
                        struct X2dBpReader rd;
                        assert(x2d_bp_reader_init(&rd, s->srv_rx.data + hdr_end, (size_t)clen) == 0);
                        char sname[64] = {0};
                        assert(x2d_bp_dict_get_string(&rd, "SenderComputerName", sname, sizeof(sname)) == 0);
                        assert(strcmp(sname, "Hasselblad X2D") == 0);
                    }
                    int is_ask = (memcmp(s->srv_rx.data, "POST /Ask ", 10) == 0);
                    char rhdr[256];
                    int rlen = snprintf(rhdr, sizeof(rhdr),
                                        "HTTP/1.1 200 OK\r\n"
                                        "Content-Length: %zu\r\n"
                                        "Connection: %s\r\n\r\n",
                                        resp_bp.len, is_ask ? "keep-alive" : "close");
                    s->api->SSL_write(s->srv_ssl, rhdr, rlen);
                    if (resp_bp.len > 0) {
                        s->api->SSL_write(s->srv_ssl, resp_bp.data, (int)resp_bp.len);
                    }
                    x2d_bp_buf_free(&resp_bp);
                    if (is_ask) {
                        /* Keep Conn #2 open for POST /Upload on the same TLS session */
                        size_t consumed = hdr_end + (size_t)clen;
                        size_t rem = s->srv_rx.len - consumed;
                        if (rem > 0) memmove(s->srv_rx.data, s->srv_rx.data + consumed, rem);
                        s->srv_rx.len = rem;
                        s->srv_replied = false;
                    } else {
                        s->srv_replied = true;
                    }
                    s->phase++;
                }
            } else if (memcmp(s->srv_rx.data, "POST /Upload ", 13) == 0) {
                /* Check for HTTP chunked terminator "0\r\n\r\n" */
                const uint8_t *body = s->srv_rx.data + hdr_end;
                size_t blen = s->srv_rx.len - hdr_end;
                if (blen >= 5 && memcmp(body + blen - 5, "0\r\n\r\n", 5) == 0) {
                    /* Decode chunked transfer encoding into uploaded_dvzip */
                    size_t p = 0;
                    while (p < blen) {
                        const uint8_t *crlf = (const uint8_t *)memmem(body + p, blen - p, "\r\n", 2);
                        assert(crlf != NULL);
                        size_t csz = (size_t)strtoul((const char *)(body + p), NULL, 16);
                        p = (size_t)(crlf - body) + 2;
                        if (csz == 0) break;
                        assert(p + csz + 2 <= blen);
                        x2d_bp_buf_put(&s->uploaded_dvzip, body + p, csz);
                        p += csz + 2;
                    }
                    const char *ok = "HTTP/1.1 200 OK\r\nContent-Length: 0\r\nConnection: close\r\n\r\n";
                    s->api->SSL_write(s->srv_ssl, ok, (int)strlen(ok));
                    s->srv_replied = true;
                    s->phase++;
                }
            }
        }
    }

    /* Flush server net_bio -> TCP TX */
    while (s->api->BIO_ctrl_pending(s->srv_net_bio) > 0) {
        int n = s->api->BIO_read(s->srv_net_bio, tmp, (int)sizeof(tmp));
        if (n <= 0) break;
        x2d_net6_tcp_send(&s->srv_n6, tmp, (size_t)n);
    }
}

/* Simulates the wireless medium: delivers all queued 802.11 AWDL frames in both directions */
static void sim_poll_rx(void *user, int timeout_ms) {
    (void)timeout_ms;
    e2e_sim_t *s = (e2e_sim_t *)user;
    uint8_t frame[1600];
    size_t flen = 0;

    for (int round = 0; round < 16; ++round) {
        bool moved = false;

        /* 1. Client -> Server 802.11 AWDL QoS Data frames */
        while (air_q_pop(&s->c2s, frame, &flen)) {
            moved = true;
            uint8_t smac[6];
            const uint8_t *ip6 = NULL;
            size_t ip6_len = 0;
            assert(x2d_awdl_decap_ipv6(frame, flen, smac, &ip6, &ip6_len));
            x2d_net6_input(&s->srv_n6, smac, ip6, ip6_len);

            if (s->srv_n6.tcp.state == X2D_TCP_ESTABLISHED && !s->srv_ssl) {
                s->srv_ssl = s->api->SSL_new(s->srv_ctx);
                void *ibio = NULL;
                assert(s->srv_ssl && s->api->BIO_new_bio_pair(&ibio, 16384, &s->srv_net_bio, 16384) == 1);
                s->api->SSL_set_bio(s->srv_ssl, ibio, ibio);
            }
            if (s->srv_n6.tcp.state == X2D_TCP_CLOSE_WAIT || s->srv_n6.tcp.state == X2D_TCP_CLOSED) {
                srv_pump_tls(s);
                x2d_net6_tcp_close(&s->srv_n6);
                srv_reset_conn(s);
            }
        }

        srv_pump_tls(s);

        /* 2. Server -> Client 802.11 AWDL QoS Data frames */
        while (air_q_pop(&s->s2c, frame, &flen)) {
            moved = true;
            uint8_t smac[6];
            const uint8_t *ip6 = NULL;
            size_t ip6_len = 0;
            assert(x2d_awdl_decap_ipv6(frame, flen, smac, &ip6, &ip6_len));
            x2d_net6_input(&s->cli_n6, smac, ip6, ip6_len);
        }

        if (!moved) break;
    }
}

int main(void) {
    /* 1. Create a deterministic 12 KB mock JPEG test file */
    const char *jpeg_path = "/tmp/X2D_TEST.JPG";
    const size_t jpeg_size = 12345;
    uint8_t *orig_jpeg = (uint8_t *)malloc(jpeg_size);
    assert(orig_jpeg != NULL);
    orig_jpeg[0] = 0xFF; orig_jpeg[1] = 0xD8; orig_jpeg[2] = 0xFF; orig_jpeg[3] = 0xE0;
    for (size_t i = 4; i < jpeg_size - 2; ++i) {
        orig_jpeg[i] = (uint8_t)((i * 73U + 19U) & 0xFFU);
    }
    orig_jpeg[jpeg_size - 2] = 0xFF; orig_jpeg[jpeg_size - 1] = 0xD9;
    FILE *fp = fopen(jpeg_path, "wb");
    assert(fp && fwrite(orig_jpeg, 1, jpeg_size, fp) == jpeg_size);
    fclose(fp);

    /* 2. Load TLS + BIO pair API via dlopen (exact same runtime path as X2D BoringSSL) */
    x2d_tls6_api_t api;
    assert(x2d_tls6_api_load(&api) == 0);

    e2e_sim_t sim;
    memset(&sim, 0, sizeof(sim));
    sim.api = &api;
    x2d_bp_buf_init(&sim.srv_rx);
    x2d_bp_buf_init(&sim.uploaded_dvzip);

    *(void **)(&sim.sapi.TLS_server_method)       = dlsym(api.h_ssl,    "TLS_server_method");
    *(void **)(&sim.sapi.SSL_CTX_use_certificate) = dlsym(api.h_ssl,    "SSL_CTX_use_certificate");
    *(void **)(&sim.sapi.SSL_CTX_use_PrivateKey)  = dlsym(api.h_ssl,    "SSL_CTX_use_PrivateKey");
    *(void **)(&sim.sapi.SSL_accept)              = dlsym(api.h_ssl,    "SSL_accept");
    *(void **)(&sim.sapi.EVP_PKEY_Q_keygen)       = dlsym(api.h_crypto, "EVP_PKEY_Q_keygen");
    *(void **)(&sim.sapi.EVP_PKEY_free)           = dlsym(api.h_crypto, "EVP_PKEY_free");
    *(void **)(&sim.sapi.EVP_sha256)              = dlsym(api.h_crypto, "EVP_sha256");
    *(void **)(&sim.sapi.X509_new)                = dlsym(api.h_crypto, "X509_new");
    *(void **)(&sim.sapi.X509_free)               = dlsym(api.h_crypto, "X509_free");
    *(void **)(&sim.sapi.X509_set_version)        = dlsym(api.h_crypto, "X509_set_version");
    *(void **)(&sim.sapi.X509_getm_notBefore)     = dlsym(api.h_crypto, "X509_getm_notBefore");
    *(void **)(&sim.sapi.X509_getm_notAfter)      = dlsym(api.h_crypto, "X509_getm_notAfter");
    *(void **)(&sim.sapi.X509_gmtime_adj)         = dlsym(api.h_crypto, "X509_gmtime_adj");
    *(void **)(&sim.sapi.X509_set_pubkey)         = dlsym(api.h_crypto, "X509_set_pubkey");
    *(void **)(&sim.sapi.X509_sign)               = dlsym(api.h_crypto, "X509_sign");
    assert(sim.sapi.TLS_server_method && sim.sapi.SSL_CTX_use_certificate &&
           sim.sapi.SSL_CTX_use_PrivateKey && sim.sapi.SSL_accept &&
           sim.sapi.EVP_PKEY_Q_keygen && sim.sapi.X509_new && sim.sapi.X509_sign);

    /* 3. Generate ephemeral in-memory self-signed EC P-256 cert + key (zero CLI dependency) */
    void *pkey = sim.sapi.EVP_PKEY_Q_keygen(NULL, NULL, "EC", "P-256");
    void *cert = sim.sapi.X509_new();
    assert(pkey && cert);
    sim.sapi.X509_set_version(cert, 2);
    sim.sapi.X509_gmtime_adj(sim.sapi.X509_getm_notBefore(cert), 0);
    sim.sapi.X509_gmtime_adj(sim.sapi.X509_getm_notAfter(cert), 86400);
    assert(sim.sapi.X509_set_pubkey(cert, pkey) == 1);
    assert(sim.sapi.X509_sign(cert, pkey, sim.sapi.EVP_sha256()) > 0);

    sim.srv_ctx = api.SSL_CTX_new(sim.sapi.TLS_server_method());
    assert(sim.srv_ctx != NULL);
    assert(sim.sapi.SSL_CTX_use_certificate(sim.srv_ctx, cert) == 1);
    assert(sim.sapi.SSL_CTX_use_PrivateKey(sim.srv_ctx, pkey) == 1);
    sim.sapi.X509_free(cert);
    sim.sapi.EVP_PKEY_free(pkey);
    int rc = 0;

    /* 4. Initialize client (X2D) & server (Mac Mini) AWDL + userspace IPv6 stacks */
    const uint8_t x2d_mac[6]  = { 0x00, 0x90, 0x4C, 0x12, 0xD0, 0x01 };
    const uint8_t mac_mac[6]  = { 0x92, 0xC0, 0xD0, 0x90, 0x89, 0x86 };
    x2d_awdl_init(&sim.cli_awdl, x2d_mac, "Hasselblad-X2D");
    x2d_awdl_init(&sim.srv_awdl, mac_mac, "Mac-mini");
    x2d_net6_init(&sim.cli_n6, x2d_mac, sim_cli_tx, NULL, &sim);
    x2d_net6_init(&sim.srv_n6, mac_mac, sim_srv_tx, NULL, &sim);
    sim.srv_isn = 0x50000U;
    srv_reset_conn(&sim);

    /* 5. Run full production AirDrop client (/Discover -> /Ask -> /Upload) over 802.11 AWDL! */
    x2d_tls6_opener_ctx_t opener;
    memset(&opener, 0, sizeof(opener));
    opener.api             = &api;
    opener.n6              = &sim.cli_n6;
    memcpy(opener.peer_mac, mac_mac, 6);
    memcpy(opener.peer_ip, sim.srv_n6.self_ip, 16);
    opener.peer_port       = 8770;
    opener.next_local_port = 41000;
    opener.next_isn        = 0x10000U;
    opener.poll_rx         = sim_poll_rx;
    opener.poll_user       = &sim;

    const char *files[1] = { jpeg_path };
    struct X2dAirDropSendResult res;
    int send_rc = x2d_airdrop_send_files_with_opener(
        x2d_tls6_opener_cb, &opener, "Hasselblad X2D", files, 1, &res);

    assert(send_rc == 0);
    assert(res.discover_http == 200);
    assert(res.ask_http == 200);
    assert(res.upload_http == 200);
    assert(strcmp(res.receiver_name, "Mac mini") == 0);
    assert(strcmp(res.receiver_model, "Mac14,3") == 0);
    assert(sim.uploaded_dvzip.len > 100);

    /* 6. Decode framed DVZip ([u32 BE len][zlib]) + verify ODC CPIO contains exact original JPEG! */
    assert(sim.uploaded_dvzip.len >= 12);
    struct X2dZlibApi z;
    assert(x2d_zlib_load(&z) == 0);
    struct X2dBpBuf cpio_raw;
    x2d_bp_buf_init(&cpio_raw);
    {
        size_t pos = 0;
        uint8_t *out_blk = (uint8_t *)malloc(131072U);
        assert(out_blk != NULL);
        while (pos + 4U <= sim.uploaded_dvzip.len) {
            uint32_t clen = ((uint32_t)sim.uploaded_dvzip.data[pos] << 24) |
                            ((uint32_t)sim.uploaded_dvzip.data[pos + 1] << 16) |
                            ((uint32_t)sim.uploaded_dvzip.data[pos + 2] << 8) |
                            (uint32_t)sim.uploaded_dvzip.data[pos + 3];
            pos += 4U;
            assert(clen > 0U && pos + clen <= sim.uploaded_dvzip.len);
            unsigned long dlen = 131072UL;
            assert(z.uncompress(out_blk, &dlen, sim.uploaded_dvzip.data + pos, clen) == 0);
            x2d_bp_buf_put(&cpio_raw, out_blk, (size_t)dlen);
            pos += clen;
        }
        assert(pos == sim.uploaded_dvzip.len);
        free(out_blk);
    }
    x2d_zlib_close(&z);

    /* Parse ODC CPIO ("070707") entry for "./X2D_TEST.JPG" and compare byte-for-byte */
    bool found_jpeg = false;
    size_t cp = 0;
    while (cp + 76 <= cpio_raw.len && memcmp(cpio_raw.data + cp, "070707", 6) == 0) {
        char nsz_s[7] = {0}, fsz_s[12] = {0};
        memcpy(nsz_s, cpio_raw.data + cp + 59, 6);
        memcpy(fsz_s, cpio_raw.data + cp + 65, 11);
        size_t nsz = (size_t)strtoul(nsz_s, NULL, 8);
        size_t fsz = (size_t)strtoull(fsz_s, NULL, 8);
        const char *name = (const char *)(cpio_raw.data + cp + 76);
        const uint8_t *fdata = cpio_raw.data + cp + 76 + nsz;
        assert(cp + 76 + nsz + fsz <= cpio_raw.len);
        if (strstr(name, "X2D_TEST.JPG") != NULL) {
            assert(fsz == jpeg_size);
            assert(memcmp(fdata, orig_jpeg, jpeg_size) == 0);
            found_jpeg = true;
            break;
        }
        cp += 76 + nsz + fsz;
    }
    assert(found_jpeg);
    x2d_bp_buf_free(&cpio_raw);
    (void)rc;

    printf("[PASS] test_airdrop_e2e_awdl: TLS 1.2+ /Discover(200) -> /Ask(200) -> /Upload(200) "
           "peer='%s' (%s), wire_dvzip=%zu B, 802.11_frames=%u, JPEG byte-for-byte MATCH!\n",
           res.receiver_name, res.receiver_model, sim.uploaded_dvzip.len, sim.total_dot11_frames);

    /* Cleanup */
    if (sim.srv_ssl) api.SSL_free(sim.srv_ssl);
    if (sim.srv_net_bio) api.BIO_free(sim.srv_net_bio);
    api.SSL_CTX_free(sim.srv_ctx);
    x2d_bp_buf_free(&sim.srv_rx);
    x2d_bp_buf_free(&sim.uploaded_dvzip);
    x2d_tls6_api_unload(&api);
    free(orig_jpeg);
    return 0;
}
