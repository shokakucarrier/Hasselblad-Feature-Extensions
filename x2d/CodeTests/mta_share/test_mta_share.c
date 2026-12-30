/* Host Unit Test Suite for X2D Mutual Transmission Alliance (MTA) Foundation:
 *   1. Zero-Copy Streaming ZIP Store engine (verified by exact size + Python zipfile.testzip)
 *   2. BLE Advertisement & Scan Response parser (Xiaomi/OPPO/vivo/Honor + 5GHz + UTF-8)
 *   3. CHAR_P2P JSON & WebSocket RFC 6455 handshake/framing + MTA JSON control messages
 *   4. X2D Broadcom BSA UIPC wire framing & BSA_DISC_NEW_EVT (0x40CB) decoder */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "x2d_zip_stream.h"
#include "x2d_mta_proto.h"
#include "x2d_bsa_ble.h"

struct MemFile {
    const uint8_t *data;
    uint32_t       len;
};

static int mem_read_fn(unsigned idx, uint32_t off, uint8_t *dst, size_t len, void *ctx) {
    (void)idx;
    const struct MemFile *mf = (const struct MemFile *)ctx;
    if (!mf || off >= mf->len) return 0;
    size_t rem = mf->len - off;
    size_t n = rem < len ? rem : len;
    memcpy(dst, mf->data + off, n);
    return (int)n;
}

static void test_zip_stream(const char *out_zip_path) {
    static uint8_t photo1[4096];
    static uint8_t photo2[131072];
    for (size_t i = 0; i < sizeof(photo1); ++i) photo1[i] = (uint8_t)((i * 73u + 19u) & 0xFFu);
    for (size_t i = 0; i < sizeof(photo2); ++i) photo2[i] = (uint8_t)(((i * 131u) ^ (i >> 5)) & 0xFFu);

    struct MemFile mf1 = { photo1, (uint32_t)sizeof(photo1) };
    struct MemFile mf2 = { photo2, (uint32_t)sizeof(photo2) };

    struct X2dZipStream zs;
    x2d_zip_init(&zs, mem_read_fn);
    assert(x2d_zip_add_file(&zs, "X2D_0001.JPG", mf1.len, &mf1) == 0);
    assert(x2d_zip_add_file(&zs, "X2D_0002_原片.3FR", mf2.len, &mf2) == 0);

    uint64_t expected_total = x2d_zip_total_size(&zs);
    assert(expected_total > mf1.len + mf2.len);

    FILE *fp = out_zip_path ? fopen(out_zip_path, "wb") : NULL;
    uint8_t chunk[37]; /* Prime small chunk size to stress every state boundary */
    uint64_t total_read = 0;
    for (;;) {
        int n = x2d_zip_stream_read(&zs, chunk, sizeof(chunk));
        assert(n >= 0);
        if (n == 0) break;
        if (fp) assert(fwrite(chunk, 1, (size_t)n, fp) == (size_t)n);
        total_read += (uint64_t)n;
    }
    if (fp) fclose(fp);

    assert(total_read == expected_total);
    printf("  [PASS] zip_stream (files=2, exact_bytes=%llu)\n", (unsigned long long)total_read);
}

static void test_mta_ble_and_json(void) {
    /* 1. Xiaomi HyperOS 128-bit MTA BLE Advertisement + 0x1B1E + 0xFFFF Scan Response */
    const uint8_t xiaomi_ad[] = {
        /* AD 1: Complete 128-bit Service UUID 00003331-0000-1000-8000-008123456789 */
        0x11, 0x07, 0x89, 0x67, 0x45, 0x23, 0x81, 0x00, 0x00, 0x80,
        0x00, 0x10, 0x00, 0x00, 0x31, 0x33, 0x00, 0x00,
        /* AD 2: HyperOS Service Data 0x16, UUID = 0x1B1E (brand=0x1E Xiaomi), sender_id=0x0F8A */
        0x09, 0x16, 0x1E, 0x1B, 0x0F, 0x8A, 0x00, 0x00, 0x00, 0x00,
        /* AD 3: Scan Response Service Data 0x16, UUID = 0xFFFF, 4B header + UTF-8 name */
        0x16, 0x16, 0xFF, 0xFF, 0x01, 0x02, 0x0F, 0x8A,
        'X','i','a','o','m','i',' ','1','5',' ','U','l','t','r','a'
    };
    struct X2dMtaPeer p;
    memset(&p, 0, sizeof(p));
    assert(x2d_mta_parse_ble_ad(xiaomi_ad, sizeof(xiaomi_ad), &p) == 1);
    assert(p.is_mta == 1);
    assert(p.brand_id == X2D_MTA_BRAND_XIAOMI);
    assert(p.supports_5ghz == 1);
    assert(p.sender_id == 0x0F8Au);
    assert(strcmp(x2d_mta_brand_name(p.brand_id), "Xiaomi") == 0);
    assert(strcmp(p.device_name, "Xiaomi 15 Ultra") == 0);

    /* 2. Live-captured ColorOS 15/16 (OnePlus 15) 0x012A + 0x0204 Scan Response */
    const uint8_t oneplus_ad[] = {
        0x02, 0x01, 0x02,
        0x11, 0x07, 0x89, 0x67, 0x45, 0x23, 0x81, 0x00, 0x00, 0x80,
        0x00, 0x10, 0x00, 0x00, 0x31, 0x33, 0x00, 0x00,
        0x09, 0x16, 0x2A, 0x01, 'C', '8', '3', '7', '6', '4',
        0x1E, 0x16, 0x04, 0x02, '8', 'E', '1', '6', '5', 'A',
        'O', 'n', 'e', 'P', 'l', 'u', 's', ' ', '1', '5',
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x01
    };
    memset(&p, 0, sizeof(p));
    assert(x2d_mta_parse_ble_ad(oneplus_ad, sizeof(oneplus_ad), &p) == 1);
    assert(p.is_mta == 1 && p.brand_id == 0x2Au && p.supports_5ghz == 1);
    assert(strcmp(p.device_name, "OnePlus 15") == 0);

    /* 2a. Live-captured Lenovo Y700 tablet: 6B Identity (0x0164) + 27B ScanRsp (0x0101)
     * with UTF-8 CJK name + 0x09 ('\t') MTA truncation marker */
    const uint8_t lenovo_ad[] = {
        0x02, 0x01, 0x02,
        0x11, 0x07, 0x89, 0x67, 0x45, 0x23, 0x81, 0x00, 0x00, 0x80,
        0x00, 0x10, 0x00, 0x00, 0x31, 0x33, 0x00, 0x00,
        0x09, 0x16, 0x64, 0x01, 0x73, 0x96, 0x64, 0xFA, 0xAF, 0x85,
        0x1E, 0x16, 0x01, 0x01, 0x98, 0xD3, 0xF1, 0x48, 0x05, 0x7F, 0x09, 0x31, 0x12, 0xB0,
        0xE8, 0x81, 0x94, 0xE6, 0x83, 0xB3, 0x41, 0x49, 0xE6, 0x99, 0xBA, 0xE8, 0x83, 0xBD,
        0x35, 0x09, 0x01
    };
    memset(&p, 0, sizeof(p));
    assert(x2d_mta_parse_ble_ad(lenovo_ad, sizeof(lenovo_ad), &p) == 1);
    assert(p.is_mta == 1 && p.brand_id == 0x64u);
    assert(strcmp(p.device_name, "\xE8\x81\x94\xE6\x83\xB3" "AI" "\xE6\x99\xBA\xE8\x83\xBD" "5") == 0);

    /* 2b. Non-MTA advertisement & phantom 0x01XX without 00003331 MUST be ignored */
    const uint8_t non_mta[] = { 0x02, 0x01, 0x06, 0x05, 0xFF, 0x4C, 0x00, 0x10, 0x02 };
    memset(&p, 0, sizeof(p));
    assert(x2d_mta_parse_ble_ad(non_mta, sizeof(non_mta), &p) == 0);
    assert(p.is_mta == 0);
    const uint8_t phantom_01xx[] = { 0x09, 0x16, 0x8A, 0x01, 0x44, 0x43, 0, 0, 0, 0 };
    memset(&p, 0, sizeof(p));
    assert(x2d_mta_parse_ble_ad(phantom_01xx, sizeof(phantom_01xx), &p) == 0);
    assert(p.is_mta == 0);

    /* 3. CHAR_P2P JSON credential payload */
    char json[256];
    int n = x2d_mta_build_p2p_json(json, sizeof(json), "x2d1", "DIRECT-X2-Hasselblad",
                                   "Pass1234", "aa:bb:cc:dd:ee:ff", 8443u);
    assert(n > 0);
    assert(strstr(json, "\"ssid\":\"DIRECT-X2-Hasselblad\"") != NULL);
    assert(strstr(json, "\"psk\":\"Pass1234\"") != NULL);
    assert(strstr(json, "\"port\":8443") != NULL);

    /* 4. RFC 6455 Official Test Vector for Sec-WebSocket-Accept */
    char accept[32];
    assert(x2d_ws_compute_accept("dGhlIHNhbXBsZSBub25jZQ==", accept) == 0);
    assert(strcmp(accept, "s3pPLMBiTxaQ9kYGzzhZRbK+xOo=") == 0);

    /* 5. WebSocket text frame encode + decode + MTA action:id:name?json wire format */
    char ws_msg[384];
    int vn = x2d_mta_build_ws_version_neg(ws_msg, sizeof(ws_msg));
    assert(vn > 0 && strncmp(ws_msg, "action:0:versionNegotiation?", 28) == 0 &&
           strstr(ws_msg, "\"versions\":[1]") != NULL);
    int sn = x2d_mta_build_ws_send_req(ws_msg, sizeof(ws_msg), "1880647605", "x2d1",
                                       "Hasselblad X2D", "X2D_0001.JPG", "image/jpeg", 24500000ULL);
    assert(sn > 0 && strncmp(ws_msg, "action:1:sendRequest?", 21) == 0 &&
           strstr(ws_msg, "\"totalSize\":24500000") != NULL);

    uint8_t wire[512];
    int wlen = x2d_ws_encode_text(ws_msg, (size_t)sn, wire, sizeof(wire));
    assert(wlen == sn + 4);
    uint8_t op = 0, dec[512];
    size_t dlen = 0;
    assert(x2d_ws_decode_frame(wire, (size_t)wlen, &op, dec, sizeof(dec), &dlen) == wlen);
    assert(op == 0x1u && dlen == (size_t)sn && memcmp(dec, ws_msg, dlen) == 0);

    /* Masked client->server WebSocket frame ("ack") */
    const uint8_t masked_frame[] = { 0x81, 0x83, 0x37, 0xFA, 0x21, 0x3D,
                                     'a' ^ 0x37, 'c' ^ 0xFA, 'k' ^ 0x21 };
    assert(x2d_ws_decode_frame(masked_frame, sizeof(masked_frame), &op, dec, sizeof(dec), &dlen) == 9);
    assert(op == 0x1u && dlen == 3u && memcmp(dec, "ack", 3) == 0);

    /* 6. HTTP download URI parser */
    char tid[32];
    assert(x2d_mta_parse_download_req("GET /download?taskId=1880647605 HTTP/1.1\r\nHost: 192.168.49.1\r\n\r\n",
                                      tid, sizeof(tid)) == 1);
    assert(strcmp(tid, "1880647605") == 0);

    printf("  [PASS] mta_ble_and_json (RFC6455_accept=ok, WS_codec=ok, BLE_AD=ok)\n");
}

static void test_bsa_uipc(void) {
    uint8_t disc_req[X2D_BSA_DISC_START_PAYLOAD_LEN];
    x2d_bsa_build_disc_start_ble(disc_req, 5u);
    assert(disc_req[31] == 0x40u); /* (1 << 30) bit in LE */
    assert(disc_req[32] == 0x10u); /* BLE mode */
    assert(disc_req[35] == 5u);
    assert(disc_req[36] == 1u);

    uint8_t frame[128];
    int n = x2d_bsa_encode_frame(X2D_BSA_OP_DISC_START, disc_req, sizeof(disc_req), frame, sizeof(frame));
    assert(n == (int)sizeof(disc_req) + 4);
    assert(frame[0] == (uint8_t)(sizeof(disc_req) + 2u) && frame[1] == 0u);
    assert(frame[2] == 0xC8u && frame[3] == 0x00u);

    uint16_t op = 0, plen = 0;
    const uint8_t *pl = NULL;
    assert(x2d_bsa_decode_frame(frame, (size_t)n, &op, &pl, &plen) == n);
    assert(op == X2D_BSA_OP_DISC_START && plen == sizeof(disc_req));

    /* Verified 524-byte BSA_DISC_NEW_EVT (0x40CB) carrying an OPPO 5GHz MTA beacon */
    uint8_t evt[524];
    memset(evt, 0, sizeof(evt));
    evt[0] = 0x11; evt[1] = 0x22; evt[2] = 0x33; evt[3] = 0x44; evt[4] = 0x55; evt[5] = 0x66;
    evt[0x104] = (uint8_t)(-58); /* RSSI = -58 dBm */
    evt[0x208] = 0x02;           /* BLE device */
    const uint8_t oppo_ad[] = {
        0x11, 0x07, 0x89, 0x67, 0x45, 0x23, 0x81, 0x00, 0x00, 0x80,
        0x00, 0x10, 0x00, 0x00, 0x31, 0x33, 0x00, 0x00,
        0x09, 0x16, 0x0A, 0x01, 0x12, 0x34, 0, 0, 0, 0
    };
    memcpy(evt + 0x116, oppo_ad, sizeof(oppo_ad));

    struct X2dBsaDiscEvent de;
    assert(x2d_bsa_parse_disc_new_evt(evt, sizeof(evt), &de) == 0);
    assert(de.rssi == -58 && de.device_type == 0x02 && de.eir_present == 1);
    struct X2dMtaPeer peer;
    memset(&peer, 0, sizeof(peer));
    assert(x2d_mta_parse_ble_ad(de.eir_data, sizeof(de.eir_data), &peer) == 1);
    assert(peer.brand_id == X2D_MTA_BRAND_OPPO && peer.supports_5ghz == 1 && peer.sender_id == 0x1234u);

    /* BSA BLE GATT Client builders (verified live against X2D 4.2.0 bsa_server) */
    uint8_t reg[X2D_BSA_BLE_CL_REG_LEN];
    x2d_bsa_build_ble_cl_register(reg, 0x5242u);
    assert(reg[0] == 2u && reg[2] == 0x42u && reg[3] == 0x52u && reg[32] == 1u);

    uint8_t open_b[X2D_BSA_BLE_CL_OPEN_LEN];
    const uint8_t bda[6] = { 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF };
    x2d_bsa_build_ble_cl_open(open_b, 3u, bda, 1u);
    assert(open_b[0] == 3u && open_b[1] == 0xAAu && open_b[7] == 1u);

    uint8_t open_evt[12] = { 0, 0, 0x05, 0x00, 3u, 0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF, 0 };
    struct X2dBsaBleOpenEvt oev;
    assert(x2d_bsa_parse_ble_open_evt(open_evt, sizeof(open_evt), &oev) == 0);
    assert(oev.status == 0u && oev.conn_id == 5u && oev.client_if == 3u);

    uint8_t cload[X2D_BSA_BLE_CL_CACHE_LOAD_LEN];
    x2d_bsa_build_ble_cl_cache_load(cload, 5u, bda);
    assert(x2d_bsa_get16(cload + 6) == 5u && memcmp(cload + 8, bda, 6) == 0);

    uint8_t mtu_b[X2D_BSA_BLE_CL_MTU_LEN];
    x2d_bsa_build_ble_cl_cfg_mtu(mtu_b, 5u, 247u);
    assert(x2d_bsa_get16(mtu_b) == 5u && x2d_bsa_get16(mtu_b + 2) == 247u);

    uint8_t rd_b[X2D_BSA_BLE_CL_READ_LEN];
    x2d_bsa_build_ble_cl_read(rd_b, 5u, 0x9955u, 0x9954u);
    assert(x2d_bsa_get16(rd_b) == 5u && x2d_bsa_get16(rd_b + 8) == 0x9955u &&
           rd_b[28] == 1u && x2d_bsa_get16(rd_b + 36) == 0x9954u &&
           rd_b[0x84] == 0u && rd_b[0x85] == 0u);

    uint8_t wr_b[X2D_BSA_BLE_CL_WRITE_LEN];
    const char *js = "{\"ssid\":\"DIRECT-X2\"}";
    assert(x2d_bsa_build_ble_cl_write(wr_b, 5u, 0x9955u, 0x9953u,
                                      (const uint8_t *)js, (uint16_t)strlen(js), 2u) == 0);
    assert(x2d_bsa_get16(wr_b) == 5u && x2d_bsa_get16(wr_b + 8) == 0x9955u &&
           wr_b[28] == 1u && x2d_bsa_get16(wr_b + 36) == 0x9953u && wr_b[56] == 2u &&
           x2d_bsa_get16(wr_b + 58) == strlen(js) &&
           memcmp(wr_b + 60, js, strlen(js)) == 0 && wr_b[392] == 0u);

    printf("  [PASS] bsa_uipc (4B_framing=ok, DISC_START=ok, DISC_NEW_EVT=ok, GATT_CL=ok)\n");
}

int main(int argc, char **argv) {
    const char *zip_out = (argc > 1) ? argv[1] : NULL;
    printf("=== X2D Mutual Transmission Alliance (MTA) Unit Tests ===\n");
    test_zip_stream(zip_out);
    test_mta_ble_and_json();
    test_bsa_uipc();
    printf("X2D_MTA_FOUNDATION_PASS\n");
    return 0;
}
