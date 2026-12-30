/* X2D 100C: Mutual Transmission Alliance (互传联盟 / MTA) Protocol Core.
 *
 * Implements the community-documented MTA v1 wire protocol (referencing CatShare,
 * EasyShare, cattysend, mtapy, and HMTA):
 *   1. BLE Advertisement & Scan Response parser:
 *        - AD Type 0x16 (16-bit Service Data) UUID 0x01XX (Brand ID + 5GHz flag + sender_id)
 *        - Scan Response UUID 0xFFFF / 0x3331 UTF-8 device name
 *   2. GATT Handshake payload codec:
 *        - Service UUID: 00003331-0000-1000-8000-00805f9b34fb
 *        - CHAR_P2P JSON builder ({id, ssid, psk, mac, port, catShare})
 *   3. RFC 6455 WebSocket handshake (builtin SHA-1 + Base64) & frame codec
 *   4. MTA JSON control messages (versionNegotiation / sendRequest / ack / download URI)
 *
 * Pure freestanding C11 header (zero external crypto/JSON libraries). */
#ifndef X2D_MTA_PROTO_H
#define X2D_MTA_PROTO_H

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

/* MTA BLE GATT 16-bit UUIDs (base 0000XXXX-0000-1000-8000-00805f9b34fb) */
#define X2D_MTA_SVC_UUID16         0x3331u
#define X2D_MTA_ADV_NAME_UUID16    0xFFFFu

/* Known MTA Brand IDs (low 7 bits of 0x01XX Service Data UUID) */
enum X2dMtaBrand {
    X2D_MTA_BRAND_UNKNOWN  = 0x00,
    X2D_MTA_BRAND_OPPO     = 0x0A,
    X2D_MTA_BRAND_REALME   = 0x0B,
    X2D_MTA_BRAND_ONEPLUS  = 0x0C,
    X2D_MTA_BRAND_VIVO     = 0x14,
    X2D_MTA_BRAND_XIAOMI   = 0x1E,
    X2D_MTA_BRAND_BLACKSHK = 0x1F,
    X2D_MTA_BRAND_MEIZU    = 0x28,
    X2D_MTA_BRAND_SAMSUNG  = 0x32,
    X2D_MTA_BRAND_ZTE      = 0x3C,
    X2D_MTA_BRAND_HISENSE  = 0x46,
    X2D_MTA_BRAND_ASUS     = 0x50,
    X2D_MTA_BRAND_LENOVO   = 0x5A,
    X2D_MTA_BRAND_HONOR    = 0x64,
    X2D_MTA_BRAND_HUAWEI   = 0x65
};

static inline const char *x2d_mta_brand_name(uint8_t brand_id) {
    switch (brand_id) {
    case X2D_MTA_BRAND_OPPO:     return "OPPO";
    case X2D_MTA_BRAND_REALME:   return "realme";
    case X2D_MTA_BRAND_ONEPLUS:  return "OnePlus";
    case X2D_MTA_BRAND_VIVO:     return "vivo";
    case X2D_MTA_BRAND_XIAOMI:   return "Xiaomi";
    case X2D_MTA_BRAND_BLACKSHK: return "BlackShark";
    case X2D_MTA_BRAND_MEIZU:    return "Meizu";
    case X2D_MTA_BRAND_SAMSUNG:  return "Samsung";
    case X2D_MTA_BRAND_ZTE:      return "ZTE";
    case X2D_MTA_BRAND_HISENSE:  return "Hisense";
    case X2D_MTA_BRAND_ASUS:     return "ASUS";
    case X2D_MTA_BRAND_LENOVO:   return "Lenovo";
    case X2D_MTA_BRAND_HONOR:    return "Honor";
    case X2D_MTA_BRAND_HUAWEI:   return "Huawei";
    default:                     return "MTA-Device";
    }
}

struct X2dMtaPeer {
    int      is_mta;
    uint8_t  bd_addr[6];
    int8_t   rssi;
    uint8_t  brand_id;
    int      supports_5ghz;
    uint16_t sender_id;
    char     device_name[48];
};

/* MTA 128-bit GATT Service UUID: 00003331-0000-1000-8000-008123456789 (LE wire order) */
static const uint8_t X2D_MTA_SVC_UUID128_LE[16] = {
    0x89, 0x67, 0x45, 0x23, 0x81, 0x00, 0x00, 0x80,
    0x00, 0x10, 0x00, 0x00, 0x31, 0x33, 0x00, 0x00
};

/* Parse raw BLE EIR / Advertisement + Scan Response AD structures (up to 240 bytes from BSA).
 * Returns 1 if an MTA peer advertisement was recognized, 0 otherwise. */
static inline int x2d_mta_parse_ble_ad(const uint8_t *ad, size_t ad_len,
                                       struct X2dMtaPeer *out) {
    if (!ad || !out) return 0;
    int found_mta = out->is_mta;

    size_t pos = 0;
    while (pos < ad_len) {
        uint8_t field_len = ad[pos];
        if (field_len == 0) break;
        if (pos + 1u + field_len > ad_len) break;
        uint8_t ad_type = ad[pos + 1u];
        const uint8_t *val = ad + pos + 2u;
        size_t val_len = (size_t)field_len - 1u;

        /* AD Type 0x06/0x07: Incomplete/Complete List of 128-bit Service UUIDs */
        if ((ad_type == 0x06u || ad_type == 0x07u) && val_len >= 16u) {
            for (size_t i = 0; i + 16u <= val_len; i += 16u) {
                if (memcmp(val + i, X2D_MTA_SVC_UUID128_LE, 16u) == 0) {
                    out->is_mta = 1;
                    out->supports_5ghz = 1;
                    found_mta = 1;
                }
            }
        } else if (ad_type == 0x16u && val_len >= 2u) {
            /* AD Type 0x16: Service Data - 16-bit UUID */
            uint16_t uuid16 = (uint16_t)val[0] | ((uint16_t)val[1] << 8);
            const uint8_t *sd = val + 2u;
            size_t sd_len = val_len - 2u;

            /* MTA Identity Service Data: UUID 0x01XX or HyperOS 0x1B1E (low byte = brand | 5GHz) */
            if (((uuid16 & 0xFF00u) == 0x0100u || uuid16 == 0x1B1Eu) && sd_len >= 2u) {
                uint8_t low = (uint8_t)(uuid16 & 0xFFu);
                out->brand_id = (uint8_t)(low & 0x7Fu);
                if (uuid16 == 0x1B1Eu || (low & 0x80u)) out->supports_5ghz = 1;
                out->sender_id = (uint16_t)((sd[0] << 8) | sd[1]);
                out->is_mta = 1;
                found_mta = 1;
            } else if (uuid16 == X2D_MTA_SVC_UUID16) {
                out->is_mta = 1;
                found_mta = 1;
            } else if (uuid16 == X2D_MTA_ADV_NAME_UUID16 && sd_len >= 4u) {
                /* Scan Response Name payload: [hdr0, hdr1, id_hi, id_lo, utf8_name...] */
                size_t name_off = (sd_len > 10u && sd[0] == 0x00u) ? 10u : 4u;
                if (name_off < sd_len) {
                    size_t nlen = sd_len - name_off;
                    if (nlen >= sizeof(out->device_name)) nlen = sizeof(out->device_name) - 1u;
                    memcpy(out->device_name, sd + name_off, nlen);
                    out->device_name[nlen] = '\0';
                }
            }
        } else if ((ad_type == 0x02u || ad_type == 0x03u) && val_len >= 2u) {
            /* Incomplete/Complete List of 16-bit Service Class UUIDs */
            for (size_t i = 0; i + 1u < val_len; i += 2u) {
                uint16_t u16 = (uint16_t)val[i] | ((uint16_t)val[i + 1u] << 8);
                if (u16 == X2D_MTA_SVC_UUID16) {
                    out->is_mta = 1;
                    found_mta = 1;
                }
            }
        } else if ((ad_type == 0x08u || ad_type == 0x09u) && val_len > 0u &&
                   out->device_name[0] == '\0') {
            /* Fallback: Standard BLE Shortened/Complete Local Name */
            size_t nlen = val_len < (sizeof(out->device_name) - 1u)
                ? val_len : (sizeof(out->device_name) - 1u);
            memcpy(out->device_name, val, nlen);
            out->device_name[nlen] = '\0';
        }

        pos += 1u + (size_t)field_len;
    }

    return found_mta;
}

/* JSON string escaper for SSID/file names */
static inline size_t x2d_mta_json_escape(const char *src, char *dst, size_t cap) {
    if (!src || !dst || cap == 0) return 0;
    size_t w = 0;
    for (size_t i = 0; src[i] != '\0' && w + 2u < cap; ++i) {
        char c = src[i];
        if (c == '"' || c == '\\') {
            dst[w++] = '\\';
            dst[w++] = c;
        } else if ((unsigned char)c >= 0x20u) {
            dst[w++] = c;
        }
    }
    dst[w] = '\0';
    return w;
}

/* Build CHAR_P2P JSON credential payload written over BLE GATT to the receiving phone. */
static inline int x2d_mta_build_p2p_json_freq(char *out, size_t cap,
                                              const char *sender_id_hex,
                                              const char *ssid,
                                              const char *psk,
                                              const char *mac,
                                              uint16_t port,
                                              int freq_mhz) {
    if (!out || cap < 64 || !sender_id_hex || !ssid || !psk || !mac) return -1;
    char e_ssid[128], e_psk[128];
    x2d_mta_json_escape(ssid, e_ssid, sizeof(e_ssid));
    x2d_mta_json_escape(psk, e_psk, sizeof(e_psk));
    int n;
    if (freq_mhz > 0) {
        n = snprintf(out, cap,
                     "{\"id\":\"%s\",\"ssid\":\"%s\",\"psk\":\"%s\","
                     "\"mac\":\"%s\",\"port\":%u,\"freq\":%d,\"catShare\":1}",
                     sender_id_hex, e_ssid, e_psk, mac, (unsigned)port, freq_mhz);
    } else {
        n = snprintf(out, cap,
                     "{\"id\":\"%s\",\"ssid\":\"%s\",\"psk\":\"%s\","
                     "\"mac\":\"%s\",\"port\":%u,\"catShare\":1}",
                     sender_id_hex, e_ssid, e_psk, mac, (unsigned)port);
    }
    return (n > 0 && (size_t)n < cap) ? n : -1;
}

static inline int x2d_mta_build_p2p_json(char *out, size_t cap,
                                         const char *sender_id_hex,
                                         const char *ssid,
                                         const char *psk,
                                         const char *mac,
                                         uint16_t port) {
    return x2d_mta_build_p2p_json_freq(out, cap, sender_id_hex, ssid, psk, mac, port, 0);
}

/* Build MTA WebSocket action:0:versionNegotiation?<json> wire frame */
static inline int x2d_mta_build_ws_version_neg(char *out, size_t cap) {
    if (!out || cap < 96) return -1;
    int n = snprintf(out, cap,
                     "action:0:versionNegotiation?{\"version\":1,\"versions\":\"[1]\"}");
    return (n > 0 && (size_t)n < cap) ? n : -1;
}

/* Build MTA WebSocket action:1:sendRequest?<json> wire frame */
static inline int x2d_mta_build_ws_send_req(char *out, size_t cap,
                                            const char *task_id,
                                            const char *sender_id,
                                            const char *sender_name,
                                            const char *file_name,
                                            const char *mime_type,
                                            uint64_t total_size) {
    if (!out || cap < 160 || !task_id || !sender_id || !sender_name || !file_name || !mime_type) {
        return -1;
    }
    char e_sname[96], e_fname[256];
    x2d_mta_json_escape(sender_name, e_sname, sizeof(e_sname));
    x2d_mta_json_escape(file_name, e_fname, sizeof(e_fname));
    int n = snprintf(out, cap,
                     "action:1:sendRequest?{\"taskId\":\"%s\",\"id\":\"%s\","
                     "\"senderId\":\"%s\",\"senderName\":\"%s\","
                     "\"fileName\":\"%s\",\"fileCount\":1,\"mimeType\":\"%s\","
                     "\"totalSize\":%llu,\"fileSize\":%llu}",
                     task_id, task_id, sender_id, e_sname, e_fname, mime_type,
                     (unsigned long long)total_size, (unsigned long long)total_size);
    return (n > 0 && (size_t)n < cap) ? n : -1;
}

/* Parse HTTP GET /download?taskId=<id> request line; writes taskId into `task_out`. */
static inline int x2d_mta_parse_download_req(const char *http_req, char *task_out, size_t cap) {
    if (!http_req || !task_out || cap < 4) return 0;
    const char *p = strstr(http_req, "GET /download?taskId=");
    if (!p) return 0;
    p += 21;
    size_t w = 0;
    while (p[w] != '\0' && p[w] != ' ' && p[w] != '&' && p[w] != '\r' && p[w] != '\n') {
        if (w + 1u >= cap) return 0;
        task_out[w] = p[w];
        ++w;
    }
    task_out[w] = '\0';
    return w > 0 ? 1 : 0;
}

/* ---- Builtin Minimal SHA-1 & Base64 for RFC 6455 Sec-WebSocket-Accept ---- */

static inline uint32_t x2d_sha1_rol(uint32_t v, unsigned n) {
    return (v << n) | (v >> (32u - n));
}

static inline void x2d_sha1_digest(const uint8_t *msg, size_t len, uint8_t out20[20]) {
    uint32_t h0 = 0x67452301u, h1 = 0xEFCDAB89u, h2 = 0x98BADCFEu,
             h3 = 0x10325476u, h4 = 0xC3D2E1F0u;
    uint64_t bit_len = (uint64_t)len * 8ULL;
    size_t total_blocks = ((len + 9u) + 63u) / 64u;
    uint8_t blk[64];

    for (size_t b = 0; b < total_blocks; ++b) {
        memset(blk, 0, sizeof(blk));
        size_t off = b * 64u;
        for (size_t i = 0; i < 64u; ++i) {
            if (off + i < len) blk[i] = msg[off + i];
            else if (off + i == len) blk[i] = 0x80u;
        }
        if (b + 1u == total_blocks) {
            for (int i = 0; i < 8; ++i) {
                blk[56 + i] = (uint8_t)((bit_len >> (56 - i * 8)) & 0xFFu);
            }
        }
        uint32_t w[80];
        for (int i = 0; i < 16; ++i) {
            w[i] = ((uint32_t)blk[i * 4] << 24) | ((uint32_t)blk[i * 4 + 1] << 16) |
                   ((uint32_t)blk[i * 4 + 2] << 8) | (uint32_t)blk[i * 4 + 3];
        }
        for (int i = 16; i < 80; ++i) {
            w[i] = x2d_sha1_rol(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1u);
        }
        uint32_t a = h0, bb = h1, c = h2, d = h3, e = h4;
        for (int i = 0; i < 80; ++i) {
            uint32_t f, k;
            if (i < 20)      { f = (bb & c) | ((~bb) & d); k = 0x5A827999u; }
            else if (i < 40) { f = bb ^ c ^ d;             k = 0x6ED9EBA1u; }
            else if (i < 60) { f = (bb & c) | (bb & d) | (c & d); k = 0x8F1BBCDCu; }
            else             { f = bb ^ c ^ d;             k = 0xCA62C1D6u; }
            uint32_t tmp = x2d_sha1_rol(a, 5u) + f + e + k + w[i];
            e = d; d = c; c = x2d_sha1_rol(bb, 30u); bb = a; a = tmp;
        }
        h0 += a; h1 += bb; h2 += c; h3 += d; h4 += e;
    }
    uint32_t hs[5] = { h0, h1, h2, h3, h4 };
    for (int i = 0; i < 5; ++i) {
        out20[i * 4 + 0] = (uint8_t)((hs[i] >> 24) & 0xFFu);
        out20[i * 4 + 1] = (uint8_t)((hs[i] >> 16) & 0xFFu);
        out20[i * 4 + 2] = (uint8_t)((hs[i] >> 8) & 0xFFu);
        out20[i * 4 + 3] = (uint8_t)(hs[i] & 0xFFu);
    }
}

static inline size_t x2d_b64_encode(const uint8_t *in, size_t len, char *out, size_t cap) {
    static const char T[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    size_t w = 0;
    for (size_t i = 0; i < len; i += 3u) {
        if (w + 4u >= cap) return 0;
        uint32_t v = ((uint32_t)in[i] << 16) |
                     (i + 1u < len ? ((uint32_t)in[i + 1u] << 8) : 0u) |
                     (i + 2u < len ? (uint32_t)in[i + 2u] : 0u);
        out[w++] = T[(v >> 18) & 0x3Fu];
        out[w++] = T[(v >> 12) & 0x3Fu];
        out[w++] = (i + 1u < len) ? T[(v >> 6) & 0x3Fu] : '=';
        out[w++] = (i + 2u < len) ? T[v & 0x3Fu] : '=';
    }
    out[w] = '\0';
    return w;
}

/* Compute RFC 6455 Sec-WebSocket-Accept from client's Sec-WebSocket-Key. */
static inline int x2d_ws_compute_accept(const char *client_key, char out_accept[32]) {
    if (!client_key || !out_accept) return -1;
    static const char GUID[] = "258EAFA5-E914-47DA-95CA-C5AB0DC85B11";
    size_t klen = strlen(client_key);
    if (klen == 0 || klen > 64) return -1;
    uint8_t buf[128];
    memcpy(buf, client_key, klen);
    memcpy(buf + klen, GUID, sizeof(GUID) - 1u);
    uint8_t sha[20];
    x2d_sha1_digest(buf, klen + sizeof(GUID) - 1u, sha);
    return x2d_b64_encode(sha, 20u, out_accept, 32u) == 28u ? 0 : -1;
}

/* Encode an unmasked server->client RFC 6455 WebSocket text frame (opcode 0x1). */
static inline int x2d_ws_encode_text(const char *text, size_t len, uint8_t *out, size_t cap) {
    if (!text || !out) return -1;
    size_t hdr = (len <= 125u) ? 2u : (len <= 65535u ? 4u : 10u);
    if (hdr + len > cap) return -1;
    out[0] = 0x81u; /* FIN=1, opcode=TEXT */
    if (len <= 125u) {
        out[1] = (uint8_t)len;
    } else if (len <= 65535u) {
        out[1] = 126u;
        out[2] = (uint8_t)((len >> 8) & 0xFFu);
        out[3] = (uint8_t)(len & 0xFFu);
    } else {
        out[1] = 127u;
        for (int i = 0; i < 8; ++i) {
            out[2 + i] = (uint8_t)(((uint64_t)len >> (56 - i * 8)) & 0xFFu);
        }
    }
    memcpy(out + hdr, text, len);
    return (int)(hdr + len);
}

/* Decode a single RFC 6455 WebSocket frame (masked client->server or unmasked).
 * Returns total bytes consumed from `in`, 0 if incomplete, or <0 on error. */
static inline int x2d_ws_decode_frame(const uint8_t *in, size_t in_len,
                                      uint8_t *opcode_out, uint8_t *payload_out,
                                      size_t payload_cap, size_t *payload_len_out) {
    if (!in || in_len < 2u || !opcode_out || !payload_out || !payload_len_out) return 0;
    uint8_t opcode = (uint8_t)(in[0] & 0x0Fu);
    int masked = (in[1] & 0x80u) ? 1 : 0;
    uint64_t plen = (uint64_t)(in[1] & 0x7Fu);
    size_t off = 2u;
    if (plen == 126u) {
        if (in_len < 4u) return 0;
        plen = ((uint64_t)in[2] << 8) | (uint64_t)in[3];
        off = 4u;
    } else if (plen == 127u) {
        if (in_len < 10u) return 0;
        plen = 0;
        for (int i = 0; i < 8; ++i) plen = (plen << 8) | in[2 + i];
        off = 10u;
    }
    uint8_t mask[4] = {0, 0, 0, 0};
    if (masked) {
        if (in_len < off + 4u) return 0;
        memcpy(mask, in + off, 4u);
        off += 4u;
    }
    if (plen > (uint64_t)payload_cap) return -1;
    if (in_len < off + (size_t)plen) return 0;
    for (size_t i = 0; i < (size_t)plen; ++i) {
        payload_out[i] = masked ? (uint8_t)(in[off + i] ^ mask[i & 3u]) : in[off + i];
    }
    *opcode_out = opcode;
    *payload_len_out = (size_t)plen;
    return (int)(off + (size_t)plen);
}

#endif
