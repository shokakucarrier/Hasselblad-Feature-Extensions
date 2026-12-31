/* X2D 100C: Minimal Zero-Dependency Apple Binary Property List (bplist00) Codec.
 *
 * Implements the subset of Apple's bplist00 format required for AirDrop HTTP/1.1 endpoints:
 *   - POST /Discover (request & response)
 *   - POST /Ask      (request with Files[] metadata + optional FileIcon JPEG, & response)
 *
 * Supports: BOOL (false/true), INT (1/2/4/8 B), DATA, ASCII STRING, UTF-16BE STRING,
 *           ARRAY, DICT. Pure C11, zero external libraries. */
#ifndef X2D_AIRDROP_BPLIST_H
#define X2D_AIRDROP_BPLIST_H

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>

/* ---- Low-level big-endian helpers ---- */
static inline void x2d_bp_be16(uint8_t *p, uint16_t v) {
    p[0] = (uint8_t)(v >> 8);
    p[1] = (uint8_t)(v & 0xFFu);
}

static inline void x2d_bp_be32(uint8_t *p, uint32_t v) {
    p[0] = (uint8_t)(v >> 24);
    p[1] = (uint8_t)((v >> 16) & 0xFFu);
    p[2] = (uint8_t)((v >> 8) & 0xFFu);
    p[3] = (uint8_t)(v & 0xFFu);
}

static inline void x2d_bp_be64(uint8_t *p, uint64_t v) {
    x2d_bp_be32(p, (uint32_t)(v >> 32));
    x2d_bp_be32(p + 4, (uint32_t)(v & 0xFFFFFFFFu));
}

static inline uint64_t x2d_bp_read_be(const uint8_t *p, size_t n) {
    uint64_t v = 0;
    for (size_t i = 0; i < n; ++i) v = (v << 8) | p[i];
    return v;
}

/* ---- Growable byte buffer ---- */
struct X2dBpBuf {
    uint8_t *data;
    size_t   len;
    size_t   cap;
    int      err;
};

static inline void x2d_bp_buf_init(struct X2dBpBuf *b) {
    memset(b, 0, sizeof(*b));
}

static inline void x2d_bp_buf_free(struct X2dBpBuf *b) {
    free(b->data);
    memset(b, 0, sizeof(*b));
}

static inline int x2d_bp_buf_reserve(struct X2dBpBuf *b, size_t extra) {
    if (b->err) return -1;
    if (b->len + extra <= b->cap) return 0;
    size_t ncap = b->cap ? b->cap * 2u : 512u;
    while (ncap < b->len + extra) ncap *= 2u;
    uint8_t *nd = (uint8_t *)realloc(b->data, ncap);
    if (!nd) {
        b->err = 1;
        return -1;
    }
    b->data = nd;
    b->cap = ncap;
    return 0;
}

static inline void x2d_bp_buf_put(struct X2dBpBuf *b, const void *src, size_t n) {
    if (n == 0u || x2d_bp_buf_reserve(b, n) != 0) return;
    memcpy(b->data + b->len, src, n);
    b->len += n;
}

static inline void x2d_bp_buf_put8(struct X2dBpBuf *b, uint8_t v) {
    x2d_bp_buf_put(b, &v, 1u);
}

/* ---- bplist00 DOM / Writer ---- */
#define X2D_BP_MAX_OBJS 256u

struct X2dBpWriter {
    struct X2dBpBuf body;
    uint32_t        offsets[X2D_BP_MAX_OBJS];
    uint32_t        num_objs;
    uint8_t         ref_size; /* 1 or 2 bytes per object ref */
};

static inline void x2d_bp_writer_init(struct X2dBpWriter *w) {
    memset(w, 0, sizeof(*w));
    w->ref_size = 2u; /* 2-byte object refs support up to 65535 objects cleanly */
    x2d_bp_buf_put(&w->body, "bplist00", 8u);
}

static inline void x2d_bp_writer_free(struct X2dBpWriter *w) {
    x2d_bp_buf_free(&w->body);
}

static inline int x2d_bp_alloc_obj(struct X2dBpWriter *w) {
    if (w->body.err || w->num_objs >= X2D_BP_MAX_OBJS) {
        w->body.err = 1;
        return -1;
    }
    int idx = (int)w->num_objs++;
    w->offsets[idx] = (uint32_t)w->body.len;
    return idx;
}

static inline void x2d_bp_write_marker_len(struct X2dBpBuf *b, uint8_t hi_nibble, size_t len) {
    if (len < 15u) {
        x2d_bp_buf_put8(b, (uint8_t)(hi_nibble | (uint8_t)len));
    } else {
        x2d_bp_buf_put8(b, (uint8_t)(hi_nibble | 0x0Fu));
        if (len <= 0xFFu) {
            x2d_bp_buf_put8(b, 0x10u);
            x2d_bp_buf_put8(b, (uint8_t)len);
        } else if (len <= 0xFFFFu) {
            uint8_t tmp[3] = {0x11u, (uint8_t)(len >> 8), (uint8_t)(len & 0xFFu)};
            x2d_bp_buf_put(b, tmp, 3u);
        } else {
            uint8_t tmp[5];
            tmp[0] = 0x12u;
            x2d_bp_be32(tmp + 1, (uint32_t)len);
            x2d_bp_buf_put(b, tmp, 5u);
        }
    }
}

static inline int x2d_bp_add_bool(struct X2dBpWriter *w, int val) {
    int idx = x2d_bp_alloc_obj(w);
    if (idx < 0) return -1;
    x2d_bp_buf_put8(&w->body, val ? 0x09u : 0x08u);
    return idx;
}

static inline int x2d_bp_add_int(struct X2dBpWriter *w, uint64_t val) {
    int idx = x2d_bp_alloc_obj(w);
    if (idx < 0) return -1;
    if (val <= 0xFFu) {
        uint8_t tmp[2] = {0x10u, (uint8_t)val};
        x2d_bp_buf_put(&w->body, tmp, 2u);
    } else if (val <= 0xFFFFu) {
        uint8_t tmp[3] = {0x11u, (uint8_t)(val >> 8), (uint8_t)(val & 0xFFu)};
        x2d_bp_buf_put(&w->body, tmp, 3u);
    } else if (val <= 0xFFFFFFFFu) {
        uint8_t tmp[5];
        tmp[0] = 0x12u;
        x2d_bp_be32(tmp + 1, (uint32_t)val);
        x2d_bp_buf_put(&w->body, tmp, 5u);
    } else {
        uint8_t tmp[9];
        tmp[0] = 0x13u;
        x2d_bp_be64(tmp + 1, val);
        x2d_bp_buf_put(&w->body, tmp, 9u);
    }
    return idx;
}

static inline int x2d_bp_add_data(struct X2dBpWriter *w, const uint8_t *data, size_t len) {
    int idx = x2d_bp_alloc_obj(w);
    if (idx < 0) return -1;
    x2d_bp_write_marker_len(&w->body, 0x40u, len);
    if (len > 0u) x2d_bp_buf_put(&w->body, data, len);
    return idx;
}

static inline int x2d_bp_add_string(struct X2dBpWriter *w, const char *s) {
    if (!s) s = "";
    size_t len = strlen(s);
    int is_ascii = 1;
    for (size_t i = 0; i < len; ++i) {
        if ((unsigned char)s[i] >= 0x80u) {
            is_ascii = 0;
            break;
        }
    }
    int idx = x2d_bp_alloc_obj(w);
    if (idx < 0) return -1;
    if (is_ascii) {
        x2d_bp_write_marker_len(&w->body, 0x50u, len);
        if (len > 0u) x2d_bp_buf_put(&w->body, s, len);
    } else {
        /* Decode UTF-8 to BMP UTF-16BE for non-ASCII filenames/device names */
        size_t u16_cap = len;
        uint16_t *u16 = (uint16_t *)malloc((u16_cap ? u16_cap : 1u) * sizeof(uint16_t));
        if (!u16) {
            w->body.err = 1;
            return -1;
        }
        size_t u16_len = 0;
        const unsigned char *p = (const unsigned char *)s;
        for (size_t i = 0; i < len; ) {
            uint32_t cp = 0;
            if (p[i] < 0x80u) {
                cp = p[i++];
            } else if ((p[i] & 0xE0u) == 0xC0u && i + 1 < len) {
                cp = ((uint32_t)(p[i] & 0x1Fu) << 6) | (p[i + 1] & 0x3Fu);
                i += 2;
            } else if ((p[i] & 0xF0u) == 0xE0u && i + 2 < len) {
                cp = ((uint32_t)(p[i] & 0x0Fu) << 12) | ((uint32_t)(p[i + 1] & 0x3Fu) << 6) | (p[i + 2] & 0x3Fu);
                i += 3;
            } else if ((p[i] & 0xF8u) == 0xF0u && i + 3 < len) {
                cp = ((uint32_t)(p[i] & 0x07u) << 18) | ((uint32_t)(p[i + 1] & 0x3Fu) << 12) |
                     ((uint32_t)(p[i + 2] & 0x3Fu) << 6) | (p[i + 3] & 0x3Fu);
                i += 4;
            } else {
                cp = '?';
                i++;
            }
            if (cp <= 0xFFFFu) {
                u16[u16_len++] = (uint16_t)cp;
            } else {
                cp -= 0x10000u;
                u16[u16_len++] = (uint16_t)(0xD800u + (cp >> 10));
                if (u16_len < u16_cap) u16[u16_len++] = (uint16_t)(0xDC00u + (cp & 0x3FFu));
            }
        }
        x2d_bp_write_marker_len(&w->body, 0x60u, u16_len);
        for (size_t i = 0; i < u16_len; ++i) {
            uint8_t be[2];
            x2d_bp_be16(be, u16[i]);
            x2d_bp_buf_put(&w->body, be, 2u);
        }
        free(u16);
    }
    return idx;
}

static inline int x2d_bp_add_array(struct X2dBpWriter *w, const int *refs, size_t count) {
    int idx = x2d_bp_alloc_obj(w);
    if (idx < 0) return -1;
    x2d_bp_write_marker_len(&w->body, 0xA0u, count);
    for (size_t i = 0; i < count; ++i) {
        uint8_t be[2];
        x2d_bp_be16(be, (uint16_t)refs[i]);
        x2d_bp_buf_put(&w->body, be, 2u);
    }
    return idx;
}

static inline int x2d_bp_add_dict(struct X2dBpWriter *w, const int *keys, const int *vals, size_t count) {
    int idx = x2d_bp_alloc_obj(w);
    if (idx < 0) return -1;
    x2d_bp_write_marker_len(&w->body, 0xD0u, count);
    for (size_t i = 0; i < count; ++i) {
        uint8_t be[2];
        x2d_bp_be16(be, (uint16_t)keys[i]);
        x2d_bp_buf_put(&w->body, be, 2u);
    }
    for (size_t i = 0; i < count; ++i) {
        uint8_t be[2];
        x2d_bp_be16(be, (uint16_t)vals[i]);
        x2d_bp_buf_put(&w->body, be, 2u);
    }
    return idx;
}

/* Finalize bplist00 with offset table and 32-byte trailer.
 * root_idx is the object index of the top-level dict. */
static inline int x2d_bp_finish(struct X2dBpWriter *w, int root_idx) {
    if (w->body.err || root_idx < 0 || (uint32_t)root_idx >= w->num_objs) return -1;
    uint64_t off_table_offset = (uint64_t)w->body.len;
    uint8_t off_int_size = (off_table_offset <= 0xFFu) ? 1u :
                           (off_table_offset <= 0xFFFFu) ? 2u : 4u;

    for (uint32_t i = 0; i < w->num_objs; ++i) {
        uint32_t off = w->offsets[i];
        if (off_int_size == 1u) {
            x2d_bp_buf_put8(&w->body, (uint8_t)off);
        } else if (off_int_size == 2u) {
            uint8_t be[2];
            x2d_bp_be16(be, (uint16_t)off);
            x2d_bp_buf_put(&w->body, be, 2u);
        } else {
            uint8_t be[4];
            x2d_bp_be32(be, off);
            x2d_bp_buf_put(&w->body, be, 4u);
        }
    }

    uint8_t trailer[32];
    memset(trailer, 0, sizeof(trailer));
    trailer[6] = off_int_size;
    trailer[7] = w->ref_size;
    x2d_bp_be64(trailer + 8, (uint64_t)w->num_objs);
    x2d_bp_be64(trailer + 16, (uint64_t)root_idx);
    x2d_bp_be64(trailer + 24, off_table_offset);
    x2d_bp_buf_put(&w->body, trailer, 32u);
    return w->body.err ? -1 : 0;
}

/* ---- bplist00 Reader (extracts top-level dict strings/ints/bools) ---- */
struct X2dBpReader {
    const uint8_t *buf;
    size_t         len;
    uint8_t        off_size;
    uint8_t        ref_size;
    uint64_t       num_objs;
    uint64_t       top_obj;
    uint64_t       off_table_off;
};

static inline int x2d_bp_reader_init(struct X2dBpReader *r, const uint8_t *buf, size_t len) {
    memset(r, 0, sizeof(*r));
    if (!buf || len < 40u || memcmp(buf, "bplist00", 8u) != 0) return -1;
    const uint8_t *tr = buf + len - 32u;
    r->buf = buf;
    r->len = len;
    r->off_size = tr[6];
    r->ref_size = tr[7];
    r->num_objs = x2d_bp_read_be(tr + 8, 8);
    r->top_obj = x2d_bp_read_be(tr + 16, 8);
    r->off_table_off = x2d_bp_read_be(tr + 24, 8);
    if (r->off_size < 1u || r->off_size > 8u || r->ref_size < 1u || r->ref_size > 8u) return -1;
    if (r->num_objs == 0u || r->top_obj >= r->num_objs) return -1;
    if (r->off_table_off < 8u || r->off_table_off + r->num_objs * r->off_size > len - 32u) return -1;
    return 0;
}

static inline int x2d_bp_obj_offset(const struct X2dBpReader *r, uint64_t idx, size_t *off_out) {
    if (idx >= r->num_objs) return -1;
    size_t pos = (size_t)r->off_table_off + (size_t)idx * r->off_size;
    uint64_t off = x2d_bp_read_be(r->buf + pos, r->off_size);
    if (off < 8u || off >= r->off_table_off) return -1;
    *off_out = (size_t)off;
    return 0;
}

static inline int x2d_bp_read_count(const struct X2dBpReader *r, size_t pos,
                                    uint8_t low_nibble, size_t *count_out, size_t *next_pos) {
    if (low_nibble < 0x0Fu) {
        *count_out = low_nibble;
        *next_pos = pos + 1u;
        return 0;
    }
    if (pos + 2u > r->off_table_off) return -1;
    uint8_t imark = r->buf[pos + 1u];
    if ((imark & 0xF0u) != 0x10u) return -1;
    size_t nbytes = (size_t)1u << (imark & 0x0Fu);
    if (nbytes > 8u || pos + 2u + nbytes > r->off_table_off) return -1;
    *count_out = (size_t)x2d_bp_read_be(r->buf + pos + 2u, nbytes);
    *next_pos = pos + 2u + nbytes;
    return 0;
}

/* Read an ASCII or UTF-16BE string object into a UTF-8 buffer. Returns 0 on success. */
static inline int x2d_bp_read_string_obj(const struct X2dBpReader *r, uint64_t idx,
                                         char *out, size_t cap) {
    if (!out || cap == 0u) return -1;
    size_t pos = 0;
    if (x2d_bp_obj_offset(r, idx, &pos) != 0) return -1;
    uint8_t mark = r->buf[pos];
    uint8_t type = mark & 0xF0u;
    size_t cnt = 0, dpos = 0;
    if (x2d_bp_read_count(r, pos, mark & 0x0Fu, &cnt, &dpos) != 0) return -1;

    if (type == 0x50u) { /* ASCII */
        if (dpos + cnt > r->off_table_off) return -1;
        size_t copy = cnt < cap - 1u ? cnt : cap - 1u;
        memcpy(out, r->buf + dpos, copy);
        out[copy] = '\0';
        return 0;
    }
    if (type == 0x60u) { /* UTF-16BE */
        if (dpos + cnt * 2u > r->off_table_off) return -1;
        size_t o = 0;
        for (size_t i = 0; i < cnt && o + 4u < cap; ++i) {
            uint16_t ch = (uint16_t)x2d_bp_read_be(r->buf + dpos + i * 2u, 2);
            if (ch < 0x80u) {
                out[o++] = (char)ch;
            } else if (ch < 0x800u) {
                out[o++] = (char)(0xC0u | (ch >> 6));
                out[o++] = (char)(0x80u | (ch & 0x3Fu));
            } else {
                out[o++] = (char)(0xE0u | (ch >> 12));
                out[o++] = (char)(0x80u | ((ch >> 6) & 0x3Fu));
                out[o++] = (char)(0x80u | (ch & 0x3Fu));
            }
        }
        out[o] = '\0';
        return 0;
    }
    return -1;
}

/* Look up a string key in the top-level dict and return its value object index. */
static inline int x2d_bp_dict_find(const struct X2dBpReader *r, const char *key_name,
                                   uint64_t *val_idx_out) {
    size_t pos = 0;
    if (x2d_bp_obj_offset(r, r->top_obj, &pos) != 0) return -1;
    uint8_t mark = r->buf[pos];
    if ((mark & 0xF0u) != 0xD0u) return -1;
    size_t cnt = 0, dpos = 0;
    if (x2d_bp_read_count(r, pos, mark & 0x0Fu, &cnt, &dpos) != 0) return -1;
    if (dpos + cnt * 2u * r->ref_size > r->off_table_off) return -1;

    char kbuf[128];
    for (size_t i = 0; i < cnt; ++i) {
        uint64_t kref = x2d_bp_read_be(r->buf + dpos + i * r->ref_size, r->ref_size);
        if (x2d_bp_read_string_obj(r, kref, kbuf, sizeof(kbuf)) == 0 && strcmp(kbuf, key_name) == 0) {
            *val_idx_out = x2d_bp_read_be(r->buf + dpos + (cnt + i) * r->ref_size, r->ref_size);
            return 0;
        }
    }
    return -1;
}

static inline int x2d_bp_dict_get_string(const struct X2dBpReader *r, const char *key_name,
                                         char *out, size_t cap) {
    uint64_t vref = 0;
    if (x2d_bp_dict_find(r, key_name, &vref) != 0) return -1;
    return x2d_bp_read_string_obj(r, vref, out, cap);
}

/* ---- High-level AirDrop Payload Builders ---- */
struct X2dAirDropFileMeta {
    const char *file_name;   /* Basename, e.g. "B0000123.JPG" or "B0000123.3FR" */
    const char *uti_type;    /* e.g. "public.jpeg", "com.hasselblad.3fr-raw-image" */
    const char *bom_path;    /* e.g. "./B0000123.JPG" */
    uint64_t    file_size;   /* Optional byte size (>0 emits FileSize key for iOS 26+) */
};

static inline const char *x2d_airdrop_guess_uti(const char *filename) {
    if (!filename) return "public.data";
    const char *dot = strrchr(filename, '.');
    if (!dot) return "public.data";
    if (strcasecmp(dot, ".jpg") == 0 || strcasecmp(dot, ".jpeg") == 0) return "public.jpeg";
    if (strcasecmp(dot, ".png") == 0) return "public.png";
    if (strcasecmp(dot, ".heic") == 0 || strcasecmp(dot, ".heif") == 0) return "public.heic";
    if (strcasecmp(dot, ".3fr") == 0) return "com.hasselblad.3fr-raw-image";
    if (strcasecmp(dot, ".fff") == 0) return "com.hasselblad.fff-raw-image";
    if (strcasecmp(dot, ".dng") == 0) return "com.adobe.raw-image";
    if (strcasecmp(dot, ".tif") == 0 || strcasecmp(dot, ".tiff") == 0) return "public.tiff";
    if (strcasecmp(dot, ".txt") == 0) return "public.plain-text";
    return "public.data";
}

/* Build POST /Discover bplist (empty dict {} works for Everyone mode on macOS/iOS). */
static inline int x2d_airdrop_build_discover_plist(struct X2dBpBuf *out) {
    struct X2dBpWriter w;
    x2d_bp_writer_init(&w);
    int root = x2d_bp_add_dict(&w, NULL, NULL, 0u);
    if (x2d_bp_finish(&w, root) != 0) {
        x2d_bp_writer_free(&w);
        return -1;
    }
    *out = w.body;
    return 0;
}

/* Build POST /Ask bplist with sender identity, TransferID ({id: UUID}), file metadata array, and optional JPEG FileIcon. */
static inline int x2d_airdrop_build_ask_plist_ex(
    struct X2dBpBuf *out,
    const char *sender_name,
    const char *sender_model,
    const char *sender_id,
    const char *transfer_id,
    const struct X2dAirDropFileMeta *files,
    size_t num_files,
    const uint8_t *file_icon_jpg,
    size_t file_icon_len) {
    if (!out || !files || num_files == 0u || num_files > 32u) return -1;
    struct X2dBpWriter w;
    x2d_bp_writer_init(&w);

    int k_fn = x2d_bp_add_string(&w, "FileName");
    int k_ft = x2d_bp_add_string(&w, "FileType");
    int k_bp = x2d_bp_add_string(&w, "FileBomPath");
    int k_id = x2d_bp_add_string(&w, "FileIsDirectory");
    int k_fs = -1;
    int v_false = x2d_bp_add_bool(&w, 0);

    int file_dicts[32];
    for (size_t i = 0; i < num_files; ++i) {
        int v_fn = x2d_bp_add_string(&w, files[i].file_name);
        int v_ft = x2d_bp_add_string(&w, files[i].uti_type ? files[i].uti_type : x2d_airdrop_guess_uti(files[i].file_name));
        int v_bp = x2d_bp_add_string(&w, files[i].bom_path);
        int fk[5] = {k_fn, k_ft, k_bp, k_id, 0};
        int fv[5] = {v_fn, v_ft, v_bp, v_false, 0};
        size_t fc = 4u;
        if (files[i].file_size > 0u) {
            if (k_fs < 0) k_fs = x2d_bp_add_string(&w, "FileSize");
            fk[fc] = k_fs;
            fv[fc] = x2d_bp_add_int(&w, files[i].file_size);
            fc++;
        }
        file_dicts[i] = x2d_bp_add_dict(&w, fk, fv, fc);
    }
    int v_files = x2d_bp_add_array(&w, file_dicts, num_files);

    int rk[10], rv[10];
    size_t rn = 0;
    rk[rn] = x2d_bp_add_string(&w, "SenderComputerName");
    rv[rn++] = x2d_bp_add_string(&w, sender_name ? sender_name : "Hasselblad X2D 100C");
    rk[rn] = x2d_bp_add_string(&w, "SenderModelName");
    rv[rn++] = x2d_bp_add_string(&w, sender_model ? sender_model : "X2D 100C");
    rk[rn] = x2d_bp_add_string(&w, "SenderID");
    rv[rn++] = x2d_bp_add_string(&w, sender_id ? sender_id : "a1b2c3d4e5f6");
    rk[rn] = x2d_bp_add_string(&w, "BundleID");
    rv[rn++] = x2d_bp_add_string(&w, "com.apple.finder");
    rk[rn] = x2d_bp_add_string(&w, "ConvertMediaFormats");
    rv[rn++] = v_false;
    if (transfer_id && transfer_id[0]) {
        int k_tid_id = x2d_bp_add_string(&w, "id");
        int v_tid_id = x2d_bp_add_string(&w, transfer_id);
        int v_tid_dict = x2d_bp_add_dict(&w, &k_tid_id, &v_tid_id, 1u);
        rk[rn] = x2d_bp_add_string(&w, "TransferID");
        rv[rn++] = v_tid_dict;
    }
    rk[rn] = x2d_bp_add_string(&w, "Files");
    rv[rn++] = v_files;
    if (file_icon_jpg && file_icon_len > 0u) {
        rk[rn] = x2d_bp_add_string(&w, "FileIcon");
        rv[rn++] = x2d_bp_add_data(&w, file_icon_jpg, file_icon_len);
    }

    int root = x2d_bp_add_dict(&w, rk, rv, rn);
    if (x2d_bp_finish(&w, root) != 0) {
        x2d_bp_writer_free(&w);
        return -1;
    }
    *out = w.body;
    return 0;
}

static inline int x2d_airdrop_build_ask_plist(
    struct X2dBpBuf *out,
    const char *sender_name,
    const char *sender_model,
    const char *sender_id,
    const struct X2dAirDropFileMeta *files,
    size_t num_files,
    const uint8_t *file_icon_jpg,
    size_t file_icon_len) {
    return x2d_airdrop_build_ask_plist_ex(out, sender_name, sender_model, sender_id, NULL,
                                          files, num_files, file_icon_jpg, file_icon_len);
}

#endif /* X2D_AIRDROP_BPLIST_H */
