#ifndef X2D_SUBJECT_IPC_H
#define X2D_SUBJECT_IPC_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <fcntl.h>
#include <unistd.h>

#ifdef __cplusplus
extern "C" {
#endif

#define X2D_SUBJ_CAT_NONE     0u
#define X2D_SUBJ_CAT_PET      1u
#define X2D_SUBJ_CAT_VEHICLE  2u

#define X2D_SUBJ_MASK_PET     1u
#define X2D_SUBJ_MASK_VEHICLE 2u

#define X2D_SUBJ_MAX_BOXES    8
#define X2D_SUBJ_BOXES_MAGIC  0x58325342u /* 'X2SB' */
#define X2D_SUBJ_BOXES_VER    1u

#define X2D_SUBJ_PET_CFG_PATH "/blackbox/x2d-pet-detect.txt"
#define X2D_SUBJ_VEH_CFG_PATH "/blackbox/x2d-vehicle-detect.txt"
#define X2D_SUBJ_BOXES_PATH   "/tmp/x2d-subject-boxes.bin"
#define X2D_SUBJ_CMD_PATH     "/tmp/x2d-subject-cmd.txt"
#define X2D_SUBJ_MODEL_PARAM  "/system/etc/x2d-models/yolo11n.ncnn.param"
#define X2D_SUBJ_MODEL_BIN    "/system/etc/x2d-models/yolo11n.ncnn.bin"
#define X2D_SUBJ_DET_LIB      "/system/lib64/libx2d_subject_det.so"

/* Command kinds in /tmp/x2d-subject-cmd.txt: "X2DSUBC1 <seq> <cmd> <track_id>\n" */
#define X2D_SUBJ_CMD_LOCK     1u
#define X2D_SUBJ_CMD_UNLOCK   2u

/* Raw single-frame detection from YOLO11n (all coordinates normalized 0..10000) */
struct X2dSubjectDet {
    int32_t x1;
    int32_t y1;
    int32_t x2;
    int32_t y2;
    int32_t aim_x;
    int32_t aim_y;
    uint16_t conf_milli;
    uint8_t coco_cls;
    uint8_t category; /* X2D_SUBJ_CAT_PET or X2D_SUBJ_CAT_VEHICLE */
};

/* Temporally smoothed & tracked subject box published to GUI */
struct X2dSubjectBox {
    uint32_t track_id;
    int32_t x1;
    int32_t y1;
    int32_t x2;
    int32_t y2;
    int32_t aim_x;
    int32_t aim_y;
    uint16_t conf_milli;
    uint8_t coco_cls;
    uint8_t category;
    uint8_t is_locked;
    uint8_t is_primary;
    uint16_t age_frames;
};

/* Fixed binary snapshot published atomically to /tmp/x2d-subject-boxes.bin */
struct X2dSubjectBoxesMsg {
    uint32_t magic;
    uint32_t version;
    uint32_t seq;
    uint32_t enabled_mask;
    uint64_t timestamp_ms;
    uint32_t active_af_id;
    uint32_t locked_id;
    uint32_t face_yielding;
    uint32_t count;
    uint32_t last_infer_ms;
    uint32_t model_ready;
    struct X2dSubjectBox boxes[X2D_SUBJ_MAX_BOXES];
};

static inline uint8_t x2d_coco_to_category(int coco_cls) {
    switch (coco_cls) {
    case 14: /* bird */
    case 15: /* cat */
    case 16: /* dog */
    case 17: /* horse */
    case 18: /* sheep */
    case 19: /* cow */
    case 20: /* elephant */
    case 21: /* bear */
    case 22: /* zebra */
    case 23: /* giraffe */
        return X2D_SUBJ_CAT_PET;
    case 1:  /* bicycle */
    case 2:  /* car */
    case 3:  /* motorcycle */
    case 4:  /* airplane */
    case 5:  /* bus */
    case 6:  /* train */
    case 7:  /* truck */
    case 8:  /* boat */
        return X2D_SUBJ_CAT_VEHICLE;
    default:
        return X2D_SUBJ_CAT_NONE;
    }
}

static inline int x2d_coco_enabled(int coco_cls, uint32_t enabled_mask) {
    uint8_t cat = x2d_coco_to_category(coco_cls);
    if (cat == X2D_SUBJ_CAT_PET) return (enabled_mask & X2D_SUBJ_MASK_PET) != 0u;
    if (cat == X2D_SUBJ_CAT_VEHICLE) return (enabled_mask & X2D_SUBJ_MASK_VEHICLE) != 0u;
    return 0;
}

static inline int x2d_subject_read_flag_file(const char *path, const char *prefix) {
    int fd = open(path, O_RDONLY | O_CLOEXEC | O_NOFOLLOW);
    if (fd < 0) return 0;
    char buf[32];
    ssize_t n = read(fd, buf, sizeof(buf) - 1);
    close(fd);
    if (n <= 0) return 0;
    buf[n] = '\0';
    size_t plen = strlen(prefix);
    if ((size_t)n < plen + 2) return 0;
    if (memcmp(buf, prefix, plen) != 0) return 0;
    if (buf[plen] == '1' && (buf[plen + 1] == '\n' || buf[plen + 1] == '\0')) return 1;
    return 0;
}

static inline uint32_t x2d_subject_read_enabled_mask(void) {
    uint32_t mask = 0u;
    if (x2d_subject_read_flag_file(X2D_SUBJ_PET_CFG_PATH, "X2DPET1 ")) mask |= X2D_SUBJ_MASK_PET;
    if (x2d_subject_read_flag_file(X2D_SUBJ_VEH_CFG_PATH, "X2DVEH1 ")) mask |= X2D_SUBJ_MASK_VEHICLE;
    return mask;
}

/* C ABI exported by libx2d_subject_det.so */
typedef void *(*x2d_subdet_create_fn)(const char *param_path, const char *bin_path, int threads);
typedef void (*x2d_subdet_destroy_fn)(void *ctx);
typedef int (*x2d_subdet_detect_nv12_fn)(void *ctx,
                                         const uint8_t *y_plane, int y_stride,
                                         const uint8_t *uv_plane, int uv_stride,
                                         int src_w, int src_h,
                                         int target_size,
                                         uint32_t enabled_mask,
                                         int conf_milli,
                                         struct X2dSubjectDet *out_dets,
                                         int max_dets);

#ifdef __cplusplus
}
#endif

#endif
