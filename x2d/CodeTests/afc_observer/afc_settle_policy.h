/* 原厂计数器只在画面变化通过检查时增加；不修改计数器或原厂参数。
 * Rev 23: 接入统一 X2dAfBus 状态机：
 *   - ACQUIRE / PURSUIT（首次捕获/连续追焦）使用 1 帧快速放行 (~16ms)，消除 83ms 滞后；
 *   - LOCKED（静止锁焦）保持 5 帧稳健防抖 (~83ms @ 60fps)，防止焦面微颤。 */
#ifndef X2D_AFC_SETTLE_POLICY_H
#define X2D_AFC_SETTLE_POLICY_H

static inline unsigned afc_settle_frames_for_mode(int mode) {
    /* Rev 21+23: 静止锁焦态统一 5 帧 (~83ms @ 60fps)，三档区分点在 3D 跟踪与 YOLO 置信度 */
    (void)mode;
    return 5;
}

static inline unsigned afc_settle_frames_for_state(int mode, int settle_fast) {
    if (settle_fast) return 1;
    return afc_settle_frames_for_mode(mode);
}

static inline int afc_settle_result_for_state(int original, unsigned channel, int afc,
                                              unsigned stable, unsigned fps100,
                                              int mode, int settle_fast) {
    if (original != 1 || channel != 0 || afc != 1 ||
        fps100 == 0 || fps100 > 24000) return original;
    unsigned frames = afc_settle_frames_for_state(mode, settle_fast);
    return stable >= frames ? 0 : original;
}

static inline int afc_settle_result_for_mode(int original, unsigned channel, int afc,
                                             unsigned stable, unsigned fps100, int mode) {
    return afc_settle_result_for_state(original, channel, afc, stable, fps100, mode, 0);
}

static inline int afc_settle_result(int original, unsigned channel, int afc,
                                    unsigned stable, unsigned fps100) {
    if (original != 1 || channel != 0 || afc != 1 ||
        fps100 == 0 || fps100 > 24000) return original;
#ifdef X2D_AFC_SETTLE_ONE_FRAME
    unsigned frames = 1;
#else
    unsigned frames = (fps100 + 1500) / 3000;
#endif
    if (!frames) frames = 1;
    return stable >= frames ? 0 : original;
}
#endif
