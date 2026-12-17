/* 原厂计数器只在画面变化通过检查时增加；不修改计数器或原厂参数。
 * 根据 /blackbox/x2d-afc-response.txt 的 3 档模式动态决定 AFC 稳定等待帧数。 */
#ifndef X2D_AFC_SETTLE_POLICY_H
#define X2D_AFC_SETTLE_POLICY_H

static inline unsigned afc_settle_frames_for_mode(int mode) {
    if (mode == 0) return 2;  /* 快速: ~33ms @ 60fps */
    if (mode == 2) return 10; /* 稳健: ~167ms @ 60fps */
    return 5;                 /* 中等(默认): ~83ms @ 60fps */
}

static inline int afc_settle_result_for_mode(int original, unsigned channel, int afc,
                                             unsigned stable, unsigned fps100, int mode) {
    if (original != 1 || channel != 0 || afc != 1 ||
        fps100 == 0 || fps100 > 24000) return original;
    unsigned frames = afc_settle_frames_for_mode(mode);
    return stable >= frames ? 0 : original;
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
