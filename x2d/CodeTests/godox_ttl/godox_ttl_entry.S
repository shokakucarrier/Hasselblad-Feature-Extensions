.text
.align 4
.global x2d_godox_log_mgr_trampoline
.hidden x2d_godox_log_mgr_trampoline
.type x2d_godox_log_mgr_trampoline, %function
x2d_godox_log_mgr_trampoline:
    /* Fast path: only intercept nikonflash log tag (x0 == g_nikonflash_tag) */
    adrp x16, g_nikonflash_tag
    ldr  x16, [x16, :lo12:g_nikonflash_tag]
    cmp  x0, x16
    b.ne .L_passthrough

    /* Save caller args + lr, call C observer with (ret_lr, x19, x20, x21, x22, x28) */
    stp  x29, x30, [sp, #-48]!
    mov  x29, sp
    stp  x0, x1, [sp, #16]
    stp  x2, x3, [sp, #32]

    mov  x0, x30
    mov  x1, x19
    mov  x2, x20
    mov  x3, x21
    mov  x4, x22
    mov  x5, x28
    bl   x2d_godox_on_nikonflash_log
    /* If C returns 1 at 0xd08d0 (CLS wireless detected), zero w19 so stock cbz w19 sets is_profoto=1 */
    cbz  w0, .L_keep_x19
    mov  x19, xzr
.L_keep_x19:

    ldp  x0, x1, [sp, #16]
    ldp  x2, x3, [sp, #32]
    ldp  x29, x30, [sp], #48

.L_passthrough:
    adrp x16, g_orig_log_mgr_check
    ldr  x16, [x16, :lo12:g_orig_log_mgr_check]
    br   x16
.size x2d_godox_log_mgr_trampoline, .-x2d_godox_log_mgr_trampoline
