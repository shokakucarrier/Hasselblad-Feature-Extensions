#!/usr/bin/env python3
"""
patch_bcm43752_fw.py — Patch stock BCM43752A2 firmware (fw_bcm43752a2_ag.bin)
with a minimal Thumb-2 wlc_doiovar_patch hook for safe ROM/RAM reading.

Target firmware:
  4362a2-roml/config_sdio_release_dji Version=18.35.387.23.16801.1 (717,241 B)
  RAM_BASE          = 0x00170000
  HOOK_VA           = 0x00180900  (inside 1,832 B zero-padding at end of .text)
  MEMCPY_VA         = 0x0018329c
  DOIOVAR_PATCH_VA  = 0x0019c854
  DOIOVAR_PTR_VA    = 0x001f8fe8  (literal pool entry holding 0x0019c855)
"""

import os
import struct
import subprocess
import sys
import tempfile

RAM_BASE = 0x00170000
HOOK_VA = 0x00180900
MEMCPY_VA = 0x0018329C
DOIOVAR_PATCH_VA = 0x0019C854
DOIOVAR_PTR_VA = 0x001F8FE8
EXPECTED_ORIG_PTR = 0x0019C855

ASM_SRC = f"""
    .syntax unified
    .thumb
    .cpu cortex-r4

    .section .text.hook, "ax", %progbits
    .global _start
    .thumb_func
_start:
    cmp.w   r1, #280            @ IOV_GVAL(140) == chan_info_list GET
    bne.w   call_orig
    cmp     r3, #16             @ plen >= 16 bytes
    blo.w   call_orig
    push    {{r4, lr}}          @ sp += -8; a=[sp,#8], alen=[sp,#12]
    ldr.w   r12, [r2, #1]       @ magic at p+1 (4-byte aligned after "chan_info_list\\0" + pad)
    movw    r4, #0x4452
    movt    r4, #0x5832         @ 0x58324452 ("RD2X")
    cmp     r12, r4
    bne     restore_orig
    ldr.w   r1, [r2, #5]        @ src = chip_addr
    ldr.w   r2, [r2, #9]        @ len = read_len
    ldr     r0, [sp, #8]        @ dst = a
    ldr     r4, [sp, #12]       @ alen
    cmp     r2, r4
    it      hi
    movhi   r2, r4              @ clamp len <= alen
    bl      fw_memcpy
    movs    r0, #0              @ BCME_OK
    pop     {{r4, pc}}
restore_orig:
    pop     {{r4, lr}}
call_orig:
    b.w     fw_doiovar_patch
"""

LD_SCRIPT = f"""
SECTIONS {{
    . = {hex(HOOK_VA)};
    .text : {{ *(.text*) }}
}}
PROVIDE(fw_memcpy = {hex(MEMCPY_VA | 1)});
PROVIDE(fw_doiovar_patch = {hex(DOIOVAR_PATCH_VA | 1)});
"""


def build_hook_bytes() -> bytes:
    with tempfile.TemporaryDirectory() as td:
        s_path = os.path.join(td, "hook.s")
        o_path = os.path.join(td, "hook.o")
        ld_path = os.path.join(td, "hook.ld")
        elf_path = os.path.join(td, "hook.elf")
        bin_path = os.path.join(td, "hook.bin")

        with open(s_path, "w") as f:
            f.write(ASM_SRC)
        with open(ld_path, "w") as f:
            f.write(LD_SCRIPT)

        ndk_bin = "/home/kaine/Android/Sdk/ndk/30.0.16138531/toolchains/llvm/prebuilt/linux-arm64/bin"
        clang = os.path.join(ndk_bin, "clang")
        lld = os.path.join(ndk_bin, "ld.lld")
        objcopy = os.path.join(ndk_bin, "llvm-objcopy")
        objdump = os.path.join(ndk_bin, "llvm-objdump")

        subprocess.run([clang, "--target=armv7r-none-eabi", "-mthumb", "-c", s_path, "-o", o_path], check=True)
        subprocess.run([lld, "-T", ld_path, o_path, "-o", elf_path], check=True)
        subprocess.run([objcopy, "-O", "binary", "-j", ".text", elf_path, bin_path], check=True)

        dis = subprocess.run([objdump, "-d", "--triple=thumbv7r-none-eabi", elf_path],
                             text=True, capture_output=True, check=True)
        print(dis.stdout)

        with open(bin_path, "rb") as f:
            return f.read()


def main():
    in_path = sys.argv[1] if len(sys.argv) > 1 else "/tmp/fw_bcm43752a2_ag.bin"
    out_path = sys.argv[2] if len(sys.argv) > 2 else "/tmp/fw_bcm43752a2_romdump.bin"

    with open(in_path, "rb") as f:
        fw = bytearray(f.read())

    orig_ptr = struct.unpack_from("<I", fw, DOIOVAR_PTR_VA - RAM_BASE)[0]
    if orig_ptr != EXPECTED_ORIG_PTR:
        raise RuntimeError(f"Unexpected pointer at {hex(DOIOVAR_PTR_VA)}: {hex(orig_ptr)}")

    hook_bytes = build_hook_bytes()
    print(f"Hook size: {len(hook_bytes)} bytes at {hex(HOOK_VA)}")

    hook_off = HOOK_VA - RAM_BASE
    if any(b != 0 for b in fw[hook_off : hook_off + len(hook_bytes)]):
        raise RuntimeError(f"Target cave at {hex(HOOK_VA)} is not zero-filled!")

    fw[hook_off : hook_off + len(hook_bytes)] = hook_bytes
    struct.pack_into("<I", fw, DOIOVAR_PTR_VA - RAM_BASE, HOOK_VA | 1)

    with open(out_path, "wb") as f:
        f.write(fw)
    print(f"Wrote patched firmware ({len(fw)} bytes) to {out_path}")


if __name__ == "__main__":
    main()
