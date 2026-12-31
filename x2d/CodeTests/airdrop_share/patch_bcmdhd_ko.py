#!/usr/bin/env python3
"""
X2D 100C (4.2.0): Binary Patcher for stock /system/lib/modules/bcmdhd.ko -> bcmdhd_awdl.ko.

Applies two surgical, ABI-exact AArch64 patches to a COPY of stock bcmdhd.ko
(never modifies stock bcmdhd.ko or standby Slot 1):
  1. dhd_mon_if_subif_start_xmit (.text+0x8300c):
       Branch directly to 0x830b8 (dhd_start_xmit) so monitor sub-interfaces pass
       raw radiotap + 802.11 Management/Action/Data frames untouched instead of
       dropping non-Data frames ((fc & 0x0c) != 0x08).
  2. dhd_ioctl (.text+0x29524 -> trampoline in dead space .text+0x83018):
       Adds custom ioctl cmd 0x58 (DHD_X2D_READ_MEM) that safely acquires
       dhd_os_sdlock + dhdsdio_clkctl(CLK_AVAIL) and calls dhd_bus_membytes(read)
       to read BCM43752A2 ROM/RAM over SDIO (for Nexmon-style firmware patching).
"""
import struct
import sys
from pathlib import Path

TEXT_FILE_OFF = 0x00000068
RELA_TEXT_OFF = 0x00152520
RELA_TEXT_ENT = 24

# Exact verified symbols in stock X2D 4.2.0 bcmdhd.ko (.text offsets)
ADDR_DHD_IOCTL_DEFAULT = 0x29524
ADDR_DHD_IOCTL_UNLOCK  = 0x29598
ADDR_MON_XMIT_PULL     = 0x8300C
ADDR_MON_XMIT_SEND     = 0x830B8
ADDR_STUB              = 0x83018

ADDR_SD_LOCK           = 0x10D94
ADDR_SD_UNLOCK         = 0x10DE0
ADDR_CLKCTL            = 0x8E580
ADDR_BUS_MEMBYTES      = 0x98800

DEAD_RELA_OFFSETS      = {0x83014, 0x83078, 0x830B4}


def enc_b(pc: int, target: int) -> int:
    delta = (target - pc) >> 2
    assert -(1 << 25) <= delta < (1 << 25), f"B out of range: {hex(pc)} -> {hex(target)}"
    return 0x14000000 | (delta & 0x03FFFFFF)


def enc_bl(pc: int, target: int) -> int:
    delta = (target - pc) >> 2
    assert -(1 << 25) <= delta < (1 << 25), f"BL out of range: {hex(pc)} -> {hex(target)}"
    return 0x94000000 | (delta & 0x03FFFFFF)


def enc_bcond(pc: int, target: int, cond: int) -> int:
    delta = (target - pc) >> 2
    assert -(1 << 18) <= delta < (1 << 18), f"B.cond out of range"
    return 0x54000000 | ((delta & 0x7FFFF) << 5) | (cond & 0xF)


def patch_bcmdhd(src_path: Path, dst_path: Path) -> None:
    buf = bytearray(src_path.read_bytes())

    # Verify ELF64 AArch64 and exact stock instruction anchors
    assert buf[:4] == b"\x7fELF" and buf[4] == 2, "Not ELF64"
    orig_ioctl = struct.unpack_from("<I", buf, TEXT_FILE_OFF + ADDR_DHD_IOCTL_DEFAULT)[0]
    assert orig_ioctl == 0x128002D4, f"Unexpected insn at 0x29524: {hex(orig_ioctl)}"
    orig_mon = struct.unpack_from("<I", buf, TEXT_FILE_OFF + ADDR_MON_XMIT_PULL)[0]
    assert orig_mon == 0xAA1403E0, f"Unexpected insn at 0x8300c: {hex(orig_mon)}"

    # Patch 1: dhd_mon_if_subif_start_xmit -> b 0x830b8 (skip radiotap strip & Data-only filter)
    struct.pack_into("<I", buf, TEXT_FILE_OFF + ADDR_MON_XMIT_PULL,
                     enc_b(ADDR_MON_XMIT_PULL, ADDR_MON_XMIT_SEND))
    # NOP at 0x83010..0x83014 (dead skb_pull)
    struct.pack_into("<I", buf, TEXT_FILE_OFF + 0x83010, 0xD503201F)
    struct.pack_into("<I", buf, TEXT_FILE_OFF + 0x83014, 0xD503201F)

    # Patch 2: dhd_ioctl default case (0x29524) -> b 0x83018
    struct.pack_into("<I", buf, TEXT_FILE_OFF + ADDR_DHD_IOCTL_DEFAULT,
                     enc_b(ADDR_DHD_IOCTL_DEFAULT, ADDR_STUB))

    # Build 18-instruction SDIO-locked DHD_X2D_READ_MEM (cmd == 0x58) stub at 0x83018
    # On entry: x19=dhd_pub, x21=buf, w24=buflen, w0=ioc->cmd
    pc = ADDR_STUB
    addr_unsup = ADDR_STUB + 16 * 4  # instruction index 16
    stub = [
        0x7101601F,                           # 0:  cmp  w0, #0x58
        enc_bcond(pc + 4, addr_unsup, 0x1),   # 1:  b.ne unsup
        0x7100131F,                           # 2:  cmp  w24, #4
        enc_bcond(pc + 12, addr_unsup, 0x3),  # 3:  b.lo unsup
        0xAA1303E0,                           # 4:  mov  x0, x19            ; dhd_pub
        enc_bl(pc + 20, ADDR_SD_LOCK),        # 5:  bl   dhd_os_sdlock
        0xF9400660,                           # 6:  ldr  x0, [x19, #8]      ; bus
        0x52800061,                           # 7:  mov  w1, #3             ; CLK_AVAIL
        0x52800002,                           # 8:  mov  w2, #0
        enc_bl(pc + 36, ADDR_CLKCTL),         # 9:  bl   dhdsdio_clkctl
        0xB94002A2,                           # 10: ldr  w2, [x21]          ; chip_addr
        0xAA1303E0,                           # 11: mov  x0, x19            ; dhd_pub
        0x52800001,                           # 12: mov  w1, #0             ; set = 0 (read)
        0xAA1503E3,                           # 13: mov  x3, x21            ; buf
        0x2A1803E4,                           # 14: mov  w4, w24            ; size
        enc_bl(pc + 60, ADDR_BUS_MEMBYTES),   # 15: bl   dhd_bus_membytes
    ]
    # Wait: insert epilogue before unsup so index matches!
    addr_unsup = ADDR_STUB + 19 * 4
    stub[1] = enc_bcond(pc + 4, addr_unsup, 0x1)
    stub[3] = enc_bcond(pc + 12, addr_unsup, 0x3)
    stub.extend([
        0x2A0003F4,                           # 16: mov  w20, w0            ; save ret
        0xAA1303E0,                           # 17: mov  x0, x19
        enc_bl(pc + 72, ADDR_SD_UNLOCK),      # 18: bl   dhd_os_sdunlock
        # Jump back to dhd_ioctl unlock/return
    ])
    # Wait: adjust unsup to index 20
    addr_unsup = ADDR_STUB + 20 * 4
    stub[1] = enc_bcond(pc + 4, addr_unsup, 0x1)
    stub[3] = enc_bcond(pc + 12, addr_unsup, 0x3)
    stub.append(enc_b(pc + 76, ADDR_DHD_IOCTL_UNLOCK))  # 19: b dhd_ioctl_unlock
    stub.append(0x128002D4)                              # 20: mov w20, #-23 (BCME_UNSUPPORTED)
    stub.append(enc_b(pc + 84, ADDR_DHD_IOCTL_UNLOCK))  # 21: b dhd_ioctl_unlock

    assert ADDR_STUB + len(stub) * 4 <= ADDR_MON_XMIT_SEND
    for i, insn in enumerate(stub):
        struct.pack_into("<I", buf, TEXT_FILE_OFF + ADDR_STUB + i * 4, insn)

    # Neutralize the 3 dead relocations in .rela.text (0x83014, 0x83078, 0x830b4)
    # Parse ELF64 section header table to find .rela.text cleanly
    e_shoff = struct.unpack_from("<Q", buf, 40)[0]
    e_shentsize, e_shnum = struct.unpack_from("<HH", buf, 58)
    cleared = 0
    for s in range(e_shnum):
        sh = e_shoff + s * e_shentsize
        sh_type, _, _, sh_offset, sh_size = struct.unpack_from("<IQQQQ", buf, sh + 4)
        # SHT_RELA == 4 and matches .rela.text offset
        if sh_type == 4 and sh_offset == RELA_TEXT_OFF:
            for pos in range(sh_offset, sh_offset + sh_size, RELA_TEXT_ENT):
                r_offset = struct.unpack_from("<Q", buf, pos)[0]
                if r_offset in DEAD_RELA_OFFSETS:
                    struct.pack_into("<QQq", buf, pos, 0, 0, 0)  # R_AARCH64_NONE
                    cleared += 1
    assert cleared == len(DEAD_RELA_OFFSETS), f"Expected 3 cleared relas, got {cleared}"

    dst_path.write_bytes(buf)
    print(f"[OK] Wrote {dst_path} ({len(buf)} bytes, cleared {cleared} dead relocations)")


if __name__ == "__main__":
    src = Path(sys.argv[1]) if len(sys.argv) > 1 else Path("/home/kaine/Projects/Hasselblad/.lab/system/lib/modules/bcmdhd.ko")
    dst = Path(sys.argv[2]) if len(sys.argv) > 2 else Path("/tmp/bcmdhd_awdl.ko")
    patch_bcmdhd(src, dst)
