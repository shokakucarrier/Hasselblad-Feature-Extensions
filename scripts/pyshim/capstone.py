# Minimal AArch64 Capstone shim backed by NDK 30 llvm-objdump via minimal ELF64 wrapper.
import os, re, shutil, struct, subprocess, tempfile
from pathlib import Path

CS_ARCH_ARM64 = 1
CS_MODE_LITTLE_ENDIAN = 0
_DEFAULT_OBJDUMP = "/home/kaine/Android/Sdk/ndk/30.0.16248370/toolchains/llvm/prebuilt/linux-x86_64/bin/llvm-objdump"
LLVM_OBJDUMP = os.environ.get("LLVM_OBJDUMP") or (
    _DEFAULT_OBJDUMP if Path(_DEFAULT_OBJDUMP).exists() else (shutil.which("llvm-objdump") or "/usr/bin/llvm-objdump")
)

def _wrap_elf64_aarch64(code: bytes, vaddr: int) -> bytes:
    shstr = b"\x00.text\x00.shstrtab\x00"
    ehdr_sz = 64
    text_off = ehdr_sz
    shstr_off = text_off + len(code)
    pad = (-shstr_off) & 7
    shstr_off += pad
    shdr_off = shstr_off + len(shstr)
    shdr_pad = (-shdr_off) & 7
    shdr_off += shdr_pad
    ehdr = struct.pack(
        "<16sHHIQQQIHHHHHH",
        b"\x7fELF\x02\x01\x01" + b"\x00" * 9,
        2, 183, 1, vaddr, 0, shdr_off, 0, ehdr_sz, 0, 0, 64, 3, 2,
    )
    sh_null = b"\x00" * 64
    sh_text = struct.pack("<IIQQQQIIQQ", 1, 1, 6, vaddr, text_off, len(code), 0, 0, 4, 0)
    sh_shstr = struct.pack("<IIQQQQIIQQ", 7, 3, 0, 0, shstr_off, len(shstr), 0, 0, 1, 0)
    return ehdr + code + b"\x00" * pad + shstr + b"\x00" * shdr_pad + sh_null + sh_text + sh_shstr

class Operand:
    def __init__(self, imm=0, reg=0, mem=None):
        self.imm = imm
        self.reg = reg
        self.mem = mem

class Insn:
    def __init__(self, address, raw_bytes, mnemonic, op_str, operands):
        self.address = address
        self.bytes = raw_bytes
        self.mnemonic = mnemonic
        self.op_str = op_str
        self.operands = operands

class Cs:
    def __init__(self, arch, mode):
        self.detail = False

    def disasm(self, code: bytes, offset: int):
        if not code:
            return []
        elf_bytes = _wrap_elf64_aarch64(code, offset)
        with tempfile.NamedTemporaryFile(suffix=".elf", delete=False) as tf:
            tf.write(elf_bytes)
            tpath = Path(tf.name)
        try:
            r = subprocess.run(
                [LLVM_OBJDUMP, "-d", "--no-show-raw-insn", str(tpath)],
                capture_output=True, text=True, check=True,
            )
        finally:
            tpath.unlink(missing_ok=True)
        insns = []
        line_re = re.compile(r"^\s*([0-9a-fA-F]+):\s+(\S+)(?:\s+(.*))?$")
        for line in r.stdout.splitlines():
            m = line_re.match(line)
            if not m:
                continue
            addr = int(m.group(1), 16)
            mnem = m.group(2).strip()
            ops = (m.group(3) or "").strip()
            comment_imm = None
            if "//" in ops:
                ops_part, cmt = ops.split("//", 1)
                ops = ops_part.strip()
                cm = re.search(r"0x([0-9a-fA-F]+)", cmt)
                if cm:
                    comment_imm = int(cm.group(1), 16)
            idx = addr - offset
            if idx < 0 or idx + 4 > len(code):
                continue
            raw = code[idx:idx + 4]
            parts = []
            cur = []
            depth = 0
            for ch in ops:
                if ch == "[":
                    depth += 1
                elif ch == "]":
                    depth -= 1
                if ch == "," and depth == 0:
                    parts.append("".join(cur).strip())
                    cur = []
                else:
                    cur.append(ch)
            if cur:
                parts.append("".join(cur).strip())
            word = struct.unpack("<I", raw)[0]
            pc_imm = None
            if mnem == "adrp":
                immlo = (word >> 29) & 3
                immhi = (word >> 5) & 0x7ffff
                imm = (immhi << 2) | immlo
                if imm & (1 << 20):
                    imm -= 1 << 21
                pc_imm = (addr & ~0xfff) + (imm << 12)
            elif mnem == "adr":
                immlo = (word >> 29) & 3
                immhi = (word >> 5) & 0x7ffff
                imm = (immhi << 2) | immlo
                if imm & (1 << 20):
                    imm -= 1 << 21
                pc_imm = addr + imm
            elif mnem in ("b", "bl"):
                imm = word & 0x3ffffff
                if imm & (1 << 25):
                    imm -= 1 << 26
                pc_imm = addr + (imm << 2)
            elif mnem.startswith("b.") or mnem in ("cbz", "cbnz"):
                imm = (word >> 5) & 0x7ffff
                if imm & (1 << 18):
                    imm -= 1 << 19
                pc_imm = addr + (imm << 2)
            elif mnem in ("tbz", "tbnz"):
                imm = (word >> 5) & 0x3fff
                if imm & (1 << 13):
                    imm -= 1 << 14
                pc_imm = addr + (imm << 2)
            operands = []
            for p_i, p in enumerate(parts):
                imm_val = 0
                if p_i == len(parts) - 1 and pc_imm is not None:
                    imm_val = pc_imm
                elif p.startswith("#"):
                    s = p[1:].strip()
                    try:
                        imm_val = int(s, 0)
                    except ValueError:
                        imm_val = 0
                elif p.startswith("0x"):
                    try:
                        imm_val = int(p, 16)
                    except ValueError:
                        imm_val = 0
                elif p_i == len(parts) - 1 and comment_imm is not None:
                    imm_val = comment_imm
                operands.append(Operand(imm=imm_val))
            if mnem == "fmov" and "#" in ops:
                m_f = re.search(r"#([0-9]+\.[0-9]+)$", ops)
                if m_f:
                    val = float(m_f.group(1))
                    ops = ops[:m_f.start()] + f"#{val:.8f}"
            insns.append(Insn(addr, raw, mnem, ops, operands))
        return insns
