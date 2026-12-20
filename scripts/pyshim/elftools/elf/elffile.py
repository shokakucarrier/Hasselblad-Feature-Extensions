# Pure-Python minimal ELF64 shim compatible with pyelftools calls in Hasselblad-Feature-Extensions.
import struct

EM_MAP = {183: "EM_AARCH64", 62: "EM_X86_64"}
PT_MAP = {0: "PT_NULL", 1: "PT_LOAD", 2: "PT_DYNAMIC", 3: "PT_INTERP", 4: "PT_NOTE", 6: "PT_PHDR", 0x6474e551: "PT_GNU_STACK"}
DT_MAP = {
    0: "DT_NULL", 1: "DT_NEEDED", 2: "DT_PLTRELSZ", 3: "DT_PLTGOT", 4: "DT_HASH",
    5: "DT_STRTAB", 6: "DT_SYMTAB", 7: "DT_RELA", 8: "DT_RELASZ", 9: "DT_RELAENT",
    10: "DT_STRSZ", 11: "DT_SYMENT", 12: "DT_INIT", 13: "DT_FINI", 14: "DT_SONAME",
    15: "DT_RPATH", 16: "DT_SYMBOLIC", 25: "DT_INIT_ARRAY", 26: "DT_FINI_ARRAY",
    27: "DT_INIT_ARRAYSZ", 28: "DT_FINI_ARRAYSZ", 29: "DT_RUNPATH", 30: "DT_FLAGS",
}
STT_MAP = {0: "STT_NOTYPE", 1: "STT_OBJECT", 2: "STT_FUNC", 3: "STT_SECTION", 4: "STT_FILE", 5: "STT_COMMON", 6: "STT_TLS"}
STB_MAP = {0: "STB_LOCAL", 1: "STB_GLOBAL", 2: "STB_WEAK"}

class Symbol:
    def __init__(self, name, st_info, st_other, st_shndx, st_value, st_size):
        self.name = name
        self._d = {
            "st_value": st_value,
            "st_size": st_size,
            "st_shndx": "SHN_UNDEF" if st_shndx == 0 else st_shndx,
            "st_info": {"type": STT_MAP.get(st_info & 0xf, str(st_info & 0xf)), "bind": STB_MAP.get(st_info >> 4, str(st_info >> 4))},
            "st_other": {"visibility": st_other & 3},
        }
    def __getitem__(self, k):
        return self._d[k]

class Reloc:
    def __init__(self, r_offset, r_info, r_addend):
        self._d = {"r_offset": r_offset, "r_info": r_info, "r_info_sym": r_info >> 32, "r_info_type": r_info & 0xffffffff, "r_addend": r_addend}
    def __getitem__(self, k):
        return self._d[k]

class DynTag:
    def __init__(self, d_tag, d_val):
        class Entry:
            pass
        self.entry = Entry()
        self.entry.d_tag = DT_MAP.get(d_tag, d_tag)
        self.entry.d_val = d_val

class Segment:
    def __init__(self, raw, hdr):
        self._raw = raw
        self._d = hdr
    def __getitem__(self, k):
        return self._d[k]
    def data(self):
        return self._raw[self._d["p_offset"]:self._d["p_offset"] + self._d["p_filesz"]]

class Section:
    def __init__(self, elf, name, hdr):
        self._elf = elf
        self.name = name
        self._d = hdr
    def __getitem__(self, k):
        return self._d[k]
    def data(self):
        return self._elf._raw[self._d["sh_offset"]:self._d["sh_offset"] + self._d["sh_size"]]
    def _strtab(self):
        return self._elf.get_section(self._d["sh_link"]).data()
    def _cstr(self, buf, off):
        if off >= len(buf):
            return ""
        end = buf.find(b"\x00", off)
        return buf[off:end if end != -1 else len(buf)].decode("utf-8", errors="replace")
    def iter_symbols(self):
        d = self.data()
        st = self._strtab()
        entsz = self._d["sh_entsize"] or 24
        for off in range(0, len(d), entsz):
            st_name, st_info, st_other, st_shndx, st_value, st_size = struct.unpack_from("<IBBHQQ", d, off)
            yield Symbol(self._cstr(st, st_name), st_info, st_other, st_shndx, st_value, st_size)
    def get_symbol(self, idx):
        d = self.data()
        st = self._strtab()
        entsz = self._d["sh_entsize"] or 24
        st_name, st_info, st_other, st_shndx, st_value, st_size = struct.unpack_from("<IBBHQQ", d, idx * entsz)
        return Symbol(self._cstr(st, st_name), st_info, st_other, st_shndx, st_value, st_size)
    def iter_relocations(self):
        d = self.data()
        entsz = self._d["sh_entsize"] or 24
        for off in range(0, len(d), entsz):
            r_offset, r_info, r_addend = struct.unpack_from("<QQq", d, off)
            yield Reloc(r_offset, r_info, r_addend)
    def iter_tags(self):
        d = self.data()
        for off in range(0, len(d), 16):
            d_tag, d_val = struct.unpack_from("<QQ", d, off)
            yield DynTag(d_tag, d_val)
            if d_tag == 0:
                break

class ELFFile:
    def __init__(self, stream):
        self._raw = stream.read()
        assert self._raw[:4] == b"\x7fELF" and self._raw[4] == 2 and self._raw[5] == 1, "Only 64-bit LE ELF supported"
        e_type, e_machine, e_version, e_entry, e_phoff, e_shoff, e_flags, e_ehsize, e_phentsize, e_phnum, e_shentsize, e_shnum, e_shstrndx = struct.unpack_from("<HHIQQQIHHHHHH", self._raw, 16)
        self._hdr = {"e_type": e_type, "e_machine": EM_MAP.get(e_machine, e_machine), "e_entry": e_entry}
        self._segments = []
        for i in range(e_phnum):
            p_type, p_flags, p_offset, p_vaddr, p_paddr, p_filesz, p_memsz, p_align = struct.unpack_from("<IIQQQQQQ", self._raw, e_phoff + i * e_phentsize)
            self._segments.append(Segment(self._raw, {
                "p_type": PT_MAP.get(p_type, p_type), "p_flags": p_flags, "p_offset": p_offset,
                "p_vaddr": p_vaddr, "p_paddr": p_paddr, "p_filesz": p_filesz, "p_memsz": p_memsz, "p_align": p_align,
            }))
        raw_secs = []
        for i in range(e_shnum):
            sh_name, sh_type, sh_flags, sh_addr, sh_offset, sh_size, sh_link, sh_info, sh_addralign, sh_entsize = struct.unpack_from("<IIQQQQIIQQ", self._raw, e_shoff + i * e_shentsize)
            raw_secs.append({
                "sh_name": sh_name, "sh_type": sh_type, "sh_flags": sh_flags, "sh_addr": sh_addr,
                "sh_offset": sh_offset, "sh_size": sh_size, "sh_link": sh_link, "sh_info": sh_info,
                "sh_addralign": sh_addralign, "sh_entsize": sh_entsize,
            })
        shstr = b""
        if e_shnum and e_shstrndx < e_shnum:
            s = raw_secs[e_shstrndx]
            shstr = self._raw[s["sh_offset"]:s["sh_offset"] + s["sh_size"]]
        self._sections = []
        self._by_name = {}
        for s in raw_secs:
            end = shstr.find(b"\x00", s["sh_name"])
            name = shstr[s["sh_name"]:end if end != -1 else len(shstr)].decode("utf-8", errors="replace") if shstr else ""
            sec = Section(self, name, s)
            self._sections.append(sec)
            if name:
                self._by_name[name] = sec
    def __getitem__(self, k):
        return self._hdr[k]
    def iter_segments(self):
        return iter(self._segments)
    def iter_sections(self):
        return iter(self._sections)
    def get_section(self, idx):
        return self._sections[idx]
    def get_section_by_name(self, name):
        return self._by_name.get(name)
