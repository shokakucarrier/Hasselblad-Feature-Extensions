#!/usr/bin/env python3
"""
Hasselblad X2D 100C (Firmware 4.2.0) Cross-Platform ADB TUI Installer & Diagnostics.

Supports Linux and Windows using Python 3.9+ standard library only (no pip packages,
no Phocus required):
  - Auto-enables USB ADB via X2D Vendor Interface 3 (libusb-1.0 on Linux/macOS,
    native WinUSB SetupDi/winusb.dll on Windows with libusb-1.0.dll fallback).
  - Installs / updates verified AArch64 extension payloads atomically over ADB.
  - Verifies 5/5 stock core binary SHA-256 guards, SELinux labels, and /system ro mount.
  - Provides live diagnostics, junk cleanup (never touches DCIM), quick AF-C / 3D-Tracking /
    LiveView settings, and safe uninstall.
"""
from __future__ import annotations

import argparse
from contextlib import contextmanager
import ctypes as C
import ctypes.util
import datetime
import hashlib
import json
import math
import os
import platform
import re
import secrets
import shutil
import struct
import subprocess
import sys
import time
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

IS_WINDOWS = sys.platform.startswith("win")
ROOT = Path(__file__).resolve().parents[1]

# X2D 100C 4.2.0 USB identity & WinUSB Vendor Interface 3 GUID
X2D_VID = 0x2756
X2D_PID = 0x0009
X2D_WINUSB_GUID = "CC135687-5267-4313-B0C7-C344609D6EF0"
TARGET_USB_CONFIG = "rndis,mass_storage,bulk,acm,adb"

# Immutable stock X2D 100C 4.2.0 core binary SHA-256 guards (NEVER modified!)
STOCK_GUARDS: Dict[str, str] = {
    "/system/bin/camera-gui": "16391452abdc69de9e0807e065c0f4ab3f1ccb5fc288f6fc4e6f5cb3bdca12e0",
    "/system/bin/camera-service": "fbcf828f73bca13f0c8b95e7dd0b95ac483ae36954ec06179098c8a1a65f9f82",
    "/system/bin/camera-storage": "8c086e9c2a340c2a388e92ae3de39d6d0e5ce19ac3d582626112a24fd3b97aef",
    "/system/lib64/libaaa.so": "feef8a8dc3a27395e47232c2b25a5da7a7ab335922fbb527e637c439e35bcec7",
    "/system/lib64/librcam.so": "72ebc8deebce4a29047c475e77ab4edbf2860abb1f572fea45260fe17ad0bda5",
}

# Standard extension file map: local filename (in payload dir) -> (remote path, chmod mode)
KNOWN_PAYLOAD_FILES: Dict[str, Tuple[str, str]] = {
    "libx2d_native_menu.so": ("/system/lib64/libx2d_native_menu.so", "644"),
    "libx2d_face_lock.so": ("/system/lib64/libx2d_face_lock.so", "644"),
    "libx2d_face_continuity.so": ("/system/lib64/libx2d_face_continuity.so", "644"),
    "libx2d_face_publication.so": ("/system/lib64/libx2d_face_publication.so", "644"),
    "libx2d_af_base0.so": ("/system/lib64/libx2d_af_base0.so", "644"),
    "libx2d_af_probe.so": ("/system/lib64/libx2d_af_probe.so", "644"),
    "libx2d_afc_settle.so": ("/system/lib64/libx2d_afc_settle.so", "644"),
    "libx2d_afc_phase.so": ("/system/lib64/libx2d_afc_phase.so", "644"),
    "libx2d_afc_roi.so": ("/system/lib64/libx2d_afc_roi.so", "644"),
    "libx2d_afc_track.so": ("/system/lib64/libx2d_afc_track.so", "644"),
    "libx2d_esflash_hotshoe.so": ("/system/lib64/libx2d_esflash_hotshoe.so", "644"),
    "libx2d_audio_preview.so": ("/system/lib64/libx2d_audio_preview.so", "644"),
    "libx2d_quarter_native.so": ("/system/lib64/libx2d_quarter_native.so", "644"),
    "x2d-native-flow": ("/system/bin/x2d-native-flow", "755"),
    "x2d-esflash": ("/system/bin/x2d-esflash", "755"),
    "inputs_pixel": ("/system/bin/x2d-pixel-overclock/inputs", "755"),
    "inputs_disk400": ("/system/bin/x2d-native-disk400/inputs", "755"),
    "merge16": ("/system/bin/x2d-multi-resolution/merge16", "755"),
    "render16": ("/system/bin/x2d-multi-resolution/render16", "755"),
}

# Exact ordered camera-service LD_PRELOAD chain & matching environment flags.
# Only libraries physically present in /system/lib64 are emitted, preventing broken preloads.
CAMERA_SERVICE_PRELOAD_SPEC: Sequence[Tuple[str, Sequence[Tuple[str, str]]]] = (
    ("libx2d_esflash_hotshoe.so", (("X2D_ESFLASH_CAMERA_CHILD", "1"),)),
    ("libx2d_afc_phase.so", (("X2D_AFC_PHASE_PRIORITY", "1"),)),
    ("libx2d_afc_roi.so", (("X2D_AFC_ROI_300", "1"),)),
    ("libx2d_afc_settle.so", (("X2D_AFC_SETTLE_33MS", "1"),)),
    ("libx2d_af_probe.so", (("X2D_AF_PROBE", "1"),)),
    ("libx2d_face_lock.so", (("X2D_FACE_LOCK_BACKEND", "1"),)),
    ("libx2d_face_continuity.so", (("X2D_FACE_CONTINUITY", "1"),)),
    ("libx2d_face_publication.so", (("X2D_FACE_PUBLICATION", "1"),)),
    ("libx2d_afc_track.so", (("X2D_AFC_TRACKING", "1"),)),
)

CAMERA_SERVICE_RC_STOCK = """service camera-service /system/bin/camera-service
    setenv XDG_RUNTIME_DIR /tmp
    class core
    user root
    group root
"""

X2D_SHUTTER_AUDIO_RC = """# 本项目效果设置与音频服务；非 critical，失败不循环重启。
service x2d-shutter-audio /system/bin/x2d-native-flow audio
    class core
    user root
    group root
    seclabel u:r:shell:s0
    oneshot
"""

X2D_ESFLASH_RC = """# The fixed component is started by camera-service; no init security-domain override.
service x2d-esflash /system/bin/x2d-esflash
    class core
    disabled
    user root
    group root
    oneshot
"""

UI_SVG_ASSETS: Dict[str, str] = {
    "stack.svg": "/system/etc/x2d-pixel-overclock/stack.svg",
    "stack-disabled.svg": "/system/etc/x2d-pixel-overclock/stack-disabled.svg",
    "multishot.svg": "/system/etc/x2d-pixel-overclock/multishot.svg",
}


def render_camera_service_rc(present_lib_names: Sequence[str]) -> str:
    """Build exact camera-service.rc from the libx2d_*.so set actually present in /system/lib64."""
    present = set(present_lib_names)
    preloads: List[str] = []
    pre_env: List[Tuple[str, str]] = []
    post_env: List[Tuple[str, str]] = []
    early_keys = {
        "X2D_ESFLASH_CAMERA_CHILD",
        "X2D_AF_PROBE",
        "X2D_FACE_LOCK_BACKEND",
        "X2D_FACE_CONTINUITY",
        "X2D_FACE_PUBLICATION",
    }
    for lib, envs in CAMERA_SERVICE_PRELOAD_SPEC:
        chosen = lib
        if lib == "libx2d_af_probe.so" and lib not in present and "libx2d_af_base0.so" in present:
            chosen = "libx2d_af_base0.so"
        if chosen not in present:
            continue
        preloads.append(f"/system/lib64/{chosen}")
        for k, v in envs:
            if k in early_keys:
                pre_env.append((k, v))
            else:
                post_env.append((k, v))
    if not preloads:
        return CAMERA_SERVICE_RC_STOCK
    lines = ["service camera-service /system/bin/camera-service"]
    for k, v in pre_env:
        lines.append(f"    setenv {k} {v}")
    lines.append("    setenv LD_PRELOAD " + ":".join(preloads))
    for k, v in post_env:
        lines.append(f"    setenv {k} {v}")
    lines.extend([
        "    setenv XDG_RUNTIME_DIR /tmp",
        "    class core",
        "    user root",
        "    group root",
        "",
    ])
    return "\n".join(lines)


def render_camera_gui_rc(current_rc: str, enable_native_menu: bool, feature_mask: int = 255) -> str:
    """Idempotently inject or strip libx2d_native_menu.so in camera-gui.rc."""
    raw_lines = [l.rstrip("\r") for l in current_rc.splitlines()]
    cleaned = [
        l for l in raw_lines
        if not re.match(r"^\s*setenv\s+LD_PRELOAD\s+/system/lib64/libx2d_native_menu\.so\s*$", l)
        and not re.match(r"^\s*setenv\s+X2D_NATIVE_UI_FEATURES\s+\d+\s*$", l)
    ]
    if not enable_native_menu:
        return "\n".join(cleaned).rstrip("\n") + "\n"
    out: List[str] = []
    injected = False
    for line in cleaned:
        out.append(line)
        if not injected and line.startswith("service camera-gui "):
            out.append("    setenv LD_PRELOAD /system/lib64/libx2d_native_menu.so")
            out.append(f"    setenv X2D_NATIVE_UI_FEATURES {feature_mask}")
            injected = True
    if not injected:
        raise RuntimeError("camera-gui.rc 格式异常: 未找到 'service camera-gui ' 入口")
    return "\n".join(out).rstrip("\n") + "\n"


def render_camera_storage_rc(current_rc: str, enable_quarter: bool) -> str:
    """Idempotently inject or strip libx2d_quarter_native.so in camera-storage.rc."""
    raw_lines = [l.rstrip("\r") for l in current_rc.splitlines()]
    cleaned = [
        l for l in raw_lines
        if not re.match(r"^\s*setenv\s+LD_PRELOAD\s+/system/lib64/libx2d_quarter_native\.so\s*$", l)
        and not re.match(r"^\s*setenv\s+X2D_QUARTER_NATIVE\s+\d+\s*$", l)
    ]
    if not enable_quarter:
        return "\n".join(cleaned).rstrip("\n") + "\n"
    out: List[str] = []
    injected = False
    for line in cleaned:
        out.append(line)
        if not injected and line.startswith("service camera-storage "):
            out.append("    setenv X2D_QUARTER_NATIVE 1")
            out.append("    setenv LD_PRELOAD /system/lib64/libx2d_quarter_native.so")
            injected = True
    if not injected:
        raise RuntimeError("camera-storage.rc 格式异常: 未找到 'service camera-storage ' 入口")
    return "\n".join(out).rstrip("\n") + "\n"

# ---------------------------------------------------------------------------
# ANSI Terminal Helpers (Linux & Windows 10/11 VT100)
# ---------------------------------------------------------------------------

ANSI_ENABLED = True


def init_terminal() -> None:
    global ANSI_ENABLED
    if IS_WINDOWS:
        try:
            k32 = C.windll.kernel32
            h = k32.GetStdHandle(-11)  # STD_OUTPUT_HANDLE
            mode = C.c_uint32()
            if k32.GetConsoleMode(h, C.byref(mode)):
                # ENABLE_VIRTUAL_TERMINAL_PROCESSING = 0x0004
                if not k32.SetConsoleMode(h, mode.value | 0x0004):
                    ANSI_ENABLED = False
            else:
                ANSI_ENABLED = False
        except Exception:
            ANSI_ENABLED = False
    elif not sys.stdout.isatty():
        ANSI_ENABLED = False


def ctext(text: str, code: str) -> str:
    if not ANSI_ENABLED:
        return text
    return f"\033[{code}m{text}\033[0m"


def bold(s: str) -> str:
    return ctext(s, "1")


def green(s: str) -> str:
    return ctext(s, "32")


def yellow(s: str) -> str:
    return ctext(s, "33")


def red(s: str) -> str:
    return ctext(s, "31")


def cyan(s: str) -> str:
    return ctext(s, "36")


def dim(s: str) -> str:
    return ctext(s, "2")


def clear_screen() -> None:
    if ANSI_ENABLED and sys.stdout.isatty():
        sys.stdout.write("\033[2J\033[H")
        sys.stdout.flush()


def read_key() -> str:
    """Cross-platform single key reader supporting UP/DOWN/ENTER/ESC and chars."""
    if not sys.stdin.isatty():
        line = sys.stdin.readline()
        return line.strip().lower() if line else "q"
    if IS_WINDOWS:
        import msvcrt

        ch = msvcrt.getwch()
        if ch in ("\x00", "\xe0"):
            ch2 = msvcrt.getwch()
            return {"H": "UP", "P": "DOWN", "K": "LEFT", "M": "RIGHT"}.get(ch2, "")
        if ch in ("\r", "\n"):
            return "ENTER"
        if ch == "\x1b":
            return "ESC"
        if ch == "\x03":
            raise KeyboardInterrupt
        return ch.lower()
    else:
        import termios
        import tty

        fd = sys.stdin.fileno()
        old = termios.tcgetattr(fd)
        try:
            tty.setraw(fd)
            ch = sys.stdin.read(1)
            if ch == "\x1b":
                ch2 = sys.stdin.read(1)
                if ch2 == "[":
                    ch3 = sys.stdin.read(1)
                    return {"A": "UP", "B": "DOWN", "C": "RIGHT", "D": "LEFT"}.get(ch3, "ESC")
                return "ESC"
            if ch in ("\r", "\n"):
                return "ENTER"
            if ch == "\x03":
                raise KeyboardInterrupt
            return ch.lower()
        finally:
            termios.tcsetattr(fd, termios.TCSADRAIN, old)


def pause_prompt(msg: str = "按任意键返回菜单...") -> None:
    print()
    print(dim(msg))
    try:
        if sys.stdin.isatty():
            read_key()
        else:
            input()
    except (EOFError, KeyboardInterrupt):
        pass


def ask_yes_no(prompt: str, default: bool = False) -> bool:
    hint = "[Y/n]" if default else "[y/N]"
    try:
        ans = input(f"{prompt} {hint}: ").strip().lower()
    except (EOFError, KeyboardInterrupt):
        return False
    if not ans:
        return default
    return ans in ("y", "yes")


# ---------------------------------------------------------------------------
# Cross-Platform X2D USB Interface 3 Protocol (Linux libusb + Windows WinUSB)
# ---------------------------------------------------------------------------

class UsbError(RuntimeError):
    pass


def crc16_ccitt(data: bytes) -> int:
    value = 0
    for byte in data:
        value ^= byte << 8
        for _ in range(8):
            value = ((value << 1) ^ (0x1021 if value & 0x8000 else 0)) & 0xFFFF
    return value


def build_shell_request(command: str, tag: int) -> bytes:
    try:
        text = command.encode("ascii")
    except UnicodeEncodeError:
        raise UsbError("SHELL_ASCII_ONLY") from None
    if not 1 <= len(text) <= 231 or any(x < 32 or x > 126 for x in text):
        raise UsbError("SHELL_REQUEST_LIMIT")
    p = bytearray(257)
    p[:5] = bytes([10, 0, 8, 5, 252])
    struct.pack_into("<I", p, 5, 65)
    struct.pack_into("<I", p, 13, tag)
    p[25 : 25 + len(text)] = text
    struct.pack_into("<I", p, 17, crc16_ccitt(bytes(p[21:257])))
    return bytes(p)


def parse_shell_frame(p: bytes, tag: int) -> int:
    if len(p) not in (260, 1024) or p[:5] != bytes([9, 0, 5, 8, 252]):
        raise UsbError("SHELL_FRAME")
    msg, function, received, check, status = struct.unpack_from("<IIIII", p, 5)
    if msg != 65 or received != tag:
        raise UsbError("SHELL_HEADER")
    if check != crc16_ccitt(p[21:257]):
        raise UsbError("SHELL_CRC")
    if function not in (0, 4):
        raise UsbError("SHELL_REPLY_TYPE")
    if status:
        raise UsbError("SHELL_REMOTE_FAILURE")
    return function


def select_control_pipes(order: Sequence[int]) -> Tuple[int, int]:
    if len(order) != 4 or len(set(order)) != 4:
        raise UsbError("USB_PIPE_MISMATCH")
    for i, ep in enumerate(order):
        if not (ep & 15) or (ep & 0x70) or bool(ep & 0x80) != (i >= 2):
            raise UsbError("USB_PIPE_MISMATCH")
    return order[3], order[1]  # (pipe_in, pipe_out)


class X2dUsbProtocol:
    """Protocol framing over either LibusbWire (Linux/macOS) or WinUsbWire (Windows)."""

    def __init__(self, wire) -> None:
        self.wire = wire

    def _drain_stale(self) -> None:
        try:
            for _ in range(4):
                data = self.wire.read(120)
                if not data:
                    break
        except Exception:
            pass

    def _matching(self, parameter: bool = False, sequence: int = 0, tag: int = 0, timeout_s: float = 20.0) -> bytes:
        deadline = time.monotonic() + timeout_s
        stale = 0
        while True:
            rem_ms = int((deadline - time.monotonic()) * 1000)
            if rem_ms <= 0:
                raise UsbError("USB_MATCH_DEADLINE")
            p = self.wire.read(rem_ms)
            if p[:4] == bytes([3, 0, 5, 8]):
                if len(p) >= 8 and p[4] >= 3 and p[7] == 0x82:
                    seq = int.from_bytes(p[5:7], "little")
                    if parameter and seq == sequence:
                        return p
            elif p[:5] == bytes([9, 0, 5, 8, 252]):
                if len(p) in (260, 1024):
                    received = struct.unpack_from("<I", p, 13)[0]
                    if not parameter and received == tag:
                        return p
                    parse_shell_frame(p, received)
            stale += 1
            if stale > 24:
                raise UsbError("USB_STALE_REPLY_LIMIT")

    def handshake(self) -> str:
        """Read parameter 27 (firmware version) & 28 (camera running) to verify X2D 4.2.0."""
        self._drain_stale()
        fw = ""
        for seq, ident in ((1, 27), (2, 28)):
            req = bytes([4, 0, 8, 5, 5, seq & 0xFF, (seq >> 8) & 0xFF, 2, ident & 0xFF, (ident >> 8) & 0xFF])
            self.wire.write(req)
            rep = self._matching(parameter=True, sequence=seq, timeout_s=10.0)
            val = rep[8 : 5 + rep[4]].decode("ascii", errors="replace")
            if ident == 27:
                fw = val
                if val not in ("S5,4.2.0", "S6,v4.2.0"):
                    raise UsbError(f"USB_FIRMWARE_MISMATCH: {val}")
            elif ident == 28 and val != "i1":
                raise UsbError(f"USB_CAMERA_NOT_RUNNING: {val}")
        return fw

    def shell(self, command: str, tag: Optional[int] = None) -> str:
        if tag is None:
            tag = secrets.randbelow(0x7FFFFFFF - 200) + 1
        self.wire.write(build_shell_request(command, tag))
        output = bytearray()
        for _ in range(64):
            p = self._matching(parameter=False, tag=tag, timeout_s=20.0)
            fn = parse_shell_frame(p, tag)
            if fn == 0:
                return output.decode("utf-8", errors="replace")
            if fn == 4:
                chunk = p[25:257].split(b"\x00", 1)[0]
                if len(output) + len(chunk) > 8192:
                    raise UsbError("SHELL_OUTPUT_LIMIT")
                output.extend(chunk)
        raise UsbError("SHELL_FRAME_LIMIT")


class _LibusbDevDesc(C.Structure):
    _fields_ = [
        ("length", C.c_uint8), ("type", C.c_uint8), ("usb", C.c_uint16),
        ("cls", C.c_uint8), ("sub", C.c_uint8), ("protocol", C.c_uint8), ("packet", C.c_uint8),
        ("vid", C.c_uint16), ("pid", C.c_uint16), ("device", C.c_uint16),
        ("manufacturer", C.c_uint8), ("product", C.c_uint8), ("serial", C.c_uint8), ("configs", C.c_uint8),
    ]


class _LibusbEndpoint(C.Structure):
    _fields_ = [
        ("length", C.c_uint8), ("type", C.c_uint8), ("address", C.c_uint8),
        ("attributes", C.c_uint8), ("packet", C.c_uint16), ("interval", C.c_uint8),
        ("refresh", C.c_uint8), ("synch", C.c_uint8), ("extra", C.c_void_p), ("extra_len", C.c_int),
    ]


class _LibusbIfaceDesc(C.Structure):
    _fields_ = [
        ("length", C.c_uint8), ("type", C.c_uint8), ("number", C.c_uint8), ("alt", C.c_uint8),
        ("count", C.c_uint8), ("cls", C.c_uint8), ("sub", C.c_uint8), ("protocol", C.c_uint8),
        ("string", C.c_uint8), ("endpoints", C.POINTER(_LibusbEndpoint)),
        ("extra", C.c_void_p), ("extra_len", C.c_int),
    ]


class _LibusbIface(C.Structure):
    _fields_ = [("alts", C.POINTER(_LibusbIfaceDesc)), ("count", C.c_int)]


class _LibusbConfig(C.Structure):
    _fields_ = [
        ("length", C.c_uint8), ("type", C.c_uint8), ("total", C.c_uint16),
        ("count", C.c_uint8), ("value", C.c_uint8), ("string", C.c_uint8), ("attrs", C.c_uint8),
        ("power", C.c_uint8), ("interfaces", C.POINTER(_LibusbIface)),
        ("extra", C.c_void_p), ("extra_len", C.c_int),
    ]


def find_libusb_library() -> Optional[str]:
    candidates: List[str] = []
    if IS_WINDOWS:
        candidates.extend([
            str(ROOT / "libusb-1.0.dll"),
            str(Path(__file__).resolve().parent / "libusb-1.0.dll"),
            "libusb-1.0.dll",
        ])
    else:
        found = ctypes.util.find_library("usb-1.0")
        if found:
            candidates.append(found)
        candidates.extend([
            "/lib/x86_64-linux-gnu/libusb-1.0.so.0",
            "/usr/lib/x86_64-linux-gnu/libusb-1.0.so.0",
            "/usr/lib/aarch64-linux-gnu/libusb-1.0.so.0",
            "/usr/lib64/libusb-1.0.so.0",
            "/usr/lib/libusb-1.0.so.0",
            "/opt/homebrew/lib/libusb-1.0.dylib",
            "/usr/local/lib/libusb-1.0.dylib",
        ])
    for path in candidates:
        try:
            C.CDLL(path)
            return path
        except OSError:
            continue
    return None


class LibusbWire:
    def __init__(self, library: str) -> None:
        self.lib = C.CDLL(library)
        self.context = C.c_void_p()
        self.handle = C.c_void_p()
        self.claimed = False
        self.pipe_in = 0
        self.pipe_out = 0
        ptr = C.c_void_p
        sigs = {
            "init": (C.c_int, [C.POINTER(ptr)]),
            "exit": (None, [ptr]),
            "get_device_list": (C.c_ssize_t, [ptr, C.POINTER(C.POINTER(ptr))]),
            "free_device_list": (None, [C.POINTER(ptr), C.c_int]),
            "get_device_descriptor": (C.c_int, [ptr, C.POINTER(_LibusbDevDesc)]),
            "get_active_config_descriptor": (C.c_int, [ptr, C.POINTER(C.POINTER(_LibusbConfig))]),
            "free_config_descriptor": (None, [C.POINTER(_LibusbConfig)]),
            "open": (C.c_int, [ptr, C.POINTER(ptr)]),
            "close": (None, [ptr]),
            "get_configuration": (C.c_int, [ptr, C.POINTER(C.c_int)]),
            "kernel_driver_active": (C.c_int, [ptr, C.c_int]),
            "claim_interface": (C.c_int, [ptr, C.c_int]),
            "release_interface": (C.c_int, [ptr, C.c_int]),
            "bulk_transfer": (C.c_int, [ptr, C.c_uint8, ptr, C.c_int, C.POINTER(C.c_int), C.c_uint]),
        }
        for name, (res, args) in sigs.items():
            fn = getattr(self.lib, "libusb_" + name)
            fn.restype = res
            fn.argtypes = args

    @staticmethod
    def _check(rc: int, stage: str) -> None:
        if rc < 0:
            hint = "请检查 USB 权限(Linux 可用 sudo 或 udev 规则)并关闭 Phocus"
            raise UsbError(f"{stage} (libusb={rc}) — {hint}")

    def __enter__(self) -> "LibusbWire":
        try:
            self._check(self.lib.libusb_init(C.byref(self.context)), "USB_INIT")
            devs = C.POINTER(C.c_void_p)()
            cnt = self.lib.libusb_get_device_list(self.context, C.byref(devs))
            self._check(cnt, "USB_ENUMERATE")
            try:
                matches = []
                for i in range(cnt):
                    d = _LibusbDevDesc()
                    self._check(self.lib.libusb_get_device_descriptor(devs[i], C.byref(d)), "USB_DESCRIPTOR")
                    if (d.vid, d.pid) == (X2D_VID, X2D_PID):
                        matches.append(devs[i])
                if len(matches) != 1:
                    raise UsbError(f"未检测到唯一一台第一代 X2D (VID=2756 PID=0009), 当前匹配={len(matches)}")
                cfg = C.POINTER(_LibusbConfig)()
                self._check(self.lib.libusb_get_active_config_descriptor(matches[0], C.byref(cfg)), "USB_CONFIG")
                try:
                    cands = []
                    for i in range(cfg.contents.count):
                        iface = cfg.contents.interfaces[i]
                        for j in range(iface.count):
                            alt = iface.alts[j]
                            if (alt.number, alt.alt, alt.cls, alt.sub, alt.protocol, alt.count) == (3, 0, 255, 0, 0, 4):
                                eps = [alt.endpoints[k].address for k in range(4)]
                                cands.append(select_control_pipes(eps))
                    if len(cands) != 1:
                        raise UsbError("USB_INTERFACE_3_MISMATCH")
                    self.pipe_in, self.pipe_out = cands[0]
                finally:
                    self.lib.libusb_free_config_descriptor(cfg)
                self._check(self.lib.libusb_open(matches[0], C.byref(self.handle)), "USB_OPEN")
                drv = self.lib.libusb_kernel_driver_active(self.handle, 3)
                if drv == 1:
                    raise UsbError("USB_INTERFACE_BUSY: 请先关闭 Phocus")
                self._check(self.lib.libusb_claim_interface(self.handle, 3), "USB_CLAIM")
                self.claimed = True
            finally:
                self.lib.libusb_free_device_list(devs, 1)
            return self
        except BaseException:
            self.close()
            raise

    def write(self, data: bytes) -> None:
        buf = C.create_string_buffer(data)
        xfer = C.c_int()
        self._check(self.lib.libusb_bulk_transfer(self.handle, self.pipe_out, buf, len(data), C.byref(xfer), 20000), "USB_WRITE")
        if xfer.value != len(data):
            raise UsbError("USB_SHORT_WRITE")

    def read(self, timeout_ms: int) -> bytes:
        buf = C.create_string_buffer(1024)
        xfer = C.c_int()
        self._check(self.lib.libusb_bulk_transfer(self.handle, self.pipe_in, buf, 1024, C.byref(xfer), max(50, timeout_ms)), "USB_READ")
        return buf.raw[: xfer.value]

    def close(self) -> None:
        if self.handle:
            if self.claimed:
                try:
                    self.lib.libusb_release_interface(self.handle, 3)
                except Exception:
                    pass
                self.claimed = False
            self.lib.libusb_close(self.handle)
            self.handle = C.c_void_p()
        if self.context:
            self.lib.libusb_exit(self.context)
            self.context = C.c_void_p()

    def __exit__(self, *exc) -> None:
        self.close()


class _WinGuid(C.Structure):
    _fields_ = [
        ("Data1", C.c_uint32),
        ("Data2", C.c_uint16),
        ("Data3", C.c_uint16),
        ("Data4", C.c_uint8 * 8),
    ]

    @classmethod
    def from_str(cls, s: str) -> "_WinGuid":
        parts = s.strip("{}").split("-")
        b = bytes.fromhex(parts[3] + parts[4])
        return cls(int(parts[0], 16), int(parts[1], 16), int(parts[2], 16), (C.c_uint8 * 8)(*b))


class _WinSpDevIfaceData(C.Structure):
    _fields_ = [
        ("cbSize", C.c_uint32),
        ("InterfaceClassGuid", _WinGuid),
        ("Flags", C.c_uint32),
        ("Reserved", C.c_void_p),
    ]


class _WinUsbIfaceDesc(C.Structure):
    _fields_ = [
        ("bLength", C.c_uint8), ("bDescriptorType", C.c_uint8), ("bInterfaceNumber", C.c_uint8),
        ("bAlternateSetting", C.c_uint8), ("bNumEndpoints", C.c_uint8), ("bInterfaceClass", C.c_uint8),
        ("bInterfaceSubClass", C.c_uint8), ("bInterfaceProtocol", C.c_uint8), ("iInterface", C.c_uint8),
    ]


class _WinUsbPipeInfo(C.Structure):
    _fields_ = [
        ("PipeType", C.c_int),
        ("PipeId", C.c_uint8),
        ("MaximumPacketSize", C.c_uint16),
        ("Interval", C.c_uint8),
    ]


class WinUsbWire:
    """Native Windows WinUSB wire using setupapi.dll + kernel32.dll + winusb.dll (zero Phocus/pip)."""

    def __init__(self) -> None:
        self.setupapi = C.WinDLL("setupapi", use_last_error=True)
        self.kernel32 = C.WinDLL("kernel32", use_last_error=True)
        self.winusb = C.WinDLL("winusb", use_last_error=True)
        self.file_handle = C.c_void_p()
        self.usb_handle = C.c_void_p()
        self.pipe_in = 0
        self.pipe_out = 0
        self._bind()

    def _bind(self) -> None:
        self.setupapi.SetupDiGetClassDevsW.argtypes = [C.POINTER(_WinGuid), C.c_wchar_p, C.c_void_p, C.c_uint32]
        self.setupapi.SetupDiGetClassDevsW.restype = C.c_void_p
        self.setupapi.SetupDiEnumDeviceInterfaces.argtypes = [C.c_void_p, C.c_void_p, C.POINTER(_WinGuid), C.c_uint32, C.POINTER(_WinSpDevIfaceData)]
        self.setupapi.SetupDiEnumDeviceInterfaces.restype = C.c_int
        self.setupapi.SetupDiGetDeviceInterfaceDetailW.argtypes = [C.c_void_p, C.POINTER(_WinSpDevIfaceData), C.c_void_p, C.c_uint32, C.POINTER(C.c_uint32), C.c_void_p]
        self.setupapi.SetupDiGetDeviceInterfaceDetailW.restype = C.c_int
        self.setupapi.SetupDiDestroyDeviceInfoList.argtypes = [C.c_void_p]
        self.setupapi.SetupDiDestroyDeviceInfoList.restype = C.c_int

        self.kernel32.CreateFileW.argtypes = [C.c_wchar_p, C.c_uint32, C.c_uint32, C.c_void_p, C.c_uint32, C.c_uint32, C.c_void_p]
        self.kernel32.CreateFileW.restype = C.c_void_p
        self.kernel32.CloseHandle.argtypes = [C.c_void_p]
        self.kernel32.CloseHandle.restype = C.c_int

        self.winusb.WinUsb_Initialize.argtypes = [C.c_void_p, C.POINTER(C.c_void_p)]
        self.winusb.WinUsb_Initialize.restype = C.c_int
        self.winusb.WinUsb_Free.argtypes = [C.c_void_p]
        self.winusb.WinUsb_Free.restype = C.c_int
        self.winusb.WinUsb_QueryInterfaceSettings.argtypes = [C.c_void_p, C.c_uint8, C.POINTER(_WinUsbIfaceDesc)]
        self.winusb.WinUsb_QueryInterfaceSettings.restype = C.c_int
        self.winusb.WinUsb_QueryPipe.argtypes = [C.c_void_p, C.c_uint8, C.c_uint8, C.POINTER(_WinUsbPipeInfo)]
        self.winusb.WinUsb_QueryPipe.restype = C.c_int
        self.winusb.WinUsb_SetPipePolicy.argtypes = [C.c_void_p, C.c_uint8, C.c_uint32, C.c_uint32, C.c_void_p]
        self.winusb.WinUsb_SetPipePolicy.restype = C.c_int
        self.winusb.WinUsb_WritePipe.argtypes = [C.c_void_p, C.c_uint8, C.c_void_p, C.c_uint32, C.POINTER(C.c_uint32), C.c_void_p]
        self.winusb.WinUsb_WritePipe.restype = C.c_int
        self.winusb.WinUsb_ReadPipe.argtypes = [C.c_void_p, C.c_uint8, C.c_void_p, C.c_uint32, C.POINTER(C.c_uint32), C.c_void_p]
        self.winusb.WinUsb_ReadPipe.restype = C.c_int

    def _enumerate(self) -> List[str]:
        guid = _WinGuid.from_str(X2D_WINUSB_GUID)
        hdev = self.setupapi.SetupDiGetClassDevsW(C.byref(guid), None, None, 0x12)
        invalid = C.c_void_p(-1).value
        if not hdev or hdev == invalid:
            raise UsbError(f"WINUSB_ENUMERATE (err={C.get_last_error()})")
        paths: List[str] = []
        try:
            for idx in range(128):
                data = _WinSpDevIfaceData()
                data.cbSize = C.sizeof(_WinSpDevIfaceData)
                if not self.setupapi.SetupDiEnumDeviceInterfaces(hdev, None, C.byref(guid), idx, C.byref(data)):
                    err = C.get_last_error()
                    if err == 259:  # ERROR_NO_MORE_ITEMS
                        break
                    raise UsbError(f"WINUSB_ENUM (err={err})")
                req = C.c_uint32(0)
                self.setupapi.SetupDiGetDeviceInterfaceDetailW(hdev, C.byref(data), None, 0, C.byref(req), None)
                if req.value < 8 or req.value > 4096:
                    continue
                buf = C.create_string_buffer(req.value)
                cb = 8 if C.sizeof(C.c_void_p) == 8 else 6
                struct.pack_into("<I", buf, 0, cb)
                if not self.setupapi.SetupDiGetDeviceInterfaceDetailW(hdev, C.byref(data), buf, req.value, C.byref(req), None):
                    raise UsbError(f"WINUSB_DETAIL (err={C.get_last_error()})")
                dev_path = C.wstring_at(C.addressof(buf) + 4)
                low = dev_path.lower()
                if low.startswith("\\\\?\\usb#vid_2756&pid_0009&mi_03#") and low.endswith("#{" + X2D_WINUSB_GUID.lower() + "}"):
                    paths.append(dev_path)
            return paths
        finally:
            self.setupapi.SetupDiDestroyDeviceInfoList(hdev)

    def __enter__(self) -> "WinUsbWire":
        try:
            paths = self._enumerate()
            if len(paths) != 1:
                raise UsbError(f"WinUSB 未找到唯一一台 X2D Interface 3 (匹配={len(paths)})，请关闭 Phocus 并确认相机已开机")
            invalid = C.c_void_p(-1).value
            fh = self.kernel32.CreateFileW(paths[0], 0xC0000000, 3, None, 3, 0x40000080, None)
            if not fh or fh == invalid:
                raise UsbError(f"WINUSB_OPEN (err={C.get_last_error()})，请关闭 Phocus")
            self.file_handle = C.c_void_p(fh)
            if not self.winusb.WinUsb_Initialize(self.file_handle, C.byref(self.usb_handle)):
                raise UsbError(f"WINUSB_INIT (err={C.get_last_error()})")
            desc = _WinUsbIfaceDesc()
            if not self.winusb.WinUsb_QueryInterfaceSettings(self.usb_handle, 0, C.byref(desc)):
                raise UsbError("WINUSB_INTERFACE")
            if (desc.bInterfaceNumber, desc.bAlternateSetting, desc.bInterfaceClass, desc.bInterfaceSubClass, desc.bInterfaceProtocol, desc.bNumEndpoints) != (3, 0, 255, 0, 0, 4):
                raise UsbError("WINUSB_INTERFACE_MISMATCH")
            order = []
            for idx in range(4):
                pi = _WinUsbPipeInfo()
                if not self.winusb.WinUsb_QueryPipe(self.usb_handle, 0, idx, C.byref(pi)):
                    raise UsbError("WINUSB_PIPE")
                if pi.PipeType != 2:
                    raise UsbError("WINUSB_PIPE_TYPE")
                order.append(pi.PipeId)
            self.pipe_in, self.pipe_out = select_control_pipes(order)
            tmo = C.c_uint32(5000)
            self.winusb.WinUsb_SetPipePolicy(self.usb_handle, self.pipe_in, 3, 4, C.byref(tmo))
            self.winusb.WinUsb_SetPipePolicy(self.usb_handle, self.pipe_out, 3, 4, C.byref(tmo))
            return self
        except BaseException:
            self.close()
            raise

    def write(self, data: bytes) -> None:
        buf = C.create_string_buffer(data)
        xfer = C.c_uint32(0)
        if not self.winusb.WinUsb_WritePipe(self.usb_handle, self.pipe_out, buf, len(data), C.byref(xfer), None):
            raise UsbError(f"WINUSB_WRITE (err={C.get_last_error()})")
        if xfer.value != len(data):
            raise UsbError("WINUSB_SHORT_WRITE")

    def read(self, timeout_ms: int) -> bytes:
        tmo = C.c_uint32(max(50, timeout_ms))
        self.winusb.WinUsb_SetPipePolicy(self.usb_handle, self.pipe_in, 3, 4, C.byref(tmo))
        buf = C.create_string_buffer(1024)
        xfer = C.c_uint32(0)
        if not self.winusb.WinUsb_ReadPipe(self.usb_handle, self.pipe_in, buf, 1024, C.byref(xfer), None):
            raise UsbError(f"WINUSB_READ (err={C.get_last_error()})")
        return buf.raw[: xfer.value]

    def close(self) -> None:
        if self.usb_handle:
            self.winusb.WinUsb_Free(self.usb_handle)
            self.usb_handle = C.c_void_p()
        if self.file_handle:
            self.kernel32.CloseHandle(self.file_handle)
            self.file_handle = C.c_void_p()

    def __exit__(self, *exc) -> None:
        self.close()


@contextmanager
def open_x2d_usb_wire():
    """Open X2D USB Interface 3 cleanly on either Windows (WinUSB -> libusb) or Linux/macOS (libusb)."""
    if IS_WINDOWS:
        try:
            wire = WinUsbWire()
            wire.__enter__()
        except (UsbError, OSError) as win_err:
            lib = find_libusb_library()
            if lib:
                with LibusbWire(lib) as lw:
                    yield lw
                return
            raise UsbError(str(win_err)) from None
        try:
            yield wire
        finally:
            wire.close()
        return
    lib = find_libusb_library()
    if not lib:
        raise UsbError("未找到 libusb-1.0 动态库 (Linux 请安装 libusb-1.0-0)")
    with LibusbWire(lib) as lw:
        yield lw


# ---------------------------------------------------------------------------
# Cross-Platform ADB Client
# ---------------------------------------------------------------------------

def discover_adb(explicit: Optional[str] = None) -> Optional[str]:
    exe = "adb.exe" if IS_WINDOWS else "adb"
    candidates: List[str] = []
    if explicit:
        candidates.append(explicit)
    in_path = shutil.which(exe)
    if in_path:
        candidates.append(in_path)
    for env_key in ("ANDROID_HOME", "ANDROID_SDK_ROOT"):
        val = os.environ.get(env_key)
        if val:
            candidates.append(str(Path(val) / "platform-tools" / exe))
    home = Path.home()
    candidates.extend([
        str(ROOT / "platform-tools" / exe),
        str(home / "Android" / "Sdk" / "platform-tools" / exe),
    ])
    if IS_WINDOWS:
        localapp = os.environ.get("LOCALAPPDATA")
        if localapp:
            candidates.append(str(Path(localapp) / "Android" / "Sdk" / "platform-tools" / exe))
    for c in candidates:
        if c and Path(c).is_file():
            return str(Path(c))
    return None


class AdbClient:
    def __init__(self, adb_bin: Optional[str], serial: Optional[str] = None, socket_spec: Optional[str] = None) -> None:
        self.adb_bin = adb_bin
        self.serial = serial
        self.socket_spec = socket_spec or os.environ.get("X2D_ADB_SOCKET")

    def _base_cmd(self, with_serial: bool = True) -> List[str]:
        if not self.adb_bin:
            raise RuntimeError("未找到 adb 可执行文件，请安装 Android Platform-Tools 或指定 --adb 路径")
        cmd = [self.adb_bin]
        if self.socket_spec:
            cmd.extend(["-L", self.socket_spec])
        if with_serial and self.serial:
            cmd.extend(["-s", self.serial])
        return cmd

    def _run(self, args: Sequence[str], timeout: int = 30, with_serial: bool = True) -> subprocess.CompletedProcess:
        cmd = self._base_cmd(with_serial=with_serial) + list(args)
        return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout, errors="replace")

    def devices(self) -> List[Tuple[str, str]]:
        if not self.adb_bin:
            return []
        try:
            r = self._run(["devices"], timeout=8, with_serial=False)
            found = self._parse_devices(r.stdout)
        except (OSError, subprocess.SubprocessError):
            found = []
        # Helpful WSL2 fallback: probe localabstract:adb-server if default socket has no devices
        if not found and not self.socket_spec and not IS_WINDOWS:
            try:
                r2 = subprocess.run(
                    [self.adb_bin, "-L", "localabstract:adb-server", "devices"],
                    capture_output=True, text=True, timeout=5, errors="replace",
                )
                found2 = self._parse_devices(r2.stdout)
                if found2:
                    self.socket_spec = "localabstract:adb-server"
                    found = found2
            except (OSError, subprocess.SubprocessError):
                pass
        return found

    @staticmethod
    def _parse_devices(stdout: str) -> List[Tuple[str, str]]:
        out: List[Tuple[str, str]] = []
        for line in stdout.splitlines()[1:]:
            parts = line.strip().split()
            if len(parts) >= 2:
                out.append((parts[0], parts[1]))
        return out

    def ensure_connected(self) -> str:
        devs = [(s, st) for s, st in self.devices() if st == "device"]
        if not devs:
            raise RuntimeError("未检测到在线的 ADB 设备，请先执行「开启机内 ADB」或检查 USB 线连接。")
        if self.serial:
            if not any(s == self.serial for s, _ in devs):
                raise RuntimeError(f"指定的 ADB 序列号 {self.serial} 未在线。")
            return self.serial
        self.serial = devs[0][0]
        return self.serial

    def shell(self, command: str, timeout: int = 30) -> Tuple[int, str, str]:
        self.ensure_connected()
        r = self._run(["shell", command], timeout=timeout)
        return r.returncode, r.stdout, r.stderr

    def push(self, local: Path, remote: str, timeout: int = 60) -> None:
        self.ensure_connected()
        r = self._run(["push", str(local), remote], timeout=timeout)
        if r.returncode != 0:
            raise RuntimeError(f"adb push 失败 ({local.name} -> {remote}): {r.stdout} {r.stderr}")

    def pull(self, remote: str, local: Path, timeout: int = 30) -> bool:
        self.ensure_connected()
        local.parent.mkdir(parents=True, exist_ok=True)
        r = self._run(["pull", remote, str(local)], timeout=timeout)
        return r.returncode == 0


# ---------------------------------------------------------------------------
# ELF & Payload Safety Verification
# ---------------------------------------------------------------------------

def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def verify_aarch64_elf(path: Path) -> Tuple[bool, str]:
    try:
        hdr = path.read_bytes()[:64]
    except OSError as e:
        return False, f"无法读取: {e}"
    if len(hdr) < 20 or hdr[:4] != b"\x7fELF":
        return False, "不是合法的 ELF 文件"
    if hdr[4] != 2 or hdr[5] != 1:
        return False, "不是 64 位小端 ELF"
    e_machine = struct.unpack_from("<H", hdr, 18)[0]
    if e_machine != 183:  # EM_AARCH64
        return False, f"架构不是 AArch64 (e_machine={e_machine})"
    return True, "ELF64 AArch64 OK"


def discover_payload_items(payload_dir: Path) -> List[Dict[str, str]]:
    """Discover installable AArch64 items from either deploy_manifest.json or directory scan."""
    items: List[Dict[str, str]] = []
    manifest_file = payload_dir / "deploy_manifest.json"
    if manifest_file.is_file():
        data = json.loads(manifest_file.read_text(encoding="utf-8"))
        for entry in data:
            local = Path(entry["local"])
            if not local.is_file():
                local = payload_dir / local.name
            remote = entry["remote"]
            mode = str(entry.get("mode", "644"))
            if remote in STOCK_GUARDS:
                raise RuntimeError(f"安全拦截：禁止覆盖原厂核心文件 {remote}")
            if not local.is_file():
                raise RuntimeError(f"清单中缺少本地文件: {local}")
            items.append({"local": str(local), "remote": remote, "mode": mode, "name": local.name})
        return items

    for name, (remote, mode) in KNOWN_PAYLOAD_FILES.items():
        candidate = payload_dir / name
        if candidate.is_file():
            items.append({"local": str(candidate), "remote": remote, "mode": mode, "name": name})
    return items


# ---------------------------------------------------------------------------
# Core Operations: Enable ADB, Diagnose, Install, Quick Settings, Uninstall
# ---------------------------------------------------------------------------

def op_enable_adb(adb: AdbClient, wait_seconds: int = 25) -> bool:
    print(bold("\n[1] 检查现有 ADB 连接..."))
    devs = [(s, st) for s, st in adb.devices() if st == "device"]
    if devs:
        print(green(f"  ✓ ADB 已在线: {devs[0][0]}"))
        adb.serial = devs[0][0]
        return True

    print(bold("[2] 通过 X2D USB Interface 3 开启机内 ADB..."))
    try:
        with open_x2d_usb_wire() as wire:
            proto = X2dUsbProtocol(wire)
            fw = proto.handshake()
            print(f"  ✓ 已握手 X2D 100C (固件校验: {fw})")
            state = proto.shell("getprop sys.usb.state; true").strip()
            adbd = proto.shell("pidof adbd; true").strip()
            print(f"    当前 sys.usb.state={state or 'unknown'}  adbd_pid={adbd or 'none'}")
            if "adb" in state and adbd:
                print(yellow("  ! 机内 adbd 已运行，若主机未见设备，请检查 Windows ADB 驱动或 WSL2 usbipd attach。"))
            else:
                print(f"  -> 切换 USB 配置为 {TARGET_USB_CONFIG} (将触发短暂 USB 重枚举)...")
                try:
                    proto.shell(f"setprop sys.usb.config none; setprop sys.usb.config {TARGET_USB_CONFIG}; true")
                except UsbError:
                    print("    已发送重枚举指令（USB 短暂断开属正常现象）。")
    except UsbError as e:
        print(red(f"  ✗ USB Interface 3 通信失败: {e}"))
        if not IS_WINDOWS and os.geteuid() != 0:
            print(yellow("    提示(Linux): 尝试使用 sudo 运行本脚本，或配置 udev 规则:"))
            print(dim('      SUBSYSTEM=="usb", ATTR{idVendor}=="2756", ATTR{idProduct}=="0009", MODE="0666"'))
        elif IS_WINDOWS:
            print(yellow("    提示(Windows): 请先关闭 Phocus 并确保相机处于开机状态；如驱动异常请确认设备管理器中的 Hasselblad 接口。"))
        return False

    print(bold(f"[3] 等待 ADB 设备上线 (最多 {wait_seconds} 秒)..."))
    for sec in range(1, wait_seconds + 1):
        time.sleep(1.0)
        devs = [(s, st) for s, st in adb.devices() if st == "device"]
        if devs:
            adb.serial = devs[0][0]
            print(green(f"  ✓ ADB 已上线: {adb.serial} (耗时 {sec}s)"))
            return True
        if sec % 5 == 0:
            print(dim(f"    等待中... ({sec}/{wait_seconds}s)"))

    print(red("  ✗ 超时未检测到 ADB 设备。"))
    if IS_WINDOWS:
        print(yellow("    Windows 提示: 请在设备管理器检查「Android Composite ADB Interface」是否已安装 Google USB Driver。"))
    else:
        print(yellow("    Linux/WSL2 提示: 若在 WSL2 下，重枚举后可能需要在 Windows 端重新 usbipd attach。"))
    return False


def atomic_install_cmds(staged_p: str, remote_p: str, mode: str) -> List[str]:
    """Generate short (<160 byte) ASCII atomic install commands safe for USB Interface 3 (231B limit)."""
    return [
        f"p={remote_p}; cp {staged_p} $p.new && chmod {mode} $p.new && chown 0:0 $p.new",
        f"p={remote_p}; chcon u:object_r:system_file:s0 $p.new && mv $p.new $p",
    ]


def _usb_batch(cmds: Sequence[str]) -> Optional[List[str]]:
    """Run short (<230 char) privileged shell commands via X2D USB Interface 3 if available."""
    try:
        with open_x2d_usb_wire() as wire:
            proto = X2dUsbProtocol(wire)
            proto.handshake()
            return [proto.shell(c) for c in cmds]
    except Exception:
        return None


def run_priv_cmds(adb: AdbClient, cmds: Sequence[str], timeout: int = 60) -> Tuple[str, List[str]]:
    """
    Execute short privileged commands via USB Interface 3 (preferred on X2D 4.2.0 because
    stock adbd runs in SELinux-confined domain), falling back cleanly to adb shell when
    USB Interface 3 is unavailable and ADB has root privilege.
    """
    usb_out = _usb_batch(cmds)
    if usb_out is not None:
        return "usb-if3", usb_out
    out: List[str] = []
    for c in cmds:
        rc, stdout, stderr = adb.shell(c, timeout=timeout)
        if rc != 0:
            raise RuntimeError(
                f"特权命令执行失败 (ADB rc={rc}, 且 USB Interface 3 不可用): {c}\n{stdout} {stderr}"
            )
        out.append(stdout)
    return "adb", out


def _read_usb_diag() -> Dict[str, str]:
    """Optional high-privilege read-only telemetry over USB Interface 3 (for /tmp/x2d-* and stock hashes)."""
    cmds = [
        "/system/bin/x2d-native-flow ui-ready 2>&1; true",
        "sha256sum /system/bin/camera-gui /system/bin/camera-service /system/bin/camera-storage /system/lib64/libaaa.so /system/lib64/librcam.so; true",
        "cat /tmp/x2d-afc-track.json 2>&1; true",
        "cat /tmp/x2d-afc-phase.json 2>&1; true",
        "cat /tmp/x2d-afc-settle.json 2>&1; true",
        "cat /tmp/x2d-face-lock-backend.json 2>&1; true",
    ]
    res = _usb_batch(cmds)
    if not res:
        return {}
    keys = ("ui_ready", "guards", "track", "phase", "settle", "face")
    return {k: v.strip() for k, v in zip(keys, res)}


def op_diagnose(adb: AdbClient, auto_clean: bool = False) -> bool:
    print(bold("\n=== Hasselblad X2D 100C 全面健康诊断 ==="))
    adb.ensure_connected()

    _, out, _ = adb.shell(
        'echo "FINGERPRINT=$(getprop ro.build.fingerprint)"; '
        'echo "MOUNT=$(mount | grep " /system ")"; '
        'echo "AFC_RESP=$(cat /blackbox/x2d-afc-response.txt 2>/dev/null || echo default)"; '
        'echo "AFC_TRK=$(cat /blackbox/x2d-afc-tracking.txt 2>/dev/null || echo default)"; '
        'echo "LV_TMO=$(cat /blackbox/x2d-liveview-timeout.txt 2>/dev/null || echo default)"; '
        'echo "TMP_CNT=$(ls -A /data/local/tmp 2>/dev/null | wc -l)"; '
        'echo "CORE_CNT=$(ls -A /blackbox/system/coredump 2>/dev/null | wc -l)"; '
        'echo "LIBAAA=$(sha256sum /system/lib64/libaaa.so 2>/dev/null | cut -d" " -f1)"; '
        'echo "LIBRCAM=$(sha256sum /system/lib64/librcam.so 2>/dev/null | cut -d" " -f1)"; '
        'df -h /system /blackbox /tmp | tail -n +2'
    )
    kv: Dict[str, str] = {}
    disk_lines: List[str] = []
    for line in out.splitlines():
        if "=" in line and not line.startswith("/dev/") and not line.startswith("tmpfs"):
            k, v = line.split("=", 1)
            kv[k.strip()] = v.strip()
        elif line.strip():
            disk_lines.append(line.strip())

    mount_line = kv.get("MOUNT", "")
    is_ro = "(ro," in mount_line or " ro," in mount_line
    print(f"  设备指纹 : {kv.get('FINGERPRINT', 'unknown')}")
    print(f"  /system  : {green('只读 (ro)') if is_ro else red('警告: 非只读! ' + mount_line)}")
    print(f"  AF-C 响应: {kv.get('AFC_RESP', 'default')}  |  3D 追踪: {kv.get('AFC_TRK', 'default')}  |  取景超时: {kv.get('LV_TMO', 'default')}")
    print(f"  磁盘占用 :")
    for dl in disk_lines:
        print(f"    {dl}")

    # Verify stock libraries readable from ADB
    aaa_ok = kv.get("LIBAAA") == STOCK_GUARDS["/system/lib64/libaaa.so"]
    rcam_ok = kv.get("LIBRCAM") == STOCK_GUARDS["/system/lib64/librcam.so"]
    print(f"  原厂库校验 (ADB): libaaa.so={green('OK') if aaa_ok else red('MISMATCH')}  librcam.so={green('OK') if rcam_ok else red('MISMATCH')}")

    # Extended telemetry & 5/5 stock guards via USB Interface 3 when accessible
    usb_diag = _read_usb_diag()
    if usb_diag:
        ui_r = usb_diag.get("ui_ready", "")
        print(f"  UI 状态  : {green(ui_r) if 'NATIVE_UI_READY' in ui_r else yellow(ui_r or 'N/A')}")
        guard_ok = 0
        for gline in usb_diag.get("guards", "").splitlines():
            parts = gline.split()
            if len(parts) == 2 and parts[1] in STOCK_GUARDS and parts[0] == STOCK_GUARDS[parts[1]]:
                guard_ok += 1
        print(f"  5/5 原厂核心守护: {green(f'{guard_ok}/5 完整无改动') if guard_ok == 5 else red(f'{guard_ok}/5 异常!')}")
        for label, key in (("3D 追踪", "track"), ("AF-C 稳定", "phase"), ("AF-C 沉降", "settle"), ("人脸/人眼", "face")):
            raw = usb_diag.get(key, "")
            if raw.startswith("{"):
                try:
                    j = json.loads(raw)
                    st = green("READY") if j.get("ready") else red(f"NOT_READY(reason={j.get('reason')})")
                    extra = ""
                    if key == "track":
                        extra = (
                            f" enabled={j.get('enabled')} sessions={j.get('sessions')}"
                            f" frames={j.get('framesOk')} drops={j.get('framesDrop', 0)}"
                            f" pan={j.get('panEvents', 0)} score={j.get('scoreMilli', 0)}"
                            f" lastUs={j.get('lastUs', 0)} mapFail={j.get('mapFail')}"
                        )
                    elif key == "phase":
                        extra = (
                            f" rev={j.get('gateRevision')} mode={j.get('mode')}"
                            f" inFlight={j.get('pdafInflightRetargets', 0)}"
                            f" zPursuit={j.get('zPursuitTriggers', 0)} zLead={j.get('zLeadApplied', 0)}"
                            f" oor={j.get('pdafOorFastJumps', 0)} promo={j.get('pdafDirectPromotions', 0)}"
                            f" fv={j.get('pdafFvPasses', 0)}/{j.get('pdafFvRejects', 0)}"
                            f" trust={j.get('pdafTrust', 0)} lvShu={j.get('lvShutterUs', 0)}us"
                            f" aeBoost={j.get('lvAeBoosted', 0)}"
                        )
                    print(f"  模块[{label}]: {st}{extra}")
                except ValueError:
                    print(f"  模块[{label}]: {yellow(raw[:80])}")
    else:
        print(dim("  (注: USB Interface 3 未打开或无权限，已跳过 /tmp/x2d-*.json 深度遥测)"))

    # Check extension files & SELinux labels
    _, ext_ls, _ = adb.shell("ls -Z /system/lib64/libx2d_*.so /system/bin/x2d-native-flow 2>/dev/null")
    bad_ctx = [l for l in ext_ls.splitlines() if l.strip() and "u:object_r:system_file:s0" not in l]
    ext_cnt = len([l for l in ext_ls.splitlines() if l.strip()])
    print(f"  已装扩展文件: {ext_cnt} 项, SELinux 标签: {green('全部正常 (system_file)') if not bad_ctx else red('存在异常标签!')}")

    # Junk check
    tmp_cnt = int(kv.get("TMP_CNT", "0") or "0")
    core_cnt = int(kv.get("CORE_CNT", "0") or "0")
    print(f"  临时/转储残留: /data/local/tmp={tmp_cnt} 项, /blackbox/system/coredump={core_cnt} 项")
    if (tmp_cnt > 0 or core_cnt > 0) and (auto_clean or (sys.stdin.isatty() and ask_yes_no("  是否清理上述临时文件与 coredump (绝不触碰 DCIM 照片)?", default=True))):
        run_priv_cmds(adb, [
            "rm -rf /data/local/tmp/x2d_* /data/local/tmp/stage_* /blackbox/system/coredump/core.odindb-send.*.tar.gz; true"
        ])
        print(green("  ✓ 已安全清理调试残留文件。"))
    return is_ro and aaa_ok and rcam_ok


def op_install(adb: AdbClient, payload_dir: Path, ensure_rc: bool = True, assume_yes: bool = False) -> bool:
    print(bold(f"\n=== 通过 ADB + 特权通道安全安装 / 更新 X2D 扩展 ===\n  产物目录: {payload_dir}"))
    if not payload_dir.is_dir():
        print(red(f"  ✗ 产物目录不存在: {payload_dir}"))
        print(yellow("    请先运行 scripts/build_x2d_payload.py 构建产物到 outputs/deploy/，或通过 --payload 指定目录。"))
        return False

    items = discover_payload_items(payload_dir)
    if not items:
        print(red("  ✗ 产物目录中未发现任何可安装的 X2D 扩展二进制 (如 libx2d_native_menu.so / libx2d_afc_track.so)。"))
        return False

    print(bold(f"  [1/5] 预校验 {len(items)} 个本地 AArch64 产物..."))
    for it in items:
        p = Path(it["local"])
        ok, msg = verify_aarch64_elf(p)
        if not ok:
            print(red(f"    ✗ {p.name}: {msg}"))
            return False
        it["sha256"] = sha256_file(p)
        it["size"] = str(p.stat().st_size)
        print(f"    ✓ {p.name:28s} -> {it['remote']} ({p.stat().st_size} B, sha256={it['sha256'][:12]}...)")

    adb.ensure_connected()
    print(bold("  [2/5] 校验相机固件版本与原厂核心库哈希..."))
    _, chk, _ = adb.shell("sha256sum /system/lib64/libaaa.so /system/lib64/librcam.so 2>/dev/null")
    if STOCK_GUARDS["/system/lib64/libaaa.so"] not in chk or STOCK_GUARDS["/system/lib64/librcam.so"] not in chk:
        print(red("  ✗ 相机 libaaa.so 或 librcam.so 与第一代 X2D 100C 固件 4.2.0 不一致，已中止安装！"))
        return False
    print(green("    ✓ 确认目标设备为第一代 X2D 100C 固件 4.2.0"))

    if not assume_yes and sys.stdin.isatty():
        print(yellow("\n  警告: 修改相机 /system 分区存在风险。安装过程绝不修改 5 个原厂核心程序，并会在完成后强制重新挂载 /system 为只读。"))
        if not ask_yes_no("  确认开始写入上述文件到相机?", default=False):
            print("  已取消安装。")
            return False

    # Backup original init rc files locally & read existing installed libx2d_*.so list
    stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
    backup_dir = ROOT / "outputs" / f"adb-backup-{stamp}"
    backup_dir.mkdir(parents=True, exist_ok=True)
    _, rc_reads = run_priv_cmds(adb, [
        "cat /system/etc/init/camera-service.rc 2>/dev/null; true",
        "cat /system/etc/init/camera-gui.rc 2>/dev/null; true",
        "cat /system/etc/init/camera-storage.rc 2>/dev/null; true",
        "ls /system/lib64/libx2d_*.so 2>/dev/null; true",
    ])
    cur_svc_rc, cur_gui_rc, cur_stg_rc, cur_libs_out = rc_reads
    (backup_dir / "camera-service.rc").write_text(cur_svc_rc, encoding="utf-8")
    (backup_dir / "camera-gui.rc").write_text(cur_gui_rc, encoding="utf-8")
    (backup_dir / "camera-storage.rc").write_text(cur_stg_rc, encoding="utf-8")
    print(f"  [3/5] 已备份当前 init 配置到: {backup_dir}")

    # Stage all binaries + optional config/SVG assets to /data/local/tmp/x2d_s via fast ADB push
    stage = "/data/local/tmp/x2d_s"
    adb.shell(f"rm -rf {stage} && mkdir -p {stage}")
    stage_entries: List[Tuple[str, str, str, Optional[str]]] = []  # (staged_path, remote_path, mode, expected_sha)
    stage_idx = 0

    def push_stage(local_p: Path, remote_p: str, mode: str, expected_sha: Optional[str]) -> None:
        nonlocal stage_idx
        remote_tmp = f"{stage}/f_{stage_idx}"
        stage_idx += 1
        adb.push(local_p, remote_tmp)
        stage_entries.append((remote_tmp, remote_p, mode, expected_sha))

    for it in items:
        push_stage(Path(it["local"]), it["remote"], it["mode"], it["sha256"])

    existing_libs = {Path(l.strip()).name for l in cur_libs_out.splitlines() if l.strip()}
    new_libs = {Path(it["remote"]).name for it in items if it["remote"].startswith("/system/lib64/")}
    final_libs = existing_libs | new_libs
    installed_remotes = {it["remote"] for it in items}

    if ensure_rc:
        # 1. Dynamically render camera-service.rc with exact present libx2d_*.so chain (incl. libx2d_afc_track.so)
        desired_svc_rc = render_camera_service_rc(sorted(final_libs))
        if desired_svc_rc != cur_svc_rc:
            p_rc = backup_dir / "camera-service.rc.new"
            p_rc.write_text(desired_svc_rc, encoding="utf-8", newline="\n")
            push_stage(p_rc, "/system/etc/init/camera-service.rc", "644", sha256_file(p_rc))

        # 2. Ensure camera-gui.rc preloads libx2d_native_menu.so & installs feature-mask + Drive Mode SVG icons
        if "libx2d_native_menu.so" in final_libs and cur_gui_rc.strip():
            desired_gui_rc = render_camera_gui_rc(cur_gui_rc, enable_native_menu=True, feature_mask=255)
            if desired_gui_rc != cur_gui_rc:
                p_gui = backup_dir / "camera-gui.rc.new"
                p_gui.write_text(desired_gui_rc, encoding="utf-8", newline="\n")
                push_stage(p_gui, "/system/etc/init/camera-gui.rc", "644", sha256_file(p_gui))
            p_mask = backup_dir / "x2d-feature-mask"
            p_mask.write_text("255\n", encoding="utf-8", newline="\n")
            push_stage(p_mask, "/system/etc/x2d-feature-mask", "644", sha256_file(p_mask))
            for svg_name, remote_svg in UI_SVG_ASSETS.items():
                src_svg = payload_dir / "assets" / svg_name
                if not src_svg.is_file():
                    src_svg = ROOT / "x2d/assets/ui" / svg_name
                if src_svg.is_file():
                    push_stage(src_svg, remote_svg, "644", sha256_file(src_svg))

        # 3. Ensure camera-storage.rc preloads libx2d_quarter_native.so when present
        if "libx2d_quarter_native.so" in final_libs and cur_stg_rc.strip():
            desired_stg_rc = render_camera_storage_rc(cur_stg_rc, enable_quarter=True)
            if desired_stg_rc != cur_stg_rc:
                p_stg = backup_dir / "camera-storage.rc.new"
                p_stg.write_text(desired_stg_rc, encoding="utf-8", newline="\n")
                push_stage(p_stg, "/system/etc/init/camera-storage.rc", "644", sha256_file(p_stg))

        # 4. Companion init services for x2d-native-flow audio & x2d-esflash
        if "/system/bin/x2d-native-flow" in installed_remotes:
            p_aud = backup_dir / "x2d-shutter-audio.rc"
            p_aud.write_text(X2D_SHUTTER_AUDIO_RC, encoding="utf-8", newline="\n")
            push_stage(p_aud, "/system/etc/init/x2d-shutter-audio.rc", "644", sha256_file(p_aud))
        if "/system/bin/x2d-esflash" in installed_remotes:
            p_esf = backup_dir / "x2d-esflash.rc"
            p_esf.write_text(X2D_ESFLASH_RC, encoding="utf-8", newline="\n")
            push_stage(p_esf, "/system/etc/init/x2d-esflash.rc", "644", sha256_file(p_esf))

    # Build short (<160 char) atomic privileged install commands compatible with both USB IF3 and ADB
    priv_cmds: List[str] = [
        "stop camera-gui; stop camera-service; sleep 2; true",
        "mount -o remount,rw /system",
    ]
    made_dirs = set()
    for staged_p, remote_p, mode, _ in stage_entries:
        rdir = remote_p.rsplit("/", 1)[0]
        if rdir not in made_dirs and rdir not in ("/system/lib64", "/system/bin", "/system/etc", "/system/etc/init"):
            priv_cmds.append(f"mkdir -p {rdir}")
            made_dirs.add(rdir)
        priv_cmds.extend(atomic_install_cmds(staged_p, remote_p, mode))
    priv_cmds.append(f"rm -rf {stage} && sync && mount -o remount,ro /system && echo INSTALL_OK")

    print(bold(f"  [4/5] 原子写入 {len(stage_entries)} 项文件并强制重新挂载 /system 为只读 (ro)..."))
    try:
        chan, res_list = run_priv_cmds(adb, priv_cmds)
        if "INSTALL_OK" not in res_list[-1]:
            print(red(f"  ✗ 写入未返回 INSTALL_OK ({chan}): {res_list[-1]}"))
            return False
    finally:
        # Unconditional safety net: always ensure /system is ro and staging dir removed
        try:
            run_priv_cmds(adb, [f"rm -rf {stage}; sync; mount -o remount,ro /system 2>/dev/null; true"])
        except Exception:
            adb.shell(f"rm -rf {stage}; sync; mount -o remount,ro /system 2>/dev/null; true")

    # Verify /system ro mount, all written SHA-256s, SELinux labels, and 5/5 stock binary guards
    print(bold("  [5/5] 校验只读挂载、SHA-256、SELinux 标签、5/5 原厂核心守护并重启相机服务..."))
    ver_cmds = [
        "grep ' /system ' /proc/mounts",
        "sha256sum /system/bin/camera-gui /system/bin/camera-service /system/bin/camera-storage /system/lib64/libaaa.so /system/lib64/librcam.so",
    ]
    for _, remote_p, _, _ in stage_entries:
        ver_cmds.append(f"sha256sum {remote_p} && ls -Z {remote_p}")
    _, ver_res = run_priv_cmds(adb, ver_cmds)
    if " ro," not in ver_res[0] and "(ro," not in ver_res[0]:
        print(red(f"  ✗ 警告: /system 未处于 ro 挂载状态: {ver_res[0]}"))
        return False
    for line in ver_res[1].strip().splitlines():
        parts = line.split()
        if len(parts) == 2 and parts[1] in STOCK_GUARDS and parts[0] != STOCK_GUARDS[parts[1]]:
            print(red(f"  ✗ 原厂核心守护哈希异常: {parts[1]}"))
            return False
    for idx, (_, remote_p, _, exp_sha) in enumerate(stage_entries):
        out_line = ver_res[2 + idx]
        if exp_sha and exp_sha not in out_line:
            print(red(f"    ✗ SHA-256 校验失败: {remote_p}"))
            return False
        if "u:object_r:system_file:s0" not in out_line:
            print(red(f"    ✗ SELinux 标签异常: {remote_p} -> {out_line.strip()}"))
            return False

    run_priv_cmds(adb, ["start camera-service; start camera-gui; echo STARTED"])
    print("  已重启相机服务，等待 UI 就绪 (约 15 秒)...")
    time.sleep(15)
    for attempt in range(3):
        _, ures = run_priv_cmds(adb, ["/system/bin/x2d-native-flow ui-ready 2>&1; true"])
        if "NATIVE_UI_READY_CURRENT_REQUEST" in ures[0]:
            print(green(f"  ✓ UI 就绪验证通过: {ures[0].strip()}"))
            break
        if attempt < 2:
            time.sleep(5)
    print(green("  ✓ 全部文件 SHA-256、SELinux 标签、5/5 原厂核心守护与 /system 只读挂载校验通过！"))
    op_diagnose(adb, auto_clean=False)
    return True


def op_set_blackbox_pref(adb: AdbClient, filename: str, content: str, label: str) -> bool:
    adb.ensure_connected()
    tmp = f"/blackbox/{filename}.tmp"
    dst = f"/blackbox/{filename}"
    cmd = f'printf "{content}" > {tmp} && chmod 644 {tmp} && mv {tmp} {dst} && sync && cat {dst}'
    try:
        run_priv_cmds(adb, [cmd])
    except Exception as err:
        print(red(f"  ✗ 写入 {label} 失败: {err}"))
        return False
    print(green(f"  ✓ 已更新 {label} ({dst} = {content.strip()})"))
    return True


def op_uninstall(adb: AdbClient, assume_yes: bool = False) -> bool:
    print(bold("\n=== 安全卸载扩展并恢复原厂配置 ==="))
    adb.ensure_connected()
    if not assume_yes and sys.stdin.isatty():
        if not ask_yes_no("  确认移除 /system 下的 x2d 扩展文件并恢复 camera-service.rc / camera-gui.rc / camera-storage.rc?", default=False):
            print("  已取消卸载。")
            return False

    stage = "/data/local/tmp/x2d_u"
    adb.shell(f"rm -rf {stage} && mkdir -p {stage}")
    _, rc_reads = run_priv_cmds(adb, [
        "cat /system/etc/init/camera-gui.rc 2>/dev/null; true",
        "cat /system/etc/init/camera-storage.rc 2>/dev/null; true",
    ])
    cur_gui_rc, cur_stg_rc = rc_reads

    tmp_dir = ROOT / "outputs" / "uninstall_tmp"
    tmp_dir.mkdir(parents=True, exist_ok=True)
    p_svc = tmp_dir / "camera-service.rc"
    p_svc.write_text(CAMERA_SERVICE_RC_STOCK, encoding="utf-8", newline="\n")
    adb.push(p_svc, f"{stage}/s.rc")

    cmds = [
        "stop camera-gui; stop camera-service; sleep 2; true",
        "mount -o remount,rw /system",
        *atomic_install_cmds(f"{stage}/s.rc", "/system/etc/init/camera-service.rc", "644"),
    ]
    if cur_gui_rc.strip():
        p_gui = tmp_dir / "camera-gui.rc"
        p_gui.write_text(render_camera_gui_rc(cur_gui_rc, enable_native_menu=False), encoding="utf-8", newline="\n")
        adb.push(p_gui, f"{stage}/g.rc")
        cmds.extend(atomic_install_cmds(f"{stage}/g.rc", "/system/etc/init/camera-gui.rc", "644"))
    if cur_stg_rc.strip():
        p_stg = tmp_dir / "camera-storage.rc"
        p_stg.write_text(render_camera_storage_rc(cur_stg_rc, enable_quarter=False), encoding="utf-8", newline="\n")
        adb.push(p_stg, f"{stage}/t.rc")
        cmds.extend(atomic_install_cmds(f"{stage}/t.rc", "/system/etc/init/camera-storage.rc", "644"))

    cmds.extend([
        "rm -f /system/lib64/libx2d_*.so /system/bin/x2d-native-flow /system/bin/x2d-native-setup /system/bin/x2d-esflash /system/bin/x2d-quarter-native-check",
        "rm -f /system/etc/x2d-feature-mask /system/etc/init/x2d-shutter-audio.rc /system/etc/init/x2d-esflash.rc",
        "rm -rf /system/bin/x2d-pixel-overclock /system/bin/x2d-native-disk400 /system/bin/x2d-multi-resolution /system/bin/x2d-raw-stack /system/bin/x2d-memory-manual-r17",
        "rm -rf /system/etc/x2d-pixel-overclock /system/etc/x2d-multi-resolution /system/etc/x2d-raw-stack",
        f"rm -rf {stage} && sync && mount -o remount,ro /system && echo UNINSTALL_OK",
        "start camera-service; start camera-gui; true",
    ])
    try:
        shutil.rmtree(tmp_dir, ignore_errors=True)
        _, res = run_priv_cmds(adb, cmds)
        if "UNINSTALL_OK" not in res[-2]:
            print(red(f"  ✗ 卸载未完成: {res[-2]}"))
            return False
    finally:
        try:
            run_priv_cmds(adb, [f"rm -rf {stage}; sync; mount -o remount,ro /system 2>/dev/null; true"])
        except Exception:
            adb.shell(f"rm -rf {stage}; sync; mount -o remount,ro /system 2>/dev/null; true")

    print(green("  ✓ 已安全移除扩展并重新挂载 /system 为只读，建议随后重启相机一次使 init 配置彻底生效。"))
    return True


# ---------------------------------------------------------------------------
# Interactive Cross-Platform TUI
# ---------------------------------------------------------------------------

def render_menu(adb: AdbClient, payload_dir: Path, selected: int, status_note: str) -> None:
    clear_screen()
    devs = [(s, st) for s, st in adb.devices() if st == "device"]
    conn = green(f"在线 ({devs[0][0]})") if devs else yellow("未连接 (请先选 1 开启 ADB)")
    os_name = f"{platform.system()} {platform.machine()}"

    print(bold(cyan("╔══════════════════════════════════════════════════════════════╗")))
    print(bold(cyan("║  Hasselblad X2D 100C (4.2.0) — 跨平台 ADB 扩展管理终端 (TUI) ║")))
    print(bold(cyan("╚══════════════════════════════════════════════════════════════╝")))
    print(f"  主机环境 : {os_name}   |  ADB 工具 : {adb.adb_bin or red('未找到')}")
    print(f"  相机 ADB : {conn}")
    print(f"  产物目录 : {payload_dir} ({green('存在') if payload_dir.is_dir() else dim('未就绪')})")
    if status_note:
        print(f"  最近状态 : {status_note}")
    print(dim("────────────────────────────────────────────────────────────────"))

    options = [
        ("1", "开启机内 USB ADB 并检测连接", "Linux libusb / Windows WinUSB 自动切换，无需 Phocus"),
        ("2", "安装 / 更新扩展 (ADB 通道)", "预校验 AArch64 ELF、原子写入、自动只读重挂与健康验证"),
        ("3", "机内功能参数快捷设置", "连续对焦响应(快速/中等/稳健) · 3D 追踪对焦 · 取景超时"),
        ("4", "相机健康诊断与垃圾清理", "原厂 5 项守护校验、实时遥测、安全清理调试残留"),
        ("5", "安全卸载扩展 / 恢复原厂", "移除扩展文件并还原 init 配置，绝不修改原厂核心程序"),
        ("6", "查看帮助与环境信息", "驱动提示、构建产物路径与恢复指引"),
        ("Q", "退出", ""),
    ]
    for idx, (key, title, desc) in enumerate(options):
        if idx == selected:
            prefix = bold(cyan(f" ▶ [{key}] {title}"))
            print(prefix)
            if desc:
                print(cyan(f"       {desc}"))
        else:
            print(f"   [{key}] {title}")
            if desc:
                print(dim(f"       {desc}"))
    print(dim("────────────────────────────────────────────────────────────────"))
    print(dim("  操作: ↑/↓ 选择, Enter 确认, 或直接按 1-6 / Q 退出"))


def submenu_quick_settings(adb: AdbClient) -> None:
    clear_screen()
    print(bold(cyan("=== 机内功能参数快捷设置 (/blackbox) ===")))
    try:
        adb.ensure_connected()
        _, cur, _ = adb.shell(
            'echo "RESP=$(cat /blackbox/x2d-afc-response.txt 2>/dev/null || echo default)"; '
            'echo "TRK=$(cat /blackbox/x2d-afc-tracking.txt 2>/dev/null || echo default)"; '
            'echo "LV=$(cat /blackbox/x2d-liveview-timeout.txt 2>/dev/null || echo default)"'
        )
        print(dim(f"  当前值: {' | '.join(l.strip() for l in cur.splitlines() if l.strip())}\n"))
    except Exception as e:
        print(red(f"  ✗ {e}"))
        pause_prompt()
        return

    print("  [1] 连续对焦响应 -> 快速 (Fast)")
    print("  [2] 连续对焦响应 -> 中等 (Medium, 默认)")
    print("  [3] 连续对焦响应 -> 稳健 (Steady)")
    print("  [4] 3D 追踪对焦  -> 开启 (On)")
    print("  [5] 3D 追踪对焦  -> 关闭 (Off)")
    print("  [6] 取景超时     -> 永不 (Never)")
    print("  [7] 取景超时     -> 60 秒")
    print("  [0] 返回主菜单")
    choice = input("\n  请输入编号: ").strip()
    mapping = {
        "1": ("x2d-afc-response.txt", "X2DAFC1 0\\n", "连续对焦响应=快速"),
        "2": ("x2d-afc-response.txt", "X2DAFC1 1\\n", "连续对焦响应=中等"),
        "3": ("x2d-afc-response.txt", "X2DAFC1 2\\n", "连续对焦响应=稳健"),
        "4": ("x2d-afc-tracking.txt", "X2DTRK1 1\\n", "3D 追踪对焦=开启"),
        "5": ("x2d-afc-tracking.txt", "X2DTRK1 0\\n", "3D 追踪对焦=关闭"),
        "6": ("x2d-liveview-timeout.txt", "X2DLV1 0\\n", "取景超时=永不"),
        "7": ("x2d-liveview-timeout.txt", "X2DLV1 60\\n", "取景超时=60秒"),
    }
    if choice in mapping:
        fn, body, lbl = mapping[choice]
        op_set_blackbox_pref(adb, fn, body, lbl)
        pause_prompt()


def show_help(adb: AdbClient, payload_dir: Path) -> None:
    clear_screen()
    print(bold(cyan("=== 帮助与跨平台使用说明 ===")))
    print(f"""
  1. 硬件要求:
     - 仅限第一代 Hasselblad X2D 100C，固件版本 4.2.0。
     - 使用数据线直连电脑 USB，操作前请先完全退出 Phocus。

  2. Windows 使用要点:
     - 本工具直接调用 Windows 内置 WinUSB (setupapi.dll + winusb.dll) 开启机内 ADB，
       无需安装任何第三方 Python 包，也无需运行 Phocus。
     - 若开启 ADB 后设备管理器中出现未知 Android 设备，安装 Google USB Driver 即可。
     - 可直接双击仓库根目录的 install_adb_tui.bat 启动。

  3. Linux / WSL2 使用要点:
     - 依赖系统 libusb-1.0 (Ubuntu/Debian: sudo apt install libusb-1.0-0 android-tools-adb)。
     - 普通用户访问 USB 可使用 sudo 或添加 udev 规则 (VID=2756, PID=0009)。
     - 可运行 ./install_adb_tui.sh 启动。

  4. 构建产物目录 (默认 {payload_dir}):
     - 支持 deploy_manifest.json 或直接放置已编译好的 libx2d_*.so / x2d-native-flow 等文件。
     - 可通过 --payload <目录> 指定任意产物目录，或使用 --help 查看非交互式命令行参数。

  5. 安全保障:
     - 绝不修改 5 个原厂核心二进制 (camera-gui / camera-service / camera-storage / libaaa.so / librcam.so)。
     - 每次写入后强制同步并重新挂载 /system 为只读 (ro)，并在本机 outputs/ 下留存原厂配置备份。
""")
    print(f"  当前 ADB 路径: {adb.adb_bin or '未找到'}")
    pause_prompt()


def run_tui(adb: AdbClient, payload_dir: Path) -> int:
    selected = 0
    note = ""
    while True:
        render_menu(adb, payload_dir, selected, note)
        try:
            key = read_key()
        except KeyboardInterrupt:
            print("\n已退出。")
            return 0
        if key == "UP":
            selected = (selected - 1) % 7
            continue
        if key == "DOWN":
            selected = (selected + 1) % 7
            continue
        if key in ("1", "2", "3", "4", "5", "6"):
            selected = int(key) - 1
            key = "ENTER"
        elif key in ("q", "ESC", "esc"):
            print("\n已退出。")
            return 0
        if key != "ENTER":
            continue

        try:
            if selected == 0:
                ok = op_enable_adb(adb)
                note = green("ADB 已就绪") if ok else red("开启 ADB 失败")
                pause_prompt()
            elif selected == 1:
                if not adb.devices():
                    print(yellow("\nADB 尚未在线，先自动尝试开启机内 ADB..."))
                    if not op_enable_adb(adb):
                        note = red("ADB 未连接")
                        pause_prompt()
                        continue
                custom = input(f"\n产物目录 [回车使用 {payload_dir}]: ").strip() if sys.stdin.isatty() else ""
                pdir = Path(custom).expanduser() if custom else payload_dir
                ok = op_install(adb, pdir)
                note = green("安装/更新成功") if ok else red("安装未完成")
                pause_prompt()
            elif selected == 2:
                submenu_quick_settings(adb)
                note = cyan("已访问参数设置")
            elif selected == 3:
                ok = op_diagnose(adb, auto_clean=False)
                note = green("诊断通过") if ok else yellow("诊断发现告警")
                pause_prompt()
            elif selected == 4:
                ok = op_uninstall(adb)
                note = green("卸载完成") if ok else yellow("卸载取消或失败")
                pause_prompt()
            elif selected == 5:
                show_help(adb, payload_dir)
            elif selected == 6:
                print("\n已退出。")
                return 0
        except Exception as e:
            print(red(f"\n发生错误: {e}"))
            note = red(str(e)[:60])
            pause_prompt()


# ---------------------------------------------------------------------------
# Offline Self-Test (verifies protocol, WinUSB structs, ELF guard, safety checks)
# ---------------------------------------------------------------------------

def run_self_test() -> int:
    # 1. CRC-16/CCITT & shell framing
    req = build_shell_request("id; true", 42)
    assert len(req) == 257 and req[:5] == bytes([10, 0, 8, 5, 252])
    assert struct.unpack_from("<I", req, 13)[0] == 42
    assert struct.unpack_from("<I", req, 17)[0] == crc16_ccitt(req[21:257])

    # 2. Control pipe selection (ep1 OUT, ep2 ctrl OUT, ep3 IN, ep4 ctrl IN)
    assert select_control_pipes([0x01, 0x02, 0x83, 0x84]) == (0x84, 0x02)

    # 3. WinUSB GUID & struct packing checks
    g = _WinGuid.from_str(X2D_WINUSB_GUID)
    assert g.Data1 == 0xCC135687 and g.Data2 == 0x5267 and g.Data3 == 0x4313
    assert C.sizeof(_WinUsbIfaceDesc) == 9
    assert C.sizeof(_WinUsbPipeInfo) == 12
    assert C.sizeof(_WinSpDevIfaceData) in (28, 32)

    # 4. Stock guard immutability
    assert len(STOCK_GUARDS) == 5
    for sp in STOCK_GUARDS:
        assert sp not in {v[0] for v in KNOWN_PAYLOAD_FILES.values()}

    # 5. ELF AArch64 validator
    import tempfile
    with tempfile.TemporaryDirectory() as td:
        good = Path(td) / "good.so"
        hdr = bytearray(64)
        hdr[0:4] = b"\x7fELF"
        hdr[4] = 2
        hdr[5] = 1
        struct.pack_into("<H", hdr, 18, 183)
        good.write_bytes(bytes(hdr))
        assert verify_aarch64_elf(good)[0] is True

        bad = Path(td) / "x86.so"
        struct.pack_into("<H", hdr, 18, 62)
        bad.write_bytes(bytes(hdr))
        assert verify_aarch64_elf(bad)[0] is False

    # 6. Dynamic camera-service.rc / camera-gui.rc / camera-storage.rc generation & uninstall
    full_rc = render_camera_service_rc([
        "libx2d_esflash_hotshoe.so", "libx2d_afc_phase.so", "libx2d_afc_roi.so",
        "libx2d_afc_settle.so", "libx2d_af_probe.so", "libx2d_face_lock.so",
        "libx2d_face_continuity.so", "libx2d_face_publication.so", "libx2d_afc_track.so",
    ])
    assert "libx2d_afc_track.so" in full_rc and "setenv X2D_AFC_TRACKING 1" in full_rc
    assert "setenv X2D_AFC_PHASE_PRIORITY 1" in full_rc
    min_rc = render_camera_service_rc(["libx2d_afc_phase.so", "libx2d_afc_settle.so", "libx2d_af_probe.so", "libx2d_face_lock.so", "libx2d_afc_track.so"])
    assert "libx2d_esflash_hotshoe.so" not in min_rc and "libx2d_afc_roi.so" not in min_rc
    assert "libx2d_afc_track.so" in min_rc and "setenv X2D_AFC_TRACKING 1" in min_rc
    assert render_camera_service_rc([]) == CAMERA_SERVICE_RC_STOCK

    stock_gui = "service camera-gui /system/bin/camera-gui -platform wayland-egl --fullscreen\n    setenv XDG_RUNTIME_DIR /tmp\n    class core\n"
    patched_gui = render_camera_gui_rc(stock_gui, enable_native_menu=True)
    assert "libx2d_native_menu.so" in patched_gui and "X2D_NATIVE_UI_FEATURES 255" in patched_gui
    assert render_camera_gui_rc(patched_gui, enable_native_menu=True) == patched_gui
    assert render_camera_gui_rc(patched_gui, enable_native_menu=False) == stock_gui

    stock_stg = "service camera-storage /system/bin/camera-storage\n    class core\n"
    patched_stg = render_camera_storage_rc(stock_stg, enable_quarter=True)
    assert "libx2d_quarter_native.so" in patched_stg and "X2D_QUARTER_NATIVE 1" in patched_stg
    assert render_camera_storage_rc(patched_stg, enable_quarter=False) == stock_stg

    # 7. Every atomic install command fits well inside USB Interface 3's 231-byte ASCII shell limit
    longest_paths = list({v[0] for v in KNOWN_PAYLOAD_FILES.values()} | set(UI_SVG_ASSETS.values()) | {
        "/system/etc/init/camera-service.rc",
        "/system/etc/init/camera-gui.rc",
        "/system/etc/init/camera-storage.rc",
        "/system/etc/init/x2d-shutter-audio.rc",
    })
    for rp in longest_paths:
        for c in atomic_install_cmds("/data/local/tmp/x2d_s/f_99", rp, "755"):
            req_frame = build_shell_request(c, 7)
            assert len(req_frame) == 257 and len(c) < 180, f"Command too long ({len(c)}): {c}"

    print("X2D_ADB_TUI_SELF_TEST_PASS")
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    init_terminal()
    ap = argparse.ArgumentParser(description="Hasselblad X2D 100C (4.2.0) Cross-Platform ADB TUI Installer")
    ap.add_argument("--adb", help="显式指定 adb / adb.exe 路径")
    ap.add_argument("--adb-socket", help="可选 ADB server socket (例如 WSL2 下的 localabstract:adb-server)")
    ap.add_argument("--serial", help="指定 ADB 设备序列号")
    ap.add_argument("--payload", default=str(ROOT / "outputs" / "deploy"), help="编译产物目录 (默认 outputs/deploy)")
    ap.add_argument("--enable-adb", action="store_true", help="仅开启机内 USB ADB 并等待上线")
    ap.add_argument("--diagnose", action="store_true", help="执行非交互式健康诊断")
    ap.add_argument("--cleanup", action="store_true", help="诊断并自动清理调试残留 (不触碰 DCIM)")
    ap.add_argument("--install", action="store_true", help="非交互式通过 ADB 安装/更新 --payload 中的产物")
    ap.add_argument("--uninstall", action="store_true", help="非交互式安全卸载扩展")
    ap.add_argument("--yes", action="store_true", help="跳过交互式确认")
    ap.add_argument("--set-afc-response", type=int, choices=(0, 1, 2), help="设置连续对焦响应: 0=快速 1=中等 2=稳健")
    ap.add_argument("--set-3d-tracking", type=int, choices=(0, 1), help="设置 3D 追踪对焦: 0=关闭 1=开启")
    ap.add_argument("--set-liveview-timeout", type=int, choices=(0, 10, 20, 30, 60, 120, 300), help="设置取景超时秒数 (0=永不)")
    ap.add_argument("--self-test", action="store_true", help="运行离线自检 (不连接相机)")
    args = ap.parse_args(argv)

    if args.self_test:
        return run_self_test()

    adb = AdbClient(discover_adb(args.adb), serial=args.serial, socket_spec=args.adb_socket)
    payload_dir = Path(args.payload).expanduser()

    try:
        if args.enable_adb:
            return 0 if op_enable_adb(adb) else 1
        if args.diagnose or args.cleanup:
            return 0 if op_diagnose(adb, auto_clean=args.cleanup) else 1
        if args.set_afc_response is not None:
            return 0 if op_set_blackbox_pref(adb, "x2d-afc-response.txt", f"X2DAFC1 {args.set_afc_response}\\n", f"连续对焦响应={args.set_afc_response}") else 1
        if args.set_3d_tracking is not None:
            return 0 if op_set_blackbox_pref(adb, "x2d-afc-tracking.txt", f"X2DTRK1 {args.set_3d_tracking}\\n", f"3D 追踪对焦={args.set_3d_tracking}") else 1
        if args.set_liveview_timeout is not None:
            return 0 if op_set_blackbox_pref(adb, "x2d-liveview-timeout.txt", f"X2DLV1 {args.set_liveview_timeout}\\n", f"取景超时={args.set_liveview_timeout}s") else 1
        if args.install:
            if not adb.devices():
                if not op_enable_adb(adb):
                    return 1
            return 0 if op_install(adb, payload_dir, assume_yes=args.yes) else 1
        if args.uninstall:
            return 0 if op_uninstall(adb, assume_yes=args.yes) else 1
        return run_tui(adb, payload_dir)
    except KeyboardInterrupt:
        print("\n已取消。")
        return 130
    except (RuntimeError, UsbError) as e:
        print(red(f"\n错误: {e}"))
        return 1


if __name__ == "__main__":
    sys.exit(main())
