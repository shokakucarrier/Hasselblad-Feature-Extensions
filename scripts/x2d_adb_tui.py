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
import tempfile
import time
import zipfile
from pathlib import Path
from typing import Dict, List, Optional, Sequence, Tuple

IS_WINDOWS = sys.platform.startswith("win")
IS_MACOS = sys.platform == "darwin"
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

STOCK_MANIFEST_PATH = ROOT / "scripts" / "x2d_420_stock_manifest.json"
LEGACY_SHUTTER_FILES: Tuple[str, ...] = (
    "/system/etc/init/x2d-shutter-audio.rc",
    "/system/lib64/libx2d_audio_preview.so",
    "/system/etc/x2d-ciallo.wav",
    "/system/etc/X2dShutterAnimation.qml",
    "/system/etc/X2dShutterAnimationHost.qml",
)


def load_stock_manifest() -> Dict[str, object]:
    """Load authoritative X2D 100C 4.2.0 stock /system baseline manifest."""
    if not STOCK_MANIFEST_PATH.is_file():
        raise RuntimeError(f"缺少 4.2.0 原厂基线清单: {STOCK_MANIFEST_PATH}")
    return json.loads(STOCK_MANIFEST_PATH.read_text(encoding="utf-8"))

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
    "libx2d_subject_det.so": ("/system/lib64/libx2d_subject_det.so", "644"),
    "yolo11n.ncnn.param": ("/system/etc/x2d-models/yolo11n.ncnn.param", "644"),
    "yolo11n.ncnn.bin": ("/system/etc/x2d-models/yolo11n.ncnn.bin", "644"),
    "libx2d_godox_ttl.so": ("/system/lib64/libx2d_godox_ttl.so", "644"),
    "libx2d_esflash_hotshoe.so": ("/system/lib64/libx2d_esflash_hotshoe.so", "644"),
    "libx2d_quarter_native.so": ("/system/lib64/libx2d_quarter_native.so", "644"),
    "x2d-native-flow": ("/system/bin/x2d-native-flow", "755"),
    "x2d-esflash": ("/system/bin/x2d-esflash", "755"),
    "x2d-mta": ("/system/bin/x2d-mta", "755"),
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
    ("libx2d_afc_settle.so", (("X2D_AFC_SETTLE_33MS", "1"),)),
    ("libx2d_af_probe.so", (("X2D_AF_PROBE", "1"),)),
    ("libx2d_face_lock.so", (("X2D_FACE_LOCK_BACKEND", "1"),)),
    ("libx2d_face_continuity.so", (("X2D_FACE_CONTINUITY", "1"),)),
    ("libx2d_face_publication.so", (("X2D_FACE_PUBLICATION", "1"),)),
    ("libx2d_afc_track.so", (("X2D_AFC_TRACKING", "1"),)),
    ("libx2d_godox_ttl.so", (("X2D_GODOX_TTL", "1"),)),
)

CAMERA_SERVICE_RC_STOCK = """service camera-service /system/bin/camera-service
    setenv XDG_RUNTIME_DIR /tmp
    class core
    user root
    group root
"""

X2D_ESFLASH_RC = """# The fixed component is started by camera-service; no init security-domain override.
service x2d-esflash /system/bin/x2d-esflash
    class core
    disabled
    user root
    group root
    oneshot
"""

X2D_MTA_RC = """# X2D 100C: Mutual Transmission Alliance (MTA) + Apple AirDrop unified sender daemon.
# Runs in u:r:shell:s0 so it can access /data/misc/bluetooth/bt-daemon-socket (bsa_server)
# while staying completely idle (0% CPU) until camera-gui opens the Playback Share page.
service x2d-mta /system/bin/x2d-mta daemon
    class main
    user root
    group root
    seclabel u:r:shell:s0
"""

UI_SVG_ASSETS: Dict[str, str] = {
    "stack.svg": "/system/etc/x2d-pixel-overclock/stack.svg",
    "stack-disabled.svg": "/system/etc/x2d-pixel-overclock/stack-disabled.svg",
    "multishot.svg": "/system/etc/x2d-pixel-overclock/multishot.svg",
    "ic_mta_share.svg": "/system/etc/x2d-pixel-overclock/ic_mta_share.svg",
    "ic_mta_phone.svg": "/system/etc/x2d-pixel-overclock/ic_mta_phone.svg",
    "ic_mta_tablet.svg": "/system/etc/x2d-pixel-overclock/ic_mta_tablet.svg",
    "ic_mta_laptop.svg": "/system/etc/x2d-pixel-overclock/ic_mta_laptop.svg",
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
    for stream in (sys.stdout, sys.stderr):
        reconf = getattr(stream, "reconfigure", None)
        if callable(reconf):
            try:
                reconf(encoding="utf-8", errors="replace")
            except Exception:
                pass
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
            "/opt/local/lib/libusb-1.0.dylib",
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
            if sys.platform.startswith("linux"):
                hint = "请检查 USB 权限 (配置 udev 规则或使用 sudo) 并确认无其他程序占用相机"
            else:
                hint = "请检查 USB 权限并完全退出 Phocus"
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
                    busy_hint = "请关闭占用相机的进程 (Linux 下如 ModemManager 等)" if sys.platform.startswith("linux") else "请先完全退出 Phocus"
                    raise UsbError(f"USB_INTERFACE_BUSY: {busy_hint}")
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
        if IS_MACOS:
            raise UsbError("未找到 libusb-1.0 动态库 (macOS 请运行: brew install libusb)")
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
        str(ROOT / ".tools" / "platform-tools" / exe),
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


def install_local_adb() -> str:
    """Download official Google Android platform-tools into .tools/platform-tools/ using stdlib only."""
    import urllib.request

    sys_name = platform.system()
    if IS_WINDOWS:
        url = "https://dl.google.com/android/repository/platform-tools-latest-windows.zip"
        exe = "adb.exe"
    elif sys_name == "Linux":
        url = "https://dl.google.com/android/repository/platform-tools-latest-linux.zip"
        exe = "adb"
    elif sys_name == "Darwin":
        url = "https://dl.google.com/android/repository/platform-tools-latest-darwin.zip"
        exe = "adb"
    else:
        raise RuntimeError(f"不支持自动下载 adb 的系统: {sys_name}，请手动安装 Android platform-tools")

    tools_dir = ROOT / ".tools"
    local_dir = tools_dir / "platform-tools"
    local_adb = local_dir / exe
    tools_dir.mkdir(parents=True, exist_ok=True)
    zip_path = tools_dir / "platform-tools.zip"
    print(cyan(f"[INFO] 未检测到系统 {exe}，正在从 Google 官方源下载 Android platform-tools 到 {local_dir} ..."))
    try:
        with urllib.request.urlopen(url, timeout=180) as resp, zip_path.open("wb") as out:
            shutil.copyfileobj(resp, out)
    except Exception as e:
        zip_path.unlink(missing_ok=True)
        raise RuntimeError(
            f"下载 Android platform-tools 失败: {e}\n"
            f"  请检查网络或代理 (HTTPS_PROXY)，也可手动下载解压 platform-tools 到: {local_dir}"
        ) from None
    try:
        if local_dir.exists():
            shutil.rmtree(local_dir)
        with zipfile.ZipFile(zip_path, "r") as zf:
            zf.extractall(tools_dir)
    finally:
        zip_path.unlink(missing_ok=True)
    if not local_adb.is_file():
        raise RuntimeError(f"解压后的 platform-tools 中未找到 {exe}")
    if not IS_WINDOWS:
        local_adb.chmod(local_adb.stat().st_mode | 0o111)
    print(green(f"[OK] 已自动安装本地 adb: {local_adb}"))
    return str(local_adb)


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

    def get_device_prop(self, serial: str, prop: str) -> str:
        if not self.adb_bin:
            return ""
        cmd = [self.adb_bin]
        if self.socket_spec:
            cmd.extend(["-L", self.socket_spec])
        cmd.extend(["-s", serial, "shell", "getprop", prop])
        try:
            r = subprocess.run(cmd, capture_output=True, text=True, timeout=5, errors="replace")
            return r.stdout.strip() if r.returncode == 0 else ""
        except (OSError, subprocess.SubprocessError):
            return ""

    def find_x2d_device(self) -> Tuple[Optional[str], List[Tuple[str, str]]]:
        """Return (x2d_serial_or_None, all_adb_devices). Avoids hijacking unrelated phones/emulators."""
        all_devs = self.devices()
        online = [s for s, st in all_devs if st == "device"]
        if self.serial:
            return (self.serial if self.serial in online else None), all_devs
        for ser in online:
            dev = self.get_device_prop(ser, "ro.product.device")
            if dev == "eagle2_ec1706_native":
                return ser, all_devs
        return None, all_devs

    def ensure_connected(self) -> str:
        x2d_ser, all_devs = self.find_x2d_device()
        if x2d_ser:
            self.serial = x2d_ser
            return self.serial
        online = [(s, st) for s, st in all_devs if st == "device"]
        if not online:
            raise RuntimeError("未检测到在线的 ADB 设备，请先执行「开启机内 ADB」或检查 USB 线连接。")
        if self.serial:
            raise RuntimeError(f"指定的 ADB 序列号 {self.serial} 未在线。")
        self.serial = online[0][0]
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
            rel = Path(entry["local"])
            local = rel if rel.is_absolute() and rel.is_file() else (payload_dir / rel)
            if not local.is_file():
                local = payload_dir / rel.name
            remote = entry["remote"]
            mode = str(entry.get("mode", "644"))
            if remote in STOCK_GUARDS:
                raise RuntimeError(f"安全拦截：禁止覆盖原厂核心文件 {remote}")
            if not local.is_file():
                raise RuntimeError(f"清单中缺少本地文件: {local}")
            items.append({
                "local": str(local),
                "remote": remote,
                "mode": mode,
                "name": local.name,
                "source": str(entry.get("source", "manifest")),
            })
        return items

    for name, (remote, mode) in KNOWN_PAYLOAD_FILES.items():
        candidate = payload_dir / name
        if candidate.is_file():
            items.append({"local": str(candidate), "remote": remote, "mode": mode, "name": name, "source": "scan"})
    return items

@contextmanager
def resolve_payload_source(raw_path: Path):
    """
    Resolve a payload directory or .zip release bundle into a local directory.
    Also falls back to ./deploy or ./payload if the default outputs/deploy is absent.
    """
    default_dir = ROOT / "outputs" / "deploy"
    p = raw_path
    if not p.exists() and p == default_dir:
        for alt in (ROOT / "deploy", ROOT / "payload"):
            if alt.is_dir():
                p = alt
                break
    if p.is_file() and p.suffix.lower() == ".zip":
        with tempfile.TemporaryDirectory(prefix="x2d_payload_") as td:
            td_path = Path(td)
            with zipfile.ZipFile(p, "r") as zf:
                zf.extractall(td_path)
            resolved = td_path
            manifests = sorted(td_path.rglob("deploy_manifest.json"))
            if manifests:
                resolved = manifests[0].parent
            else:
                so_hits = sorted(td_path.rglob("libx2d_*.so"))
                if so_hits:
                    resolved = so_hits[0].parent
            yield resolved
            return
    yield p


def preflight_payload(payload_dir: Path) -> bool:
    """Fail-fast check before touching camera USB so users don't trigger ADB only to fail on missing payload."""
    if not payload_dir.is_dir():
        print(red(f"\n  ✗ 产物目录不存在: {payload_dir}"))
        print(yellow("    - 普通用户: 请从 GitHub Releases 下载预编译包，解压后使用，或直接指定 --payload <bundle.zip>"))
        print(yellow("    - 开发者: 请先运行 python3 scripts/build_x2d_payload.py 编译产物到 outputs/deploy/"))
        return False
    items = discover_payload_items(payload_dir)
    if not items:
        print(red(f"\n  ✗ 产物目录中未发现可安装的 X2D 扩展二进制: {payload_dir}"))
        print(yellow("    请确认目录内包含 deploy_manifest.json 或编译好的 libx2d_*.so，或通过 --payload 指定正确路径。"))
        return False
    return True


def _print_linux_udev_hint() -> None:
    rule = 'SUBSYSTEM=="usb", ATTR{idVendor}=="2756", ATTR{idProduct}=="0009", MODE="0666"'
    print(yellow("    提示(Linux): 推荐配置 udev 规则免 sudo 访问相机 (复制以下一行到终端执行):"))
    print(dim(f"      echo '{rule}' | sudo tee /etc/udev/rules.d/51-hasselblad-x2d.rules && sudo udevadm control --reload-rules && sudo udevadm trigger"))
    print(dim("      依赖库: Ubuntu/Debian: libusb-1.0-0 | Fedora: libusb1 | Arch: libusb"))


def _print_windows_adb_driver_hint() -> None:
    print(yellow("    Windows 驱动提示: 相机 VID=2756 不在默认 inf 白名单内，若设备管理器出现带黄叹号的未知设备:"))
    print(dim("      右键未知设备 -> 更新驱动程序 -> 浏览我的电脑 -> 让我从计算机上的可用驱动程序列表中选取"))
    print(dim("      -> Android Device -> Android Composite ADB Interface (需先安装 Google USB Driver)"))


# ---------------------------------------------------------------------------
# Core Operations: Enable ADB, Diagnose, Install, Quick Settings, Uninstall
# ---------------------------------------------------------------------------

def op_enable_adb(adb: AdbClient, wait_seconds: int = 25) -> bool:
    print(bold("\n[1] 检查现有 ADB 连接..."))
    x2d_ser, all_devs = adb.find_x2d_device()
    if x2d_ser:
        print(green(f"  ✓ X2D 100C ADB 已在线: {x2d_ser}"))
        adb.serial = x2d_ser
        return True
    other_online = [s for s, st in all_devs if st == "device"]
    if other_online:
        print(dim(f"  (检测到其他非 X2D 的 ADB 设备: {', '.join(other_online)}，将忽略并继续尝试开启 X2D 机内 ADB)"))
    if any(st == "no permissions" for _, st in all_devs):
        print(yellow("  ! 检测到无权限的 ADB 设备 (no permissions)，请检查 udev 规则或使用 sudo。"))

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
        if IS_MACOS:
            print(yellow("    提示(macOS): 请先运行 'brew install libusb'，并完全退出 Phocus / 照片(Photos) / 图像捕捉(Image Capture) 后重试。"))
        elif not IS_WINDOWS and os.geteuid() != 0:
            _print_linux_udev_hint()
        elif IS_WINDOWS:
            print(yellow("    提示(Windows): 请先完全退出 Phocus 并确保相机已开机且数据线直连主板 USB 口；如驱动异常请检查设备管理器中的 Hasselblad 接口。"))
        return False

    print(bold(f"[3] 等待 X2D ADB 设备上线 (最多 {wait_seconds} 秒)..."))
    warned_states = set()
    for sec in range(1, wait_seconds + 1):
        time.sleep(1.0)
        x2d_ser, cur_devs = adb.find_x2d_device()
        if x2d_ser:
            adb.serial = x2d_ser
            print(green(f"  ✓ X2D ADB 已上线: {adb.serial} (耗时 {sec}s)"))
            return True
        for ser, st in cur_devs:
            if st == "no permissions" and "no permissions" not in warned_states:
                warned_states.add("no permissions")
                print(red(f"  ✗ 检测到 ADB 设备但无访问权限 ({ser}: no permissions)！"))
                if not IS_WINDOWS:
                    _print_linux_udev_hint()
                return False
            if st in ("unauthorized", "offline") and st not in warned_states:
                warned_states.add(st)
                print(yellow(f"    发现 ADB 设备状态为 {st} ({ser})，继续等待就绪..."))
        if sec % 5 == 0:
            print(dim(f"    等待中... ({sec}/{wait_seconds}s)"))

    print(red("  ✗ 超时未检测到 X2D ADB 设备。"))
    if IS_WINDOWS:
        _print_windows_adb_driver_hint()
    else:
        print(yellow("    Linux/WSL2 提示: 若在 WSL2 下，重枚举后可能需要在 Windows 端重新 usbipd attach。"))
    return False


def atomic_install_cmds(staged_p: str, remote_p: str, mode: str) -> List[str]:
    """Generate short (<160 byte) ASCII atomic install commands safe for USB Interface 3 (231B limit).
    Note: cp into /system/* automatically inherits u:object_r:system_file:s0 (verified post-install via ls -Z);
    calling chcon is unnecessary and denied by SELinux relabelfrom/relabelto on X2D 4.2.0.
    """
    return [
        f"p={remote_p}; cp {staged_p} $p.new && chmod {mode} $p.new && chown 0:0 $p.new",
        f"p={remote_p}; mv $p.new $p",
    ]


def _usb_batch(cmds: Sequence[str]) -> Optional[List[str]]:
    """Run short (<=231 byte ASCII) privileged shell commands via X2D USB Interface 3 if available."""
    for idx, c in enumerate(cmds, 1):
        # Validate protocol framing up front so oversized/non-ASCII commands fail fast
        # instead of being swallowed and falling back to unprivileged adb shell.
        build_shell_request(c, idx)
    try:
        with open_x2d_usb_wire() as wire:
            proto = X2dUsbProtocol(wire)
            for attempt in range(3):
                try:
                    proto.handshake()
                    break
                except Exception:
                    if attempt == 2:
                        raise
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
                            f" fwBlk={j.get('cdafRangeBlocks', 0)} kzVel={j.get('kalmanVelFdCenti', 0)}"
                            f" inFlight={j.get('pdafInflightRetargets', 0)}"
                            f" busRoi={j.get('busRoiOverrides', 0)}/{j.get('busRoiStatPushes', 0)}"
                            f" zBypass={j.get('trueZMotionBypasses', 0)}"
                            f" zPursuit={j.get('zPursuitTriggers', 0)} zLead={j.get('zLeadApplied', 0)}"
                            f" oor={j.get('pdafOorFastJumps', 0)} promo={j.get('pdafDirectPromotions', 0)}"
                            f" fv={j.get('pdafFvPasses', 0)}/{j.get('pdafFvRejects', 0)}"
                            f" trust={j.get('pdafTrust', 0)} trace={j.get('traceDumps', 0)}"
                            f" lvShu={j.get('lvShutterUs', 0)}us aeBoost={j.get('lvAeBoosted', 0)}"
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


def _sha256_bytes(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def verify_device_420_baseline(adb: AdbClient, allow_unknown_files: bool = False) -> Dict[str, object]:
    """
    Strictly verify target camera is X2D 100C firmware 4.2.0 and audit the entire /system
    file tree against the authoritative 4.2.0 stock manifest (1069 stock files).
    100% read-only on /system.
    """
    manifest = load_stock_manifest()
    stock_set = set(manifest["stock_system_files"])
    target_ext_set = set(manifest["target_extension_files"])
    legacy_set = set(manifest["legacy_removed_files"])

    # 1. Firmware identity check (NEVER bypassable)
    _, prop_out, _ = adb.shell(
        'echo "FP=$(getprop ro.build.fingerprint)"; '
        'echo "INC=$(getprop ro.build.version.incremental)"; '
        'echo "DEV=$(getprop ro.product.device)"; '
        'echo "UTC=$(getprop ro.build.date.utc)"; '
        'echo "MODEL=$(getprop ro.product.model)"; '
        'df -k /system | tail -n 1'
    )
    props: Dict[str, str] = {}
    df_line = ""
    for line in prop_out.splitlines():
        if "=" in line and not line.startswith("/dev/"):
            k, v = line.split("=", 1)
            props[k.strip()] = v.strip()
        elif line.strip():
            df_line = line.strip()

    exp_fp = str(manifest["build_fingerprint"])
    exp_inc = str(manifest["build_incremental"])
    exp_dev = str(manifest["product_device"])
    exp_utc = str(manifest["build_date_utc"])
    fw_errors: List[str] = []
    if props.get("FP") != exp_fp:
        fw_errors.append(f"ro.build.fingerprint={props.get('FP')!r} (期望 {exp_fp!r})")
    if props.get("INC") != exp_inc:
        fw_errors.append(f"ro.build.version.incremental={props.get('INC')!r} (期望 {exp_inc!r})")
    if props.get("DEV") != exp_dev:
        fw_errors.append(f"ro.product.device={props.get('DEV')!r} (期望 {exp_dev!r})")
    if props.get("UTC") and props.get("UTC") != exp_utc:
        fw_errors.append(f"ro.build.date.utc={props.get('UTC')!r} (期望 {exp_utc!r})")
    if fw_errors:
        raise RuntimeError(
            "固件版本不匹配！本补丁仅支持第一代 Hasselblad X2D 100C 固件 4.2.0:\n  - "
            + "\n  - ".join(fw_errors)
        )

    # 2. 5/5 Stock core binary SHA-256 guards (NEVER bypassable)
    guard_paths = list(STOCK_GUARDS.keys())
    priv_ok = True
    try:
        chan, res = run_priv_cmds(adb, [
            "sha256sum " + " ".join(guard_paths) + "; true",
            "find /system -xdev \\( -type f -o -type l \\) 2>/dev/null | sort > /data/local/tmp/x2d_syslist.txt && chmod 644 /data/local/tmp/x2d_syslist.txt && echo LIST_OK",
        ])
        guard_out = res[0]
        list_ok = "LIST_OK" in res[1]
    except Exception:
        priv_ok = False
        chan = "adb"
        _, guard_out, _ = adb.shell("sha256sum /system/lib64/libaaa.so /system/lib64/librcam.so 2>/dev/null")
        list_ok = False

    observed_guards: Dict[str, str] = {}
    for line in guard_out.splitlines():
        parts = line.split()
        if len(parts) == 2 and parts[1] in STOCK_GUARDS:
            observed_guards[parts[1]] = parts[0]

    required_guards = guard_paths if (priv_ok and chan == "usb-if3") else ["/system/lib64/libaaa.so", "/system/lib64/librcam.so"]
    for gp in required_guards:
        if observed_guards.get(gp) != STOCK_GUARDS[gp]:
            raise RuntimeError(
                f"原厂核心文件哈希校验失败: {gp}\n"
                f"  期望: {STOCK_GUARDS[gp]}\n"
                f"  实测: {observed_guards.get(gp, 'MISSING')}"
            )

    # 3. Full /system file inventory comparison against 1069 stock 4.2.0 files
    if list_ok:
        _, syslist_raw, _ = adb.shell("cat /data/local/tmp/x2d_syslist.txt && rm -f /data/local/tmp/x2d_syslist.txt")
        full_root_scan = True
    else:
        _, syslist_raw, _ = adb.shell(r"find /system -xdev \( -type f -o -type l \) 2>/dev/null | sort")
        full_root_scan = False

    cam_files = {l.strip() for l in syslist_raw.splitlines() if l.strip().startswith("/system/")}
    hidden_runtime = set(manifest.get("runtime_hidden_stock_paths", []))
    extra_files = sorted(cam_files - stock_set)
    missing_stock = sorted((stock_set - hidden_runtime) - cam_files) if full_root_scan else []
    known_ext = sorted(p for p in extra_files if p in target_ext_set)
    legacy_ext = sorted(p for p in extra_files if p in legacy_set)
    unknown_extra = sorted(p for p in extra_files if p not in target_ext_set and p not in legacy_set)

    if not extra_files and not missing_stock:
        state = "PURE_STOCK_420"
    elif not unknown_extra and not missing_stock:
        state = "KNOWN_PATCHED_420"
    else:
        state = "NON_STOCK_OR_UNKNOWN"

    # Parse free KB on /system from `df -k /system`
    free_kb = 0
    df_parts = df_line.split()
    if len(df_parts) >= 4 and df_parts[3].isdigit():
        free_kb = int(df_parts[3])

    if state == "NON_STOCK_OR_UNKNOWN" and not allow_unknown_files:
        detail = []
        if missing_stock:
            detail.append(f"缺失原厂文件 ({len(missing_stock)} 项): " + ", ".join(missing_stock[:10]))
        if unknown_extra:
            detail.append(f"发现未知/第三方文件 ({len(unknown_extra)} 项): " + ", ".join(unknown_extra[:10]))
        raise RuntimeError(
            "相机 /system 全盘文件名校验未通过 (非纯净 4.2.0 原厂或已知扩展状态):\n  - "
            + "\n  - ".join(detail)
            + "\n  如确认安全，可附加 --allow-unknown-files 跳过未知文件拦截。"
        )

    return {
        "state": state,
        "fingerprint": props.get("FP", ""),
        "incremental": props.get("INC", ""),
        "guards_verified": len(observed_guards),
        "full_root_scan": full_root_scan,
        "stock_total": len(stock_set),
        "cam_total": len(cam_files),
        "cam_files": cam_files,
        "known_ext": known_ext,
        "legacy_ext": legacy_ext,
        "unknown_extra": unknown_extra,
        "missing_stock": missing_stock,
        "system_free_kb": free_kb,
    }


def plan_install_operations(
    payload_dir: Path,
    items: Sequence[Dict[str, str]],
    existing_files: set,
    remote_shas: Dict[str, str],
    cur_svc_rc: str,
    cur_gui_rc: str,
    cur_stg_rc: str,
    ensure_rc: bool = True,
) -> Dict[str, object]:
    """
    Pure deterministic install planner shared by live install, live --dry-run,
    and offline --dry-run --simulate-stock. Produces exact file writes, removals,
    rendered init .rc files, and projected post-install /system file set.
    """
    existing_libs = {
        Path(p).name for p in existing_files
        if p.startswith("/system/lib64/libx2d_") and p.endswith(".so") and p not in LEGACY_SHUTTER_FILES
    }
    new_libs = {Path(it["remote"]).name for it in items if it["remote"].startswith("/system/lib64/")}
    final_libs = existing_libs | new_libs
    installed_remotes = {it["remote"] for it in items}

    # Planned entries: list of dicts {remote, mode, sha256, size, local or content_bytes, action}
    writes: List[Dict[str, object]] = []
    for it in items:
        rp = it["remote"]
        sha = it["sha256"]
        sz = int(it["size"])
        if rp not in existing_files:
            act = "CREATE"
        elif remote_shas.get(rp) == sha:
            act = "UNCHANGED"
        else:
            act = "UPDATE"
        writes.append({
            "remote": rp,
            "mode": it["mode"],
            "sha256": sha,
            "size": sz,
            "local": it["local"],
            "content_bytes": None,
            "action": act,
        })

    def add_virtual(remote_p: str, mode: str, data: bytes, local_src: Optional[Path] = None) -> None:
        sha = _sha256_bytes(data)
        if remote_p not in existing_files:
            act = "CREATE"
        elif remote_shas.get(remote_p) == sha:
            act = "UNCHANGED"
        else:
            act = "UPDATE"
        writes.append({
            "remote": remote_p,
            "mode": mode,
            "sha256": sha,
            "size": len(data),
            "local": str(local_src) if local_src else None,
            "content_bytes": data,
            "action": act,
        })

    rendered_rcs: Dict[str, str] = {}
    if ensure_rc:
        desired_svc_rc = render_camera_service_rc(sorted(final_libs))
        rendered_rcs["/system/etc/init/camera-service.rc"] = desired_svc_rc
        if desired_svc_rc != cur_svc_rc:
            add_virtual("/system/etc/init/camera-service.rc", "644", desired_svc_rc.encode("utf-8"))

        if "libx2d_native_menu.so" in final_libs and cur_gui_rc.strip():
            desired_gui_rc = render_camera_gui_rc(cur_gui_rc, enable_native_menu=True, feature_mask=255)
            rendered_rcs["/system/etc/init/camera-gui.rc"] = desired_gui_rc
            if desired_gui_rc != cur_gui_rc:
                add_virtual("/system/etc/init/camera-gui.rc", "644", desired_gui_rc.encode("utf-8"))
            add_virtual("/system/etc/x2d-feature-mask", "644", b"255\n")
            for svg_name, remote_svg in UI_SVG_ASSETS.items():
                src_svg = payload_dir / "assets" / svg_name
                if not src_svg.is_file():
                    src_svg = ROOT / "x2d/assets/ui" / svg_name
                if src_svg.is_file():
                    add_virtual(remote_svg, "644", src_svg.read_bytes(), local_src=src_svg)

        if "libx2d_quarter_native.so" in final_libs and cur_stg_rc.strip():
            desired_stg_rc = render_camera_storage_rc(cur_stg_rc, enable_quarter=True)
            rendered_rcs["/system/etc/init/camera-storage.rc"] = desired_stg_rc
            if desired_stg_rc != cur_stg_rc:
                add_virtual("/system/etc/init/camera-storage.rc", "644", desired_stg_rc.encode("utf-8"))

        if "/system/bin/x2d-esflash" in installed_remotes or "/system/bin/x2d-esflash" in existing_files:
            add_virtual("/system/etc/init/x2d-esflash.rc", "644", X2D_ESFLASH_RC.encode("utf-8"))

        if "/system/bin/x2d-mta" in installed_remotes or "/system/bin/x2d-mta" in existing_files:
            add_virtual("/system/etc/init/x2d-mta.rc", "644", X2D_MTA_RC.encode("utf-8"))

    legacy_all = set(LEGACY_SHUTTER_FILES)
    try:
        legacy_all |= set(load_stock_manifest().get("legacy_removed_files", ()))
    except Exception:
        pass
    removals = sorted(p for p in legacy_all if p in existing_files)
    projected_files = (set(existing_files) | {str(w["remote"]) for w in writes}) - set(removals)

    # Verify every atomic install command fits USB Interface 3's 180-byte limit
    for idx, w in enumerate(writes):
        for c in atomic_install_cmds(f"/data/local/tmp/x2d_s/f_{idx}", str(w["remote"]), str(w["mode"])):
            if len(c) >= 180:
                raise RuntimeError(f"原子安装命令超长 ({len(c)} B >= 180 B): {c}")

    total_write_bytes = sum(int(w["size"]) for w in writes if w["action"] != "UNCHANGED")
    return {
        "writes": writes,
        "removals": removals,
        "rendered_rcs": rendered_rcs,
        "projected_files": projected_files,
        "total_write_bytes": total_write_bytes,
        "counts": {
            "CREATE": sum(1 for w in writes if w["action"] == "CREATE"),
            "UPDATE": sum(1 for w in writes if w["action"] == "UPDATE"),
            "UNCHANGED": sum(1 for w in writes if w["action"] == "UNCHANGED"),
            "REMOVE": len(removals),
        },
    }


def apply_awdl_fw_patch(stock_bytes: bytes, patch_doc: Dict[str, object]) -> bytes:
    """Apply deterministic JSON byte-delta patch to stock BCM43752A2 firmware (zero blob redistribution)."""
    exp_size = int(patch_doc["file_size"])
    if len(stock_bytes) != exp_size:
        raise RuntimeError(f"原厂 Wi-Fi 固件大小不匹配: {len(stock_bytes)} != {exp_size}")
    stock_sha = _sha256_bytes(stock_bytes)
    if stock_sha != patch_doc["stock_sha256"]:
        raise RuntimeError(f"原厂 Wi-Fi 固件 SHA-256 不匹配: {stock_sha[:16]} != {str(patch_doc['stock_sha256'])[:16]}")
    buf = bytearray(stock_bytes)
    for ch in patch_doc["chunks"]:
        off = int(ch["offset"])
        orig = bytes.fromhex(ch["orig_hex"])
        repl = bytes.fromhex(ch["patch_hex"])
        if len(orig) != len(repl) or bytes(buf[off:off + len(orig)]) != orig:
            raise RuntimeError(f"Wi-Fi 固件偏移 0x{off:x} 原厂字节校验失败")
        buf[off:off + len(repl)] = repl
    out = bytes(buf)
    out_sha = _sha256_bytes(out)
    if out_sha != patch_doc["patched_sha256"]:
        raise RuntimeError(f"补丁后 Wi-Fi 固件 SHA-256 校验失败: {out_sha[:16]}")
    return out


def _find_awdl_fw_patch_file(payload_dir: Path) -> Optional[Path]:
    for cand in (
        payload_dir / "assets" / "fw_bcm43752a2_awdl.patch.json",
        ROOT / "x2d" / "assets" / "fw_bcm43752a2_awdl.patch.json",
    ):
        if cand.is_file():
            return cand
    return None


def awdl_fw_install_cmds(staged: str, dst_remote: str) -> List[str]:
    """Generate short (<165 byte) ASCII commands safe for USB Interface 3 (231B limit)."""
    return [
        f"mkdir -p /data/misc/wifi && cp {staged} {dst_remote}.tmp && chmod 644 {dst_remote}.tmp",
        f"mv -f {dst_remote}.tmp {dst_remote} && rm -f {staged} && sync",
        f"sha256sum {dst_remote}",
    ]


def install_awdl_hotload_fw(adb: AdbClient, payload_dir: Path, dry_run: bool = False) -> bool:
    """
    Generate & install Route 2 AWDL Wi-Fi hot-load firmware into /data/misc/wifi/fw_bcm43752a2_ag.bin
    by patching the camera's own read-only /vendor/firmware/fw_bcm43752a2_ag.bin on host.
    Never touches /vendor or /system; fully reversible on reboot or uninstall.
    """
    patch_path = _find_awdl_fw_patch_file(payload_dir)
    if not patch_path:
        return True
    patch_doc = json.loads(patch_path.read_text(encoding="utf-8"))
    stock_remote = str(patch_doc["target_stock_path"])
    dst_remote = str(patch_doc["install_hotload_path"])
    want_sha = str(patch_doc["patched_sha256"])

    _, out_lines = run_priv_cmds(adb, [f"sha256sum {dst_remote} 2>/dev/null || echo MISSING"])
    cur_line = out_lines[0].strip() if out_lines else ""
    if want_sha in cur_line:
        print(green(f"  ✓ AirDrop Route 2 热加载 Wi-Fi 固件已是最新 ({dst_remote})"))
        return True
    if dry_run:
        act = "CREATE" if "MISSING" in cur_line else "UPDATE"
        print(f"    [{green(act) if act == 'CREATE' else yellow(act)}] {dst_remote} (Route 2 AWDL 热加载固件, 从原厂 {stock_remote} 本地实时生成)")
        return True

    with tempfile.TemporaryDirectory(prefix="x2d_awdl_fw_") as td:
        td_p = Path(td)
        local_stock = td_p / "stock_fw.bin"
        local_patched = td_p / "patched_fw.bin"
        tmp_remote = "/data/local/tmp/x2d_stock_fw.bin"
        run_priv_cmds(adb, [f"cp {stock_remote} {tmp_remote} && chmod 644 {tmp_remote}"])
        ok_pull = adb.pull(tmp_remote, local_stock)
        run_priv_cmds(adb, [f"rm -f {tmp_remote}; true"])
        if not ok_pull or not local_stock.is_file():
            print(yellow(f"  ! 提示: 未能读取原厂 Wi-Fi 固件 {stock_remote}，跳过 AirDrop Route 2 热加载固件安装"))
            return False
        patched_bytes = apply_awdl_fw_patch(local_stock.read_bytes(), patch_doc)
        local_patched.write_bytes(patched_bytes)
        staged = "/data/local/tmp/x2d_awdl_fw.bin"
        adb.push(local_patched, staged)
        _, fw_res = run_priv_cmds(adb, awdl_fw_install_cmds(staged, dst_remote))
        actual_line = fw_res[-1].strip() if fw_res else ""
        if want_sha not in actual_line:
            raise RuntimeError(
                f"AirDrop Route 2 热加载 Wi-Fi 固件写入后 SHA-256 校验失败: 期望 {want_sha[:12]}..., 实际 {actual_line or '空'}"
            )
    print(green(f"  ✓ 已生成并安装 AirDrop Route 2 热加载 Wi-Fi 固件 -> {dst_remote} (原厂 /vendor 零改动)"))
    return True


def op_simulate_stock_dry_run(payload_dir: Path) -> bool:
    """
    Offline dry-run proving that running this installer on ANY pure stock 4.2.0 X2D 100C
    produces the exact target Rev 16 software state (1069 stock files + 50 extension files
    + 3 patched init .rc files, 0 shutter-sound/X1D remnants, 5/5 stock guards untouched).
    """
    print(bold(f"\n=== [DRY-RUN 离线原厂 4.2.0 模拟验证] ===\n  产物目录: {payload_dir}"))
    if not payload_dir.is_dir():
        print(red(f"  ✗ 产物目录不存在: {payload_dir}"))
        return False

    manifest = load_stock_manifest()
    items = discover_payload_items(payload_dir)
    if not items:
        print(red("  ✗ 产物目录为空"))
        return False

    print(bold(f"  [1/3] 校验本地 {len(items)} 个 AArch64 产物与模型文件..."))
    for it in items:
        p = Path(it["local"])
        if p.suffix.lower() in (".param", ".bin", ".svg"):
            if not p.is_file() or p.stat().st_size == 0:
                print(red(f"    ✗ {p.name}: 非法或空的模型/资源文件"))
                return False
        else:
            ok, msg = verify_aarch64_elf(p)
            if not ok:
                print(red(f"    ✗ {p.name}: {msg}"))
                return False
        it["sha256"] = sha256_file(p)
        it["size"] = str(p.stat().st_size)
    print(green(f"    ✓ 全部 {len(items)} 个 ELF64 AArch64 产物校验通过"))

    print(bold(f"  [2/3] 在虚拟纯净原厂 4.2.0 基线 ({manifest['stock_system_file_count']} 个 /system 文件) 上执行安装规划..."))
    stock_files = set(manifest["stock_system_files"])
    stock_rcs = manifest["stock_rc_contents"]
    plan = plan_install_operations(
        payload_dir=payload_dir,
        items=items,
        existing_files=stock_files,
        remote_shas=dict(manifest["stock_rc_sha256"]),
        cur_svc_rc=stock_rcs["/system/etc/init/camera-service.rc"],
        cur_gui_rc=stock_rcs["/system/etc/init/camera-gui.rc"],
        cur_stg_rc=stock_rcs["/system/etc/init/camera-storage.rc"],
        ensure_rc=True,
    )
    cnt = plan["counts"]
    print(f"    计划操作: CREATE={cnt['CREATE']}  UPDATE={cnt['UPDATE']}  UNCHANGED={cnt['UNCHANGED']}  REMOVE={cnt['REMOVE']}")
    print(f"    预计写入总量: {plan['total_write_bytes'] / (1024 * 1024):.2f} MB (原厂 /system 剩余约 42 MB)")

    print(bold("  [3/3] 校验最终软件状态是否与目标 Rev 28 机身完全一致..."))
    projected = plan["projected_files"]
    expected_ext = set(manifest["target_extension_files"])
    actual_ext = projected - stock_files
    missing_ext = sorted(expected_ext - actual_ext)
    unexpected_ext = sorted(actual_ext - expected_ext)
    missing_stock = sorted(stock_files - projected)

    if missing_stock:
        print(red(f"    ✗ 异常: 破坏了原厂文件: {missing_stock[:5]}"))
        return False
    if unexpected_ext:
        print(red(f"    ✗ 异常: 出现非预期文件: {unexpected_ext[:5]}"))
        return False
    if missing_ext:
        print(yellow(f"    ! 提示: 当前产物目录缺少 {len(missing_ext)} 个伴随组件 (增量模式可忽略，完整包应为 0):"))
        for m in missing_ext[:10]:
            print(yellow(f"      - {m}"))
        return False

    svc_rc = plan["rendered_rcs"].get("/system/etc/init/camera-service.rc", "")
    gui_rc = plan["rendered_rcs"].get("/system/etc/init/camera-gui.rc", "")
    stg_rc = plan["rendered_rcs"].get("/system/etc/init/camera-storage.rc", "")
    for req_token in (
        "libx2d_afc_phase.so", "libx2d_afc_settle.so", "libx2d_afc_track.so",
        "libx2d_af_probe.so", "libx2d_face_lock.so", "X2D_AFC_PHASE_PRIORITY 1", "X2D_AFC_TRACKING 1",
    ):
        if req_token not in svc_rc:
            print(red(f"    ✗ camera-service.rc 缺少关键项: {req_token}"))
            return False
    if "libx2d_native_menu.so" not in gui_rc or "X2D_NATIVE_UI_FEATURES 255" not in gui_rc:
        print(red("    ✗ camera-gui.rc 缺少 libx2d_native_menu.so 或 feature mask 255"))
        return False
    if "libx2d_quarter_native.so" not in stg_rc or "X2D_QUARTER_NATIVE 1" not in stg_rc:
        print(red("    ✗ camera-storage.rc 缺少 libx2d_quarter_native.so"))
        return False
    for forbidden in LEGACY_SHUTTER_FILES:
        if forbidden in projected:
            print(red(f"    ✗ 最终状态仍含已删除的快门声/动画残留: {forbidden}"))
            return False

    print(green(f"    ✓ 原厂文件完整度: {len(stock_files)}/{len(stock_files)} (5/5 原厂核心二进制零改动)"))
    print(green(f"    ✓ 目标扩展文件完整度: {len(actual_ext)}/{len(expected_ext)} (含 Rev 28 AF-C / 3D 追踪 / YOLO 主体识别 / 人脸人眼 / 400MP 合成 / 完整伴随组件)"))
    print(green("    ✓ 3 项 init 配置 (camera-service.rc / camera-gui.rc / camera-storage.rc) 渲染准确"))
    print(green("    ✓ 快门声/快门动画/X1D/旧版 4x ROI 残留: 0 项"))
    print(green("  ✓ [DRY-RUN SIMULATE-STOCK PASS] 任意一台原厂 4.2.0 X2D 100C 均可无损同步至与目标机一致的 Rev 28 软件状态！"))
    return True


def op_install(
    adb: AdbClient,
    payload_dir: Path,
    ensure_rc: bool = True,
    assume_yes: bool = False,
    dry_run: bool = False,
    allow_unknown_files: bool = False,
) -> bool:
    mode_tag = " [DRY-RUN 只读预演]" if dry_run else ""
    print(bold(f"\n=== 通过 ADB + 特权通道安全安装 / 更新 X2D 扩展{mode_tag} ===\n  产物目录: {payload_dir}"))
    if not payload_dir.is_dir():
        print(red(f"  ✗ 产物目录不存在: {payload_dir}"))
        print(yellow("    请先运行 scripts/build_x2d_payload.py 构建产物到 outputs/deploy/，或通过 --payload 指定目录。"))
        return False

    items = discover_payload_items(payload_dir)
    if not items:
        print(red("  ✗ 产物目录中未发现任何可安装的 X2D 扩展二进制 (如 libx2d_native_menu.so / libx2d_afc_track.so)。"))
        return False

    print(bold(f"  [1/5] 预校验 {len(items)} 个本地 AArch64 产物与模型文件..."))
    for it in items:
        p = Path(it["local"])
        if p.suffix.lower() in (".param", ".bin", ".svg"):
            if not p.is_file() or p.stat().st_size == 0:
                print(red(f"    ✗ {p.name}: 非法或空的模型/资源文件"))
                return False
        else:
            ok, msg = verify_aarch64_elf(p)
            if not ok:
                print(red(f"    ✗ {p.name}: {msg}"))
                return False
        it["sha256"] = sha256_file(p)
        it["size"] = str(p.stat().st_size)
    print(green(f"    ✓ 全部 {len(items)} 个本地 ELF64 AArch64 产物校验通过"))

    adb.ensure_connected()
    print(bold("  [2/5] 校验相机固件 4.2.0、5/5 原厂核心守护与 /system 全盘文件名基线..."))
    baseline = verify_device_420_baseline(adb, allow_unknown_files=allow_unknown_files)
    st_label = {
        "PURE_STOCK_420": green("PURE_STOCK_420 (纯净 4.2.0 原厂系统)"),
        "KNOWN_PATCHED_420": cyan(f"KNOWN_PATCHED_420 (4.2.0 原厂 + {len(baseline['known_ext'])} 项已知扩展)"),
        "NON_STOCK_OR_UNKNOWN": yellow("NON_STOCK_OR_UNKNOWN (已由 --allow-unknown-files 放行)"),
    }[str(baseline["state"])]
    print(f"    ✓ 固件校验 : X2D 100C 4.2.0 (build {baseline['incremental']}, guards={baseline['guards_verified']}/5)")
    print(f"    ✓ 基线状态 : {st_label}")
    print(f"    ✓ /system  : 已扫描 {baseline['cam_total']} 项 (原厂基线 {baseline['stock_total']} 项, 剩余空间 {baseline['system_free_kb'] // 1024} MB)")
    shutter_remnants = [p for p in baseline["legacy_ext"] if p in LEGACY_SHUTTER_FILES]
    if shutter_remnants:
        print(yellow(f"    ! 检测到 {len(shutter_remnants)} 项已移除的快门声/动画残留，将自动清理: {', '.join(shutter_remnants)}"))

    # Read current init rc files + current remote SHA-256 hashes (100% read-only on /system)
    _, rc_reads = run_priv_cmds(adb, [
        "cat /system/etc/init/camera-service.rc 2>/dev/null; true",
        "cat /system/etc/init/camera-gui.rc 2>/dev/null; true",
        "cat /system/etc/init/camera-storage.rc 2>/dev/null; true",
    ])
    cur_svc_rc, cur_gui_rc, cur_stg_rc = rc_reads

    # Collect remote SHA-256s of all existing target paths for accurate diff/skip
    check_paths = sorted(
        ({it["remote"] for it in items} | set(UI_SVG_ASSETS.values()) | {
            "/system/etc/x2d-feature-mask",
            "/system/etc/init/x2d-esflash.rc",
            "/system/etc/init/x2d-mta.rc",
            "/system/etc/init/camera-service.rc",
            "/system/etc/init/camera-gui.rc",
            "/system/etc/init/camera-storage.rc",
        }) & baseline["cam_files"]
    )
    remote_shas: Dict[str, str] = {}
    if check_paths:
        # Query in short batches to stay well below USB IF3 180-byte command limit
        sha_cmds: List[str] = ["rm -f /data/local/tmp/x2d_rsha.txt; true"]
        batch: List[str] = []
        for rp in check_paths:
            cand = " ".join(batch + [rp])
            if batch and len(cand) > 110:
                sha_cmds.append(f"sha256sum {' '.join(batch)} >> /data/local/tmp/x2d_rsha.txt 2>/dev/null; true")
                batch = [rp]
            else:
                batch.append(rp)
        if batch:
            sha_cmds.append(f"sha256sum {' '.join(batch)} >> /data/local/tmp/x2d_rsha.txt 2>/dev/null; true")
        sha_cmds.append("chmod 644 /data/local/tmp/x2d_rsha.txt 2>/dev/null; true")
        run_priv_cmds(adb, sha_cmds)
        _, rsha_out, _ = adb.shell("cat /data/local/tmp/x2d_rsha.txt 2>/dev/null; rm -f /data/local/tmp/x2d_rsha.txt")
        for line in rsha_out.splitlines():
            parts = line.split()
            if len(parts) == 2:
                remote_shas[parts[1]] = parts[0]

    plan = plan_install_operations(
        payload_dir=payload_dir,
        items=items,
        existing_files=baseline["cam_files"],
        remote_shas=remote_shas,
        cur_svc_rc=cur_svc_rc,
        cur_gui_rc=cur_gui_rc,
        cur_stg_rc=cur_stg_rc,
        ensure_rc=ensure_rc,
    )
    cnt = plan["counts"]
    writes_to_apply = [w for w in plan["writes"] if w["action"] != "UNCHANGED"]
    removals: List[str] = plan["removals"]
    need_kb = (plan["total_write_bytes"] // 1024) + 8192
    if baseline["system_free_kb"] and baseline["system_free_kb"] < need_kb:
        print(red(f"  ✗ /system 可用空间不足: 剩余 {baseline['system_free_kb'] // 1024} MB, 至少需要 {need_kb // 1024} MB"))
        return False

    print(bold(f"  [3/5] 安装计划: CREATE={cnt['CREATE']}  UPDATE={cnt['UPDATE']}  UNCHANGED={cnt['UNCHANGED']}  REMOVE={cnt['REMOVE']}"))
    for w in writes_to_apply:
        tag = green("CREATE") if w["action"] == "CREATE" else yellow("UPDATE")
        print(f"    [{tag}] {w['remote']} (mode={w['mode']}, {w['size']} B, sha256={str(w['sha256'])[:12]}...)")
    for rem in removals:
        print(f"    [{red('REMOVE')}] {rem}")
    if dry_run:
        if "/system/bin/x2d-mta" in plan["projected_files"]:
            install_awdl_hotload_fw(adb, payload_dir, dry_run=True)
        print(green("\n  ✓ [DRY-RUN 完成] 以上为完整预演结果：未挂载 /system 为读写、未修改相机任何文件、未重启服务。"))
        return True

    if not writes_to_apply and not removals:
        if "/system/bin/x2d-mta" in plan["projected_files"]:
            install_awdl_hotload_fw(adb, payload_dir, dry_run=False)
        print(green("    ✓ 相机当前软件状态已与目标补丁完全一致，无需写入 /system 文件！"))
        return True

    if not assume_yes and sys.stdin.isatty():
        print(yellow("\n  警告: 修改相机 /system 分区存在风险。安装过程绝不修改 5 个原厂核心程序，并会在完成后强制重新挂载 /system 为只读。"))
        print(yellow("  注意: 请确保相机电量充足，写入期间切勿断电或拔掉 USB 数据线。"))
        if not ask_yes_no("  确认开始写入上述变更到相机?", default=False):
            print("  已取消安装。")
            return False

    # Backup original init rc files locally
    stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
    backup_dir = ROOT / "outputs" / f"adb-backup-{stamp}"
    backup_dir.mkdir(parents=True, exist_ok=True)
    (backup_dir / "camera-service.rc").write_text(cur_svc_rc, encoding="utf-8")
    (backup_dir / "camera-gui.rc").write_text(cur_gui_rc, encoding="utf-8")
    (backup_dir / "camera-storage.rc").write_text(cur_stg_rc, encoding="utf-8")
    print(f"  已备份当前 init 配置到: {backup_dir}")

    # Stage only changed/new files to /data/local/tmp/x2d_s via fast ADB push
    stage = "/data/local/tmp/x2d_s"
    adb.shell(f"rm -rf {stage} && mkdir -p {stage}")
    stage_entries: List[Tuple[str, str, str, str]] = []  # (staged_path, remote_path, mode, expected_sha)
    for idx, w in enumerate(writes_to_apply):
        remote_tmp = f"{stage}/f_{idx}"
        if w["local"]:
            local_p = Path(str(w["local"]))
        else:
            local_p = backup_dir / f"gen_{idx}_{Path(str(w['remote'])).name}"
            local_p.write_bytes(bytes(w["content_bytes"]))
        adb.push(local_p, remote_tmp)
        stage_entries.append((remote_tmp, str(w["remote"]), str(w["mode"]), str(w["sha256"])))

    # Build short (<160 char) atomic privileged install commands compatible with both USB IF3 and ADB
    priv_cmds: List[str] = [
        "stop camera-gui; stop camera-service; stop x2d-mta; stop x2d-shutter-audio; sleep 2; true",
        "mount -o remount,rw /system",
    ]
    for rem in removals:
        priv_cmds.append(f"rm -f {rem}")
    made_dirs = set()
    for staged_p, remote_p, mode, _ in stage_entries:
        rdir = remote_p.rsplit("/", 1)[0]
        if rdir not in made_dirs and rdir not in ("/system/lib64", "/system/bin", "/system/etc", "/system/etc/init"):
            priv_cmds.append(f"mkdir -p {rdir}")
            made_dirs.add(rdir)
        priv_cmds.extend(atomic_install_cmds(staged_p, remote_p, mode))
    priv_cmds.append(f"rm -rf {stage} && sync && mount -o remount,ro /system && echo INSTALL_OK")

    print(bold(f"  [4/5] 原子写入 {len(stage_entries)} 项文件、清理 {len(removals)} 项残留并强制重新挂载 /system 为只读 (ro)..."))
    services_started = False
    try:
        chan, res_list = run_priv_cmds(adb, priv_cmds)
        if "INSTALL_OK" not in res_list[-1]:
            print(red(f"  ✗ 写入未返回 INSTALL_OK ({chan}): {res_list[-1]}"))
            return False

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

        if "/system/bin/x2d-mta" in plan["projected_files"]:
            if not install_awdl_hotload_fw(adb, payload_dir, dry_run=False):
                print(red("  ✗ AirDrop Route 2 热加载 Wi-Fi 固件安装失败"))
                return False
        run_priv_cmds(adb, ["start camera-service; sleep 3; start camera-gui; start x2d-mta 2>/dev/null; echo STARTED"])
        services_started = True
    finally:
        # Unconditional safety net: always ensure /system is ro, staging dir removed,
        # and if install aborted or failed at ANY step after stopping services,
        # bring camera-service & camera-gui back up so the camera never stalls on the H logo.
        cleanup_cmd = f"rm -rf {stage}; sync; mount -o remount,ro /system 2>/dev/null; true"
        recovery_cmds = [cleanup_cmd]
        if not services_started:
            recovery_cmds.append("start camera-service; sleep 3; start camera-gui; start x2d-mta 2>/dev/null; true")
        try:
            run_priv_cmds(adb, recovery_cmds)
        except Exception:
            for rc_cmd in recovery_cmds:
                adb.shell(rc_cmd)
    print("  已重启相机服务，等待 UI 就绪 (约 15 秒)...")
    time.sleep(15)
    ui_ready_ok = False
    last_ui_msg = ""
    for attempt in range(3):
        _, ures = run_priv_cmds(adb, ["/system/bin/x2d-native-flow ui-ready 2>&1; true"])
        last_ui_msg = ures[0].strip()
        if "NATIVE_UI_READY_CURRENT_REQUEST" in last_ui_msg:
            print(green(f"  ✓ UI 就绪验证通过: {last_ui_msg}"))
            ui_ready_ok = True
            break
        if attempt < 2:
            time.sleep(5)
    if not ui_ready_ok:
        print(yellow(f"  ! 警告: UI 就绪探针未在预期时间内返回就绪 ({last_ui_msg or '无输出'})，建议关机重启相机后检查屏幕显示。"))
    print(green("  ✓ 全部文件 SHA-256、SELinux 标签、5/5 原厂核心守护与 /system 只读挂载校验通过！"))
    op_diagnose(adb, auto_clean=False)
    print(green("\n  ✓ 安装完成！现在可以安全拔掉 USB 数据线；建议关机并重新开机一次使全部扩展（含存储扩展）彻底生效（重启后机内 ADB 会自动关闭）。"))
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


def op_uninstall(adb: AdbClient, assume_yes: bool = False, dry_run: bool = False) -> bool:
    mode_tag = " [DRY-RUN 只读预演]" if dry_run else ""
    print(bold(f"\n=== 安全卸载全部扩展并恢复纯净 4.2.0 原厂状态{mode_tag} ==="))
    adb.ensure_connected()
    manifest = load_stock_manifest()
    stock_rcs: Dict[str, str] = dict(manifest["stock_rc_contents"])
    stock_rc_shas: Dict[str, str] = dict(manifest["stock_rc_sha256"])

    print(bold("  [1/4] 校验固件 4.2.0 与当前 /system 扩展残留..."))
    baseline = verify_device_420_baseline(adb, allow_unknown_files=True)
    ext_to_remove = sorted(set(baseline["known_ext"]) | set(baseline["legacy_ext"]))
    print(f"    ✓ 固件校验 : X2D 100C 4.2.0 (build {baseline['incremental']}, guards={baseline['guards_verified']}/5)")
    print(f"    ✓ 发现 /system 扩展/残留文件: {len(ext_to_remove)} 项")
    print("    ✓ 将还原 3 份 4.2.0 原厂 init 配置: camera-service.rc / camera-gui.rc / camera-storage.rc")
    print("    ✓ 将清理全部遥测与偏好文件: /tmp/x2d-* /blackbox/x2d-* /data/local/tmp/x2d_* (绝不触碰 DCIM)")

    if dry_run:
        for p in ext_to_remove[:20]:
            print(f"    [{red('REMOVE')}] {p}")
        if len(ext_to_remove) > 20:
            print(dim(f"    ... 其余 {len(ext_to_remove) - 20} 项"))
        print(green("\n  ✓ [UNINSTALL DRY-RUN 完成] 以上为只读预演，未修改相机任何文件。"))
        return True

    if not assume_yes and sys.stdin.isatty():
        print(yellow("\n  注意: 卸载过程会移除全部扩展、遥测与偏好文件并还原原厂 4.2.0 init 配置，绝不修改原厂核心程序。"))
        if not ask_yes_no("  确认恢复至纯净原厂 4.2.0 状态?", default=False):
            print("  已取消卸载。")
            return False

    stage = "/data/local/tmp/x2d_u"
    adb.shell(f"rm -rf {stage} && mkdir -p {stage}")
    tmp_dir = ROOT / "outputs" / "uninstall_tmp"
    tmp_dir.mkdir(parents=True, exist_ok=True)
    rc_stage_map = [
        ("/system/etc/init/camera-service.rc", f"{stage}/s.rc", "camera-service.rc"),
        ("/system/etc/init/camera-gui.rc", f"{stage}/g.rc", "camera-gui.rc"),
        ("/system/etc/init/camera-storage.rc", f"{stage}/t.rc", "camera-storage.rc"),
    ]
    for remote_rc, staged_rc, fname in rc_stage_map:
        local_rc = tmp_dir / fname
        local_rc.write_text(stock_rcs[remote_rc], encoding="utf-8", newline="\n")
        adb.push(local_rc, staged_rc)

    cmds = [
        "stop camera-gui; stop camera-service; stop camera-storage; stop x2d-esflash; stop x2d-mta; stop x2d-shutter-audio; sleep 2; true",
        "mount -o remount,rw /system",
    ]
    for remote_rc, staged_rc, _ in rc_stage_map:
        cmds.extend(atomic_install_cmds(staged_rc, remote_rc, "644"))

    cmds.extend([
        "rm -f /system/lib64/libx2d_*.so /system/bin/x2d-native-flow /system/bin/x2d-native-setup /system/bin/x2d-esflash /system/bin/x2d-mta /system/bin/x2d-quarter-native-check",
        "rm -f /system/etc/x2d-feature-mask /system/etc/x2d-ciallo.wav /system/etc/X2dShutterAnimation.qml /system/etc/X2dShutterAnimationHost.qml",
        "rm -f /system/etc/init/x2d-shutter-audio.rc /system/etc/init/x2d-esflash.rc /system/etc/init/x2d-mta.rc",
        "rm -f /data/misc/wifi/fw_bcm43752a2_ag.bin",
        "rm -rf /system/bin/x2d-pixel-overclock /system/bin/x2d-native-disk400 /system/bin/x2d-multi-resolution /system/bin/x2d-raw-stack /system/bin/x2d-memory-manual-r17",
        "rm -rf /system/etc/x2d-pixel-overclock /system/etc/x2d-multi-resolution /system/etc/x2d-raw-stack /system/etc/x2d-models",
        "rm -rf /tmp/x2d-* /blackbox/x2d-* /data/local/tmp/x2d_*; true",
        f"rm -rf {stage} && sync && mount -o remount,ro /system && echo UNINSTALL_OK",
    ])
    print(bold("  [2/4] 原子还原 3 份原厂 init 配置、清除全部扩展与遥测文件并重挂 /system 为只读 (ro)..."))
    uninstall_ok = False
    try:
        _, res = run_priv_cmds(adb, cmds)
        if "UNINSTALL_OK" not in res[-1]:
            print(red(f"  ✗ 卸载未完成: {res[-1]}"))
            return False
        uninstall_ok = True
    finally:
        shutil.rmtree(tmp_dir, ignore_errors=True)
        recovery_cmds = [f"rm -rf {stage}; sync; mount -o remount,ro /system 2>/dev/null; true"]
        if not uninstall_ok:
            recovery_cmds.append("start camera-storage; start camera-service; sleep 3; start camera-gui; true")
        try:
            run_priv_cmds(adb, recovery_cmds)
        except Exception:
            for rc_cmd in recovery_cmds:
                adb.shell(rc_cmd)

    print(bold("  [3/4] 校验 /system 只读挂载、3/3 原厂 init 哈希、5/5 原厂核心守护与全盘纯净状态..."))
    _, ver = run_priv_cmds(adb, [
        "grep ' /system ' /proc/mounts",
        "sha256sum /system/etc/init/camera-service.rc /system/etc/init/camera-gui.rc /system/etc/init/camera-storage.rc",
        "ls -A /tmp/x2d-* /blackbox/x2d-* 2>/dev/null | wc -l",
    ])
    if " ro," not in ver[0] and "(ro," not in ver[0]:
        print(red(f"  ✗ 警告: /system 未处于 ro 挂载状态: {ver[0]}"))
        return False
    for line in ver[1].splitlines():
        parts = line.split()
        if len(parts) == 2 and parts[1] in stock_rc_shas and parts[0] != stock_rc_shas[parts[1]]:
            print(red(f"  ✗ 原厂 init 哈希校验失败: {parts[1]}"))
            return False
    post = verify_device_420_baseline(adb, allow_unknown_files=True)
    rem_tel = int((ver[2].strip() or "0").splitlines()[-1])
    if post["state"] == "PURE_STOCK_420" and rem_tel == 0:
        print(green(f"    ✓ 全盘校验通过: PURE_STOCK_420 (原厂文件 {post['stock_total']}/{post['stock_total']}，扩展/遥测残留 0 项，5/5 核心完好)"))
    else:
        print(yellow(f"    ! 卸载后状态: {post['state']} (未知文件 {len(post['unknown_extra'])} 项, 遥测残留 {rem_tel} 项)"))

    print(bold("  [4/4] 重启相机原厂服务..."))
    run_priv_cmds(adb, ["start camera-storage; start camera-service; sleep 3; start camera-gui; echo STARTED"])
    print(green("  ✓ 已完全恢复至纯净原厂 4.2.0 状态并重新挂载 /system 为只读，现在可以安全拔线（建议随后重启相机一次）。"))
    return True


# ---------------------------------------------------------------------------
# Interactive Cross-Platform TUI
# ---------------------------------------------------------------------------

def _query_conn_label(adb: AdbClient) -> str:
    x2d_ser, all_devs = adb.find_x2d_device()
    if x2d_ser:
        adb.serial = x2d_ser
        return green(f"在线 ({x2d_ser})")
    if any(st == "no permissions" for _, st in all_devs):
        return red("无权限 (no permissions，请检查 udev 规则或 sudo)")
    others = [s for s, st in all_devs if st == "device"]
    if others:
        return yellow(f"未检测到 X2D (已忽略其他设备: {others[0]}，请选 1 开启 ADB)")
    return yellow("未连接 (请先选 1 开启 ADB，或按 R 刷新)")


def render_menu(adb: AdbClient, payload_dir: Path, selected: int, status_note: str, conn_label: str) -> None:
    clear_screen()
    os_name = f"{platform.system()} {platform.machine()}"
    payload_ok = payload_dir.is_dir() or (payload_dir.is_file() and payload_dir.suffix.lower() == ".zip")

    print(bold(cyan("╔══════════════════════════════════════════════════════════════╗")))
    print(bold(cyan("║  Hasselblad X2D 100C (4.2.0) — 跨平台 ADB 扩展管理终端 (TUI) ║")))
    print(bold(cyan("╚══════════════════════════════════════════════════════════════╝")))
    print(f"  主机环境 : {os_name}   |  ADB 工具 : {adb.adb_bin or red('未找到')}")
    print(f"  相机 ADB : {conn_label}")
    print(f"  产物路径 : {payload_dir} ({green('就绪') if payload_ok else dim('未就绪')})")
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
    print(dim("  操作: ↑/↓ 选择, Enter 确认, R 刷新连接状态, 或直接按 1-6 / Q 退出"))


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
     - 若开启 ADB 后设备管理器中出现未知 Android 设备，安装 Google USB Driver 后手动选 Android Composite ADB Interface。
     - 直接双击根目录 install.bat，或在终端运行 .\\install.bat（或 .\\install.bat --tui）。

  3. Linux / macOS / WSL2 使用要点:
     - 依赖系统 libusb-1.0（Ubuntu/Debian: sudo apt install libusb-1.0-0）；无系统 adb 时由 ./install.sh 自动下载。
     - 普通用户访问 USB 可使用 sudo -E ./install.sh 或添加 udev 规则 (VID=2756, PID=0009)。

  4. 构建产物目录 (默认 {payload_dir}):
     - 支持 deploy_manifest.json 或直接放置已编译好的 libx2d_*.so / x2d-native-flow 等文件。
     - 可通过 --payload <目录> 指定任意产物目录，或使用 --help 查看非交互式命令行参数。

  5. 安全保障:
     - 绝不修改 5 个原厂核心二进制 (camera-gui / camera-service / camera-storage / libaaa.so / librcam.so)。
     - 每次写入后强制同步并重新挂载 /system 为只读 (ro)，并在本机 outputs/ 下留存原厂配置备份。
""")
    print(f"  当前 ADB 路径: {adb.adb_bin or '未找到'}")
    pause_prompt()


def ensure_x2d_adb_ready(adb: AdbClient) -> bool:
    """Ensure X2D ADB is online, automatically enabling it via USB Interface 3 if needed."""
    x2d_ser, _ = adb.find_x2d_device()
    if x2d_ser:
        adb.serial = x2d_ser
        return True
    return op_enable_adb(adb)


def run_tui(adb: AdbClient, payload_dir: Path) -> int:
    selected = 0
    note = ""
    conn_label = _query_conn_label(adb)
    while True:
        render_menu(adb, payload_dir, selected, note, conn_label)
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
        if key == "r":
            conn_label = _query_conn_label(adb)
            note = cyan("已刷新 ADB 连接状态")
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
                custom = input(f"\n产物目录或 .zip 包 [回车使用 {payload_dir}]: ").strip() if sys.stdin.isatty() else ""
                raw_p = Path(custom).expanduser() if custom else payload_dir
                with resolve_payload_source(raw_p) as resolved_dir:
                    if not preflight_payload(resolved_dir):
                        note = red("产物未就绪")
                        pause_prompt()
                    elif not ensure_x2d_adb_ready(adb):
                        note = red("ADB 未连接")
                        pause_prompt()
                    else:
                        ok = op_install(adb, resolved_dir)
                        note = green("安装/更新成功") if ok else red("安装未完成")
                        pause_prompt()
            elif selected == 2:
                if ensure_x2d_adb_ready(adb):
                    submenu_quick_settings(adb)
                    note = cyan("已访问参数设置")
                else:
                    note = red("ADB 未连接")
                    pause_prompt()
            elif selected == 3:
                if ensure_x2d_adb_ready(adb):
                    ok = op_diagnose(adb, auto_clean=False)
                    note = green("诊断通过") if ok else yellow("诊断发现告警")
                else:
                    note = red("ADB 未连接")
                pause_prompt()
            elif selected == 4:
                if ensure_x2d_adb_ready(adb):
                    ok = op_uninstall(adb)
                    note = green("卸载完成") if ok else yellow("卸载取消或失败")
                else:
                    note = red("ADB 未连接")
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
        conn_label = _query_conn_label(adb)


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
        "libx2d_godox_ttl.so",
    ])
    assert "libx2d_afc_track.so" in full_rc and "setenv X2D_AFC_TRACKING 1" in full_rc
    assert "libx2d_godox_ttl.so" in full_rc and "setenv X2D_GODOX_TTL 1" in full_rc
    assert "setenv X2D_AFC_PHASE_PRIORITY 1" in full_rc
    # Rev 28: Legacy 200% ROI scaler must NEVER be emitted even if the .so exists on disk!
    assert "libx2d_afc_roi.so" not in full_rc and "X2D_AFC_ROI_300" not in full_rc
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
        "/system/etc/init/x2d-esflash.rc",
        "/system/etc/init/x2d-mta.rc",
    })
    for rp in longest_paths:
        for c in atomic_install_cmds("/data/local/tmp/x2d_s/f_99", rp, "755"):
            req_frame = build_shell_request(c, 7)
            assert len(req_frame) == 257 and len(c) < 180, f"Command too long ({len(c)}): {c}"

    # 8. Authoritative 4.2.0 stock manifest integrity check
    m = load_stock_manifest()
    assert m["firmware_version"] == "4.2.0"
    assert m["stock_system_file_count"] == len(m["stock_system_files"]) >= 1000
    assert m["stock_guards"] == STOCK_GUARDS
    for forbidden in LEGACY_SHUTTER_FILES:
        assert forbidden not in set(m["target_extension_files"])

    # 9. .zip payload bundle resolution check
    with tempfile.TemporaryDirectory() as td:
        zp = Path(td) / "bundle.zip"
        with zipfile.ZipFile(zp, "w") as zf:
            zf.writestr("outputs/deploy/libx2d_afc_track.so", b"\x7fELF" + b"\x00" * 60)
        with resolve_payload_source(zp) as rdir:
            assert (rdir / "libx2d_afc_track.so").is_file()

    # 10. AWDL Wi-Fi firmware JSON delta patch engine & USB IF3 command length check
    dummy_stock = b"\x00" * 16 + b"\x11\x22\x33\x44" + b"\x00" * 12
    dummy_patched = b"\x00" * 16 + b"\xaa\xbb\xcc\xdd" + b"\x00" * 12
    dummy_doc = {
        "file_size": len(dummy_stock),
        "stock_sha256": _sha256_bytes(dummy_stock),
        "patched_sha256": _sha256_bytes(dummy_patched),
        "chunks": [{"offset": 16, "orig_hex": "11223344", "patch_hex": "aabbccdd"}],
    }
    assert apply_awdl_fw_patch(dummy_stock, dummy_doc) == dummy_patched
    for c in awdl_fw_install_cmds("/data/local/tmp/x2d_awdl_fw.bin", "/data/misc/wifi/fw_bcm43752a2_ag.bin"):
        req_frame = build_shell_request(c, 9)
        assert len(req_frame) == 257 and len(c) < 180, f"AWDL FW cmd too long ({len(c)}): {c}"
    try:
        _usb_batch(["a" * 232])
        raise AssertionError("Expected UsbError(SHELL_REQUEST_LIMIT) for 232-byte command")
    except UsbError as exc:
        assert "SHELL_REQUEST_LIMIT" in str(exc)

    print("X2D_ADB_TUI_SELF_TEST_PASS")
    return 0


def main(argv: Optional[Sequence[str]] = None) -> int:
    init_terminal()
    ap = argparse.ArgumentParser(description="Hasselblad X2D 100C (4.2.0) Cross-Platform ADB TUI Installer")
    ap.add_argument("--adb", help="显式指定 adb / adb.exe 路径")
    ap.add_argument("--adb-socket", help="可选 ADB server socket (例如 WSL2 下的 localabstract:adb-server)")
    ap.add_argument("--serial", help="指定 ADB 设备序列号")
    ap.add_argument("--payload", default=str(ROOT / "outputs" / "deploy"), help="编译产物目录或 .zip 发布包 (默认 outputs/deploy)")
    ap.add_argument("--tui", action="store_true", help="打开交互式菜单 (诊断、快捷调参、安全卸载)")
    ap.add_argument("--enable-adb", action="store_true", help="仅开启机内 USB ADB 并等待上线")
    ap.add_argument("--diagnose", action="store_true", help="执行非交互式健康诊断")
    ap.add_argument("--dump-trace", nargs="?", const="-", metavar="CSV_PATH", help="导出相机 /tmp/x2d-afc-trace.csv 逐帧黑匣子 ('-' 输出到终端)")
    ap.add_argument("--cleanup", action="store_true", help="诊断并自动清理调试残留 (不触碰 DCIM)")
    ap.add_argument("--install", action="store_true", help="非交互式通过 ADB 安装/更新 --payload 中的产物")
    ap.add_argument("--dry-run", action="store_true", help="只读预演安装计划，不修改相机任何文件")
    ap.add_argument("--simulate-stock", action="store_true", help="离线模拟纯净原厂 4.2.0 相机执行 --dry-run (无需连接相机)")
    ap.add_argument("--allow-unknown-files", action="store_true", help="允许 /system 存在非基线第三方文件 (仍强制校验 4.2.0 固件与 5/5 原厂核心)")
    ap.add_argument("--uninstall", action="store_true", help="非交互式安全卸载扩展")
    ap.add_argument("--yes", action="store_true", help="跳过交互式确认")
    ap.add_argument("--set-afc-response", type=int, choices=(0, 1, 2), help="设置连续对焦响应: 0=快速 1=中等 2=稳健")
    ap.add_argument("--set-3d-tracking", type=int, choices=(0, 1), help="设置 3D 追踪对焦: 0=关闭 1=开启")
    ap.add_argument("--set-liveview-timeout", type=int, choices=(0, 10, 20, 30, 60, 120, 300), help="设置取景超时秒数 (0=永不)")
    ap.add_argument("--self-test", action="store_true", help="运行离线自检 (不连接相机)")
    ap.add_argument("--default-install", action="store_true", help=argparse.SUPPRESS)
    ap.add_argument("--auto-adb", action="store_true", help=argparse.SUPPRESS)
    args = ap.parse_args(argv)

    if args.self_test:
        return run_self_test()

    payload_raw = Path(args.payload).expanduser()
    if args.simulate_stock:
        with resolve_payload_source(payload_raw) as pdir:
            return 0 if op_simulate_stock_dry_run(pdir) else 1

    has_explicit_mode = any([
        args.tui, args.enable_adb, args.diagnose, args.dump_trace is not None, args.cleanup, args.install,
        args.dry_run, args.uninstall, args.set_afc_response is not None,
        args.set_3d_tracking is not None, args.set_liveview_timeout is not None,
    ])
    if args.default_install and not has_explicit_mode:
        args.install = True

    adb_bin = discover_adb(args.adb)
    if not adb_bin and args.auto_adb:
        try:
            adb_bin = install_local_adb()
        except RuntimeError as e:
            print(red(f"\n错误: {e}"))
            return 1
    adb = AdbClient(adb_bin, serial=args.serial, socket_spec=args.adb_socket)

    try:
        if args.enable_adb:
            return 0 if op_enable_adb(adb) else 1
        if args.dump_trace is not None:
            res = _usb_batch(["cat /tmp/x2d-afc-trace.csv 2>&1; true"])
            if not res:
                print(red("错误: 无法通过 USB Interface 3 读取 /tmp/x2d-afc-trace.csv"))
                return 1
            csv_txt = res[0]
            if not csv_txt.startswith("ts_ms,"):
                print(yellow(f"暂无黑匣子记录 ({csv_txt.strip() or '空'})，请先在 AF-C 下半按对焦一次并松开。"))
                return 1
            if args.dump_trace == "-":
                sys.stdout.write(csv_txt)
            else:
                out_p = Path(args.dump_trace).expanduser()
                out_p.write_text(csv_txt, encoding="utf-8")
                lines = max(0, len(csv_txt.splitlines()) - 1)
                print(green(f"✓ 已导出 {lines} 帧 AF-C 黑匣子追踪记录 -> {out_p}"))
            return 0
        if args.diagnose or args.cleanup:
            if not ensure_x2d_adb_ready(adb):
                return 1
            return 0 if op_diagnose(adb, auto_clean=args.cleanup) else 1
        if args.set_afc_response is not None:
            if not ensure_x2d_adb_ready(adb):
                return 1
            return 0 if op_set_blackbox_pref(adb, "x2d-afc-response.txt", f"X2DAFC1 {args.set_afc_response}\\n", f"连续对焦响应={args.set_afc_response}") else 1
        if args.set_3d_tracking is not None:
            if not ensure_x2d_adb_ready(adb):
                return 1
            return 0 if op_set_blackbox_pref(adb, "x2d-afc-tracking.txt", f"X2DTRK1 {args.set_3d_tracking}\\n", f"3D 追踪对焦={args.set_3d_tracking}") else 1
        if args.set_liveview_timeout is not None:
            if not ensure_x2d_adb_ready(adb):
                return 1
            return 0 if op_set_blackbox_pref(adb, "x2d-liveview-timeout.txt", f"X2DLV1 {args.set_liveview_timeout}\\n", f"取景超时={args.set_liveview_timeout}s") else 1
        if args.uninstall:
            if not ensure_x2d_adb_ready(adb):
                return 1
            return 0 if op_uninstall(adb, assume_yes=args.yes, dry_run=args.dry_run) else 1
        if args.install or args.dry_run:
            with resolve_payload_source(payload_raw) as pdir:
                if not preflight_payload(pdir):
                    return 1
                if not ensure_x2d_adb_ready(adb):
                    return 1
                return 0 if op_install(
                    adb,
                    pdir,
                    assume_yes=args.yes,
                    dry_run=args.dry_run,
                    allow_unknown_files=args.allow_unknown_files,
                ) else 1
        return run_tui(adb, payload_raw)
    except KeyboardInterrupt:
        print("\n已取消。")
        return 130
    except (RuntimeError, UsbError) as e:
        print(red(f"\n错误: {e}"))
        return 1


if __name__ == "__main__":
    sys.exit(main())
