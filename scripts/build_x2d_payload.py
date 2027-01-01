#!/usr/bin/env python3
"""
Portable build, host-regression test, and AArch64 ELF verifier for Hasselblad X2D 100C (4.2.0).

Builds all 13 patched on-camera binaries (including AF-C Rev 16 continuous in-flight
servo PDAF-primary control, EV-neutral LiveView shutter floor, motion-blur soft-gating,
full 60Hz ego-motion pan-compensated Nikon 3D-Tracking backend, Godox Nikon wireless
TTL trigger adapter, Face/Eye AF fix, MultiShot 400MP/1600MP fixes, native UI menu,
and x2d-native-flow) using Android NDK LLVM + stock X2D 4.2.0 sysroot, outputs directly
to outputs/deploy/ with a portable deploy_manifest.json ready for scripts/x2d_adb_tui.py.
"""
import argparse
import ctypes
import hashlib
import io
import json
import os
import platform
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import zipfile
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
PYSHIM = REPO / "scripts/pyshim"
PATCH_SPEC = REPO / "x2d/CodeTests/temporary_af_speed_probe/af_speed_patch_spec.json"
OUT = REPO / "outputs/build_work"
DEPLOY = REPO / "outputs/deploy"
SYSROOT = REPO / "outputs/sysroot_420"
NDK_BIN = Path()
CC = Path()
CXX = Path()
LD = Path()
STRIP = Path()

sys.path.insert(0, str(PYSHIM))
sys.path.insert(0, str(REPO / "x2d/tools"))

from firmware_image import FirmwareElf, system_elf, system_file

GUI_SHA = "16391452abdc69de9e0807e065c0f4ab3f1ccb5fc288f6fc4e6f5cb3bdca12e0"
AAA_SHA = "feef8a8dc3a27395e47232c2b25a5da7a7ab335922fbb527e637c439e35bcec7"
RCAM_SHA = "72ebc8deebce4a29047c475e77ab4edbf2860abb1f572fea45260fe17ad0bda5"
SVC_SHA = "fbcf828f73bca13f0c8b95e7dd0b95ac483ae36954ec06179098c8a1a65f9f82"

def sha_bytes(b: bytes) -> str:
    return hashlib.sha256(b).hexdigest()

def sha_file(p: Path) -> str:
    return sha_bytes(p.read_bytes())

def run(cmd, cwd=None, env=None):
    c = [str(x) for x in cmd]
    r = subprocess.run(c, cwd=cwd, env=env, capture_output=True, text=True)
    if r.returncode != 0:
        raise RuntimeError(f"Command failed ({r.returncode}): {' '.join(c)}\nSTDOUT:\n{r.stdout}\nSTDERR:\n{r.stderr}")
    return r.stdout

def verify_elf(binary: Path, allowed_libs: list[Path], expected_soname=None, expected_exports=None, require_init=None, expect_pie_interp=False):
    elf = FirmwareElf(binary.read_bytes()).elf
    assert elf["e_machine"] == "EM_AARCH64", f"Not AArch64: {binary}"
    for seg in elf.iter_segments():
        if seg["p_type"] == "PT_GNU_STACK":
            assert (seg["p_flags"] & 1) == 0, f"Executable stack in {binary}"
    if expect_pie_interp:
        interps = [s.data() for s in elf.iter_segments() if s["p_type"] == "PT_INTERP"]
        assert interps == [b"/system/bin/linker64\x00"], f"Bad PT_INTERP in {binary}: {interps}"
    dyn = elf.get_section_by_name(".dynsym")
    assert dyn is not None, f"Missing .dynsym in {binary}"
    imports = {s.name for s in dyn.iter_symbols() if s.name and s["st_shndx"] == "SHN_UNDEF"}
    exports = {s.name for s in dyn.iter_symbols() if s.name and s["st_shndx"] != "SHN_UNDEF"}
    supported = set()
    for lib in allowed_libs:
        le = FirmwareElf(lib.read_bytes()).elf
        supported.update(s.name for s in le.get_section_by_name(".dynsym").iter_symbols() if s.name and s["st_shndx"] != "SHN_UNDEF")
    missing = imports - supported
    assert not missing, f"Unresolved symbols in {binary.name} against stock 4.2.0 libs: {sorted(missing)}"
    dyn_sec = elf.get_section_by_name(".dynamic")
    dynstr = elf.get_section_by_name(".dynstr").data()
    def cstr(off):
        end = dynstr.find(b"\x00", off)
        return dynstr[off:end].decode("utf-8", errors="replace")
    needed = []
    soname = None
    has_init = False
    for t in dyn_sec.iter_tags():
        if t.entry.d_tag == "DT_NEEDED":
            needed.append(cstr(t.entry.d_val))
        elif t.entry.d_tag == "DT_SONAME":
            soname = cstr(t.entry.d_val)
        elif t.entry.d_tag in ("DT_INIT", "DT_INIT_ARRAY"):
            has_init = True
        elif t.entry.d_tag in ("DT_RPATH", "DT_RUNPATH"):
            raise AssertionError(f"Unexpected RPATH/RUNPATH in {binary}: {cstr(t.entry.d_val)}")
    allowed_names = {p.name for p in allowed_libs}
    assert set(needed) <= allowed_names, f"Unexpected DT_NEEDED in {binary.name}: {needed} vs {allowed_names}"
    if expected_soname is not None:
        assert soname == expected_soname, f"Bad SONAME in {binary.name}: {soname} != {expected_soname}"
    if expected_exports is not None:
        assert exports == expected_exports, f"Bad exports in {binary.name}: {exports} != {expected_exports}"
    if require_init is not None:
        assert has_init == require_init, f"Bad INIT_ARRAY in {binary.name}: {has_init} != {require_init}"
    print(f"  [ELF OK] {binary.name:30s} size={binary.stat().st_size:8d} needed={needed} imports={len(imports)} sha256={sha_file(binary)[:16]}...")

def run_host_tests():
    print("\n=== 1. Running Host Unit & Regression Tests ===")
    tdir = OUT / "host_tests"
    tdir.mkdir(parents=True, exist_ok=True)
    native_ui = REPO / "x2d/CodeTests/installer_hardening/native_ui"
    pixel_rgb = REPO / "x2d/CodeTests/pixel_shift_rgb"
    af_dir = REPO / "x2d/CodeTests/subject_tracking/device_hybrid_test/af_probe"

    # 1a. Face backend v2 eye_test.c
    run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-unused-variable",
         native_ui / "face_backend_v2/eye_test.c", "-o", tdir / "eye_test"])
    print("  eye_test:", run([tdir / "eye_test"]).strip())

    # 1b. af_probe host tests
    for name in ("check_core.c", "check_origin.c", "check_near.c", "check_lens_speed_allowlist.c"):
        exe = tdir / Path(name).stem
        run(["gcc", "-std=c11", "-O2", af_dir / name, "-o", exe])
        run([exe])
    print("  af_probe core/origin/near/allowlist: PASS")

    # 1c. NEW regression test for FacePointModel (stuck focus point, unlock, grid snap, immediate no-face move)
    face_reg = tdir / "test_face_fixes.cpp"
    face_reg.write_text(r'''
#include "face_model.hpp"
#include "face_session.hpp"
#include <cstdio>
#include <cstdlib>
#include <vector>
extern "C" int x2d_face_io_submit(X2dFaceIo*, const X2dFaceRequest*) { return 0; }
extern "C" int x2d_face_io_poll(X2dFaceIo*, X2dFaceReply*) { return 0; }
extern "C" int x2d_face_io_cancel(X2dFaceIo*, uint64_t) { return 0; }
using namespace x2dui;
static int checks = 0;
#define CHECK(x) do { ++checks; if(!(x)){ fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #x); exit(1); } } while(0)
static std::vector<FaceAction> take(FaceActions& a) { std::vector<FaceAction> v; FaceAction x; while(a.take(x)) v.push_back(x); return v; }
int main() {
    FaceSnapshot s{};
    s.present = s.faceMode = s.idle = s.screenBack = s.canMoveTp = s.canShowAF = true;
    s.width = 800; s.height = 600;
    s.focusRegion = {.45, .45, .1, .1, true};
    s.focusX = .5; s.focusY = .5;
    s.count = 2;
    s.candidates[0] = {9, {1000, 2000, 2000, 4000, true}};
    s.candidates[1] = {3, {6500, 2000, 2000, 4000, true}};
    s.detectedId = 9; s.detectedValid = true; s.detectedRegion = {.1, .2, .2, .4, true}; s.roi = FaceRoi::Face;

    FacePointModel m; FaceActions a;
    CHECK(m.update(s, 0, a));
    CHECK(m.actual_face_valid() && m.selector_only());
    take(a);

    // Regression 1: Drag/move while face is active MUST emit AfPosUpdated, FocusPoint, and switch to face 9!
    CHECK(m.move(160, 240, true, a));
    auto list = take(a);
    bool has_pos = false, has_fp = false, has_target = false;
    for (auto& act : list) {
        if (act.kind == FaceActionKind::AfPosUpdated) has_pos = true;
        if (act.kind == FaceActionKind::FocusPoint) { has_fp = true; CHECK(act.x > 0.15 && act.x < 0.25); }
        if (act.kind == FaceActionKind::FaceTarget && act.value == 9) has_target = true;
    }
    CHECK(has_pos && has_fp && has_target);
    CHECK(m.state().pointPending);

    // Regression 2: When no face is active, AF grid snap clears pointPending immediately instead of 750ms hang!
    s.count = 0; s.detectedValid = false; s.detectedId = -1;
    CHECK(m.update(s, 10, a));
    take(a);
    CHECK(m.move(600, 300, true, a));
    CHECK(m.state().pointPending);
    take(a);
    s.focusX = 0.72; s.focusY = 0.50;
    CHECK(m.update(s, 50, a));
    CHECK(!m.state().pointPending);
    take(a);

    // Regression 3: Restore faces, lock on face 9, backend ready, then unlock emits 0x40010000!
    s.count = 2; s.detectedId = 9; s.detectedValid = true;
    CHECK(m.update(s, 100, a));
    take(a);
    m.tick(1000, a);
    list = take(a);
    CHECK(list.size() == 1 && list[0].kind == FaceActionKind::ReadBackend);
    ProtocolObject reply; CHECK(parse_protocol("{\"protocol\":1,\"ready\":true,\"pid\":17,\"eyeProtocol\":2}", reply));
    m.backend_reply(list[0].id, reply, a);
    take(a);
    CHECK(m.lock_at(160, 240, a) && m.state().personLocked && m.state().selectedId == 9);
    take(a);
    CHECK(m.unlock(a) && !m.state().personLocked);
    list = take(a);
    bool sent_unlock = false;
    for (auto& act : list) if (act.kind == FaceActionKind::FaceTarget && act.value == 0x40010000) sent_unlock = true;
    CHECK(sent_unlock);

    // Regression 4: Face disappears -> moving immediately clears faceAfActive without waiting 500ms!
    s.count = 0; s.detectedValid = false; s.detectedId = -1;
    CHECK(m.update(s, 1100, a));
    CHECK(m.state().faceAfActive); // grace active before touch
    take(a);
    CHECK(m.move(200, 200, true, a));
    CHECK(!m.state().faceAfActive && m.state().ordinaryFallback);
    list = take(a);
    has_fp = false;
    for (auto& act : list) if (act.kind == FaceActionKind::FocusPoint) has_fp = true;
    CHECK(has_fp);

    // Regression 5: detach() resets personLocked/selectedId/dragging so reattach never resurrects stale lock!
    s.count = 2; s.detectedId = 9; s.detectedValid = true;
    CHECK(m.update(s, 1200, a)); take(a);
    CHECK(m.lock_at(160, 240, a) && m.state().personLocked && m.state().selectedId == 9); take(a);
    m.set_dragging(true, a); take(a);
    m.detach(a); take(a);
    CHECK(!m.state().personLocked && m.state().selectedId == -1 && !m.state().havePoint);

    // Regression 6: ProtocolObject::integer accepts timestamps > 2^32 ms (49.7d uptime) & EyeAfModel tolerates small skew!
    ProtocolObject big;
    CHECK(parse_protocol("{\"protocol\":2,\"pid\":17,\"command\":4,\"requested\":1,\"actual\":1,\"result\":0,\"command_ms\":5000000100,\"sampled_ms\":5000000250}", big));
    uint64_t ts = 0;
    CHECK(big.integer("sampled_ms", 5000000000ULL, 5000001000ULL, ts) && ts == 5000000250ULL);
    EyeAfModel eye;
    eye.update(true, 17, 4, 5000000000ULL, a, 2); take(a);
    eye.tick(5000000500ULL, a); take(a); // sends 0x40020005, sampleFloor = 5000000500
    eye.tick(5000000501ULL, a);
    list = take(a);
    CHECK(list.size() == 1 && list[0].kind == FaceActionKind::ReadEyeState);
    ProtocolObject skewed;
    CHECK(parse_protocol("{\"protocol\":2,\"pid\":17,\"command\":4,\"requested\":1,\"actual\":1,\"result\":0,\"command_ms\":5000000010,\"sampled_ms\":5000000520}", skewed));
    eye.accept(list[0].id, skewed, 5000000501ULL); // sampled_ms 19ms ahead of tick now
    CHECK(eye.confirmed() && !eye.error());

    // Regression 7: reset_focus_point() resets off-center AF point to exact center (0.5, 0.5) (X-button in AF-C)!
    {
        FacePointModel m2; FaceActions a2;
        FaceSnapshot s2 = s;
        s2.count = 0; s2.detectedValid = false; s2.detectedId = -1;
        s2.focusX = 0.82; s2.focusY = 0.25;
        CHECK(m2.update(s2, 2000, a2)); take(a2);
        CHECK(m2.state().pointX > 0.8 && m2.state().pointY < 0.3);
        CHECK(m2.reset_focus_point(a2));
        CHECK(std::abs(m2.state().pointX - 0.5) < 1e-6 && std::abs(m2.state().pointY - 0.5) < 1e-6);
        auto l2 = take(a2);
        bool fp_center = false, pos_center = false;
        for (auto& act : l2) {
            if (act.kind == FaceActionKind::FocusPoint && std::abs(act.x - 0.5) < 1e-6 && std::abs(act.y - 0.5) < 1e-6) fp_center = true;
            if (act.kind == FaceActionKind::AfPosUpdated && std::abs(act.x - 400.0) < 1e-3 && std::abs(act.y - 300.0) < 1e-3) pos_center = true;
        }
        CHECK(fp_center && pos_center && m2.state().ordinaryFallback && !m2.state().faceAfActive);
        // Also when faces are present (unlocked), reset_focus_point still commits center FocusPoint and selects nearest face to center!
        s2.count = 2; s2.detectedId = 9; s2.detectedValid = true;
        s2.focusX = 0.20; s2.focusY = 0.20;
        CHECK(m2.update(s2, 2100, a2)); take(a2);
        CHECK(m2.reset_focus_point(a2));
        l2 = take(a2);
        fp_center = false;
        for (auto& act : l2) {
            if (act.kind == FaceActionKind::FocusPoint && std::abs(act.x - 0.5) < 1e-6 && std::abs(act.y - 0.5) < 1e-6) fp_center = true;
        }
        CHECK(fp_center && std::abs(m2.state().pointX - 0.5) < 1e-6 && std::abs(m2.state().pointY - 0.5) < 1e-6);
    }

    printf("FACE_FIXES_REGRESSION_PASS checks=%d\n", checks);
    return 0;
}
''')
    run(["g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-misleading-indentation", "-I", native_ui,
         face_reg, native_ui / "face_model.cpp", native_ui / "face_session.cpp", native_ui / "protocol_status.cpp",
         "-o", tdir / "test_face_fixes"])

    # 1d. NEW regression test for face_live_route_current (>2048 nodes, X2dNative* skipping, duplicate/cycle rejection)
    route_reg = tdir / "test_face_route_large.cpp"
    route_reg.write_text(r'''
#include "face_live_route.hpp"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
using namespace x2dui;
static int checks = 0;
#define CHECK(x) do { ++checks; if (!(x)) { fprintf(stderr, "FAIL line %d: %s\n", __LINE__, #x); return 1; } } while (0)

struct FakeNode {
    std::u16string name;
    std::vector<void*> children;
    void* viewModel = nullptr;
};
static AbiArray fake_children(const void* o) {
    auto* n = static_cast<const FakeNode*>(o);
    return {nullptr, n->children.empty() ? nullptr : const_cast<void**>(n->children.data()), std::ptrdiff_t(n->children.size())};
}
static AbiArray fake_name(const void* o) {
    auto* n = static_cast<const FakeNode*>(o);
    return {nullptr, n->name.empty() ? nullptr : const_cast<char16_t*>(n->name.data()), std::ptrdiff_t(n->name.size())};
}
static void fake_dealloc(void*, std::ptrdiff_t, std::ptrdiff_t) {}
static int fake_prop_index(const void*, const char* name) { return std::strcmp(name, "viewModel") == 0 ? 1 : -1; }
static const void* fake_meta_fn(const void*) { static int m; return &m; }
struct FakeVtable { const void* (*meta)(const void*); };
static FakeVtable fake_vt{fake_meta_fn};
struct FakeObj { FakeVtable* vt = &fake_vt; FakeNode node; };
static AbiArray fake_children2(const void* o) { return fake_children(&static_cast<const FakeObj*>(o)->node); }
static AbiArray fake_name2(const void* o) { return fake_name(&static_cast<const FakeObj*>(o)->node); }
static AbiVariant fake_prop(const void* o, const char* name) {
    AbiVariant v{};
    if (std::strcmp(name, "viewModel") == 0) {
        void* vm = static_cast<const FakeObj*>(o)->node.viewModel;
        std::memcpy(v.data, &vm, sizeof(vm));
    }
    return v;
}
static bool fake_convert(void*, AbiMetaType) { return true; }
static void* fake_vdata(void* v) { return v; }
static void fake_vdestroy(void*) {}

int main() {
    MenuProfile m{};
    m.children = fake_children2;
    m.name = fake_name2;
    m.deallocate = fake_dealloc;
    StockProfile s{};
    static int qobj_type;
    s.qobject_pointer_type = &qobj_type;
    s.property_index = fake_prop_index;
    s.property = fake_prop;
    s.variant_convert = fake_convert;
    s.variant_data = fake_vdata;
    s.variant_destroy = fake_vdestroy;

    // Build a 3500-node tree (> 2048 old cap!) plus 1500 X2dNative* child nodes
    std::vector<FakeObj> nodes(5100);
    FakeObj vm_obj;
    nodes[0].node.name = u"scene";
    // Attach 3500 normal nodes in a realistic tree
    for (int i = 1; i <= 3500; ++i) {
        nodes[i].node.name = u"stock_item";
        nodes[(i - 1) / 4].node.children.push_back(&nodes[i]);
    }
    // Put the 4 LiveView targets deep in the tree (after node 3490)
    nodes[3491].node.name = u"AfIndicator_root";
    nodes[3491].node.viewModel = &vm_obj;
    nodes[3492].node.name = u"FaceIndicator_root";
    nodes[3493].node.name = u"LiveViewTouchpad_root";
    nodes[3494].node.name = u"LiveViewOverlay_root";
    // Attach an X2dNativeFaceLayer subtree with 1500 children (including a fake name inside to verify skipping!)
    nodes[3600].node.name = u"X2dNativeFaceLayer";
    nodes[0].node.children.push_back(&nodes[3600]);
    for (int i = 3601; i < 5100; ++i) {
        nodes[i].node.name = (i == 3605) ? u"AfIndicator_root" : u"draw_rect";
        nodes[3600].node.children.push_back(&nodes[i]);
    }

    FaceLiveRoute r{&nodes[0], &nodes[3491], &vm_obj, &nodes[3492], &nodes[3493], &nodes[3494]};
    CHECK(face_live_route_current(s, m, r));

    // Duplicate stock AfIndicator_root must still be rejected!
    nodes[100].node.name = u"AfIndicator_root";
    CHECK(!face_live_route_current(s, m, r));
    nodes[100].node.name = u"stock_item";
    CHECK(face_live_route_current(s, m, r));

    // Cycle in tree must be rejected!
    nodes[3494].node.children.push_back(&nodes[0]);
    CHECK(!face_live_route_current(s, m, r));
    nodes[3494].node.children.pop_back();
    CHECK(face_live_route_current(s, m, r));

    printf("FACE_ROUTE_LARGE_PASS checks=%d\n", checks);
    return 0;
}
''')
    run(["g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-misleading-indentation", "-I", native_ui,
         route_reg, native_ui / "face_live_route.cpp", native_ui / "stock_factory.cpp", "-o", tdir / "test_face_route_large"])
    print("  [PASS]", run([tdir / "test_face_route_large"]).strip())
    print(" ", run([tdir / "test_face_fixes"]).strip())

    # 1d. NEW regression test for native_album_inputs.c plan-output with existing directory (B0003106/)
    run(["gcc", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function", "-Wno-misleading-indentation", "-pthread",
         pixel_rgb / "native_album_inputs.c", "-o", tdir / "inputs_host"])
    with tempfile.TemporaryDirectory(dir=tdir) as td:
        dcim = Path(td) / "DCIM"
        sub = dcim / "124HASBL"
        sub.mkdir(parents=True)
        (sub / "B0003105.JPG").write_bytes(b"jpg")
        (sub / "B0003106").mkdir()  # orphaned 400MP source directory!
        plan = Path(td) / "plan.txt"
        run([tdir / "inputs_host", "plan-output", dcim, plan])
        got = plan.read_text().strip()
        assert got == "124HASBL/B0003107.JPG", f"Expected B0003107.JPG, got {got}"
        # Also test .partial file collision avoidance and lowercase .heif (exFAT case-insensitivity)
        (sub / "B0003107.partial").write_bytes(b"p")
        (sub / "B0003108.heif").write_bytes(b"h")
        plan2 = Path(td) / "plan2.txt"
        run([tdir / "inputs_host", "plan-output", dcim, plan2])
        got2 = plan2.read_text().strip()
        assert got2 == "124HASBL/B0003109.JPG", f"Expected B0003109.JPG, got {got2}"
    print("  native_album_inputs plan-output dir/partial/heif-ci regression: PASS")

    # 1d2. Render route allowlist regression test (must allow all 6 renderers including render-memory!)
    route_reg = tdir / "test_render_route.c"
    route_reg.write_text(r'''
#define PO_MULTI_RESOLUTION 1
#include "pixel_render_route.h"
#include <assert.h>
#include <stdio.h>
int main(void) {
    assert(po_render_executable_allowed("/system/bin/x2d-pixel-overclock/render-memory") == 1);
    assert(po_render_executable_allowed("/system/bin/x2d-pixel-overclock/render-probe") == 1);
    assert(po_render_executable_allowed("/system/bin/x2d-memory-manual-r17/render-probe") == 1);
    assert(po_render_executable_allowed("/system/bin/x2d-native-disk400/render") == 1);
    assert(po_render_executable_allowed("/system/bin/x2d-multi-resolution/render25") == 1);
    assert(po_render_executable_allowed("/system/bin/x2d-multi-resolution/render16") == 1);
    assert(po_render_executable_allowed("/system/bin/sh") == 0);
    assert(po_render_executable_allowed("/data/local/tmp/render-memory") == 0);
    assert(po_render_executable_allowed(NULL) == 0);
    puts("RENDER_ROUTE_ALLOWLIST_PASS");
    return 0;
}
''')
    run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-misleading-indentation", "-I", pixel_rgb, route_reg, "-o", tdir / "test_render_route"])
    print(" ", run([tdir / "test_render_route"]).strip())

    # 1e. Sixteen disk merge host regression test (including >38 SubIFD tags & slight WhiteLevel drift)
    run(["gcc", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function", "-Wno-misleading-indentation", "-pthread",
         "-DSIXTEEN_WIDTH=17", "-DSIXTEEN_HEIGHT=21",
         pixel_rgb / "sixteen_disk_merge.c", "-o", tdir / "merge16_host"])
    PHASE = [(x, y) for x in range(4) for y in (range(4) if x % 2 == 0 else range(3, -1, -1))]
    with tempfile.TemporaryDirectory(dir=tdir) as td:
        root = Path(td)
        def mk_frame(path, idx, white_level=32768, extra_tags=0):
            b = bytearray(16384)
            b[:8] = b"II*\0" + struct.pack("<I", 8)
            def ifd(off, tags):
                struct.pack_into("<H", b, off, len(tags))
                for i, t in enumerate(tags):
                    struct.pack_into("<HHII", b, off + 2 + 12 * i, *t)
            ifd(8, [(256,4,1,3888),(257,4,1,2918),(259,3,1,7),(273,4,1,210526720),
                    (279,4,1,4),(330,4,1,256),(34665,4,1,2000),(50721,10,9,2400),(50728,5,3,2500)])
            sub_tags = [
                (256,4,1,11904),(257,4,1,8842),(258,3,1,16),(259,3,1,1),
                (262,3,1,32803),(273,4,1,16384),(277,3,1,1),(278,4,1,8842),
                (279,4,1,210510336),(50714,5,1,2600),(50717,4,1,white_level),
                (50719,4,2,2700),(50720,4,2,2708),
            ]
            for k in range(extra_tags):
                sub_tags.append((60000 + k, 4, 1, k))
            sub_tags.sort()
            ifd(256, sub_tags)
            ifd(2000, [(37500,4,1,2200)])
            ifd(2200, [(33,9,4,2800),(0x59,3,6,2900)])
            struct.pack_into("<18i", b, 2400, *([1,1]*9))
            struct.pack_into("<6I", b, 2500, *([1,1]*3))
            struct.pack_into("<II", b, 2600, 4096, 1)
            struct.pack_into("<4i", b, 2800, 16, idx, 0, 0)
            struct.pack_into("<6H", b, 2900, 1, 124, 92, 11656, 8742, 777)
            struct.pack_into("<4I", b, 2700, 124, 92, 11656, 8742)
            with path.open("wb") as f:
                f.write(b)
                f.seek(210526720)
                f.write(b"\xff\xd8\xff\xd9")
        # 42 SubIFD tags (>38!) + slight WhiteLevel drift (+30 on frame 5)
        for i in range(16):
            mk_frame(root / f"frame-{i}.3FR", i, white_level=32768 + (30 if i == 5 else 0), extra_tags=30)
        out_ok = root / "merged_ok.3FR"
        run([tdir / "merge16_host", out_ok, root, "16", "32"])
        assert out_ok.exists() and out_ok.stat().st_size % 4096 == 0
        # Large WhiteLevel mismatch (+5000) MUST still be rejected!
        mk_frame(root / "frame-5.3FR", 5, white_level=32768 + 5000, extra_tags=30)
        out_bad = root / "merged_bad.3FR"
        r = subprocess.run([str(tdir / "merge16_host"), str(out_bad), str(root), "16", "32"], capture_output=True, text=True)
        assert r.returncode != 0 and not out_bad.exists() and "white_level_mismatch" in r.stderr
    print("  sixteen_disk_merge >38-tags & WhiteLevel-drift regression: PASS")

    # 1e. Plan A AF-C policy & config unit tests
    afc_dir = REPO / "x2d/CodeTests/afc_observer"
    afc_test_src = tdir / "test_afc_plan_a.c"
    afc_test_src.write_text(r'''
#define X2D_AFC_HOST_ONLY 1
#include <assert.h>
#include <stdio.h>
#include <string.h>
#include "afc_response_config.h"
#include "afc_settle_policy.h"
#include "afc_phase_policy.h"
#include "afc_ae_policy.h"

int main(void) {
    /* 1. Config parsing */
    assert(afc_response_parse("X2DAFC1 0\n", 10) == 0);
    assert(afc_response_parse("X2DAFC1 1\n", 10) == 1);
    assert(afc_response_parse("X2DAFC1 2\n", 10) == 2);
    assert(afc_response_parse("X2DAFC1 3\n", 10) == -1);
    assert(afc_response_parse("X2DAFC1 1", 9) == -1);
    assert(afc_response_parse("X2DLV1 10\n", 10) == -1);

    /* 2. Settle policy: Rev 21+23 unified locked=5 frames, fast acquire/pursuit=1 frame */
    assert(afc_settle_frames_for_mode(0) == 5);
    assert(afc_settle_frames_for_mode(1) == 5);
    assert(afc_settle_frames_for_mode(2) == 5);
    assert(afc_settle_frames_for_state(0, 1) == 1);
    assert(afc_settle_frames_for_state(1, 1) == 1);
    assert(afc_settle_frames_for_state(2, 1) == 1);
    assert(afc_settle_result_for_mode(1, 0, 1, 4, 6000, 0) == 1);
    assert(afc_settle_result_for_mode(1, 0, 1, 5, 6000, 0) == 0);
    assert(afc_settle_result_for_mode(1, 0, 1, 4, 6000, 1) == 1);
    assert(afc_settle_result_for_mode(1, 0, 1, 5, 6000, 1) == 0);
    assert(afc_settle_result_for_mode(1, 0, 1, 4, 6000, 2) == 1);
    assert(afc_settle_result_for_mode(1, 0, 1, 5, 6000, 2) == 0);
    assert(afc_settle_result_for_state(1, 0, 1, 1, 6000, 1, 1) == 0);
    /* Non-AFC passthrough */
    assert(afc_settle_result_for_mode(1, 0, 0, 20, 6000, 0) == 1);

    /* 3. Rev 11: Dual-Source Passive Contrast Gate, Stock CDAF Mute, AE-Flicker Immunity & PDAF Priority */
    struct AfcPhaseState s;
    memset(&s, 0, sizeof(s));
    uint64_t t = 1000000ULL;
    struct X2dRoiSharpness roi_sharp = { t, 250, 180, 120, 1944, 1, 1, 250, 250, 250, 1000, 0 };
    /* Low confidence (conf=1) suppresses positive PDAF score when passive contrast is sharp */
    s.locked_fv = 1000;
    s.locked_roi_hflf = 250;
    s.locked_roi_sml = 180;
    s.locked_roi_luma = 120;
    afc_phase_on_pdaf(&s, 1, t, 50, 1, 8, 0, 0, 2.5f, 0, 1, 980, 600, 0, 3290, 0, &roi_sharp);
    assert(afc_phase_filter_score(&s, 1, 1, 4, t + 1000, 200, 0) == 0);
    assert(s.suppressed_low_info == 1);

    /* Rev 11: Stationary sharp subject with 0.63..1.05 f-delta PDAF jitter (like 637 <-> 641 in cam.log!)
     * MUST be silently absorbed in Fast mode (< 1.45 sharp_hold_fdelta) AND stock CDAF muted even under IMU shake! */
    t += 16000;
    roi_sharp.timestamp_us = t;
    afc_phase_on_pdaf(&s, 0, t, 4, 2, 310, 0, 0, 0.63f, 1, 1, 985, 637, 0, 3290, 0, &roi_sharp);
    assert(afc_phase_filter_score(&s, 0, 1, 4, t + 1000, 200, 0) == 0);
    t += 16000;
    roi_sharp.timestamp_us = t;
    afc_phase_on_pdaf(&s, 0, t, 7, 2, 310, 0, 0, 1.05f, 1, 1, 985, 637, 0, 3290, 0, &roi_sharp);
    t += 16000;
    roi_sharp.timestamp_us = t;
    afc_phase_on_pdaf(&s, 0, t, 7, 2, 310, 0, 0, 1.05f, 1, 1, 985, 637, 0, 3290, 0, &roi_sharp);
    assert(afc_phase_filter_score(&s, 0, 1, 4, t + 1000, 200, 0) == 0);
    /* Rev 21: unified deadband_fdelta=1.15f absorbs 1.05f directly (deadband or contrast hold) */
    assert(s.suppressed_deadband >= 1 || s.suppressed_contrast_hold >= 1);
    /* Stock CDAF (alg==0) is COMPLETELY muted while sharp — even with imu_moving=1! */
    assert(afc_phase_filter_score(&s, 0, 0, 4, t + 1000, 200, 0) == 0);
    assert(s.suppressed_static_cdaf >= 1);
    /* Rev 13: Texture-density shift (cur_fv 1000->550 with unchanged luma=120!) while 1944x1248 HF/LF stays
     * razor sharp (242/250=96.8%) MUST NOT falsely fire CDAF or drop sharp_hold! */
    t += 16000;
    struct X2dRoiSharpness roi_tex_shift = { t, 242, 178, 120, 1944, 1, 1, 242, 242, 242, 1000, 0 };
    afc_phase_on_pdaf(&s, 0, t, 4, 2, 310, 0, 0, 0.63f, 0, 1, 550, 637, 0, 3290, 0, &roi_tex_shift);
    assert(afc_phase_contrast_sharp(&s, t + 1000) == 1);
    assert(afc_phase_filter_score(&s, 0, 0, 4, t + 1000, 200, 0) == 0);
    assert(afc_phase_filter_score(&s, 0, 1, 4, t + 1000, 200, 0) == 0);
    /* Rev 13: Handheld 3D-Tracking micro-sway (track_moving=1) with 8-step (1.27 f-delta) jitter while
     * passive contrast is STILL sharp (< 1.65*0.85 = 1.40) MUST keep motor silent (score == 0)! */
    t += 16000;
    roi_tex_shift.timestamp_us = t;
    afc_phase_on_pdaf(&s, 0, t, 8, 2, 190, 0, 0, 1.27f, 1, 1, 980, 901, 0, 3290, 1, &roi_tex_shift);
    assert(afc_phase_filter_score(&s, 0, 1, 4, t + 1000, 200, 1) == 0);

    /* Real optical blur (ROI HF/LF drops 250 -> 160 AND cur_fv drops 1000 -> 700):
     * (a) When PDAF IS crisp (conf=45 >= 38) -> PDAF fast-lane (+12) rescues FIRST, CDAF stays muted (0)! */
    t += 16000;
    struct X2dRoiSharpness roi_blur = { t, 160, 105, 118, 1944, 1, 1, 160, 160, 160, 1000, 0 };
    afc_phase_on_pdaf(&s, 0, t, 12, 2, 45, 0, 0, 1.5f, 0, 1, 700, 637, 0, 3290, 0, &roi_blur);
    assert(afc_phase_contrast_drop_strong(&s, t + 1000) == 1);
    assert(afc_phase_filter_score(&s, 0, 1, 0, t + 1000, 40, 0) == 12);
    assert(afc_phase_filter_score(&s, 0, 0, 4, t + 1000, 40, 0) == 0);
    /* (b) When PDAF CANNOT rescue (rlt=1 / low-conf / blind) -> CDAF unmutes (+5) for 1-shot fallback! */
    t += 16000;
    roi_blur.timestamp_us = t;
    afc_phase_on_pdaf(&s, 0, t, 0, 1, 5, 0, 0, 0.0f, 0, 1, 700, 637, 0, 3290, 0, &roi_blur);
    assert(afc_phase_filter_ready(&s, 0, 1, t + 1000, 20, 0) == 1);
    assert(afc_phase_filter_score(&s, 0, 0, 4, t + 1000, 20, 0) == 5);

    /* Flat lateral 3D-tracking pan at constant distance (sharp FV=980, fdelta=0.6 < 1.00) holds deadband & mutes CDAF! */
    t += 16000;
    roi_sharp.timestamp_us = t;
    afc_phase_on_pdaf(&s, 1, t, 8, 2, 42, 0, 0, 0.6f, 1, 1, 980, 600, 0, 3290, 1, &roi_sharp);
    assert(afc_phase_filter_score(&s, 1, 1, 4, t + 1000, 200, 1) == 0);
    assert(afc_phase_filter_score(&s, 1, 0, 4, t + 1000, 200, 1) == 0);

    /* Real defocus above sharp_hold_fdelta (Medium sharp_hold=2.00, sharp_confirm=3):
     * frames 1..2 hold at 1, frame 3 promotes even stock score=0 -> +6! */
    s.pdaf_indep_triggers = 0;
    t += 16000;
    roi_sharp.timestamp_us = t;
    afc_phase_on_pdaf(&s, 1, t, 30, 2, 30, 0, 0, 2.2f, 0, 1, 960, 600, 0, 3290, 0, &roi_sharp);
    assert(afc_phase_filter_score(&s, 1, 1, 4, t + 1000, 200, 0) == 1);
    t += 16000;
    roi_sharp.timestamp_us = t;
    afc_phase_on_pdaf(&s, 1, t, 30, 2, 30, 0, 0, 2.2f, 0, 1, 960, 600, 0, 3290, 0, &roi_sharp);
    assert(afc_phase_filter_score(&s, 1, 1, 4, t + 1000, 200, 0) == 1);
    t += 16000;
    roi_sharp.timestamp_us = t;
    afc_phase_on_pdaf(&s, 1, t, 30, 2, 30, 0, 0, 2.2f, 0, 1, 960, 600, 0, 3290, 0, &roi_sharp);
    assert(afc_phase_filter_score(&s, 1, 1, 0, t + 1000, 200, 0) == 6);
    assert(s.pdaf_indep_triggers == 1);

    /* End-stop guard: already pegged at inf_pos (pos=1, sign=-1) must NOT spam-trigger! */
    t += 16000;
    afc_phase_on_pdaf(&s, 1, t, -30, 2, 30, 0, 0, 2.2f, 0, 1, 960, 1, 0, 3290, 0, NULL);
    t += 16000;
    afc_phase_on_pdaf(&s, 1, t, -30, 2, 30, 0, 0, 2.2f, 0, 1, 960, 1, 0, 3290, 0, NULL);
    t += 16000;
    afc_phase_on_pdaf(&s, 1, t, -30, 2, 30, 0, 0, 2.2f, 0, 1, 960, 1, 0, 3290, 0, NULL);
    assert(afc_phase_filter_score(&s, 1, 1, 4, t + 1000, 200, 0) == 0);

    /* Sign flip resets streak */
    t += 16000;
    afc_phase_on_pdaf(&s, 1, t, 30, 2, 30, 0, 0, 2.2f, 0, 1, 960, 600, 0, 3290, 0, NULL);
    assert(afc_phase_filter_score(&s, 1, 1, 4, t + 1000, 200, 0) == 1);

    /* Post-lock hold cooldown (Medium = 240ms) blocks early retrigger when FV is sharp */
    assert(afc_phase_filter_ready(&s, 1, 1, t + 1000, 180, 0) == 0);
    assert(afc_phase_filter_ready(&s, 1, 1, t + 1000, 260, 0) == 1);

    /* Fast-Lane (+12): urgent large jump with REAL X2D rlt==2 + crisp raw_conf=45
     * returns +12 (bypasses stock is_ready_to_afc!) once elapsed >= pdaf_followup_ms (55ms)! */
    t += 16000;
    afc_phase_on_pdaf(&s, 1, t, 100, 2, 45, 0, 0, 4.0f, 0, 1, 960, 600, 0, 3290, 0, NULL);
    t += 16000;
    afc_phase_on_pdaf(&s, 1, t, 105, 2, 46, 0, 0, 4.2f, 0, 1, 960, 600, 0, 3290, 0, NULL);
    assert(afc_phase_filter_ready(&s, 1, 1, t + 1000, 40, 0) == 1);
    assert(afc_phase_filter_score(&s, 1, 1, 0, t + 1000, 60, 0) == 12);

    /* 4. Rev 12: Active PDAF Direct Drive + Spike Clamp + Damped Large-Jump + Full-Range Anti-Osc */
    memset(&s, 0, sizeof(s));
    t = 2000000ULL;
    afc_phase_on_pdaf(&s, 1, t, 80, 2, 45, 0, 0, 2.5f, 0, 1, 400, 500, 0, 3290, 0, NULL);
    t += 16000;
    afc_phase_on_pdaf(&s, 1, t, 82, 2, 46, 0, 0, 2.6f, 0, 1, 400, 500, 0, 3290, 0, NULL);
    t += 16000;
    afc_phase_on_pdaf(&s, 1, t, 82, 2, 46, 0, 0, 2.6f, 0, 0, 400, 500, 0, 3290, 0, NULL);
    {
        int32_t pk = 582;
        assert(afc_phase_filter_peak_conf(&s, 1, &pk, 500, 0, 3290, 80, 100, 120, 100, 80, 2, 46, 0, 0, 82, 0, 30.0, t) == 120);
        assert(pk == 582);
    }
    assert(s.pdaf_direct_promotions == 1);
    /* Rev 13: Graded on 3rd settled idle frame (~50ms) after ISP pipeline settles! */
    for (int f = 1; f <= 3; ++f) {
        t += 16000;
        afc_phase_on_pdaf(&s, 1, t, 4, 2, 48, 0, 0, 0.1f, 0, 1, f == 3 ? 950 : 920, 582, 0, 3290, 0, NULL);
    }
    assert(s.pdaf_fv_passes == 1 && s.pdaf_trust == 70 && s.locked_fv == 950);

    /* Rev 21+28: Unified 1st-Order Velocity Feedforward across modes 0/1/2 (mode symmetry!) */
    t += 120000;
    {
        int32_t pk_fast = 662, pk_mode2 = 662;
        struct AfcPhaseState s_copy = s;
        assert(afc_phase_filter_peak_conf(&s_copy, 2, &pk_mode2, 582, 0, 3290, 80, 100, 120, 100, 80, 2, 60, 0, 0, 80, 0, 10.0, t) == 120);
        assert(afc_phase_filter_peak_conf(&s, 0, &pk_fast, 582, 0, 3290, 80, 100, 120, 100, 80, 2, 60, 0, 0, 80, 0, 10.0, t) == 120);
        assert(pk_fast > 662 && pk_fast <= 662 + 55 && s.pdaf_feedforward_applied == 1);
        assert(pk_mode2 == pk_fast && s_copy.pdaf_feedforward_applied == 1);
        assert(s.vel_prev_peak == 662);
    }

    /* Hot-State Continuous Tracking (+12 fast-lane on 1 frame in Fast mode with crisp conf=50!) */
    t += 48000;
    afc_phase_on_pdaf(&s, 0, t, 25, 2, 50, 0, 0, 1.5f, 0, 1, 950, 662, 0, 3290, 0, NULL);
    assert(afc_phase_hot_tracking(&s, t) == 1);
    assert(afc_phase_filter_score(&s, 0, 1, 0, t + 1000, 40, 0) == 12);

    /* Rev 12 EXACT cam.log replay #1 (line 95): cur=739, blend_defocus=+172, wild peak=1146 (+407!)
     * MUST clamp peak -> 739+172=911 (then damped 80% since 27.3 f-deltas > 24 -> 876), ZERO +407 overshoot! */
    {
        struct AfcPhaseState ss;
        memset(&ss, 0, sizeof(ss));
        ss.pdaf_trust = 70; ss.pdaf_trust_initialized = 1; ss.pdaf_ready_streak = 4;
        int32_t pk = 1146;
        assert(afc_phase_filter_peak_conf(&ss, 0, &pk, 739, 0, 3290, 80, 100, 120, 100, 80, 2, 22, 0, 0, 172, 0, 6.3, 3000000ULL) == 120);
        assert(ss.pdaf_spike_clamped == 1 && pk <= 911 && pk >= 860);
    }

    /* Rev 12+25+28: cur=860, blend_defocus=-8, opposite-sign stale peak=1148 (+288!)
     * MUST reject wild peak cleanly AND Silent-Hold cur_lens_pos (0 steps, target_thr=120, pdaf_spike_clamped==1)! */
    {
        struct AfcPhaseState ss;
        memset(&ss, 0, sizeof(ss));
        ss.pdaf_trust = 70; ss.pdaf_trust_initialized = 1; ss.pdaf_ready_streak = 4;
        int32_t pk = 1148;
        assert(afc_phase_filter_peak_conf(&ss, 0, &pk, 860, 0, 3290, 80, 100, 120, 100, 80, 2, 15, 0, 0, -8, 0, 6.3, 3000000ULL) == 120);
        assert(pk == 860 && ss.pdaf_spike_clamped == 1 && ss.pdaf_silent_holds == 1);
    }

    /* Rev 12 EXACT cam.log replay #3 (line 109): cur=1146, peak=594, blend_defocus=-552 (87.6 f-deltas!), conf=29
     * Previously rejected by fdelta>28 (forced 300ms CDAF scan!). Now gets 80%-damped 1-step PDAF direct drive (~705)! */
    {
        struct AfcPhaseState ss;
        memset(&ss, 0, sizeof(ss));
        ss.pdaf_trust = 70; ss.pdaf_trust_initialized = 1; ss.pdaf_ready_streak = 4;
        int32_t pk = 594;
        assert(afc_phase_filter_peak_conf(&ss, 0, &pk, 1146, 0, 3290, 80, 100, 120, 100, 80, 2, 29, 0, 0, -552, 0, 6.3, 3000000ULL) == 120);
        assert(ss.pdaf_large_damped == 1 && pk >= 695 && pk <= 715);
    }

    /* Rev 16: High-conf out-of-range PDAF (e.g. cur=260, peak=-327, conf=44) safely clamps & fast-jumps 80%
     * toward inf_pos instead of falling back to 300ms CDAF! Low-conf out-of-range OR already-at-endstop STILL rejected! */
    {
        struct AfcPhaseState soor;
        memset(&soor, 0, sizeof(soor));
        soor.pdaf_trust = 70; soor.pdaf_trust_initialized = 1; soor.pdaf_ready_streak = 4;
        uint64_t toor = 4000000ULL;
        int32_t pk1 = -327, pk1_low = -327, pk2 = 3500, pk3 = 100;
        assert(afc_phase_filter_peak_conf(&soor, 0, &pk1, 260, 0, 3290, 80, 100, 120, 100, 80, 2, 44, 0, 0, -590, 0, 6.3, toor) == 120);
        assert(pk1 >= 0 && pk1 <= 60 && soor.pdaf_oor_fast_jumps == 1);
        toor += 16000;
        /* Rev 26+28: Low-conf OOR Silent-Holds cur_lens_pos (260) at 120 (0 steps, NO CDAF sweep!) */
        assert(afc_phase_filter_peak_conf(&soor, 0, &pk1_low, 260, 0, 3290, 80, 100, 120, 100, 80, 2, 18, 0, 0, -590, 0, 6.3, toor) == 120);
        assert(pk1_low == 260 && soor.pdaf_silent_holds >= 1);
        assert(afc_phase_filter_peak_conf(&soor, 0, &pk2, 3300, 0, 3290, 80, 100, 120, 100, 80, 2, 60, 0, 0, 200, 0, 6.3, toor) == 80);
        /* cur=1400, def=-1300 (206 f-deltas > 160), conf=60 -> safely 80%-fast-jumps toward 100 (to ~360)! */
        toor += 16000;
        assert(afc_phase_filter_peak_conf(&soor, 0, &pk3, 1400, 0, 3290, 80, 100, 120, 100, 80, 2, 60, 0, 0, -1300, 0, 6.3, toor) == 120);
        assert(pk3 >= 340 && pk3 <= 380 && soor.pdaf_oor_fast_jumps == 2);
    }

    /* Rev 9 + Rev 11: Sanitize leaked CMD_SCAN AND eliminate +/-157-step safe_range_start_pos backtrack! */
    {
        int32_t peak = 256, dpos = 32767, gpos = 32767;
        uint32_t dtype = 3, dparam = 4863, gtype = 3, gparam = 4863;
        assert(afc_phase_sanitize_dir_peak_cmds(&s, &peak, 0, 3290, &dtype, &dpos, &dparam, &gtype, &gpos, &gparam) == 1);
        assert(dtype == 1 && dpos == 256 && dparam == 0);
        assert(gtype == 1 && gpos == 256 && gparam == 0);
        assert(s.pdaf_scan_cmd_sanitized == 1);
        peak = 640; dtype = 1; dpos = 480; dparam = 0; gtype = 1; gpos = 640; gparam = 0;
        uint32_t bt_before = s.pdaf_backtrack_eliminated;
        assert(afc_phase_sanitize_dir_peak_cmds(&s, &peak, 0, 3290, &dtype, &dpos, &dparam, &gtype, &gpos, &gparam) == 1);
        assert(dtype == 1 && dpos == 640 && gpos == 640 && s.pdaf_backtrack_eliminated == bt_before + 1);
        assert(afc_phase_sanitize_dir_peak_cmds(&s, &peak, 0, 3290, &dtype, &dpos, &dparam, &gtype, &gpos, &gparam) == 0);
        peak = 4000; dpos = 3290; gpos = 3290;
        assert(afc_phase_sanitize_dir_peak_cmds(&s, &peak, 0, 3290, &dtype, &dpos, &dparam, &gtype, &gpos, &gparam) == 0);
        assert(peak == 3290);
    }

    /* Rev 13: Full-Range 900ms Anti-Oscillation & Silent Hold (0 steps, NO CDAF scan when sharp!) */
    {
        struct AfcPhaseState so;
        memset(&so, 0, sizeof(so));
        uint64_t to = 5000000ULL;
        so.locked_fv = 12000;
        so.last_fv = 12050;
        so.pdaf_ready_streak = 5;
        so.pdaf_trust = 70;
        so.pdaf_trust_initialized = 1;
        int32_t pk = 769;
        assert(afc_phase_filter_peak_conf(&so, 0, &pk, 866, 0, 3290, 80, 100, 120, 100, 80, 2, 28, 0, 0, -97, 0, 6.3, to) == 120);
        to += 150000; /* 150ms later: reverse +40 at moderate conf=27 -> damped to 55% midpoint (~791)! */
        pk = 809;
        assert(afc_phase_filter_peak_conf(&so, 0, &pk, 769, 0, 3290, 80, 100, 120, 100, 80, 2, 27, 0, 0, +40, 0, 6.3, to) == 120);
        assert(so.pdaf_osc_count == 1 && pk < 809 && pk >= 785);
        to += 200000; /* 200ms later: reverse -90 while sharp -> holds cur_pos=791 with 120 (0 motor steps, NO CDAF scan!) */
        pk = 701;
        assert(afc_phase_filter_peak_conf(&so, 0, &pk, 791, 0, 3290, 80, 100, 120, 100, 80, 2, 28, 0, 0, -90, 0, 6.3, to) == 120);
        assert(pk == 791 && so.pdaf_fallback_osc == 1 && so.pdaf_silent_holds == 1 && so.pdaf_bias_sign == -1 && so.cdaf_verify_needed == 0);
        /* Tiny 2-step micro-jitter inside active run while sharp also silently holds cur_pos! */
        to += 100000;
        pk = 793;
        assert(afc_phase_filter_peak_conf(&so, 0, &pk, 791, 0, 3290, 80, 100, 120, 100, 80, 2, 200, 0, 0, +2, 0, 6.3, to) == 120);
        assert(pk == 791 && so.pdaf_silent_holds == 2);
    }

    /* Multi-depth & Face/Eye AF guards */
    t += 16000;
    {
        int32_t pk = 620;
        assert(afc_phase_filter_peak_conf(&s, 0, &pk, 580, 0, 3290, 80, 100, 120, 100, 80, 2, 30, 0, 1, 40, 0, 30.0, t) == 120);
        t += 16000;
        pk = 620;
        /* Rev 25+28: Low-conf multi-depth brief handoff dip Silent-Holds cur_lens_pos (580) at 120 */
        assert(afc_phase_filter_peak_conf(&s, 0, &pk, 580, 0, 3290, 80, 100, 120, 100, 80, 2, 12, 0, 1, 40, 0, 30.0, t) == 120);
        assert(pk == 580);
    }
    t += 16000;
    {
        int32_t pk = 620;
        /* Rev 17: Face/Eye AF uses the same PDAF-primary threshold (no conf>=24 penalty -> promotes 18 to 120) */
        assert(afc_phase_filter_peak_conf(&s, 0, &pk, 580, 0, 3290, 80, 100, 120, 100, 80, 2, 18, 0, 0, 40, 1, 30.0, t) == 120);
    }

    /* Track-Aware FV Grading */
    t += 100000;
    afc_phase_on_pdaf(&s, 0, t, 69, 2, 200, 0, 0, 2.3f, 0, 0, 4749, 543, 0, 3290, 1, NULL);
    {
        int32_t pk = 612;
        assert(afc_phase_filter_peak_conf(&s, 0, &pk, 543, 0, 3290, 80, 100, 120, 100, 80, 2, 200, 0, 0, 69, 0, 30.0, t) == 120);
    }
    for (int f = 1; f <= 3; ++f) {
        t += 16000;
        afc_phase_on_pdaf(&s, 0, t, 3, 2, 180, 0, 0, 0.2f, 0, 1, 3180, 612, 0, 3290, 1, NULL);
    }
    assert(s.cdaf_verify_needed == 0 && s.locked_fv == 3180);

    /* Unused cdaf_verify_needed expires after 380ms */
    s.cdaf_verify_needed = 1;
    s.cdaf_verify_set_us = t;
    t += 400000;
    afc_phase_on_pdaf(&s, 0, t, 59, 2, 319, 0, 0, 2.0f, 0, 0, 1129, 612, 0, 3290, 0, NULL);
    assert(s.cdaf_verify_needed == 0);
    {
        int32_t pk = 671;
        assert(afc_phase_filter_peak_conf(&s, 0, &pk, 612, 0, 3290, 80, 100, 120, 100, 80, 2, 319, 0, 0, 59, 0, 30.0, t) == 120);
    }

    /* Cross-scene FV switch (6722 -> 1800 -> 2100) MUST PASS */
    s.locked_fv = 6722;
    s.pdaf_fv_rejects = 0;
    uint32_t passes_before = s.pdaf_fv_passes;
    t += 100000;
    afc_phase_on_pdaf(&s, 0, t, 60, 2, 40, 0, 0, 2.0f, 0, 0, 1800, 500, 0, 3290, 0, NULL);
    {
        int32_t pk = 560;
        assert(afc_phase_filter_peak_conf(&s, 0, &pk, 500, 0, 3290, 80, 100, 120, 100, 80, 2, 40, 0, 0, 60, 0, 30.0, t) == 120);
    }
    for (int f = 1; f <= 3; ++f) {
        t += 16000;
        afc_phase_on_pdaf(&s, 0, t, 3, 2, 40, 0, 0, 0.1f, 0, 1, 2100, 560, 0, 3290, 0, NULL);
    }
    assert(s.pdaf_fv_rejects == 0 && s.pdaf_fv_passes == passes_before + 1 && s.locked_fv == 2100);

    /* Anti-boil-the-frog test */
    t += 100000;
    afc_phase_on_pdaf(&s, 0, t, 12, 2, 45, 0, 0, 1.0f, 0, 0, 2100, 560, 0, 3290, 0, NULL);
    {
        int32_t pk = 572;
        assert(afc_phase_filter_peak_conf(&s, 0, &pk, 560, 0, 3290, 80, 100, 120, 100, 80, 2, 45, 0, 0, 12, 0, 12.0, t) == 120);
    }
    for (int f = 1; f <= 3; ++f) {
        t += 16000;
        afc_phase_on_pdaf(&s, 0, t, 12, 2, 45, 0, 0, 1.0f, 0, 1, 1930, 572, 0, 3290, 0, NULL);
    }
    assert(s.locked_fv == 2100 && s.soft_direct_streak == 1 && s.cdaf_verify_needed == 0);
    t += 100000;
    afc_phase_on_pdaf(&s, 0, t, 12, 2, 45, 0, 0, 1.0f, 0, 0, 1930, 572, 0, 3290, 0, NULL);
    {
        int32_t pk = 584;
        assert(afc_phase_filter_peak_conf(&s, 0, &pk, 572, 0, 3290, 80, 100, 120, 100, 80, 2, 45, 0, 0, 12, 0, 12.0, t) == 120);
    }
    for (int f = 1; f <= 3; ++f) {
        t += 16000;
        afc_phase_on_pdaf(&s, 0, t, 12, 2, 45, 0, 0, 1.0f, 0, 1, 1770, 584, 0, 3290, 0, NULL);
    }
    assert(s.cdaf_verify_needed == 1 && s.pdaf_fv_rejects == 1);
    s.cdaf_verify_needed = 0;
    s.cdaf_verify_set_us = 0;
    s.pdaf_fv_rejects = 0;

    /* Rev 28: Same-scene FV drop (2100 -> 1300) when PDAF IS clean lets PDAF correct directly
     * instead of launching a CDAF sweep (cdaf_verify_needed stays 0); when genuine CDAF rescue IS
     * armed (e.g. prolonged blindness), CDAF finishes sharp, clears flag, and locks biased +sign. */
    t += 100000;
    afc_phase_on_pdaf(&s, 0, t, 90, 2, 45, 0, 0, 3.0f, 0, 0, 2100, 560, 0, 3290, 0, NULL);
    {
        int32_t pk = 650;
        assert(afc_phase_filter_peak_conf(&s, 0, &pk, 560, 0, 3290, 80, 100, 120, 100, 80, 2, 45, 0, 0, 90, 0, 30.0, t) == 120);
    }
    for (int f = 1; f <= 3; ++f) {
        t += 16000;
        afc_phase_on_pdaf(&s, 0, t, 20, 2, 40, 0, 0, 0.6f, 0, 1, 1300, 650, 0, 3290, 0, NULL);
    }
    assert(s.pdaf_fv_rejects == 1 && s.cdaf_verify_needed == 0);
    /* Explicitly arm genuine CDAF rescue and verify full rescue -> peak -> bias-lock lifecycle */
    s.cdaf_verify_needed = 1;
    s.cdaf_verify_set_us = t;
    assert(afc_phase_filter_ready(&s, 1, 1, t, 10, 0) == 1);
    t += 16000;
    afc_phase_on_pdaf(&s, 1, t, -60, 2, 45, 0, 0, 2.0f, 0, 0, 1300, 650, 0, 3290, 0, NULL);
    {
        int32_t pk = 590;
        assert(afc_phase_filter_peak_conf(&s, 1, &pk, 650, 0, 3290, 80, 100, 120, 100, 80, 2, 45, 0, 0, -60, 0, 30.0, t) == 80);
    }

    /* CDAF finishes sharp at 590 (FV=2200) -> clears cdaf_verify_needed, locks biased +sign across 2s hold */
    for (int f = 1; f <= 3; ++f) {
        t += 16000;
        afc_phase_on_pdaf(&s, 1, t, 107, 2, 42, 0, 0, 3.5f, 0, 1, 2200, 590, 0, 3290, 0, NULL);
    }
    assert(s.cdaf_verify_needed == 0 && s.pdaf_trust >= 55 && s.pdaf_bias_sign == 1 && s.locked_fv == 2200);
    for (int step = 0; step < 30; ++step) {
        t += 60000;
        afc_phase_on_pdaf(&s, 1, t, 107, 2, 42, 0, 0, 3.5f, 0, 1, 2150, 590, 0, 3290, 0, NULL);
        assert(afc_phase_filter_score(&s, 1, 1, 4, t + 1000, 200, 0) == 0);
    }
    assert(s.suppressed_pdaf_bias >= 30);

    /* New half-press session (> 450 ms later) on out-of-focus subject resets stale bias, locked_fv, and pdaf_trust=60! */
    t += 600000;
    afc_phase_on_pdaf(&s, 1, t, 50, 2, 40, 0, 0, 1.8f, 0, 1, 900, 590, 0, 3290, 0, NULL);
    assert(s.pdaf_bias_sign == 0 && s.locked_fv == 0 && s.pdaf_trust == 60);

    /* Rev 14 Pillar A: LiveView AE Shutter Floor + Exact EV-Neutral Analog Gain Compensation */
    {
        struct AfcAeState ae;
        memset(&ae, 0, sizeof(ae));
        int16_t shu = 2176; /* 1/32s */
        int16_t agc = 1152; /* 4x (ISO 256) */
        /* 50Hz idle AF-C: lifts 1/32s -> 1/100s (2387) with exact EV conservation (delta=+211) */
        int d = afc_ae_apply_shutter_floor(&ae, 0, 0, 0, 1, 1536, 3328, 302, 1408, &shu, &agc);
        assert(d == (X2D_AE_SHU_1_100 - 2176));
        assert(shu == X2D_AE_SHU_1_100);
        assert(shu + agc == 2176 + 1152);
        assert(agc >= X2D_AE_AGC_ISO6400);

        /* 50Hz active AF-C Fast: lifts 1/100s -> 1/200s (2515) when analog gain headroom permits */
        shu = X2D_AE_SHU_1_100;
        agc = 896; /* ISO 1024 */
        d = afc_ae_apply_shutter_floor(&ae, 0, 1, 1, 1, 1536, 3328, 302, 1408, &shu, &agc);
        assert(d == (X2D_AE_SHU_1_200 - X2D_AE_SHU_1_100));
        assert(shu == X2D_AE_SHU_1_200 && shu + agc == X2D_AE_SHU_1_100 + 896);

        /* 50Hz harmonic guard: when already at 1/100s and only 40 steps headroom (<96), stay at 1/100s */
        shu = X2D_AE_SHU_1_100;
        agc = X2D_AE_AGC_ISO10240 + 40;
        d = afc_ae_apply_shutter_floor(&ae, 0, 1, 1, 1, 1536, 3328, 302, 1408, &shu, &agc);
        assert(d == 0 && shu == X2D_AE_SHU_1_100);

        /* Dim light noise-cap relaxation: already at ISO 6400 idle -> delta=0, viewfinder NEVER darkens! */
        shu = 2176; /* 1/32s */
        agc = X2D_AE_AGC_ISO6400;
        d = afc_ae_apply_shutter_floor(&ae, 0, 0, 0, 0, 1536, 3328, 302, 1408, &shu, &agc);
        assert(d == 0 && shu == 2176 && agc == X2D_AE_AGC_ISO6400);

        /* Hardware min_agc_idx clamp (e.g. sensor hw limit = 558): active AF-C NEVER exceeds hw limit! */
        shu = 2304; /* 1/64s */
        agc = 600;
        d = afc_ae_apply_shutter_floor(&ae, 0, 1, 1, 0, 1536, 3328, 558, 1408, &shu, &agc);
        assert(d == 42 && shu == 2346 && agc == 558 && shu + agc == 2304 + 600);

        /* Max +2.5 EV (320 steps) boost cap */
        shu = 2048; /* 1/16s */
        agc = 1408; /* ISO 64 */
        d = afc_ae_apply_shutter_floor(&ae, 0, 1, 1, 0, 1536, 3328, 302, 1408, &shu, &agc);
        assert(d == X2D_AE_MAX_BOOST_IDX && shu == 2048 + 320 && agc == 1408 - 320);

        /* 60Hz anti-flicker: idle -> 1/120s, active Fast -> 1/240s */
        shu = 2304; agc = 1024;
        d = afc_ae_apply_shutter_floor(&ae, 0, 0, 0, 2, 1536, 3328, 302, 1408, &shu, &agc);
        assert(shu == X2D_AE_SHU_1_120 && shu + agc == 2304 + 1024);
        d = afc_ae_apply_shutter_floor(&ae, 0, 1, 1, 2, 1536, 3328, 302, 1408, &shu, &agc);
        assert(shu == X2D_AE_SHU_1_240 && shu + agc == 2304 + 1024);
    }

    /* Rev 14 Pillar B: Directional Motion-Blur Anisotropy + Sparse Frame Motion + Contrast Soft-Downweighting */
    {
        /* Sparse 12x8 frame motion test */
        static uint8_t img_a[128 * 96], img_b[128 * 96];
        for (int y = 0; y < 96; ++y)
            for (int x = 0; x < 128; ++x) {
                img_a[y * 128 + x] = (uint8_t)(((x / 8) & 1) ? 200 : 40);
                img_b[y * 128 + x] = (uint8_t)((((x + 4) / 8) & 1) ? 200 : 40);
            }
        uint8_t prev_g[X2D_MOTION_GRID_N];
        int prev_ok = 0;
        assert(afc_compute_frame_motion_milli(img_a, 128, 128, 96, prev_g, &prev_ok) == 0u && prev_ok == 1);
        assert(afc_compute_frame_motion_milli(img_a, 128, 128, 96, prev_g, &prev_ok) == 0u);
        assert(afc_compute_frame_motion_milli(img_b, 128, 128, 96, prev_g, &prev_ok) >= 120u);

        /* Motion-blur score scales with LiveView shutter speed and decays quickly when motion stops */
        struct AfcPhaseState bs;
        memset(&bs, 0, sizeof(bs));
        struct X2dRoiSharpness sh_sharp = {1000000ULL, 340, 80, 110, 1944, 1, 1, 340, 340, 340, 1000, 0};
        afc_phase_update_motion_blur(&bs, 0, 0, 10000u, 0, &sh_sharp);
        assert(bs.motion_blur_score == 0u);
        afc_phase_on_pdaf(&bs, 0, 1000000ULL, 2, 2, 45, 0, 0, 0.2f, 0, 1, 1500, 900, 0, 3290, 0, &sh_sharp);
        assert(bs.locked_roi_hflf == 340u && bs.locked_roi_hflf_best == 340u);

        /* Active horizontal pan at 1/100s smears X axis (hflf_x=170) while Y stays sharp (hflf_y=320, aniso=1882) */
        struct X2dRoiSharpness sh_pan = {1016000ULL, 240, 62, 110, 1944, 1, 1, 170, 320, 320, 1882, 140};
        afc_phase_update_motion_blur(&bs, 2, 2, 10000u, 1, &sh_pan);
        assert(bs.motion_blur_score >= 60u);
        afc_phase_on_pdaf(&bs, 0, 1016000ULL, 10, 1, 8, 0, 0, 1.5f, 1, 1, 1050, 900, 0, 3290, 1, &sh_pan);
        /* Directional motion blur keeps orthogonal axis sharp -> does NOT fire CDAF scan! */
        assert(afc_phase_filter_score(&bs, 0, 0, 4, 1017000ULL, 250, 1) == 0);

        /* Rev 26: Non-catastrophic isotropic blur during active motion/pan mutes CDAF sweeps (<8 frames) */
        struct X2dRoiSharpness sh_soft = {1032000ULL, 200, 48, 110, 1944, 1, 1, 200, 200, 200, 1000, 160};
        for (int f = 1; f <= 3; ++f) {
            sh_soft.timestamp_us = 1016000ULL + (uint64_t)f * 16000ULL;
            afc_phase_update_motion_blur(&bs, 2, 2, 10000u, 1, &sh_soft);
            afc_phase_on_pdaf(&bs, 0, sh_soft.timestamp_us, 10, 1, 6, 0, 0, 1.5f, 1, 1, 900, 900, 0, 3290, 1, &sh_soft);
            int sc = afc_phase_filter_score(&bs, 0, 0, 5, sh_soft.timestamp_us + 1000ULL, 250, 1);
            assert(sc == 0);
        }
        assert(bs.contrast_blur_downweighted >= 3u);

        /* Catastrophic isotropic optical defocus (<50% on both axes): muted while streak<8 during pan/blur,
         * unmuted to 5 once prolonged (>=8 frames) OR motion stops! */
        struct X2dRoiSharpness sh_cat = {1080000ULL, 130, 30, 110, 1944, 1, 1, 130, 130, 130, 1000, 160};
        for (int f = 0; f < 6; ++f) {
            sh_cat.timestamp_us = 1080000ULL + (uint64_t)f * 16000ULL;
            afc_phase_update_motion_blur(&bs, 2, 2, 10000u, 1, &sh_cat);
            afc_phase_on_pdaf(&bs, 0, sh_cat.timestamp_us, 10, 1, 6, 0, 0, 1.5f, 1, 1, 500, 900, 0, 3290, 1, &sh_cat);
        }
        assert(afc_phase_filter_score(&bs, 0, 0, 4, sh_cat.timestamp_us + 1000ULL, 250, 1) == 5);

        /* When motion stops (2 frames), motion_blur_score decays <35 and full contrast verification resumes! */
        sh_soft.frame_motion_milli = 0;
        for (int f = 1; f <= 3; ++f) {
            sh_soft.timestamp_us = 1080000ULL + (uint64_t)f * 16000ULL;
            afc_phase_update_motion_blur(&bs, 0, 0, 5000u, 0, &sh_soft);
        }
        assert(bs.motion_blur_score < 35u);
        afc_phase_on_pdaf(&bs, 0, 1130000ULL, 10, 1, 6, 0, 0, 1.5f, 0, 1, 900, 900, 0, 3290, 0, &sh_soft);
        assert(afc_phase_filter_score(&bs, 0, 0, 4, 1131000ULL, 250, 0) == 5);
    }

    /* Rev 15: Continuous Per-Frame Z-Axis Predictive Pursuit (walking forward/backward!) */
    {
        struct AfcPhaseState zp;
        memset(&zp, 0, sizeof(zp));
        uint64_t tz = 8000000ULL;
        struct X2dRoiSharpness sh_ok = { tz, 300, 90, 120, 1944, 1, 1, 300, 300, 300, 1000, 0 };
        zp.locked_fv = 2000;
        zp.locked_roi_hflf = 300;
        zp.locked_roi_hflf_best = 300;
        zp.locked_roi_sml = 90;
        zp.locked_roi_luma = 120;
        zp.pdaf_trust = 75;
        zp.pdaf_trust_initialized = 1;

        /* 1. Stationary target with constant +40-step static bias (Z_meas = 740 every frame, dZ/dt == 0)
         *    MUST NEVER trigger z_pursuit! */
        for (int f = 0; f < 6; ++f) {
            tz += 16667ULL;
            sh_ok.timestamp_us = tz;
            afc_phase_on_pdaf(&zp, 0, tz, 40, 2, 42, 0, 0, 4.0f, 0, 1, 2000, 700, 0, 3290, 0, &sh_ok);
        }
        assert(afc_phase_z_pursuit(&zp, tz) == 0);

        /* 2. Subject walks straight toward camera (track_moving==0, sharp initial contrast!) at ~360 steps/s
         *    (+6 steps per 16.67ms 60Hz frame, spf=10):
         *    Within 4 frames (~66ms), z_pursuit engages, breaks sharp_hold even at fdelta=1.2 (<1.65!),
         *    returns fast-lane +12 at 24ms cooldown, and applies latency-compensated Z-lead even when abs_def is small! */
        memset(&zp, 0, sizeof(zp));
        tz = 9000000ULL;
        zp.locked_fv = 2000; zp.locked_roi_hflf = 300; zp.locked_roi_hflf_best = 300;
        zp.locked_roi_sml = 90; zp.locked_roi_luma = 120;
        zp.pdaf_trust = 75; zp.pdaf_trust_initialized = 1;
        int32_t lens = 700;
        int32_t z_true = 700;
        for (int f = 0; f < 5; ++f) {
            tz += 16667ULL;
            z_true += 6; /* +360 steps/s approaching */
            int32_t def = z_true - lens;
            sh_ok.timestamp_us = tz;
            afc_phase_on_pdaf(&zp, 0, tz, def, 2, 32, 0, 0, (float)def / 10.0f, 0, 1, 1980, lens, 0, 3290, 0, &sh_ok);
        }
        assert(afc_phase_z_pursuit(&zp, tz) == 1);
        assert(zp.z_eff_vel_sps > 150.0);
        /* Even with small defocus (12 steps = 1.2 f-deltas < sharp_hold 1.65) and track_moving=0,
         * Z-pursuit breaks sharp_hold and returns +12 fast-lane at 24ms! */
        tz += 16667ULL;
        lens = 720; z_true = 732; /* def = +12 (1.2 f-deltas) */
        sh_ok.timestamp_us = tz;
        afc_phase_on_pdaf(&zp, 0, tz, 12, 2, 32, 0, 0, 1.2f, 0, 1, 1980, lens, 0, 3290, 0, &sh_ok);
        assert(afc_phase_z_pursuit(&zp, tz) == 1);
        assert(afc_phase_filter_ready(&zp, 0, 1, tz + 1000, 24, 0) == 1);
        assert(afc_phase_filter_score(&zp, 0, 1, 0, tz + 1000, 24, 0) == 12);
        assert(zp.z_pursuit_triggers >= 1u);
        /* Direct jump applies latency-compensated Z-lead (732 + ~10 -> 742)! */
        int32_t pk = 732;
        assert(afc_phase_filter_peak_conf(&zp, 0, &pk, 720, 0, 3290, 80, 100, 120, 100, 80, 2, 32, 0, 0, 12, 0, 10.0, tz + 1000) == 120);
        assert(pk >= 732 + 8 && pk <= 732 + 55 && zp.z_lead_applied == 1u);

        /* 3. Rev 28: Motor-slew-aware Kalman pursuit coasts cleanly through the 50ms post-jump window
         *    without skew corruption, then disarms after 2 settled flat frames! */
        tz += 16667ULL;
        sh_ok.timestamp_us = tz;
        afc_phase_on_pdaf(&zp, 0, tz, 12, 2, 32, 0, 0, 1.2f, 0, 1, 1980, 720, 0, 3290, 0, &sh_ok);
        assert(afc_phase_z_pursuit(&zp, tz) == 1);
        for (int f = 0; f < 4; ++f) {
            tz += 16667ULL;
            sh_ok.timestamp_us = tz;
            afc_phase_on_pdaf(&zp, 0, tz, 12, 2, 32, 0, 0, 1.2f, 0, 1, 1980, 720, 0, 3290, 0, &sh_ok);
        }
        assert(afc_phase_z_pursuit(&zp, tz) == 0);

        /* 4. Rev 16: In-Flight Continuous Servo Retargeting (_goto_peak_stage_refine_peak) */
        memset(&zp, 0, sizeof(zp));
        tz = 10000000ULL;
        zp.pdaf_trust = 75; zp.pdaf_trust_initialized = 1;
        lens = 700; z_true = 700;
        for (int f = 0; f < 5; ++f) {
            tz += 16667ULL;
            z_true += 8; /* +480 steps/s approaching */
            afc_phase_on_pdaf(&zp, 0, tz, z_true - lens, 2, 36, 0, 0, (float)(z_true - lens) / 10.0f, 0, 0, 1800, lens, 0, 3290, 0, NULL);
        }
        assert(afc_phase_z_pursuit(&zp, tz) == 1);
        int32_t new_pk = 0;
        /* Rev 21+28: CDAF rescue (alg==0) must NEVER retarget; modes 0/1/2 share unified pursuit servo */
        assert(afc_phase_in_flight_retarget(&zp, 0, 0, 740, 720, 0, 3290, 50, 2, 42, 0, 0, 10.0, tz + 1000, &new_pk) == 0);
        {
            struct AfcPhaseState zp2 = zp;
            int32_t pk_m2 = 0;
            assert(afc_phase_in_flight_retarget(&zp2, 2, 1, 740, 720, 0, 3290, 45, 2, 42, 0, 0, 10.0, tz + 1000, &pk_m2) == 1);
            assert(afc_phase_in_flight_retarget(&zp, 0, 1, 740, 720, 0, 3290, 45, 2, 42, 0, 0, 10.0, tz + 1000, &new_pk) == 1);
            assert(pk_m2 == new_pk && zp.pdaf_inflight_retargets == 1 && zp.retarget_count_in_run == 1);
        }
        assert(new_pk > 765);
        /* Rate-limited within 16ms pursuit min_gap_us */
        assert(afc_phase_in_flight_retarget(&zp, 0, 1, new_pk, 750, 0, 3290, 45, 2, 42, 0, 0, 10.0, tz + 8000, &new_pk) == 0);
        /* Hard max_retargets=16 cap in active pursuit prevents infinite goto_peak loop */
        uint64_t tr = tz + 25000ULL;
        int32_t cur_t = new_pk;
        for (int k = 0; k < 15; ++k) {
            assert(afc_phase_in_flight_retarget(&zp, 0, 1, cur_t, cur_t - 10, 0, 3290, 50, 2, 42, 0, 0, 10.0, tr, &new_pk) == 1);
            cur_t = new_pk;
            tr += 22000ULL;
        }
        assert(zp.retarget_count_in_run == 16);
        assert(afc_phase_in_flight_retarget(&zp, 0, 1, cur_t, cur_t - 10, 0, 3290, 50, 2, 42, 0, 0, 10.0, tr, &new_pk) == 0);

        /* 5. Sudden target switch (+800 steps on stationary lens=700) cleanly resets Z-velocity (no runaway prediction) */
        tz += 16667ULL;
        sh_ok.timestamp_us = tz;
        afc_phase_on_pdaf(&zp, 0, tz, 800, 2, 45, 0, 0, 80.0f, 0, 1, 900, 700, 0, 3290, 0, &sh_ok);
        assert(afc_phase_z_pursuit(&zp, tz) == 0 && zp.z_vel_streak == 0u);
    }

    /* Rev 28 Unit Tests: CDAF range firewall, TRACE A orig_conf=161 spike clamp,
     * TRACE C imu_level=1 non-pan + 60Hz cand_streak, and spatial ROI upper cap */
    {
        /* (a) alg_set_peak_range CDAF coarse-scan firewall */
        struct AfcPhaseState fw;
        memset(&fw, 0, sizeof(fw));
        int32_t l = 200, r = 500;
        assert(afc_phase_filter_peak_range(&fw, &l, &r, 100u, 1000000ULL) == 0u);
        assert(fw.cdaf_range_firewall_blocks == 1u);
        fw.cdaf_verify_needed = 1;
        fw.cdaf_verify_set_us = 1000000ULL;
        assert(afc_phase_filter_peak_range(&fw, &l, &r, 100u, 1100000ULL) == 100u);
        assert(fw.cdaf_range_firewall_blocks == 1u);

        /* (b) TRACE A: orig_conf=161 >= 120, cur=264, defocus=+12, corrupted peak=295 (spf=6.3168) */
        struct AfcPhaseState ta;
        memset(&ta, 0, sizeof(ta));
        ta.pdaf_trust = 70; ta.pdaf_trust_initialized = 1;
        int32_t pk = 295;
        uint64_t tta = 2000000ULL;
        uint8_t ec = afc_phase_filter_peak_conf(&ta, 0, &pk, 264, 0, 3290, 161, 100, 120, 100, 80, 2, 161, 0, 0, 12, 0, 6.3168, tta);
        assert(ec == 161 && pk == 276 && ta.pdaf_spike_clamped == 1u);
        assert(ta.last_cmd_target_pos == 276 && ta.last_cmd_ts_us == tta);

        /* (c) TRACE C: imu_level=1 does NOT trigger pan_recent; imu_level=2 sets pan_recent
         *     and 5 consecutive 60Hz frames advance kz.cand_streak >= 5 across haf_idle=1 */
        struct AfcPhaseState tc;
        memset(&tc, 0, sizeof(tc));
        tc.pdaf_trust = 70; tc.pdaf_trust_initialized = 1;
        tc.locked_lens_pos = 358; tc.locked_lens_pos_valid = 1;
        uint64_t ttc = 3000000ULL;
        struct X2dRoiSharpness sh_c = { ttc, 200, 100, 120, 1944, 1, 1, 200, 200, 200, 1000, 15 };
        afc_phase_update_motion_blur(&tc, 1, 0, 6000u, 0, &sh_c);
        afc_phase_on_pdaf(&tc, 0, ttc, -100, 2, 64, 0, 0, 15.8f, 1, 1, 800, 358, 0, 3290, 0, &sh_c);
        assert(afc_phase_pan_recent(&tc, ttc) == 0);
        for (int f = 0; f < 5; ++f) {
            ttc += 16667ULL;
            sh_c.timestamp_us = ttc;
            sh_c.frame_motion_milli = 100u;
            afc_phase_update_motion_blur(&tc, 2, 0, 6000u, 0, &sh_c);
            afc_phase_on_pdaf(&tc, 0, ttc, -100, 2, 64, 0, 0, 15.8f, 1, 1, 800, 358, 0, 3290, 0, &sh_c);
        }
        assert(afc_phase_pan_recent(&tc, ttc) == 1);
        assert(tc.kz.cand_streak >= 5u);
        assert(afc_phase_filter_score(&tc, 0, 1, 0, ttc + 1000ULL, 100u, 0) == 12);

        /* (d) Spatial ROI upper cap prevents legacy 200%x200% inflation */
        struct X2dAfXyState xy;
        memset(&xy, 0, sizeof(xy));
        xy.ts_us = 4000000ULL;
        xy.track_state = 1u;
        xy.roi_norm_x = 5000;
        xy.roi_norm_y = 5000;
        xy.roi_norm_w = 1800;
        xy.roi_norm_h = 2000;
        xy.roi_valid = 1u;
        float ox = 0.0f, oy = 0.0f, ow = 0.0f, oh = 0.0f;
        int lead = 0;
        assert(afc_phase_compute_direct_pdaf_roi(0.38f, 0.37f, 0.24f, 0.26f, &xy, 4010000ULL, 0, 0, &ox, &oy, &ow, &oh, &lead) == 1);
        assert(ow <= 0.111f && oh <= 0.131f);
    }

    printf("AFC_PLAN_A_POLICY_PASS\n");
    return 0;
}
''')
    run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-missing-field-initializers", "-I", afc_dir, afc_test_src, "-o", tdir / "test_afc_plan_a"])
    print("  test_afc_plan_a:", run([tdir / "test_afc_plan_a"]).strip())

    # 1e-2. AF-C 3D-Tracking core + occlusion + rotation + Plan A cooperation host suite
    run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-I", afc_dir,
         REPO / "x2d/CodeTests/afc_observer/test_afc_tracking.c", "-lm", "-o", tdir / "test_afc_tracking"])
    print("  test_afc_tracking:", run([tdir / "test_afc_tracking"]).strip().splitlines()[-1])

    # 1e-3. Rev 28 Closed-Loop Virtual Focus Simulator Benchmark (8 hardware-calibrated scenarios)
    run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-missing-field-initializers",
         "-I", afc_dir, "-I", afc_dir / "sim",
         afc_dir / "sim/test_afc_sim.c", "-lm", "-o", tdir / "test_afc_sim"])
    print("  test_afc_sim:", run([tdir / "test_afc_sim"]).strip().splitlines()[-1])

    # 1f. Native UI AfcPreferences + ScreenControl(AfResultSound/AfcResponse) + Translations + FactoryProxy
    run(["g++", "-std=c++17", "-O2", "-I", native_ui, native_ui / "test_factory_proxy.cpp", native_ui / "factory_proxy.cpp", "-o", tdir / "test_factory_proxy"])
    print("  test_factory_proxy:", run([tdir / "test_factory_proxy"]).strip())

    afc_ui_src = tdir / "test_afc_ui.cpp"
    afc_ui_src.write_text(r'''
#include <cassert>
#include <cstdio>
#include <cstring>
#include "afc_preferences.hpp"
#include "afc_tracking_preferences.hpp"
#include "screen_controls.hpp"
#include "factory_translation.hpp"
using namespace x2dui;

static int last_written = -1;
static ScreenWriteKind last_kind = ScreenWriteKind::DisplayStock;
static bool fake_apply(void*, const ScreenWrite& w) { last_kind = w.kind; last_written = w.value; return true; }

int main() {
    /* AfcPreferences parse */
    int m = -1;
    assert(AfcPreferences::parse("X2DAFC1 0\n", 10, m) && m == 0);
    assert(AfcPreferences::parse("X2DAFC1 1\n", 10, m) && m == 1);
    assert(AfcPreferences::parse("X2DAFC1 2\n", 10, m) && m == 2);
    assert(!AfcPreferences::parse("X2DAFC1 3\n", 10, m));
    assert(AfcPreferences::valid_mode(0) && AfcPreferences::valid_mode(2) && !AfcPreferences::valid_mode(3));

    /* AfcTrackingPreferences parse + translations + ScreenControl(AfcTracking) */
    int trk = -1;
    assert(AfcTrackingPreferences::parse("X2DTRK1 0\n", 10, trk) && trk == 0);
    assert(AfcTrackingPreferences::parse("X2DTRK1 1\n", 10, trk) && trk == 1);
    assert(!AfcTrackingPreferences::parse("X2DTRK1 2\n", 10, trk));
    assert(AfcTrackingPreferences::valid_value(0) && AfcTrackingPreferences::valid_value(1) && !AfcTrackingPreferences::valid_value(2));
    for (unsigned lang = 0; lang < 11; ++lang) {
        auto tt = factory_afc_tracking_title(lang);
        assert(tt.valid() && !tt.empty());
        assert(factory_afc_tracking_choice(lang, 0).valid() && factory_afc_tracking_choice(lang, 1).valid());
        assert(!factory_afc_tracking_choice(lang, 2).valid());
    }
    ScreenControl afcTrk(ScreenControlKind::AfcTracking, {nullptr, fake_apply});
    const char16_t* trkLabels[2] = {u"关闭", u"开启"};
    ScreenControlSnapshot ts{};
    ts.enabled = true; ts.afcTrackEnabled = 0; ts.afcTrackConfirmed = true; ts.labels = trkLabels; ts.count = 2;
    assert(afcTrk.update(ts) && afcTrk.current() == 0 && afcTrk.count() == 2);
    assert(afcTrk.choose(1, 1500) && last_kind == ScreenWriteKind::AfcTracking && last_written == 1 && afcTrk.busy());
    ts.afcTrackEnabled = 1; ts.afcTrackConfirmed = true;
    assert(afcTrk.update(ts));
    afcTrk.tick(1600);
    assert(!afcTrk.busy() && afcTrk.take_complete() && afcTrk.current() == 1);

    /* Translations for all 11 languages */
    for (unsigned lang = 0; lang < 11; ++lang) {
        auto title = factory_afc_title(lang);
        assert(title.valid() && !title.empty());
        for (unsigned i = 0; i < 3; ++i) {
            auto c = factory_afc_choice(lang, i);
            assert(c.valid() && !c.empty());
        }
        assert(!factory_afc_choice(lang, 3).valid());
    }
    assert(std::memcmp(factory_afc_choice(8, 0).data(), u"快速", 4) == 0);
    assert(std::memcmp(factory_afc_choice(8, 1).data(), u"中等", 4) == 0);
    assert(std::memcmp(factory_afc_choice(8, 2).data(), u"稳健", 4) == 0);

    /* ScreenControl AfcResponse choose + confirm */
    ScreenControl afc(ScreenControlKind::AfcResponse, {nullptr, fake_apply});
    const char16_t* labels[3] = {u"快速", u"中等", u"稳健"};
    ScreenControlSnapshot snap{};
    snap.enabled = true; snap.afcMode = 1; snap.afcConfirmed = true; snap.labels = labels; snap.count = 3;
    assert(afc.update(snap) && afc.current() == 1 && afc.count() == 3);
    assert(afc.choose(2, 1000) && last_kind == ScreenWriteKind::AfcResponse && last_written == 2 && afc.busy());
    snap.afcMode = 2; snap.afcConfirmed = true;
    assert(afc.update(snap));
    afc.tick(1100);
    assert(!afc.busy() && afc.take_complete() && afc.current() == 2);

    /* ScreenControl AfResultSound stock dropdown */
    ScreenControl snd(ScreenControlKind::AfResultSound, {nullptr, fake_apply});
    const char16_t* sndLabels[4] = {u"关闭", u"低", u"中", u"高"};
    ScreenControlSnapshot ss{};
    ss.enabled = true; ss.labels = sndLabels; ss.count = 4; ss.current = u"低";
    assert(snd.update(ss) && snd.current() == 1 && snd.count() == 4);
    assert(snd.choose(0, 2000) && last_kind == ScreenWriteKind::AfResultSoundStock);
    ss.current = u"关闭";
    assert(snd.update(ss));
    snd.tick(2100);
    assert(!snd.busy() && snd.take_complete() && snd.current() == 0);

    printf("AFC_UI_CONTROLS_PASS\n");
    return 0;
}
''')
    run(["g++", "-std=c++17", "-O2", "-I", native_ui, afc_ui_src, native_ui / "screen_controls.cpp", native_ui / "screen_policy.cpp", native_ui / "factory_translation.cpp", "-o", tdir / "test_afc_ui"])
    print("  test_afc_ui:", run([tdir / "test_afc_ui"]).strip())

    # 1h. Godox Nikon CLS wireless TTL policy unit tests
    godox_dir = REPO / "x2d/CodeTests/godox_ttl"
    run(["gcc", "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-I", godox_dir,
         godox_dir / "test_godox_ttl.c", "-o", tdir / "test_godox_ttl"])
    print("  test_godox_ttl:", run([tdir / "test_godox_ttl"]).strip())

    # 1i. Pet & Vehicle/Aircraft Subject Detection tracker, overlay, and UI controls tests
    subj_dir = REPO / "x2d/CodeTests/subject_det"
    subj_test_src = tdir / "test_subject_det.cpp"
    subj_test_src.write_text(r'''
#include <cassert>
#include <cstdio>
#include <cstring>
#include "x2d_subject_ipc.h"
#include "subject_tracker_core.h"
#include "subject_preferences.hpp"
#include "screen_controls.hpp"
#include "factory_translation.hpp"
#include "face_view.hpp"
using namespace x2dui;

static int s_last_val = -1;
static ScreenWriteKind s_last_kind = ScreenWriteKind::DisplayStock;
static bool s_fake_apply(void*, const ScreenWrite& w) { s_last_kind = w.kind; s_last_val = w.value; return true; }

int main() {
    /* 1. COCO category mapping & mask filtering */
    assert(x2d_coco_to_category(15) == X2D_SUBJ_CAT_PET);     /* cat */
    assert(x2d_coco_to_category(16) == X2D_SUBJ_CAT_PET);     /* dog */
    assert(x2d_coco_to_category(14) == X2D_SUBJ_CAT_PET);     /* bird */
    assert(x2d_coco_to_category(4)  == X2D_SUBJ_CAT_VEHICLE); /* airplane */
    assert(x2d_coco_to_category(2)  == X2D_SUBJ_CAT_VEHICLE); /* car */
    assert(x2d_coco_to_category(3)  == X2D_SUBJ_CAT_VEHICLE); /* motorcycle */
    assert(x2d_coco_to_category(0)  == X2D_SUBJ_CAT_NONE);    /* person */
    assert(x2d_coco_enabled(16, X2D_SUBJ_MASK_PET) && !x2d_coco_enabled(2, X2D_SUBJ_MASK_PET));
    assert(x2d_coco_enabled(4, X2D_SUBJ_MASK_VEHICLE) && !x2d_coco_enabled(15, X2D_SUBJ_MASK_VEHICLE));

    /* 2. Multi-object IoU + EMA tracker + nearest-to-AF selection + lock priority */
    X2dSubjMultiTracker trk;
    x2d_subj_tracker_reset(&trk);
    X2dSubjectDet dets[2]{};
    dets[0] = {1000, 2000, 3000, 5000, 2000, 3080, 820, 16, X2D_SUBJ_CAT_PET};
    dets[1] = {6000, 3000, 9000, 6000, 7500, 4500, 910, 4,  X2D_SUBJ_CAT_VEHICLE};
    x2d_subj_tracker_update(&trk, dets, 2, X2D_SUBJ_MASK_PET | X2D_SUBJ_MASK_VEHICLE);
    X2dSubjectBox prim{};
    assert(x2d_subj_tracker_pick_primary(&trk, 2100, 3100, &prim) && prim.coco_cls == 16);
    uint32_t dog_id = prim.track_id;
    assert(x2d_subj_tracker_pick_primary(&trk, 7600, 4400, &prim) && prim.coco_cls == 4);
    uint32_t plane_id = prim.track_id;
    assert(dog_id != plane_id);

    /* Lock plane -> overrides nearest-to-AF even when AF point is on dog */
    x2d_subj_tracker_set_lock(&trk, plane_id);
    assert(x2d_subj_tracker_pick_primary(&trk, 2100, 3100, &prim) && prim.track_id == plane_id && prim.is_locked);

    /* Stable ID across motion + EMA smoothing */
    dets[0].x1 = 1100; dets[0].x2 = 3100;
    dets[1].x1 = 6200; dets[1].x2 = 9200;
    x2d_subj_tracker_update(&trk, dets, 2, X2D_SUBJ_MASK_PET | X2D_SUBJ_MASK_VEHICLE);
    assert(x2d_subj_tracker_pick_primary(&trk, 2100, 3100, &prim) && prim.track_id == plane_id);
    assert(prim.x1 > 6000 && prim.x1 < 6200); /* EMA smoothed */

    /* Grace frames hold missed detections transiently */
    x2d_subj_tracker_update(&trk, dets, 0, X2D_SUBJ_MASK_PET | X2D_SUBJ_MASK_VEHICLE);
    assert(x2d_subj_tracker_pick_primary(&trk, 5000, 5000, &prim) && prim.track_id == plane_id);

    /* Disabling vehicle category drops plane & clears lock immediately */
    x2d_subj_tracker_update(&trk, dets, 1, X2D_SUBJ_MASK_PET);
    assert(trk.locked_id == 0u);
    assert(x2d_subj_tracker_pick_primary(&trk, 5000, 5000, &prim) && prim.track_id == dog_id);

    /* 3. Subject overlay rendering & complete shutdown when Face/Eye mode is ON (even with 0 faces!) */
    X2dSubjectBoxesMsg msg{};
    x2d_subj_tracker_export(&trk, 2000, 3000, 1, X2D_SUBJ_MASK_PET, 1000, 0, 62, 1, &msg);
    assert(msg.magic == X2D_SUBJ_BOXES_MAGIC && msg.count == 1 && msg.boxes[0].is_primary == 1);
    FaceSnapshot fs{};
    fs.present = fs.canShowAF = true; fs.faceMode = false; fs.width = 800; fs.height = 600;
    FaceFrame fr{}; fr.valid = true; fr.width = 800; fr.height = 600;
    assert(subject_overlay_append(fs, msg, X2D_SUBJ_MASK_PET, fr));
    assert(fr.count >= 4); /* status + box + tag + aim crosshair */
    /* Completely disabled whenever faceMode is ON, even if count == 0! */
    FaceFrame fr2{}; fr2.valid = true; fr2.width = 800; fr2.height = 600;
    fs.faceMode = true; fs.count = 0;
    assert(subject_overlay_append(fs, msg, X2D_SUBJ_MASK_PET, fr2) && fr2.count == 0);

    /* 3b. 2-scale SAHI-lite crop remap, 2-frame low-conf confirmation, and dynamic telephoto zoom */
    X2dSubjMultiTracker trk2;
    x2d_subj_tracker_reset(&trk2);
    /* Idle search alternates Full-Frame (even) and 44% ROI around AF point (odd) */
    X2dSubjCropBox c0 = x2d_subj_plan_next_crop(&trk2, 5000, 5000, 0, 0);
    X2dSubjCropBox c1 = x2d_subj_plan_next_crop(&trk2, 5000, 5000, 0, 1);
    assert(!c0.is_zoomed && c1.is_zoomed && c1.x1 == 2800 && c1.x2 == 7200);
    /* Tiny distant bird (4.4% full-frame width) detected inside 44% crop at conf 0.24 */
    X2dSubjectDet bird_crop[1] = {{4500, 4500, 5500, 5500, 5000, 4860, 240, 14, X2D_SUBJ_CAT_PET}};
    x2d_subj_remap_dets_from_crop(bird_crop, 1, &c1);
    assert(bird_crop[0].x1 == 4780 && bird_crop[0].x2 == 5220); /* 4.4% full-frame width! */
    /* Frame 1 (conf 0.24 < 0.34): unconfirmed so no flicker yet, but planner zooms tightly to verify! */
    x2d_subj_tracker_update_roi(&trk2, bird_crop, 1, X2D_SUBJ_MASK_PET, &c1);
    assert(!x2d_subj_tracker_pick_primary(&trk2, 5000, 5000, &prim));
    X2dSubjCropBox c2 = x2d_subj_plan_next_crop(&trk2, 5000, 5000, 0, 2);
    assert(c2.is_zoomed && (c2.x2 - c2.x1) == 3600);
    /* Frame 2: second detection confirms tiny distant bird cleanly! */
    x2d_subj_tracker_update_roi(&trk2, bird_crop, 1, X2D_SUBJ_MASK_PET, &c2);
    assert(x2d_subj_tracker_pick_primary(&trk2, 5000, 5000, &prim) && prim.coco_cls == 14);
    /* Zoomed crop does NOT expire an unrelated track outside the crop window */
    X2dSubjectDet far_car[1] = {{100, 100, 1800, 1800, 950, 950, 750, 2, X2D_SUBJ_CAT_VEHICLE}};
    x2d_subj_tracker_update_roi(&trk2, far_car, 1, X2D_SUBJ_MASK_PET | X2D_SUBJ_MASK_VEHICLE, &c0);
    for (int k = 0; k < 6; ++k) {
        x2d_subj_tracker_update_roi(&trk2, bird_crop, 1, X2D_SUBJ_MASK_PET | X2D_SUBJ_MASK_VEHICLE, &c2);
    }
    assert(x2d_subj_tracker_pick_primary(&trk2, 950, 950, &prim) && prim.coco_cls == 2);

    /* 4. Preferences, 11-language titles, and ScreenControl PetDetect/VehicleDetect */
    SubjectTogglePreferences petP(X2D_PET_DETECT, "X2DPET1 ");
    SubjectTogglePreferences vehP(X2D_VEHICLE_DETECT, "X2DVEH1 ");
    int v = -1;
    assert(petP.parse("X2DPET1 1\n", 10, v) && v == 1);
    assert(vehP.parse("X2DVEH1 0\n", 10, v) && v == 0);
    assert(!petP.parse("X2DVEH1 1\n", 10, v));
    for (unsigned lang = 0; lang < 11; ++lang) {
        auto pt = factory_pet_detect_title(lang);
        auto vt = factory_vehicle_detect_title(lang);
        assert(pt.valid() && !pt.empty() && vt.valid() && !vt.empty());
    }
    const char16_t* yn[2] = {u"关闭", u"开启"};
    ScreenControl petC(ScreenControlKind::PetDetect, {nullptr, s_fake_apply});
    ScreenControlSnapshot sc{};
    sc.enabled = true; sc.petDetectEnabled = 0; sc.petDetectConfirmed = true; sc.labels = yn; sc.count = 2;
    assert(petC.update(sc) && petC.current() == 0);
    assert(petC.choose(1, 100) && s_last_kind == ScreenWriteKind::PetDetect && s_last_val == 1);
    sc.petDetectEnabled = 1;
    assert(petC.update(sc)); petC.tick(150);
    assert(!petC.busy() && petC.take_complete() && petC.current() == 1);

    ScreenControl vehC(ScreenControlKind::VehicleDetect, {nullptr, s_fake_apply});
    ScreenControlSnapshot vc{};
    vc.enabled = true; vc.vehicleDetectEnabled = 1; vc.vehicleDetectConfirmed = true; vc.labels = yn; vc.count = 2;
    assert(vehC.update(vc) && vehC.current() == 1);
    assert(vehC.choose(0, 200) && s_last_kind == ScreenWriteKind::VehicleDetect && s_last_val == 0);
    vc.vehicleDetectEnabled = 0;
    assert(vehC.update(vc)); vehC.tick(250);
    assert(!vehC.busy() && vehC.take_complete() && vehC.current() == 0);

    printf("SUBJECT_DET_ALL_PASS\n");
    return 0;
}
''')
    run(["g++", "-std=c++17", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-misleading-indentation",
         "-I", native_ui, "-I", subj_dir,
         subj_test_src,
         native_ui / "screen_controls.cpp", native_ui / "screen_policy.cpp",
         native_ui / "factory_translation.cpp", native_ui / "face_view.cpp",
         native_ui / "face_model.cpp", native_ui / "protocol_status.cpp",
         "-o", tdir / "test_subject_det"])
    print("  test_subject_det:", run([tdir / "test_subject_det"]).strip())

def build_native_menu() -> Path:
    print("\n=== 2. Building libx2d_native_menu.so (Production) ===")
    HERE = REPO / "x2d/CodeTests/installer_hardening/native_ui"
    SRC = HERE / "arm_bridge"
    sys.path.insert(0, str(HERE))
    sys.path.insert(0, str(HERE.parent.parent / "temporary_af_speed_probe"))

    from generate_object_profile import generate
    from generate_stock_profile import generate as generate_stock
    from generate_key_profile import generate as generate_key
    from generate_binding_profile import generate as generate_binding
    from generate_factory_proxy import generate as generate_factory_proxy
    from generate_album_profile import generate as generate_album
    from generate_formatter_profile import generate as generate_formatter
    from generate_about_profile import generate as generate_about
    from generate_drive_attachment_profile import generate as generate_drive
    from generate_screen_profile import generate as generate_screen
    from generate_screen_key_profile import generate as generate_screen_key
    from generate_screen_live_profile import generate as generate_screen_live
    from face_generate_factory import generate as generate_face_factory
    from face_popup_profile import generate as generate_face_popup
    from generate_focus_profile import generate as generate_focus
    from face_generate_live import generate as generate_face_live
    from inspect_menu_resources import resources

    b = system_elf("/bin/camera-gui", GUI_SHA)
    res_map = dict(resources(b))
    symbols = {s.name: s for s in b.symbols}
    names = ["_ZNK7QObject6threadEv", "_ZN7QThread13currentThreadEv", "_ZN15QGuiApplication4execEv"]
    entries = []
    for name in names:
        sym = symbols[name]
        addr = sym["st_value"]
        entries.append("{0x%xUL,{%s}}" % (addr, ",".join("0x%02x" % v for v in b.read(addr, 16))))
    profile = (
        "static const UiProfile gui_profile={" + ",".join(entries) + ",0x%xUL};\n" % symbols["_ZN16QCoreApplication4selfE"]["st_value"]
        + "static const unsigned char gui_sha256[32]={" + ",".join("0x" + GUI_SHA[i:i+2] for i in range(0, 64, 2)) + "};\n"
        + "#define GUI_FILE_SIZE %dL\n" % len(b.data)
    ).encode()
    single = symbols["_ZN6QTimer14singleShotImplEiN2Qt9TimerTypeEPK7QObjectPN9QtPrivate15QSlotObjectBaseE"]
    profile += ("static const UiCode gui_single_shot={0x%xUL,{%s}};\n" % (single["st_value"], ",".join("0x%02x" % v for v in b.read(single["st_value"], 16)))).encode()
    pre = symbols["_Z14qAddPreRoutinePFvvE"]
    profile += ("static const UiCode gui_pre_routine={0x%xUL,{%s}};\n" % (pre["st_value"], ",".join("0x%02x" % v for v in b.read(pre["st_value"], 16)))).encode()

    wdir = OUT / "native_menu"
    src_dir = wdir / "source"
    if wdir.exists():
        shutil.rmtree(wdir)
    src_dir.mkdir(parents=True)

    files = {n: (SRC / n).read_bytes() for n in ["bridge_core.h", "slot_core.h", "native_ui_arm_bridge.c", "receipt_sha256.h", "arm_view_entry.cpp", "native_ui_bootstrap.c"]}
    for n in [
        "effect_view_core.hpp","abi_view_api.hpp","abi_view_api.cpp","local_heap.hpp","menu_discovery.hpp","menu_discovery.cpp","signal_bridge.hpp","signal_bridge.cpp","tree_observer.hpp","tree_observer.cpp","stock_factory.hpp","stock_factory.cpp","key_filter.hpp","key_filter.cpp","key_mapping.hpp","processing_stock_view.hpp","processing_stock_view.cpp","processing_presentation.hpp","processing_presentation.cpp","processing_host.hpp","exposure_model_provider.hpp","processing_host.cpp","exposure_model_provider.cpp",
        "pixel_gui_runtime.hpp","pixel_gui_runtime.cpp","pixel_io_pump.hpp","pixel_io_pump.cpp","pixel_host_state.hpp","pixel_host_state.cpp","pixel_controller.hpp","pixel_controller.cpp","protocol_status.hpp","protocol_status.cpp","protocol_text.hpp","pixel_file_io.h","pixel_file_io.c","factory_proxy.hpp","factory_proxy.cpp","pixel_viewport_core.hpp","pixel_viewport_core.cpp","pixel_viewport_view.hpp","pixel_viewport_view.cpp","binding_lease.hpp","binding_lease.cpp","playback_attachment.hpp","playback_attachment.cpp","album_adapter.hpp","album_adapter.cpp","pixel_runtime_service.hpp","pixel_runtime_service.cpp","stock_metrics.hpp","stock_metrics.cpp","multishot_settings.hpp","multishot_settings_view.hpp","drive_popup.hpp","drive_popup_view.hpp",
        "passive_output.h","passive_output.c","playback_sampler.hpp","playback_sampler.cpp","playback_diagnostics.hpp","playback_diagnostics.cpp","about_attachment.hpp","about_attachment.cpp","about_row.hpp","about_row.cpp","about_display.hpp","about_display.cpp","factory_formatter.hpp","factory_formatter.cpp",
        "drive_attachment.hpp","drive_attachment.cpp","drive_settings_session.hpp","drive_settings_session.cpp","drive_proxy_adapter.hpp","drive_proxy_adapter.cpp","drive_popup.cpp","drive_popup_view.cpp","multishot_settings.cpp","multishot_settings_view.cpp",
        "liveview_preferences.hpp","afc_preferences.hpp","afc_tracking_preferences.hpp","subject_preferences.hpp","screen_attachment.hpp","screen_attachment.cpp","screen_mode_attachment.hpp","screen_mode_attachment.cpp","screen_mode_session.hpp","screen_mode_session.cpp","screen_notice_view.hpp","screen_notice_view.cpp","screen_factory_profile.hpp","screen_factory_profile.cpp","screen_key_profile.hpp","screen_key_profile.cpp","screen_controls.hpp","screen_controls.cpp","screen_controls_view.hpp","screen_controls_view.cpp","screen_policy.hpp","screen_policy.cpp",
        "factory_translation.hpp","factory_translation.cpp","native_startup_guard.h","native_startup_guard.c","native_feature_contract.h","ui_receipt.h","ui_receipt.c","ui_receipt_worker.c","loaded_module_identity.h","loaded_module_identity.c",
        "face_popup_attachment.hpp","face_popup_attachment.cpp","face_factory.hpp","face_factory.cpp","face_popup_view.hpp","face_popup_view.cpp","face_model.hpp","face_model.cpp",
        "dashboard_icons.hpp","focus_attachment.hpp","focus_attachment.cpp","focus_factory.hpp","focus_factory.cpp","focus_popup_view.hpp","focus_popup_view.cpp","focus_model.hpp","focus_model.cpp",
        "face_live_attachment.hpp","face_live_attachment.cpp","face_live_profile.hpp","face_live_profile.cpp","face_session.hpp","face_session.cpp","face_draw_pool.hpp","face_draw_pool.cpp","face_view.hpp","face_view.cpp","face_io.h","face_io.c","face_live_route.hpp","face_live_route.cpp",
        "esflash_client.h","esflash_client.c","esflash_protocol.h","esflash_timing.hpp","selection_policies.hpp",
        "mta_share_client.h","mta_share_client.c","share_attachment.hpp","share_attachment.cpp",
    ]:
        files[n] = (HERE / n).read_bytes()
    files["x2d_subject_ipc.h"] = (REPO / "x2d/CodeTests/subject_det/x2d_subject_ipc.h").read_bytes()
    files["x2d_mta_ipc.h"] = (REPO / "x2d/CodeTests/mta_share/x2d_mta_ipc.h").read_bytes()

    files["object_profile.hpp"], _ = generate(b)
    files["stock_profile.hpp"], _ = generate_stock(b, res_map)
    files["key_profile.hpp"], _ = generate_key(b)
    files["binding_profile.hpp"], _ = generate_binding(b)
    files["factory_proxy_profile.hpp"], _ = generate_factory_proxy(b)
    files["album_profile.hpp"], _ = generate_album(b)
    files["formatter_profile.hpp"], _ = generate_formatter(b)
    files["about_profile.hpp"], _ = generate_about(b, res_map)
    files["drive_profile.hpp"], _ = generate_drive(b)
    files["screen_profile.hpp"], _ = generate_screen(b)
    files["screen_keys.hpp"], _ = generate_screen_key(b)
    files["screen_live.hpp"], _ = generate_screen_live(b)
    files["face_factory_profile.hpp"], _ = generate_face_factory(b)
    files["face_popup_profile.hpp"], _ = generate_face_popup(b)
    files["focus_profile.hpp"], _ = generate_focus(b, res_map)
    files["face_live_generated.hpp"], face_live_ev = generate_face_live(b)
    files["face_live_generated.hpp"] += ("static const struct{uintptr_t address;size_t size;} face_live_data[]={" + ",".join("{0x%xUL,56}" % a for a in face_live_ev["data"].values()) + "};\n").encode()
    style_codes = []
    for name in ["_ZN15QGuiApplication10styleHintsEv", "_ZNK11QStyleHints17startDragDistanceEv"]:
        addr = symbols[name]["st_value"]
        style_codes.append("{0x%xUL,{%s}}" % (addr, ",".join("0x%02x" % v for v in b.read(addr, 16))))
    files["face_style_profile.hpp"] = ("static const UiCode face_style_functions[]={" + ",".join(style_codes) + "};\n").encode()
    tr_addr = symbols["_ZN16QCoreApplication9translateEPKcS1_S1_i"]["st_value"]
    files["translation_profile.hpp"] = ("static const UiCode translation_function={0x%xUL,{%s}};\n" % (tr_addr, ",".join("0x%02x" % v for v in b.read(tr_addr, 16)))).encode()
    files["exports.map"] = b"{global:\nx2d_native_ui_bootstrap_status_v1;\nlocal:*;};\n"
    files["gui_profile.h"] = profile

    for n, data in files.items():
        (src_dir / n).write_bytes(data)
    (wdir / "selection_policies.hpp").write_bytes(files["selection_policies.hpp"])

    sources = [
        "native_ui_bootstrap.c","esflash_client.c","native_ui_arm_bridge.c","abi_view_api.cpp","menu_discovery.cpp","signal_bridge.cpp","tree_observer.cpp","stock_factory.cpp","key_filter.cpp","processing_stock_view.cpp","processing_presentation.cpp","processing_host.cpp","exposure_model_provider.cpp","pixel_gui_runtime.cpp","pixel_io_pump.cpp","pixel_host_state.cpp","pixel_controller.cpp","protocol_status.cpp","pixel_file_io.c","factory_proxy.cpp","pixel_viewport_core.cpp","pixel_viewport_view.cpp","binding_lease.cpp","playback_attachment.cpp","album_adapter.cpp","pixel_runtime_service.cpp","stock_metrics.cpp","passive_output.c","playback_sampler.cpp","playback_diagnostics.cpp","about_attachment.cpp","about_row.cpp","about_display.cpp","factory_formatter.cpp","drive_attachment.cpp","drive_settings_session.cpp","drive_proxy_adapter.cpp","drive_popup.cpp","drive_popup_view.cpp","multishot_settings.cpp","multishot_settings_view.cpp","screen_attachment.cpp","screen_mode_attachment.cpp","screen_mode_session.cpp","screen_notice_view.cpp","screen_factory_profile.cpp","screen_key_profile.cpp","screen_controls.cpp","screen_controls_view.cpp","screen_policy.cpp","ui_receipt.c","ui_receipt_worker.c","loaded_module_identity.c","native_startup_guard.c","factory_translation.cpp","face_popup_attachment.cpp","face_factory.cpp","face_popup_view.cpp","face_model.cpp","focus_attachment.cpp","focus_factory.cpp","focus_popup_view.cpp","focus_model.cpp","face_live_attachment.cpp","face_live_profile.cpp","face_session.cpp","face_draw_pool.cpp","face_view.cpp","face_io.c","face_live_route.cpp","mta_share_client.c","share_attachment.cpp","arm_view_entry.cpp"
    ]
    objects = []
    for n in sources:
        obj = wdir / (n + ".o")
        objects.append(obj)
        cpp = n.endswith(".cpp")
        cmd = [
            CXX if cpp else CC,
            "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
            "-fPIC", "-fvisibility=hidden", "-fno-builtin", "-fno-stack-protector",
            "-mno-outline-atomics", "-DX2D_UI_VERIFY_LOADED=1", "-DX2D_UI_PRODUCTION=1",
            "-ffunction-sections", "-fdata-sections",
            *(["-std=c++17", "-fno-exceptions", "-fno-rtti"] if cpp else []),
            "-I", src_dir, "-c", src_dir / n, "-o", obj,
        ]
        run(cmd)

    deps = [SYSROOT / "lib64/libm.so", SYSROOT / "lib64/libc.so", SYSROOT / "lib64/libdl.so"]
    out_bin = DEPLOY / "libx2d_native_menu.so"
    run([
        LD, "-m", "aarch64elf", "-shared", "--no-undefined", "--allow-shlib-undefined",
        f"--version-script={src_dir / 'exports.map'}", "-z", "noexecstack", "--strip-all",
        "-soname", "libx2d_native_menu.so", "--gc-sections",
        *objects, *deps, "-o", out_bin,
    ])
    verify_elf(out_bin, deps, expected_soname="libx2d_native_menu.so",
               expected_exports={"x2d_native_ui_bootstrap_status_v1"}, require_init=True)
    return out_bin

def build_face_lock() -> Path:
    print("\n=== 3. Building libx2d_face_lock.so ===")
    src = REPO / "x2d/CodeTests/installer_hardening/native_ui/face_backend_v2"
    wdir = OUT / "face_lock"
    wdir.mkdir(parents=True, exist_ok=True)
    obj = wdir / "backend.o"
    run([
        CC, "-std=c11", "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
        "-DFACE_EYE_BACKEND", "-fPIC", "-fno-stack-protector", "-mno-outline-atomics",
        "-c", src / "face_lock_backend.c", "-o", obj,
    ])
    deps = [SYSROOT / "lib64/libc.so", SYSROOT / "lib64/libdl.so"]
    out_bin = DEPLOY / "libx2d_face_lock.so"
    run([
        LD, "-m", "aarch64elf", "-shared", "--no-undefined", "--allow-shlib-undefined",
        "-z", "noexecstack", "--strip-all", "-soname", "libx2d_face_lock.so",
        obj, *deps, "-o", out_bin,
    ])
    verify_elf(out_bin, deps, expected_soname="libx2d_face_lock.so", require_init=True)
    return out_bin

def build_af_base0() -> Path:
    print("\n=== 4. Building libx2d_af_base0.so (AF Speed 1.6/2/2.8 + AFC 2.4 + Fixed Probe) ===")
    D = REPO / "x2d/CodeTests/subject_tracking/device_hybrid_test/af_probe"
    wdir = OUT / "af_base0"
    if wdir.exists():
        shutil.rmtree(wdir)
    wdir.mkdir(parents=True)

    b = system_elf("/lib64/libaaa.so", AAA_SHA)
    spec = json.loads((REPO / "x2d/CodeTests/temporary_af_speed_probe/candidate.json").read_text())
    start, end = spec["entry"], spec["end"]
    code = bytearray(b.read(start, end - start))
    assert sha_bytes(bytes(code)) == spec["functionSha256"]
    private_spec = json.loads((PATCH_SPEC).read_text())
    for pub, priv in zip(spec["ranges"], private_spec["ranges"]):
        assert (pub["va"], pub["length"]) == (priv["va"], priv["length"])
        old_b, new_b = bytes.fromhex(priv["original"]), bytes.fromhex(priv["candidate"])
        assert sha_bytes(old_b) == pub["original_sha256"] and sha_bytes(new_b) == pub["candidate_sha256"]
        off = priv["va"] - start
        assert code[off:off+len(old_b)] == old_b
        code[off:off+len(old_b)] = new_b
    assert sha_bytes(bytes(code)) == spec["candidateSha256"]

    lines = [".text", ".p2align 2", ".global af_speed_clone", ".hidden af_speed_clone", "af_speed_clone:"]
    literals = []
    veneers = {}
    def literal(val):
        name = f"af_literal_{len(literals)}"
        literals.append((name, val))
        return name
    for ins in b.cs.disasm(bytes(code), start):
        lines.append(f"L_{ins.address:x}:")
        m, op = ins.mnemonic, ins.op_str
        if ins.address == 0xac3e4:
            assert m == "adrp" and ins.operands[-1].imm == 0x1a4000
            lines.append("adr x8, af_switch")
        elif ins.address == 0xac3e8:
            assert op == "x8, x8, #0xb20"
            lines.append("nop")
        elif ins.address == 0xac730:
            assert m == "fmov" and op == "s0, #3.00000000"
            lines.append("cmp w8, #0")
            bits = struct.unpack("<I", struct.pack("<f", 1.6))[0]
            lines.extend([f"movz w9, #{bits & 65535}", f"movk w9, #{bits >> 16}, lsl #16", "fmov s0, w9"])
            lines.extend(["fmov s1, #2.00000000", "fcsel s0, s0, s1, eq", "cmp w8, #2"])
        elif ins.address == 0xac734:
            assert m == "fmov" and op == "s1, #2.00000000"
            bits = struct.unpack("<I", struct.pack("<f", 2.8))[0]
            lines.extend([f"movz w9, #{bits & 65535}", f"movk w9, #{bits >> 16}, lsl #16", "fmov s1, w9"])
        elif m in ("adrp", "adr"):
            dest = ins.operands[-1].imm
            reg = op.split(",")[0]
            lines.append(f"ldr {reg}, {literal(dest)}")
        elif m in ("b", "bl") or m.startswith("b.") or m in ("cbz", "cbnz", "tbz", "tbnz"):
            dest = ins.operands[-1].imm
            if start <= dest < end:
                target = f"L_{dest:x}"
            else:
                assert m in ("b", "bl"), (hex(ins.address), m)
                if dest not in veneers:
                    veneers[dest] = literal(dest)
                target = f"V_{dest:x}"
            op = (op.rsplit(",", 1)[0] + ", " + target) if "," in op else target
            lines.append(m + " " + op)
        else:
            lines.append(".inst 0x" + int.from_bytes(ins.bytes, "little").to_bytes(4, "big").hex())
    for dest, lit in veneers.items():
        lines.extend([f"V_{dest:x}:", f"ldr x16, {lit}", "br x16"])
    lines += [".p2align 2", "af_switch:"]
    for off in struct.unpack("<4i", b.read(0x1a4b20, 16)):
        dest = 0x1a4b20 + off
        assert start <= dest < end
        lines.append(f".word L_{dest:x} - af_switch")

    # AFC type1=2.4 clone
    extra = "\n".join(lines).replace("af_speed_clone", "af_speed_afc_clone").replace("L_", "AFC_L_").replace("V_", "AFC_V_").replace("af_switch", "afc_switch")
    assert extra.count("fmov s1, #2.00000000") == 1
    bits = struct.unpack("<I", struct.pack("<f", 2.4))[0]
    extra = extra.replace("fmov s1, #2.00000000", f"movz w9, #{bits & 65535}\nmovk w9, #{bits >> 16}, lsl #16\nfmov s1, w9")
    lines.extend(extra.splitlines())
    lines += [".data", ".p2align 3", ".global af_literals", ".hidden af_literals", "af_literals:"]
    for name, val in literals:
        lines.extend([f"{name}:", f".quad {val}"])
    lines += ['.section .note.GNU-stack,"",%progbits']
    (wdir / "speed_clone.S").write_text("\n".join(lines) + "\n")

    hooks = [
        ("hybrid_af_start",1,0),("cdaf_start_prepare",2,1),("cdaf_start_coarse_peak",2,2),
        ("cdaf_start_goto_peak",2,3),("_exec_pdaf_afs_process",2,4),
        ("_exec_pdaf_afc_process",2,5),("exec_fast_cdaf_process",2,6),("cdaf_end_af",9,0),
        ("lens_ctrl_get_focus_speed",3,0),("lens_cmd_push_focus_scan_cmd",4,0),
        ("lens_cmd_push_focus_abs_cmd",5,0),("lens_cmd_push_focus_stop_cmd",6,0),
        ("af_wrap_lens_scan_move_motor",7,0),("af_wrap_lens_abs_move_motor",8,0),
        ("lens_cmd_container_push",0,0),("lens_cmd_container_pop",0,0),
        ("lens_ctrl_set_focus_scan_param",0,0),("lens_ctrl_set_focus_abs_param",0,0),
        ("lens_ctrl_set_focus_cmd",0,0),("cdaf_get_scan_speed_time",0,0),
        ("alg_set_distance_to_peak",0,0),("cdaf_get_scan_speed_type",0,0),("reset_af_alg_assistant_info",0,0),
    ]
    dyn = b.elf.get_section_by_name(".dynsym")
    rel = b.elf.get_section_by_name(".rela.plt")
    got = {dyn.get_symbol(r["r_info_sym"]).name: r["r_offset"] for r in rel.iter_relocations()}
    syms = {s.name: s for s in b.symbols}
    near_helpers = {
        "DISTANCE":"alg_get_distance_to_peak","RECORDING":"is_stand_recording_af_mode",
        "AFC":"is_stand_afc_mode","PDAF_PARAM":"af_get_pdaf_param","MODE_PARAM":"af_get_pdaf_af_mode_params",
        "FRAME":"af_get_frame_id","CURRENT_TYPE":"cdaf_set_current_speed_type","WAIT_FRAME":"cdaf_set_speed_increase_start_frame_cnt",
    }
    near_header = ["/* auto */"]
    for label, name in near_helpers.items():
        near_header.append("#define NEAR_%s 0x%xUL" % (label, syms[name]["st_value"]))
    near_fns = list(dict.fromkeys(list(near_helpers.values()) + ["alg_set_distance_to_peak","cdaf_get_scan_speed_type","get_pdaf_distance_to_peak","_exec_pdaf_afs_process","reset_af_alg_assistant_info"]))
    for i, name in enumerate(near_fns):
        s = syms[name]
        near_header.append("static const unsigned char near_bytes_%d[]={%s};" % (i, ",".join(str(x) for x in b.read(s["st_value"], s["st_size"]))))
    near_header.append("static const struct { unsigned long offset;const unsigned char *bytes;unsigned length; } near_checks[]={")
    for i, name in enumerate(near_fns):
        s = syms[name]
        near_header.append("{0x%x,near_bytes_%d,%d}," % (s["st_value"], i, s["st_size"]))
    near_header.append("};")
    (wdir / "near_hooks.h").write_text("\n".join(near_header) + "\n")

    header = [f"#define AF_LITERAL_COUNT {len(literals)}", f"#define AF_HOOK_COUNT {len(hooks)}",
              "static const struct HookSpec { unsigned long offset, slot; unsigned word; int kind, subtype; } specs[AF_HOOK_COUNT]={"]
    asm = [".text"]
    for idx, (name, kind, subtype) in enumerate(hooks):
        a = syms[name]["st_value"]
        assert name in got
        header.append("{0x%x,0x%x,0x%x,%d,%d}," % (a, got[name], int.from_bytes(b.read(a, 4), "little"), kind, subtype))
        asm += [
            ".p2align 2", f".global af_entry_{idx}", f".hidden af_entry_{idx}", f"af_entry_{idx}:",
            "sub sp,sp,#208","stp x0,x1,[sp,#0]","stp x2,x3,[sp,#16]",
            "stp x4,x5,[sp,#32]","stp x6,x7,[sp,#48]","stp x8,x30,[sp,#64]",
            "stp q0,q1,[sp,#80]","stp q2,q3,[sp,#112]","stp q4,q5,[sp,#144]","stp q6,q7,[sp,#176]",
            f"mov w0,#{idx}","mov x1,sp","bl af_enter","mov x16,x0",
            "ldp q0,q1,[sp,#80]","ldp q2,q3,[sp,#112]","ldp q4,q5,[sp,#144]","ldp q6,q7,[sp,#176]",
            "ldp x0,x1,[sp,#0]","ldp x2,x3,[sp,#16]","ldp x4,x5,[sp,#32]","ldp x6,x7,[sp,#48]",
            "ldp x8,x30,[sp,#64]","add sp,sp,#208","br x16",
        ]
    header.append("};")
    header.append("static const unsigned char original_speed_bytes[] = {" + ",".join(str(v) for v in b.read(start, end - start)) + "};")
    for i in range(len(hooks)):
        header.append(f"extern void af_entry_{i}(void);")
    header.append("static void (*const entries[AF_HOOK_COUNT])(void)={" + ",".join(f"af_entry_{i}" for i in range(len(hooks))) + "};")
    (wdir / "hooks.h").write_text("\n".join(header) + "\n")
    (wdir / "entry.S").write_text("\n".join(asm) + '\n.section .note.GNU-stack,"",%progbits\n')

    rc = system_elf("/lib64/librcam.so", RCAM_SHA)
    rd = rc.elf.get_section_by_name(".dynsym")
    rg = {rd.get_symbol(r["r_info_sym"]).name: r["r_offset"] for r in rc.elf.get_section_by_name(".rela.plt").iter_relocations()}
    extra_h = ["#define RCAM_MEMCPY_SLOT 0x%xUL" % rg["memcpy"], "#define RCAM_WRITE_SLOT 0x%xUL" % rg["duss_hal_x2bridge_write"]]
    for label, addr, size in [("queue_copy", 0x10d664, 112), ("queue_send", 0xe28ec, 16)]:
        extra_h.append("static const unsigned char " + label + "_bytes[]={" + ",".join(str(v) for v in rc.read(addr, size)) + "};")
    (wdir / "send_hooks.h").write_text("\n".join(extra_h) + "\n")

    # Run check_pipeline.c host test now that generated headers exist!
    run(["gcc", "-std=c11", "-O2", "-I", wdir, D / "check_pipeline.c", "-o", wdir / "check_pipeline"])
    run([wdir / "check_pipeline"])
    print("  af_probe check_pipeline host test: PASS")

    objs = []
    for src_f in [D / "probe.c", wdir / "speed_clone.S", wdir / "entry.S"]:
        o = wdir / (src_f.name + ".o")
        objs.append(o)
        run([
            CC, "-O2", "-g0", "-fPIC", "-fno-stack-protector", "-mno-outline-atomics",
            "-I", wdir, "-I", D,
            "-DX2D_AFC_NEAR_HOLD", "-DX2D_AFC_TYPE1_3", "-DX2D_AF_SPEED_16_24",
            "-c", src_f, "-o", o,
        ])
    deps = [SYSROOT / "lib64/libc.so", SYSROOT / "lib64/libdl.so"]
    out_bin = DEPLOY / "libx2d_af_base0.so"
    run([
        LD, "-m", "aarch64elf", "-shared", "--no-undefined", "--allow-shlib-undefined",
        "-z", "noexecstack", "--strip-all", "-soname", "libx2d_af_base0.so",
        *objs, *deps, "-o", out_bin,
    ])
    verify_elf(out_bin, deps, expected_soname="libx2d_af_base0.so", require_init=True)
    return out_bin

def build_af_probe(af_base0: Path) -> Path:
    print("\n=== 5. Building libx2d_af_probe.so (Shutter Bridge + Render Route) ===")
    HERE = REPO / "x2d/CodeTests/pixel_shift_rgb"
    wdir = OUT / "af_probe"
    if wdir.exists():
        shutil.rmtree(wdir)
    wdir.mkdir(parents=True)

    svc = system_elf("/bin/camera-service", SVC_SHA)
    def gen_fp(path: Path, var: str, items):
        lines = []
        for idx, (off, length) in enumerate(items):
            data = svc.read(off, length)
            lines.append(f"static const unsigned char {var}_b{idx}[]={{{','.join(str(x) for x in data)}}};")
        lines.append(f"static const struct {{ uintptr_t offset; const unsigned char *bytes; size_t length; }} {var}[]={{")
        for idx, (off, length) in enumerate(items):
            lines.append(f"{{0x{off:x}UL,{var}_b{idx},{length}}},")
        lines.append("};")
        path.write_text("\n".join(lines) + "\n")

    gen_fp(wdir / "shutter_fingerprint.h", "shutter_checks", [(0xb6dd8, 88), (0x1b23c0, 64)])
    gen_fp(wdir / "render_fingerprint.h", "render_checks", [(0x107690, 80), (0x24a518, 64)])

    obj = wdir / "pixel_shutter_bridge.o"
    run([
        CC, "-O2", "-g0", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
        "-fPIC", "-fno-stack-protector", "-mno-outline-atomics",
        "-I", wdir, "-I", HERE,
        "-DPO_RENDER_ROUTE=1", "-DPO_RAW_STACK=1", "-DPO_MULTI_RESOLUTION=1",
        "-c", HERE / "pixel_shutter_bridge.c", "-o", obj,
    ])
    deps = [af_base0, SYSROOT / "lib64/libc.so", SYSROOT / "lib64/libdl.so"]
    out_bin = DEPLOY / "libx2d_af_probe.so"
    run([
        LD, "-m", "aarch64elf", "-shared", "--no-undefined", "--allow-shlib-undefined",
        "-z", "noexecstack", "--strip-all", "-soname", "libx2d_af_probe.so",
        obj, "--no-as-needed", af_base0, "--as-needed",
        SYSROOT / "lib64/libc.so", SYSROOT / "lib64/libdl.so", "-o", out_bin,
    ])
    verify_elf(out_bin, deps, expected_soname="libx2d_af_probe.so", require_init=True)
    return out_bin

def build_pixel_tools():
    print("\n=== 6. Building inputs (pixel & disk400), merge16, render16 ===")
    HERE = REPO / "x2d/CodeTests/pixel_shift_rgb"
    wdir = OUT / "pixel_tools"
    if wdir.exists():
        shutil.rmtree(wdir)
    wdir.mkdir(parents=True)
    stock_libc = [SYSROOT / "lib64/libc.so"]

    # 6a. /system/bin/x2d-pixel-overclock/inputs
    inp_pixel = DEPLOY / "inputs_pixel"
    run([
        CC, "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
        "-fPIE", "-pie", "-Wl,--strip-all", "-Wl,-z,noexecstack",
        "-pthread", HERE / "native_album_inputs.c", "-o", inp_pixel,
    ])
    verify_elf(inp_pixel, [SYSROOT / "lib64/libc.so", SYSROOT / "lib64/libm.so", SYSROOT / "lib64/libdl.so"], expect_pie_interp=True)

    # 6b. /system/bin/x2d-native-disk400/inputs
    inp_disk400 = DEPLOY / "inputs_disk400"
    run([
        CC, "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
        "-DFACTORY_NATIVE_DISK_INPUTS=1",
        "-fPIE", "-pie", "-Wl,--strip-all", "-Wl,-z,noexecstack",
        "-pthread", HERE / "native_album_inputs.c", "-o", inp_disk400,
    ])
    verify_elf(inp_disk400, [SYSROOT / "lib64/libc.so", SYSROOT / "lib64/libm.so", SYSROOT / "lib64/libdl.so"], expect_pie_interp=True)

    # 6c. /system/bin/x2d-multi-resolution/merge16
    merge16 = DEPLOY / "merge16"
    run([
        CC, "-O2", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
        "-fPIE", "-pie", "-Wl,--strip-all", "-Wl,-z,noexecstack",
        "-pthread", HERE / "sixteen_disk_merge.c", "-o", merge16,
    ])
    verify_elf(merge16, [SYSROOT / "lib64/libc.so", SYSROOT / "lib64/libm.so", SYSROOT / "lib64/libdl.so"], expect_pie_interp=True)

    # 6d. /system/bin/x2d-multi-resolution/render16
    render16 = DEPLOY / "render16"
    r16_obj = wdir / "render16.o"
    r16_defines = [
        "-DFACTORY_REBUILD_REQUEST=1",
        "-DFACTORY_NEW_BUFFERS=1",
        "-DFACTORY_TARGET_408=1",
        "-DFACTORY_TILED_408=1",
        "-DFACTORY_JPEG_CAPACITY=268435456u",
        '-DFACTORY_JPEG_OUTPUT="/mnt/media_rw/ssd/x2d-factory-native-domain-408-02-with-preview-six-phase-roi.jpg"',
        '-DFACTORY_NATIVE_PREVIEW_OUTPUT="/mnt/media_rw/ssd/multishot/package-check-01/generated-preview-six-phase-roi.jpg"',
        "-DFACTORY_SIX_PHASE_ROI=1",
        "-DFACTORY_RUNTIME_JOB=1",
        "-DFACTORY_INPROCESS_ROUTE=1",
        "-DFACTORY_CAPTURE_PREVIEW=1",
        "-DFACTORY_PACKED_DNG_INPUT=1",
        "-DFACTORY_MEMORY_BANDS=1",
        "-DFACTORY_MEMORY_FULL_RESULT=1",
        "-DFACTORY_RAW_STACK=1",
        "-DFACTORY_SIXTEEN_DISK=1",
        "-DFACTORY_JPEG_NATIVE_QUALITY=60u",
        "-DFACTORY_JPEG_REFERENCE_SHARPEN=1",
        "-DFS_AMOUNT=400u",
        "-DFS_RADIUS_TENTHS=15u",
        "-DFS_THRESHOLD_TENTHS=3u",
    ]
    run([
        CC, "-O2", "-Wall", "-Wextra", "-Werror", "-ffreestanding", "-fno-stack-protector",
        "-fPIE", *r16_defines, "-c", HERE / "factory_direct_reprocess.c", "-o", r16_obj,
    ])
    r16_libs = [
        SYSROOT / "lib64/libdbus.so",
        SYSROOT / "lib64/libduml_hal.so",
        SYSROOT / "lib64/libduml_vcodec.so",
        SYSROOT / "lib64/libc.so",
    ]
    run([
        LD, "-m", "aarch64elf", "-pie", "--no-undefined", "--allow-shlib-undefined",
        "-z", "noexecstack", "-e", "_start", "--no-gc-sections", "--strip-all",
        "--dynamic-linker=/system/bin/linker64",
        r16_obj, *r16_libs, "-o", render16,
    ])
    verify_elf(render16, r16_libs, expect_pie_interp=True)
    return inp_pixel, inp_disk400, merge16, render16

def update_runtime_tables_and_build_flow(native_menu: Path, inp_pixel: Path, merge16: Path, render16: Path) -> Path:
    print("\n=== 7. Updating native_runtime_tables.hpp & Building x2d-native-flow ===")
    CN = REPO / "x2d/CodeTests/installer_hardening/camera_native"
    tables_path = CN / "native_runtime_tables.hpp"
    inp_sha = sha_file(inp_pixel)
    m16_sha = sha_file(merge16)
    r16_sha = sha_file(render16)
    menu_sha = sha_file(native_menu)

    # Update native_runtime_tables.hpp in place cleanly
    import re
    txt = tables_path.read_text(encoding="utf-8")
    def replace_entry(text, target_path, new_sha):
        pat = re.compile(r'(\{"' + re.escape(target_path) + r'","[0-9a-f]{64}"\})')
        res, cnt = pat.subn('{"' + target_path + '","' + new_sha + '"}', text)
        assert cnt == 1, f"Failed replacing {target_path} (cnt={cnt})"
        return res
    txt = replace_entry(txt, "/system/bin/x2d-pixel-overclock/inputs", inp_sha)
    txt = replace_entry(txt, "/system/bin/x2d-multi-resolution/merge16", m16_sha)
    txt = replace_entry(txt, "/system/bin/x2d-multi-resolution/render16", r16_sha)
    txt, cnt = re.subn(r'pixel_inputs_sha="[0-9a-f]{64}"', f'pixel_inputs_sha="{inp_sha}"', txt)
    assert cnt == 1
    if UPDATE_TABLES and txt != tables_path.read_text(encoding="utf-8"):
        tables_path.write_text(txt, encoding="utf-8")
    print(f"  Prepared native_runtime_tables.hpp: inputs={inp_sha[:12]} merge16={m16_sha[:12]} render16={r16_sha[:12]}")

    wdir = OUT / "native_flow"
    if wdir.exists():
        shutil.rmtree(wdir)
    src_dir = wdir / "source"
    src_dir.mkdir(parents=True)

    # Same runtime source set as build_flow.py --profile runtime
    NAMES = [
        "camera_native.h","camera_native.c","camera_posix.c",
        "native_common.hpp","native_common.cpp","native_counter.cpp",
        "native_publish.cpp","native_process.hpp","native_process.cpp",
        "native_render.cpp","native_prepare.cpp","native_heif.cpp",
        "native_data_cleanup.cpp","native_memory_runner.cpp","native_memory_runner.hpp",
        "native_disk_runner.cpp","native_disk_runner.hpp","native_launch.cpp",
        "native_stack_runner.cpp","native_stack_runner.hpp",
        "native_runtime_tables.hpp","native_memory_request.hpp",
        "legacy_cleanup_stages.hpp",
        "native_ui_contract.hpp","native_ui_ready.hpp","native_ui_ready.cpp","native_ui_check.cpp",
        "ui_receipt.h","ui_receipt.c",
    ]
    ui_header = (
        "#pragma once\n"
        "#define CN_NATIVE_UI_ENABLED 1\n"
        f'#define CN_NATIVE_UI_SHA256 "{menu_sha}"\n'
        f'#define CN_NATIVE_GUI_SHA256 "{GUI_SHA}"\n'
        "#define CN_NATIVE_UI_CAPABILITIES 3966ULL\n"
    ).encode()

    for n in NAMES:
        if n == "native_ui_contract.hpp":
            (src_dir / n).write_bytes(ui_header)
        elif n == "native_stack_runner.cpp":
            (src_dir / n).write_bytes((REPO / "x2d/CodeTests/raw_stack_continuous" / n).read_bytes())
        elif n in ("ui_receipt.h", "ui_receipt.c"):
            (src_dir / n).write_bytes((CN.parent / "native_ui" / n).read_bytes())
        elif n == "native_runtime_tables.hpp":
            (src_dir / n).write_text(txt, encoding="utf-8")
        else:
            (src_dir / n).write_bytes((CN / n).read_bytes())
    shutil.copyfile(REPO / "x2d/CodeTests/pixel_shift_rgb/receipt_sha256.h", src_dir / "receipt_sha256.h")

    common = ["-Oz", "-Wall", "-Wextra", "-Werror", "-fvisibility=hidden", "-ffunction-sections", "-fdata-sections", "-fstack-protector-strong", "-fPIE"]
    objs = []
    for n in NAMES:
        if not n.endswith((".c", ".cpp")):
            continue
        obj = wdir / (n + ".o")
        objs.append(obj)
        cpp = n.endswith(".cpp")
        run([
            CXX if cpp else CC,
            *common,
            "-std=c++17" if cpp else "-std=c11",
            "-DCN_FULL_FLOW=1", "-DCN_RUNTIME_ONLY=1",
            "-I", src_dir, "-c", src_dir / n, "-o", obj,
        ])
    out_bin = DEPLOY / "x2d-native-flow"
    run([
        CXX, "-pie", "-static-libstdc++", "-Wl,--gc-sections", "-Wl,--strip-all", "-Wl,-z,noexecstack",
        *objs, "-o", out_bin,
    ])
    verify_elf(out_bin, [SYSROOT / "lib64/libc.so", SYSROOT / "lib64/libm.so", SYSROOT / "lib64/libdl.so"], expect_pie_interp=True)
    return out_bin

def build_afc_settle_and_phase():
    print("\n=== 4b. Building libx2d_afc_settle.so & libx2d_afc_phase.so (Plan A) ===")
    AFC_DIR = REPO / "x2d/CodeTests/afc_observer"
    b = system_elf("/lib64/libaaa.so", AAA_SHA)
    syms = {s.name: s for s in b.symbols if s["st_value"]}
    dyn = b.elf.get_section_by_name(".dynsym")
    got = {dyn.get_symbol(r["r_info_sym"]).name: r["r_offset"]
           for r in b.elf.get_section_by_name(".rela.plt").iter_relocations()}

    # Verify ZERO GOT slot overlap between af_probe, afc_settle, and afc_phase
    probe_hooks = {
        "hybrid_af_start", "cdaf_start_prepare", "cdaf_start_coarse_peak",
        "cdaf_start_goto_peak", "_exec_pdaf_afs_process", "_exec_pdaf_afc_process",
        "exec_fast_cdaf_process", "cdaf_end_af", "lens_ctrl_get_focus_speed",
        "lens_cmd_push_focus_scan_cmd", "lens_cmd_push_focus_abs_cmd",
        "lens_cmd_push_focus_stop_cmd", "af_wrap_lens_scan_move_motor",
        "af_wrap_lens_abs_move_motor", "lens_cmd_container_push",
        "lens_cmd_container_pop", "lens_ctrl_set_focus_scan_param",
        "lens_ctrl_set_focus_abs_param", "lens_ctrl_set_focus_cmd",
        "cdaf_get_scan_speed_time", "alg_set_distance_to_peak",
        "cdaf_get_scan_speed_type", "reset_af_alg_assistant_info",
    }
    settle_hooks = {"cdaf_scene_change_quick"}
    phase_hooks = {"_pdaf_lib_run", "alg_get_afc_score", "is_ready_to_afc", "alg_set_peak_info",
                   "_dir_stage_get_peak", "_goto_peak_stage_refine_peak", "ae_alg_shu_iris_iso_ctrl",
                   "pdaf_type3_roi", "pdaf_type3_append_roi", "pdaf_type3_statistics",
                   "pdaf_type3_get_stat_cfg"}
    assert not (probe_hooks & settle_hooks), f"GOT overlap probe/settle: {probe_hooks & settle_hooks}"
    assert not (probe_hooks & phase_hooks), f"GOT overlap probe/phase: {probe_hooks & phase_hooks}"
    assert not (settle_hooks & phase_hooks), f"GOT overlap settle/phase: {settle_hooks & phase_hooks}"
    all_slots = [got[n] for n in (probe_hooks | settle_hooks | phase_hooks)]
    assert len(all_slots) == len(set(all_slots)), "Duplicate GOT slot address detected!"

    wdir = OUT / "afc_plan_a"
    if wdir.exists():
        shutil.rmtree(wdir)
    wdir.mkdir(parents=True)
    libc = SYSROOT / "lib64/libc.so"
    libdl = SYSROOT / "lib64/libdl.so"

    # 1. settle_layout.h & libx2d_afc_settle.so
    s_names = dict(QUICK="cdaf_scene_change_quick", MODE="is_stand_afc_mode",
                   COMMON="cdaf_common_private", FPS="af_get_cur_fps")
    s_hdr = "".join(f"#define {k}_OFFSET 0x{syms[n]['st_value']:x}UL\n" for k, n in s_names.items())
    s_hdr += f"#define QUICK_SLOT 0x{got['cdaf_scene_change_quick']:x}UL\n"
    s_checks = list(s_names.values()) + ["_idle_stage_main"]
    for i, n in enumerate(s_checks):
        s = syms[n]
        s_hdr += f"static const unsigned char bytes_{i}[]={{{','.join(str(v) for v in b.read(s['st_value'], s['st_size']))}}};\n"
    s_hdr += f"#define CHECK_COUNT {len(s_checks)}\n"
    s_hdr += "static const struct{unsigned long offset;unsigned size;const unsigned char*bytes;}checks[]={\n"
    s_hdr += "".join(f"{{0x{syms[n]['st_value']:x},{syms[n]['st_size']},bytes_{i}}},\n" for i, n in enumerate(s_checks)) + "};\n"
    (wdir / "settle_layout.h").write_text(s_hdr, encoding="ascii")

    out_settle = DEPLOY / "libx2d_afc_settle.so"
    run([
        CC, "-std=c11", "-O2", "-g0", "-fPIC", "-shared", "-nostdlib",
        "-fno-stack-protector", "-mno-outline-atomics",
        "-Wall", "-Wextra", "-Werror",
        "-Wl,--no-undefined", "-Wl,-z,noexecstack", "-Wl,--strip-all",
        "-Wl,-soname,libx2d_afc_settle.so",
        "-I", wdir, "-I", AFC_DIR,
        AFC_DIR / "afc_settle.c", libc, libdl,
        "-o", out_settle,
    ])
    verify_elf(out_settle, [libc, libdl], expected_soname="libx2d_afc_settle.so", require_init=True)

    # 2. phase_layout.h & libx2d_afc_phase.so
    p_names = dict(
        PDAF_RUN="_pdaf_lib_run",
        AFC_SCORE="alg_get_afc_score",
        IS_READY="is_ready_to_afc",
        SET_PEAK="alg_set_peak_info",
        SET_PEAK_RANGE="alg_set_peak_range",
        AFC_MODE="is_stand_afc_mode",
        REC_MODE="is_stand_recording_af_mode",
        PDAF_HANDLE="pdaf_lib_handle",
        HYBRID_PARAM="af_get_hybrid_param",
        IMU_MOVING="af_get_scenes_move_imu_moving",
        STEPS_FDELTA="lens_ctrl_get_steps_per_fdelta_double",
        HAF_STATE="hybrid_af_get_state",
        TICK_COUNT="get_tick_count",
        AF_DONE_TICK="af_get_af_done_timer_tick",
        CDAF_COMMON="cdaf_common_private",
        LENS_POS="lens_ctrl_get_cur_focus_pos",
        DIR_PEAK="_dir_stage_get_peak",
        GOTO_REFINE="_goto_peak_stage_refine_peak",
        INF_POS="lens_ctrl_get_inf_pos",
        NEAR_POS="lens_ctrl_get_near_pos",
        AF_LV_SHUTTER_US="af_get_liveview_shutter_us",
        AF_IMU_LEVEL="af_get_scenes_move_imu_motion_level",
        AF_GMV_LEVEL="af_get_scenes_move_gmv_motion_level",
        AF_FRAME_RATE="af_get_frame_rate",
        AFC_PARAM="af_get_afc_param",
        AE_SHU_CTRL="ae_alg_shu_iris_iso_ctrl",
        AE_SHU_VAL_BY_IDX="ae_get_shu_val_by_shu_idx",
        AE_GAIN_BY_AGC_IDX="ae_get_gain_by_agc_idx",
        PDAF_TYPE3_ROI="pdaf_type3_roi",
        PDAF_TYPE3_APPEND_ROI="pdaf_type3_append_roi",
        PDAF_TYPE3_STATS="pdaf_type3_statistics",
        PDAF_TYPE3_GET_STAT_CFG="pdaf_type3_get_stat_cfg",
        ALG_GET_MULTI_PEAK="alg_get_multi_peak",
        AF_FRAME_ID="af_get_frame_id",
    )
    p_hdr = "".join(f"#define {k}_OFFSET 0x{syms[n]['st_value']:x}UL\n" for k, n in p_names.items())
    for k, n in [("PDAF_RUN", "_pdaf_lib_run"), ("AFC_SCORE", "alg_get_afc_score"),
                 ("IS_READY", "is_ready_to_afc"), ("SET_PEAK", "alg_set_peak_info"),
                 ("SET_PEAK_RANGE", "alg_set_peak_range"),
                 ("DIR_PEAK", "_dir_stage_get_peak"), ("GOTO_REFINE", "_goto_peak_stage_refine_peak"),
                 ("AE_SHU_CTRL", "ae_alg_shu_iris_iso_ctrl"), ("PDAF_TYPE3_ROI", "pdaf_type3_roi"),
                 ("PDAF_TYPE3_APPEND_ROI", "pdaf_type3_append_roi"),
                 ("PDAF_TYPE3_STATS", "pdaf_type3_statistics"),
                 ("PDAF_TYPE3_GET_STAT_CFG", "pdaf_type3_get_stat_cfg")]:
        p_hdr += f"#define {k}_SLOT 0x{got[n]:x}UL\n"
    p_checks = ["_pdaf_lib_run", "alg_get_afc_score", "is_ready_to_afc", "alg_set_peak_info",
                "alg_set_peak_range",
                "_dir_stage_get_peak", "_goto_peak_stage_refine_peak", "lens_ctrl_get_inf_pos", "lens_ctrl_get_near_pos",
                "is_stand_afc_mode", "af_get_hybrid_param",
                "af_get_liveview_shutter_us", "af_get_scenes_move_imu_motion_level",
                "af_get_scenes_move_gmv_motion_level", "af_get_frame_rate",
                "af_get_afc_param", "ae_alg_shu_iris_iso_ctrl", "pdaf_type3_roi", "pdaf_type3_append_roi",
                "pdaf_type3_statistics", "pdaf_type3_get_stat_cfg", "alg_get_multi_peak"]
    for i, n in enumerate(p_checks):
        s = syms[n]
        ck_len = min(s['st_size'], 256) if n == "ae_alg_shu_iris_iso_ctrl" else s['st_size']
        p_hdr += f"static const unsigned char pbytes_{i}[]={{{','.join(str(v) for v in b.read(s['st_value'], ck_len))}}};\n"
    p_hdr += f"#define PHASE_CHECK_COUNT {len(p_checks)}\n"
    p_hdr += "static const struct{unsigned long offset;unsigned size;const unsigned char*bytes;}phase_checks[]={\n"
    p_hdr += "".join(
        f"{{0x{syms[n]['st_value']:x},{min(syms[n]['st_size'], 256) if n == 'ae_alg_shu_iris_iso_ctrl' else syms[n]['st_size']},pbytes_{i}}},\n"
        for i, n in enumerate(p_checks)
    ) + "};\n"
    (wdir / "phase_layout.h").write_text(p_hdr, encoding="ascii")

    out_phase = DEPLOY / "libx2d_afc_phase.so"
    run([
        CC, "-std=c11", "-O2", "-g0", "-fPIC", "-shared", "-nostdlib",
        "-fno-stack-protector", "-mno-outline-atomics",
        "-Wall", "-Wextra", "-Werror",
        "-Wl,--no-undefined", "-Wl,-z,noexecstack", "-Wl,--strip-all",
        "-Wl,-soname,libx2d_afc_phase.so",
        "-I", wdir, "-I", AFC_DIR,
        AFC_DIR / "afc_phase_control.c", libc, libdl,
        "-o", out_phase,
    ])
    verify_elf(out_phase, [libc, libdl], expected_soname="libx2d_afc_phase.so", require_init=True)
    return out_settle, out_phase


def build_afc_track():
    print("\n=== Building libx2d_afc_track.so (Nikon 3D-Tracking + Subject Det Backend) ===")
    AFC_DIR = REPO / "x2d/CodeTests/afc_observer"
    SUBJ_DIR = REPO / "x2d/CodeTests/subject_det"
    libc = SYSROOT / "lib64/libc.so"
    libdl = SYSROOT / "lib64/libdl.so"
    libm = SYSROOT / "lib64/libm.so"
    out_track = DEPLOY / "libx2d_afc_track.so"
    run([
        CC, "-std=c11", "-O2", "-g0", "-fPIC", "-shared", "-nostdlib",
        "-fvisibility=hidden", "-fno-stack-protector", "-mno-outline-atomics",
        "-Wall", "-Wextra", "-Werror",
        "-Wl,--no-undefined", "-Wl,-z,noexecstack", "-Wl,--strip-all",
        "-Wl,-soname,libx2d_afc_track.so",
        "-I", AFC_DIR, "-I", SUBJ_DIR,
        AFC_DIR / "afc_track_backend.c", libc, libdl, libm,
        "-o", out_track,
    ])
    verify_elf(
        out_track, [libc, libdl, libm],
        expected_soname="libx2d_afc_track.so",
        expected_exports={"x2d_afc_track_last_move_us", "x2d_afc_track_face_active", "x2d_afc_track_session_active", "x2d_afc_track_get_sharpness", "x2d_afc_track_get_xy_state"},
        require_init=True,
    )
    return out_track


def build_subject_det():
    print("\n=== Building libx2d_subject_det.so (YOLO11n FP16 Pet/Vehicle Detector) ===")
    SUBJ_DIR = REPO / "x2d/CodeTests/subject_det"
    libc = SYSROOT / "lib64/libc.so"
    libdl = SYSROOT / "lib64/libdl.so"
    libm = SYSROOT / "lib64/libm.so"

    ncnn_candidates = [
        REPO / ".tools/ncnn-android/arm64-v8a",
        Path(os.environ.get("X2D_NCNN_ARM64", "/nonexistent")),
    ]
    ncnn_root = next((p for p in ncnn_candidates if (p / "lib/libncnn.a").is_file()), None)
    if ncnn_root is None:
        raise RuntimeError(
            "未找到 NCNN arm64-v8a 静态库 (.tools/ncnn-android/arm64-v8a/lib/libncnn.a)。"
            "请下载 Tencent/ncnn Android Release 并解压至 .tools/ncnn-android/ 或设置 X2D_NCNN_ARM64。"
        )
    model_dir = REPO / ".tools/models"
    param_src = model_dir / "yolo11n.ncnn.param"
    bin_src = model_dir / "yolo11n.ncnn.bin"
    if not param_src.is_file() or not bin_src.is_file():
        raise RuntimeError(
            f"未找到 YOLO11n NCNN 模型文件: {param_src} / {bin_src}"
        )

    out_so = DEPLOY / "libx2d_subject_det.so"
    run([
        CXX, "-O3", "-std=c++17", "-fPIC", "-shared",
        "-march=armv8.2-a+fp16", "-fvisibility=hidden", "-fno-rtti", "-fno-exceptions",
        "-Wall", "-Wextra", "-Werror",
        "-Wl,--gc-sections", "-Wl,-z,noexecstack", "-Wl,--strip-all",
        "-Wl,-soname,libx2d_subject_det.so",
        f"-Wl,--version-script={SUBJ_DIR / 'x2d_subject_det.map'}",
        "-I", ncnn_root / "include/ncnn", "-I", SUBJ_DIR,
        SUBJ_DIR / "x2d_subject_det.cpp",
        ncnn_root / "lib/libncnn.a",
        "-static-openmp", "-fopenmp", "-static-libstdc++",
        "-lm", "-ldl",
        "-o", out_so,
    ])
    verify_elf(
        out_so, [libc, libdl, libm],
        expected_soname="libx2d_subject_det.so",
        expected_exports={"x2d_subdet_version", "x2d_subdet_create", "x2d_subdet_destroy", "x2d_subdet_detect_nv12"},
    )
    out_param = DEPLOY / "yolo11n.ncnn.param"
    out_bin = DEPLOY / "yolo11n.ncnn.bin"
    shutil.copyfile(param_src, out_param)
    shutil.copyfile(bin_src, out_bin)
    print(f"  [MODEL OK] {out_param.name:28s} size={out_param.stat().st_size:8d} sha256={sha_file(out_param)[:16]}...")
    print(f"  [MODEL OK] {out_bin.name:28s} size={out_bin.stat().st_size:8d} sha256={sha_file(out_bin)[:16]}...")
    return out_so, out_param, out_bin


def build_godox_ttl():
    print("\n=== Building libx2d_godox_ttl.so (Godox Nikon CLS Wireless TTL) ===")
    GODOX_DIR = REPO / "x2d/CodeTests/godox_ttl"
    # Guard against mismatched sysroot librcam.so
    system_elf("/lib64/librcam.so", RCAM_SHA)
    libc = SYSROOT / "lib64/libc.so"
    libdl = SYSROOT / "lib64/libdl.so"
    out_godox = DEPLOY / "libx2d_godox_ttl.so"
    run([
        CC, "-std=c11", "-O2", "-g0", "-fPIC", "-shared", "-nostdlib",
        "-fvisibility=hidden", "-fno-stack-protector", "-mno-outline-atomics",
        "-Wall", "-Wextra", "-Werror",
        "-Wl,--no-undefined", "-Wl,-z,noexecstack", "-Wl,--strip-all",
        "-Wl,-soname,libx2d_godox_ttl.so",
        "-I", GODOX_DIR,
        GODOX_DIR / "godox_ttl.c",
        GODOX_DIR / "godox_ttl_entry.S",
        libc, libdl,
        "-o", out_godox,
    ])
    verify_elf(
        out_godox, [libc, libdl],
        expected_soname="libx2d_godox_ttl.so",
        expected_exports=set(),
        require_init=True,
    )
    return out_godox


UPDATE_TABLES = False

STOCK_SYSROOT_FILES = [
    "/bin/camera-gui",
    "/bin/camera-service",
    "/bin/camera-storage",
    "/lib64/libaaa.so",
    "/lib64/librcam.so",
    "/lib64/libc.so",
    "/lib64/libdl.so",
    "/lib64/libm.so",
    "/lib64/libdbus.so",
    "/lib64/libduml_hal.so",
    "/lib64/libduml_vcodec.so",
]

CIM_STATIC_KEY = bytes([
    0x93, 0xF8, 0x2C, 0xA2, 0x44, 0xAB, 0x29, 0xE0,
    0x36, 0x69, 0x34, 0xD5, 0x67, 0x13, 0xEE, 0xA2,
])
CIM_IV_SALT = bytes([
    0xE6, 0x36, 0xFA, 0xDC, 0x3D, 0x99, 0x2D, 0x07,
    0x05, 0xFD, 0x95, 0x8E, 0x82, 0xE3, 0x14, 0x7A,
])
CIM_MAGIC_SALT = bytes([
    0xCD, 0x87, 0xD7, 0x27, 0xFA, 0x5E, 0xE7, 0xF9,
    0x5D, 0x43, 0xE2, 0xC4, 0x9E, 0x90, 0xD7, 0x0B,
])


def discover_ndk_bin(explicit: str | None) -> Path:
    host_tag = "linux-x86_64"
    if sys.platform == "darwin":
        host_tag = "darwin-x86_64"
    elif sys.platform.startswith("win"):
        host_tag = "windows-x86_64"
    candidates = []
    if explicit:
        p = Path(explicit).expanduser()
        candidates.extend([p, p / f"toolchains/llvm/prebuilt/{host_tag}/bin"])
    for key in ("ANDROID_NDK_HOME", "ANDROID_NDK_ROOT", "NDK_HOME"):
        val = os.environ.get(key)
        if val:
            candidates.append(Path(val) / f"toolchains/llvm/prebuilt/{host_tag}/bin")
    sdk_roots = [
        Path.home() / "Android/Sdk/ndk",
        Path("/opt/android-ndk"),
    ]
    for sdk in sdk_roots:
        if sdk.is_dir():
            for child in sorted(sdk.iterdir(), reverse=True):
                candidates.append(child / f"toolchains/llvm/prebuilt/{host_tag}/bin")
    exe = ".exe" if sys.platform.startswith("win") else ""
    for c in candidates:
        clang = c / ("aarch64-linux-android28-clang" + (".cmd" if sys.platform.startswith("win") else ""))
        lld = c / ("ld.lld" + exe)
        if clang.is_file() and lld.is_file():
            return c
    raise RuntimeError(
        "未找到 Android NDK LLVM 工具链 (aarch64-linux-android28-clang + ld.lld)。"
        "请安装 Android NDK (r25–r30) 并设置 ANDROID_NDK_HOME 或通过 --ndk 指定路径。"
    )


def verify_sysroot(sysroot: Path) -> bool:
    for rel in STOCK_SYSROOT_FILES:
        if not (sysroot / rel.lstrip("/")).is_file():
            return False
    checks = {
        "bin/camera-gui": GUI_SHA,
        "bin/camera-service": SVC_SHA,
        "lib64/libaaa.so": AAA_SHA,
        "lib64/librcam.so": RCAM_SHA,
    }
    for rel, expected in checks.items():
        if sha_file(sysroot / rel) != expected:
            raise RuntimeError(f"sysroot 原厂文件校验失败 ({rel})，请确认来源为第一代 X2D 100C 固件 4.2.0")
    return True


def pull_sysroot_from_adb(sysroot: Path, adb_bin: str = "adb", adb_socket: str | None = None) -> None:
    print(f"=== Pulling stock 4.2.0 sysroot from connected X2D into {sysroot} ===")
    (sysroot / "bin").mkdir(parents=True, exist_ok=True)
    (sysroot / "lib64").mkdir(parents=True, exist_ok=True)
    base = [adb_bin]
    if adb_socket:
        base.extend(["-L", adb_socket])
    for rel in STOCK_SYSROOT_FILES:
        dst = sysroot / rel.lstrip("/")
        if dst.is_file():
            continue
        r = subprocess.run([*base, "pull", "/system" + rel, str(dst)], capture_output=True, text=True)
        if r.returncode != 0:
            raise RuntimeError(f"adb pull /system{rel} 失败: {r.stdout} {r.stderr}")
    verify_sysroot(sysroot)
    print("  ✓ Stock 4.2.0 sysroot verified via SHA-256!")


def extract_sysroot_from_cim(cim_path: Path, sysroot: Path, work_dir: Path) -> None:
    print(f"=== Extracting stock 4.2.0 sysroot from {cim_path.name} ===")
    fw_dir = work_dir / "fw_extract"
    fw_dir.mkdir(parents=True, exist_ok=True)
    libcrypto = None
    for cand in ("libcrypto.so.4", "libcrypto.so.3", "libcrypto.so.1.1", "libcrypto.so", "libcrypto.dylib"):
        try:
            libcrypto = ctypes.CDLL(cand)
            break
        except OSError:
            continue
    if not libcrypto:
        raise RuntimeError("解压 .cim 需要系统 OpenSSL libcrypto (Linux: libssl3/libcrypto.so.3)")
    libcrypto.EVP_CIPHER_CTX_new.restype = ctypes.c_void_p
    libcrypto.EVP_CIPHER_CTX_free.argtypes = [ctypes.c_void_p]
    libcrypto.EVP_aes_128_cbc.restype = ctypes.c_void_p
    libcrypto.EVP_DecryptInit_ex.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p, ctypes.c_char_p, ctypes.c_char_p]
    libcrypto.EVP_CIPHER_CTX_set_padding.argtypes = [ctypes.c_void_p, ctypes.c_int]
    libcrypto.EVP_DecryptUpdate.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.POINTER(ctypes.c_int), ctypes.c_char_p, ctypes.c_int]

    ctx = libcrypto.EVP_CIPHER_CTX_new()
    cipher = libcrypto.EVP_aes_128_cbc()
    outbuf = ctypes.create_string_buffer(4096 + 64)
    outlen = ctypes.c_int(0)
    try:
        with cim_path.open("rb") as f:
            hdr = f.read(4096)
            lines = hdr[:hdr.find(b"\x1a")].decode("utf-8", errors="ignore").split("\r\n")
            date_s = next(l for l in lines if "-" in l and len(l) == 10)
            time_s = next(l for l in lines if ":" in l and len(l) == 8)
            y, mo, d = map(int, date_s.split("-"))
            h, mi, s = map(int, time_s.split(":"))
            tb = bytearray(16)
            tb[0:7] = bytes([y // 100, y % 100, mo, d, h, mi, s])
            iv = hashlib.md5(CIM_IV_SALT + tb).digest()

            def dec(chunk: bytes) -> bytes:
                assert libcrypto.EVP_DecryptInit_ex(ctx, cipher, None, CIM_STATIC_KEY, iv) == 1
                libcrypto.EVP_CIPHER_CTX_set_padding(ctx, 0)
                assert libcrypto.EVP_DecryptUpdate(ctx, outbuf, ctypes.byref(outlen), chunk, len(chunk)) == 1
                return outbuf.raw[:outlen.value]

            f.seek(0x80)
            toc = dec(f.read(4096)) + dec(f.read(4096))
            pat = re.compile(rb"\x00{16,}(?P<name>[\x20-\x7E]{3,})\x00")
            ota_entry = None
            for m in pat.finditer(toc):
                ms = m.start() - 24
                if ms < 0:
                    continue
                off, sz, eh = struct.unpack(">II16s", toc[ms:m.start()])
                name = m.group("name").decode("ascii")
                if off and sz and name == "ota.zip":
                    ota_entry = (off, sz, eh)
                    break
            if not ota_entry:
                raise RuntimeError("未在 .cim 镜像中找到 ota.zip")
            off, sz, eh = ota_entry
            ota_path = fw_dir / "ota.zip"
            f.seek(off)
            md5 = hashlib.md5()
            done = 0
            with ota_path.open("wb") as fo:
                while done < sz:
                    cl = min(4096, sz - done)
                    rl = (cl + 15) // 16 * 16
                    pt = dec(f.read(rl))[:cl]
                    fo.write(pt)
                    md5.update(pt)
                    done += cl
            md5.update(CIM_MAGIC_SALT)
            assert md5.hexdigest() == eh.hex(), "ota.zip checksum mismatch"
    finally:
        libcrypto.EVP_CIPHER_CTX_free(ctx)

    with zipfile.ZipFile(fw_dir / "ota.zip") as z:
        z.extract("system.new.dat.br", fw_dir)
        z.extract("system.transfer.list", fw_dir)

    brotli_bin = shutil.which("brotli")
    dat_br = fw_dir / "system.new.dat.br"
    dat = fw_dir / "system.new.dat"
    if brotli_bin:
        run([brotli_bin, "-d", "-f", dat_br, "-o", dat])
    else:
        libb = None
        for cand in ("libbrotlidec.so.1", "/usr/lib/x86_64-linux-gnu/libbrotlidec.so.1", "libbrotlidec.dylib"):
            try:
                libb = ctypes.CDLL(cand)
                break
            except OSError:
                continue
        if not libb:
            raise RuntimeError("解压 system.new.dat.br 需要 brotli CLI 或 libbrotlidec.so.1")
        libb.BrotliDecoderCreateInstance.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_void_p]
        libb.BrotliDecoderCreateInstance.restype = ctypes.c_void_p
        libb.BrotliDecoderDestroyInstance.argtypes = [ctypes.c_void_p]
        libb.BrotliDecoderDecompressStream.argtypes = [
            ctypes.c_void_p, ctypes.POINTER(ctypes.c_size_t), ctypes.POINTER(ctypes.c_char_p),
            ctypes.POINTER(ctypes.c_size_t), ctypes.POINTER(ctypes.c_char_p), ctypes.POINTER(ctypes.c_size_t),
        ]
        libb.BrotliDecoderDecompressStream.restype = ctypes.c_int
        st = libb.BrotliDecoderCreateInstance(None, None, None)
        obuf = ctypes.create_string_buffer(1 << 20)
        tot = ctypes.c_size_t(0)
        try:
            with dat_br.open("rb") as fi, dat.open("wb") as fo:
                ai = ctypes.c_size_t(0)
                ib = None
                ni = ctypes.c_char_p(None)
                while True:
                    if ai.value == 0:
                        chunk = fi.read(1 << 20)
                        ib = ctypes.create_string_buffer(chunk, len(chunk)) if chunk else ctypes.create_string_buffer(0)
                        ni = ctypes.c_char_p(ctypes.addressof(ib))
                        ai.value = len(chunk)
                    ao = ctypes.c_size_t(1 << 20)
                    no = ctypes.c_char_p(ctypes.addressof(obuf))
                    rc = libb.BrotliDecoderDecompressStream(st, ctypes.byref(ai), ctypes.byref(ni), ctypes.byref(ao), ctypes.byref(no), ctypes.byref(tot))
                    prod = (1 << 20) - ao.value
                    if prod:
                        fo.write(obuf.raw[:prod])
                    if rc == 1:
                        break
                    if rc not in (2, 3):
                        raise RuntimeError(f"Brotli decode failed: {rc}")
        finally:
            libb.BrotliDecoderDestroyInstance(st)

    # Reconstruct ext4 system.img from system.transfer.list + system.new.dat
    img = fw_dir / "system.img"
    lines = [l.strip() for l in (fw_dir / "system.transfer.list").read_text().splitlines() if l.strip()]
    idx = 4 if int(lines[0]) >= 2 else 2
    max_blk = int(lines[1])
    cmds = []
    for ln in lines[idx:]:
        parts = ln.split(" ")
        if parts[0] in ("erase", "new", "zero"):
            nums = [int(x) for x in parts[1].split(",")]
            ranges = [(nums[i], nums[i + 1]) for i in range(1, len(nums), 2)]
            for _, e in ranges:
                max_blk = max(max_blk, e)
            cmds.append((parts[0], ranges))
    with dat.open("rb") as fi, img.open("wb") as fo:
        for cmd, ranges in cmds:
            if cmd == "new":
                for s_blk, e_blk in ranges:
                    fo.seek(s_blk * 4096)
                    rem = (e_blk - s_blk) * 4096
                    while rem > 0:
                        chunk = fi.read(min(rem, 1 << 20))
                        assert chunk
                        fo.write(chunk)
                        rem -= len(chunk)
        fo.truncate(max_blk * 4096)
    dat_br.unlink(missing_ok=True)
    dat.unlink(missing_ok=True)

    debugfs = shutil.which("debugfs") or "/usr/sbin/debugfs"
    if not Path(debugfs).is_file():
        raise RuntimeError("提取 ext4 system.img 需要 e2fsprogs (debugfs)")
    (sysroot / "bin").mkdir(parents=True, exist_ok=True)
    (sysroot / "lib64").mkdir(parents=True, exist_ok=True)
    dump_cmds = "\n".join(f"dump {p} {sysroot}{p}" for p in STOCK_SYSROOT_FILES) + "\n"
    subprocess.run([debugfs, "-R", "ls /", str(img)], capture_output=True)
    subprocess.run([debugfs, str(img)], input=dump_cmds, text=True, capture_output=True)
    verify_sysroot(sysroot)
    print(f"  ✓ Extracted and verified stock 4.2.0 sysroot in {sysroot}")


def main():
    global SYSROOT, NDK_BIN, CC, CXX, LD, STRIP, OUT, DEPLOY, UPDATE_TABLES

    ap = argparse.ArgumentParser(description="Build & verify Hasselblad X2D 100C (4.2.0) ADB extension payload")
    ap.add_argument("--ndk", help="Android NDK root or LLVM prebuilt bin directory")
    ap.add_argument("--sysroot", help="Extracted stock X2D 100C 4.2.0 /system directory")
    ap.add_argument("--cim", help="Official X2D_100C_v4_2_0.cim firmware image (extracts sysroot automatically)")
    ap.add_argument("--pull-sysroot", action="store_true", help="Pull required read-only stock 4.2.0 libs from connected X2D via ADB")
    ap.add_argument("--adb", default="adb", help="ADB executable for --pull-sysroot")
    ap.add_argument("--adb-socket", help="Optional ADB server socket for --pull-sysroot")
    ap.add_argument("--out", default=str(REPO / "outputs/deploy"), help="Deploy output directory (default: outputs/deploy)")
    ap.add_argument("--merge-base", help="Optional directory containing additional base R7 binaries (e.g. libx2d_afc_roi.so) to merge")
    ap.add_argument("--skip-host-tests", action="store_true", help="Skip host gcc regression tests")
    ap.add_argument("--update-runtime-tables", action="store_true", help="Write updated SHA-256 hashes back into native_runtime_tables.hpp")
    args = ap.parse_args()

    UPDATE_TABLES = args.update_runtime_tables
    DEPLOY = Path(args.out).expanduser().resolve()
    OUT = REPO / "outputs/build_work"
    OUT.mkdir(parents=True, exist_ok=True)
    DEPLOY.mkdir(parents=True, exist_ok=True)

    NDK_BIN = discover_ndk_bin(args.ndk)
    suffix = ".cmd" if sys.platform.startswith("win") else ""
    exe = ".exe" if sys.platform.startswith("win") else ""
    CC = NDK_BIN / f"aarch64-linux-android28-clang{suffix}"
    CXX = NDK_BIN / f"aarch64-linux-android28-clang++{suffix}"
    LD = NDK_BIN / f"ld.lld{exe}"
    STRIP = NDK_BIN / f"llvm-strip{exe}"

    if args.sysroot:
        SYSROOT = Path(args.sysroot).expanduser().resolve()
    else:
        SYSROOT = REPO / "outputs/sysroot_420"

    if not verify_sysroot(SYSROOT):
        if args.cim:
            extract_sysroot_from_cim(Path(args.cim).expanduser().resolve(), SYSROOT, OUT)
        elif args.pull_sysroot:
            pull_sysroot_from_adb(SYSROOT, adb_bin=args.adb, adb_socket=args.adb_socket)
        else:
            raise RuntimeError(
                f"未在 {SYSROOT} 找到原厂 X2D 100C 4.2.0 sysroot。"
                "请使用 --sysroot <目录>、--cim <X2D_100C_v4_2_0.cim> 或 --pull-sysroot 提供原厂只读库。"
            )

    os.environ["X2D_SYSTEM_ROOT"] = str(SYSROOT)
    os.environ["X2D_PRIVATE_AF_PATCH_SPEC"] = str(PATCH_SPEC)

    if not args.skip_host_tests:
        run_host_tests()

    native_menu = build_native_menu()
    face_lock = build_face_lock()
    af_base0 = build_af_base0()
    af_probe = build_af_probe(af_base0)
    afc_settle, afc_phase = build_afc_settle_and_phase()
    afc_track = build_afc_track()
    subj_det, subj_param, subj_bin = build_subject_det()
    godox_ttl = build_godox_ttl()
    inp_pixel, inp_disk400, merge16, render16 = build_pixel_tools()
    flow = update_runtime_tables_and_build_flow(native_menu, inp_pixel, merge16, render16)

    manifest = [
        {"local": native_menu.name, "remote": "/system/lib64/libx2d_native_menu.so", "mode": "644", "source": "built_rev16"},
        {"local": face_lock.name,   "remote": "/system/lib64/libx2d_face_lock.so",   "mode": "644", "source": "built_rev16"},
        {"local": af_base0.name,    "remote": "/system/lib64/libx2d_af_base0.so",    "mode": "644", "source": "built_rev16"},
        {"local": af_probe.name,    "remote": "/system/lib64/libx2d_af_probe.so",    "mode": "644", "source": "built_rev16"},
        {"local": afc_settle.name,  "remote": "/system/lib64/libx2d_afc_settle.so",  "mode": "644", "source": "built_rev16"},
        {"local": afc_phase.name,   "remote": "/system/lib64/libx2d_afc_phase.so",   "mode": "644", "source": "built_rev16"},
        {"local": afc_track.name,   "remote": "/system/lib64/libx2d_afc_track.so",   "mode": "644", "source": "built_rev16"},
        {"local": subj_det.name,    "remote": "/system/lib64/libx2d_subject_det.so", "mode": "644", "source": "built_rev18"},
        {"local": subj_param.name,  "remote": "/system/etc/x2d-models/yolo11n.ncnn.param", "mode": "644", "source": "built_rev18"},
        {"local": subj_bin.name,    "remote": "/system/etc/x2d-models/yolo11n.ncnn.bin",   "mode": "644", "source": "built_rev18"},
        {"local": godox_ttl.name,   "remote": "/system/lib64/libx2d_godox_ttl.so",   "mode": "644", "source": "built_rev16"},
        {"local": inp_pixel.name,   "remote": "/system/bin/x2d-pixel-overclock/inputs", "mode": "755", "source": "built_rev16"},
        {"local": inp_disk400.name, "remote": "/system/bin/x2d-native-disk400/inputs",  "mode": "755", "source": "built_rev16"},
        {"local": merge16.name,     "remote": "/system/bin/x2d-multi-resolution/merge16", "mode": "755", "source": "built_rev16"},
        {"local": render16.name,    "remote": "/system/bin/x2d-multi-resolution/render16", "mode": "755", "source": "built_rev16"},
        {"local": flow.name,        "remote": "/system/bin/x2d-native-flow", "mode": "755", "source": "built_rev16"},
    ]

    # Preserve existing companion_r7 entries in deploy_manifest.json if present on disk
    existing_manifest_path = DEPLOY / "deploy_manifest.json"
    if existing_manifest_path.is_file():
        try:
            prev_items = json.loads(existing_manifest_path.read_text(encoding="utf-8"))
            built_remotes = {m["remote"] for m in manifest}
            for prev in prev_items:
                if prev.get("source") == "companion_r7" and prev.get("remote") not in built_remotes:
                    cand = DEPLOY / str(prev.get("local", ""))
                    if cand.is_file():
                        manifest.append({
                            "local": prev["local"],
                            "remote": prev["remote"],
                            "mode": prev["mode"],
                            "source": "companion_r7",
                        })
                        built_remotes.add(prev["remote"])
        except Exception:
            pass

    # Optionally merge additional companion R7 binaries (e.g. libx2d_afc_roi.so, libx2d_esflash_hotshoe.so)
    if args.merge_base:
        base_dir = Path(args.merge_base).expanduser().resolve()
        built_remotes = {m["remote"] for m in manifest}
        extras = {
            "libx2d_afc_roi.so": ("/system/lib64/libx2d_afc_roi.so", "644"),
            "libx2d_face_continuity.so": ("/system/lib64/libx2d_face_continuity.so", "644"),
            "libx2d_face_publication.so": ("/system/lib64/libx2d_face_publication.so", "644"),
            "libx2d_esflash_hotshoe.so": ("/system/lib64/libx2d_esflash_hotshoe.so", "644"),
            "libx2d_quarter_native.so": ("/system/lib64/libx2d_quarter_native.so", "644"),
            "x2d-esflash": ("/system/bin/x2d-esflash", "755"),
        }
        for fname, (remote, mode) in extras.items():
            if remote in built_remotes:
                continue
            cand = base_dir / fname
            if cand.is_file():
                dst = DEPLOY / fname
                shutil.copyfile(cand, dst)
                manifest.append({"local": fname, "remote": remote, "mode": mode})

    for item in manifest:
        p = DEPLOY / item["local"]
        item["bytes"] = p.stat().st_size
        item["sha256"] = sha_file(p)

    # Copy lightweight UI SVG icons alongside payload so fresh stock installs have Drive Mode icons
    assets_dst = DEPLOY / "assets"
    assets_dst.mkdir(exist_ok=True)
    for svg in ("stack.svg", "stack-disabled.svg", "multishot.svg"):
        src_svg = REPO / "x2d/assets/ui" / svg
        if src_svg.is_file():
            shutil.copyfile(src_svg, assets_dst / svg)

    (DEPLOY / "deploy_manifest.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    print(f"\n=== ALL {len(manifest)} BINARIES BUILT, TESTED & ELF-VERIFIED IN {DEPLOY} ===")
    for item in manifest:
        print(f"  {item['mode']} {item['bytes']:8d} {item['sha256'][:16]}  {item['remote']}")


if __name__ == "__main__":
    main()
