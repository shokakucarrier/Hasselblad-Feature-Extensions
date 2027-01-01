# Hasselblad X2D 100C Feature Extensions (Firmware 4.2.0)
# Unified developer entry point wrapping Python build/test/install scripts.

SHELL := /usr/bin/env bash
.DEFAULT_GOAL := help

PYTHON ?= python3
CC ?= cc
NDK ?= $(or $(ANDROID_NDK_HOME),$(ANDROID_NDK_ROOT))
NCNN ?= $(X2D_NCNN_ARM64)
CIM ?=
SYSROOT ?=
PULL_SYSROOT ?=
OUT ?= outputs/deploy
PAYLOAD ?=
BUILD_FLAGS ?=

HOST_TEST_DIR := outputs/build_work/host_tests

.PHONY: help check manifest test test-host self-test simulate \
        build build-fast build-sysroot \
        tui install dry-run diagnose uninstall clean

help: ## Show available targets and common variables
	@printf "Hasselblad X2D 100C Feature Extensions — Developer Makefile\n\n"
	@printf "Usage:\n  make <target> [VAR=value ...]\n\n"
	@printf "Targets:\n"
	@awk 'BEGIN {FS = ":.*## "} /^[a-zA-Z0-9_-]+:.*## / {printf "  \033[36m%-15s\033[0m %s\n", $$1, $$2}' $(MAKEFILE_LIST)
	@printf "\nCommon variables:\n"
	@printf "  CIM=/path/to/X2D_100C_v4_2_0.cim   Official 4.2.0 firmware (auto-extracts sysroot)\n"
	@printf "  SYSROOT=/path/to/sysroot           Existing extracted 4.2.0 /system directory\n"
	@printf "  PULL_SYSROOT=1                     Pull read-only 4.2.0 libs from connected camera via ADB\n"
	@printf "  NDK=/path/to/android-ndk           Android NDK root or LLVM bin (defaults to ANDROID_NDK_HOME)\n"
	@printf "  NCNN=/path/to/ncnn-arm64           Tencent ncnn arm64-v8a dir (defaults to X2D_NCNN_ARM64)\n"
	@printf "  OUT=outputs/deploy                 Deploy output directory\n"
	@printf "  PAYLOAD=/path/to/bundle.zip        Payload dir or .zip bundle for simulate\n"

check: ## Verify source-files.json manifest, UTF-8, Python/JSON syntax & doc links
	$(PYTHON) scripts/check_sources.py

manifest: ## Regenerate source-files.json SHA-256 manifest from current working tree
	$(PYTHON) -c '\
import hashlib, json; \
from pathlib import Path; \
import scripts.check_sources as cs; \
root = Path(".").resolve(); \
actual = cs.files(root); \
manifest = {k: hashlib.sha256(p.read_bytes()).hexdigest() for k, p in sorted(actual.items())}; \
(root / "source-files.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n", encoding="utf-8"); \
print(f"Updated source-files.json ({len(manifest)} entries)")'

self-test: ## Run offline installer protocol & helper self-tests
	./install.sh --self-test

simulate: ## Run offline stock 4.2.0 install simulation (zero camera needed)
	@payload="$(PAYLOAD)"; \
	if [ -z "$$payload" ] && [ ! -f "outputs/deploy/x2d-esflash" ]; then \
		latest=$$(ls -1t outputs/Hasselblad-Feature-Extensions-*.bundle.zip 2>/dev/null | head -n 1); \
		if [ -n "$$latest" ]; then payload="$$latest"; fi; \
	fi; \
	if [ -n "$$payload" ]; then ./install.sh --simulate-stock --payload "$$payload"; else ./install.sh --simulate-stock; fi

test-host: ## Run host C unit tests & Rev 28 AF-C closed-loop virtual focus simulator
	@mkdir -p $(HOST_TEST_DIR)
	$(CC) -std=c11 -O2 -Wall -Wextra -Werror -Ix2d/src/afc_observer -Ix2d/src/subject_det \
		x2d/src/afc_observer/test_afc_tracking.c -lm -o $(HOST_TEST_DIR)/test_afc_tracking
	$(HOST_TEST_DIR)/test_afc_tracking
	$(CC) -std=c11 -O2 -Wall -Wextra -Werror -Ix2d/src/godox_ttl \
		x2d/src/godox_ttl/test_godox_ttl.c -o $(HOST_TEST_DIR)/test_godox_ttl
	$(HOST_TEST_DIR)/test_godox_ttl
	$(CC) -std=c11 -O2 -Wall -Wextra -Ix2d/src/mta_share \
		x2d/src/mta_share/test_mta_share.c -lpthread -o $(HOST_TEST_DIR)/test_mta_share
	$(HOST_TEST_DIR)/test_mta_share
	$(CC) -std=c11 -O2 -Wall -Wextra \
		x2d/src/airdrop_share/tests/test_airdrop_awdl.c -lpthread -o $(HOST_TEST_DIR)/test_airdrop_awdl
	$(HOST_TEST_DIR)/test_airdrop_awdl
	$(CC) -std=c11 -O2 -Wall -Wextra \
		x2d/src/airdrop_share/tests/test_airdrop_share.c -lz -ldl -lpthread -o $(HOST_TEST_DIR)/test_airdrop_share
	$(HOST_TEST_DIR)/test_airdrop_share
	$(PYTHON) x2d/src/afc_observer/sim/run_afc_benchmark.py

test: check self-test test-host ## Run all offline checks, installer self-tests & host unit tests

build: ## Cross-compile all AArch64 ELFs, run host tests & ELF verification
	@args=(); \
	if [ -n "$(NDK)" ]; then args+=(--ndk "$(NDK)"); fi; \
	if [ -n "$(CIM)" ]; then \
		args+=(--cim "$(CIM)"); \
	elif [ -n "$(SYSROOT)" ]; then \
		args+=(--sysroot "$(SYSROOT)"); \
	elif [ -n "$(PULL_SYSROOT)" ]; then \
		args+=(--pull-sysroot); \
	elif [ -d "outputs/sysroot_420/lib64" ]; then \
		args+=(--sysroot "outputs/sysroot_420"); \
	else \
		echo "[ERROR] No 4.2.0 sysroot found. Specify one of:" >&2; \
		echo "  make build CIM=/path/to/X2D_100C_v4_2_0.cim" >&2; \
		echo "  make build SYSROOT=/path/to/extracted_system" >&2; \
		echo "  make build PULL_SYSROOT=1" >&2; \
		exit 1; \
	fi; \
	if [ -n "$(OUT)" ]; then args+=(--out "$(OUT)"); fi; \
	if [ -n "$(NCNN)" ]; then export X2D_NCNN_ARM64="$(NCNN)"; fi; \
	$(PYTHON) scripts/build_x2d_payload.py "$${args[@]}" $(BUILD_FLAGS)

build-fast: ## Cross-compile all AArch64 ELFs skipping host regression tests
	@$(MAKE) build BUILD_FLAGS="--skip-host-tests $(BUILD_FLAGS)"

build-sysroot: ## Enable camera ADB and pull read-only 4.2.0 sysroot before building
	./install.sh --enable-adb
	@$(MAKE) build PULL_SYSROOT=1

tui: ## Launch interactive ADB installer TUI
	./install.sh

install: ## Run one-click ADB install against connected X2D 100C (4.2.0)
	./install.sh --install

dry-run: ## Read-only dry-run against connected camera (zero writes)
	./install.sh --dry-run

diagnose: ## Run read-only camera health diagnostics
	./install.sh --diagnose

uninstall: ## Uninstall extensions and restore pure stock 4.2.0
	./install.sh --uninstall

clean: ## Remove temporary host test binaries & build scratch (keeps sysroot & bundles)
	rm -rf outputs/build_work
