#!/usr/bin/env bash
# Hasselblad X2D 100C (Firmware 4.2.0) One-Click ADB Installer (Linux / macOS / WSL2)
# Usage:
#   ./install.sh                  # One-click full install (4.2.0 check + stock baseline check + confirm)
#   ./install.sh --dry-run        # Read-only dry-run against connected camera (zero writes)
#   ./install.sh --simulate-stock # Offline dry-run simulating a pure stock 4.2.0 camera
#   ./install.sh --tui            # Launch interactive TUI (diagnostics, quick settings, uninstall)
#   ./install.sh --diagnose       # Read-only health diagnostics
#   ./install.sh --uninstall      # Safely uninstall extensions & restore stock init configs
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TUI_SCRIPT="$SCRIPT_DIR/scripts/x2d_adb_tui.py"
LOCAL_ADB_DIR="$SCRIPT_DIR/.tools/platform-tools"

# 1. Check Python 3.9+
PYTHON_BIN=""
for cand in python3 python; do
    if command -v "$cand" >/dev/null 2>&1; then
        if "$cand" -c 'import sys; sys.exit(0 if sys.version_info >= (3, 9) else 1)' 2>/dev/null; then
            PYTHON_BIN="$cand"
            break
        fi
    fi
done

if [ -z "$PYTHON_BIN" ]; then
    echo "[ERROR] Python 3.9+ is required. Please install Python 3 first:" >&2
    echo "  Ubuntu/Debian: sudo apt-get install python3" >&2
    echo "  macOS:         brew install python3" >&2
    exit 1
fi

# 2. Locate system adb, or auto-install Google Android platform-tools locally into .tools/
find_adb() {
    if command -v adb >/dev/null 2>&1; then
        command -v adb
        return 0
    fi
    local candidates=(
        "$LOCAL_ADB_DIR/adb"
        "${ANDROID_HOME:-}/platform-tools/adb"
        "${ANDROID_SDK_ROOT:-}/platform-tools/adb"
        "$HOME/Android/Sdk/platform-tools/adb"
        "$HOME/Library/Android/sdk/platform-tools/adb"
    )
    for c in "${candidates[@]}"; do
        if [ -n "$c" ] && [ -x "$c" ]; then
            echo "$c"
            return 0
        fi
    done
    return 1
}

install_local_adb() {
    local os_name url zip_path
    os_name="$(uname -s)"
    case "$os_name" in
        Linux*)  url="https://dl.google.com/android/repository/platform-tools-latest-linux.zip" ;;
        Darwin*) url="https://dl.google.com/android/repository/platform-tools-latest-darwin.zip" ;;
        *)
            echo "[ERROR] Unsupported OS for auto-downloading adb: $os_name. Please install adb manually." >&2
            return 1
            ;;
    esac

    mkdir -p "$SCRIPT_DIR/.tools"
    zip_path="$SCRIPT_DIR/.tools/platform-tools.zip"
    echo "[INFO] System 'adb' not found. Downloading official Android platform-tools to $LOCAL_ADB_DIR ..."
    if command -v curl >/dev/null 2>&1; then
        curl -fSL --progress-bar "$url" -o "$zip_path"
    elif command -v wget >/dev/null 2>&1; then
        wget -O "$zip_path" "$url"
    else
        "$PYTHON_BIN" -c "import urllib.request, sys; urllib.request.urlretrieve(sys.argv[1], sys.argv[2])" "$url" "$zip_path"
    fi

    rm -rf "$LOCAL_ADB_DIR"
    "$PYTHON_BIN" -m zipfile -e "$zip_path" "$SCRIPT_DIR/.tools"
    rm -f "$zip_path"
    chmod +x "$LOCAL_ADB_DIR/adb"
    echo "[OK] Installed local adb: $LOCAL_ADB_DIR/adb"
    echo "$LOCAL_ADB_DIR/adb"
}

# Only require adb when not running offline modes (--simulate-stock / --self-test / --help)
NEED_ADB=1
for arg in "$@"; do
    case "$arg" in
        --simulate-stock|--self-test|-h|--help) NEED_ADB=0 ;;
    esac
done

ADB_ARGS=()
if [ "$NEED_ADB" -eq 1 ]; then
    if ADB_BIN="$(find_adb)"; then
        ADB_ARGS=(--adb "$ADB_BIN")
    else
        ADB_BIN="$(install_local_adb | tail -n 1)"
        if [ ! -x "$ADB_BIN" ]; then
            echo "[ERROR] Failed to install local adb. Please install Android platform-tools manually." >&2
            exit 1
        fi
        ADB_ARGS=(--adb "$ADB_BIN")
    fi
fi

# 3. Default to one-click --install when called with no arguments; support --tui for interactive menu
PASS_ARGS=()
USE_TUI=0
HAS_MODE=0
for arg in "$@"; do
    case "$arg" in
        --tui)
            USE_TUI=1
            HAS_MODE=1
            ;;
        --install|--dry-run|--simulate-stock|--diagnose|--cleanup|--uninstall|--enable-adb|--self-test|-h|--help|--set-afc-response|--set-3d-tracking|--set-liveview-timeout)
            HAS_MODE=1
            PASS_ARGS+=("$arg")
            ;;
        *)
            PASS_ARGS+=("$arg")
            ;;
    esac
done

if [ "$HAS_MODE" -eq 0 ]; then
    PASS_ARGS=(--install "${PASS_ARGS[@]}")
fi

exec "$PYTHON_BIN" "$TUI_SCRIPT" "${ADB_ARGS[@]}" "${PASS_ARGS[@]}"
