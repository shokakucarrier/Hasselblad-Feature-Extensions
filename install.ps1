<#
.SYNOPSIS
    Hasselblad X2D 100C (Firmware 4.2.0) One-Click ADB Installer (Windows PowerShell)
.DESCRIPTION
    Single-file entrypoint for installing the full X2D 100C 4.2.0 Rev 16 extension suite.
    - Requires Python 3.9+ on PATH (or py -3 launcher).
    - Uses system adb.exe if available; otherwise automatically downloads official Google
      Android platform-tools locally into .\.tools\platform-tools\.
    - Default (no args): runs one-click full install with 4.2.0 firmware & full-disk stock
      baseline verification and interactive confirmation.
    - Supports --dry-run, --simulate-stock, --tui, --diagnose, --uninstall, --yes, --help.
#>
[CmdletBinding()]
param(
    [Parameter(ValueFromRemainingArguments = $true)]
    [string[]]$ExtraArgs
)

$ErrorActionPreference = "Stop"
$ScriptDir = Split-Path -Parent $MyInvocation.MyCommand.Path
$TuiScript = Join-Path $ScriptDir "scripts\x2d_adb_tui.py"
$ToolsDir  = Join-Path $ScriptDir ".tools"
$LocalAdb  = Join-Path $ToolsDir "platform-tools\adb.exe"

# 1. Locate Python 3.9+
$PythonCmd = $null
$PythonPrefix = @()
foreach ($cand in @(
    @{ Cmd = "python";  Prefix = @() },
    @{ Cmd = "python3"; Prefix = @() },
    @{ Cmd = "py";      Prefix = @("-3") }
)) {
    if (Get-Command $cand.Cmd -ErrorAction SilentlyContinue) {
        try {
            & $cand.Cmd @($cand.Prefix + @("-c", "import sys; sys.exit(0 if sys.version_info >= (3, 9) else 1)")) 2>$null
            if ($LASTEXITCODE -eq 0) {
                $PythonCmd = $cand.Cmd
                $PythonPrefix = $cand.Prefix
                break
            }
        } catch {}
    }
}

if (-not $PythonCmd) {
    Write-Host "[ERROR] Python 3.9+ is required. Please install Python 3 from https://www.python.org/downloads/ (check 'Add Python to PATH')." -ForegroundColor Red
    exit 1
}

# 2. Locate system adb.exe or download official Google Android platform-tools locally
function Find-Adb {
    $inPath = Get-Command "adb.exe" -ErrorAction SilentlyContinue
    if ($inPath) { return $inPath.Source }
    $candidates = @(
        $LocalAdb,
        (Join-Path $env:LOCALAPPDATA "Android\Sdk\platform-tools\adb.exe"),
        (Join-Path $env:USERPROFILE "AppData\Local\Android\Sdk\platform-tools\adb.exe")
    )
    if ($env:ANDROID_HOME)     { $candidates += (Join-Path $env:ANDROID_HOME "platform-tools\adb.exe") }
    if ($env:ANDROID_SDK_ROOT) { $candidates += (Join-Path $env:ANDROID_SDK_ROOT "platform-tools\adb.exe") }
    foreach ($c in $candidates) {
        if ($c -and (Test-Path $c)) { return $c }
    }
    return $null
}

function Install-LocalAdb {
    $url = "https://dl.google.com/android/repository/platform-tools-latest-windows.zip"
    New-Item -ItemType Directory -Force -Path $ToolsDir | Out-Null
    $zipPath = Join-Path $ToolsDir "platform-tools.zip"
    Write-Host "[INFO] System 'adb.exe' not found. Downloading official Android platform-tools to $ToolsDir\platform-tools ..." -ForegroundColor Cyan
    [Net.ServicePointManager]::SecurityProtocol = [Net.SecurityProtocolType]::Tls12
    Invoke-WebRequest -Uri $url -OutFile $zipPath -UseBasicParsing
    $extractDir = Join-Path $ToolsDir "platform-tools"
    if (Test-Path $extractDir) { Remove-Item -Recurse -Force $extractDir }
    Expand-Archive -Path $zipPath -DestinationPath $ToolsDir -Force
    Remove-Item -Force $zipPath -ErrorAction SilentlyContinue
    if (-not (Test-Path $LocalAdb)) {
        throw "Downloaded platform-tools archive did not contain adb.exe"
    }
    Write-Host "[OK] Installed local adb: $LocalAdb" -ForegroundColor Green
    return $LocalAdb
}

if (-not $ExtraArgs) { $ExtraArgs = @() }
$NeedAdb = $true
$HasMode = $false
$PassArgs = @()
foreach ($a in $ExtraArgs) {
    if ($a -in @("--simulate-stock", "--self-test", "-h", "--help")) {
        $NeedAdb = $false
    }
    if ($a -eq "--tui") {
        $HasMode = $true
        continue
    }
    if ($a -in @("--install", "--dry-run", "--simulate-stock", "--diagnose", "--cleanup", "--uninstall", "--enable-adb", "--self-test", "-h", "--help", "--set-afc-response", "--set-3d-tracking", "--set-liveview-timeout")) {
        $HasMode = $true
    }
    $PassArgs += $a
}

$AdbArgs = @()
if ($NeedAdb) {
    $AdbBin = Find-Adb
    if (-not $AdbBin) {
        $AdbBin = Install-LocalAdb
    }
    $AdbArgs = @("--adb", $AdbBin)
}

if (-not $HasMode) {
    $PassArgs = @("--install") + $PassArgs
}

& $PythonCmd @($PythonPrefix + @($TuiScript) + $AdbArgs + $PassArgs)
exit $LASTEXITCODE
