# Builds and runs the host boot-journal tests (T1-T3: flash stand, codec, scanner).
# Usage: powershell -NoProfile -File test\run_boot_journal_tests.ps1 [-Profile Quick]
param([string]$Profile = "Quick")
$ErrorActionPreference = "Stop"

$root = Split-Path -Parent $PSScriptRoot
$cc = "gcc"

$gcc = Get-Command $cc -ErrorAction SilentlyContinue
if (-not $gcc) {
  Write-Host "gcc not found in PATH"
  exit 1
}
& $cc --version | Select-Object -First 1

$build = Join-Path $root "test/boot_journal/build"
New-Item -ItemType Directory -Force $build | Out-Null
$exe = Join-Path $build "boot_journal_runner.exe"

$includes = @("-I", (Join-Path $root "test/boot_journal"), "-I", (Join-Path $root "test/boot_journal/core"))
$sources = @(
  "test/boot_journal/runner.c",
  "test/boot_journal/test_flash_model.c",
  "test/boot_journal/test_record.c",
  "test/boot_journal/test_recovery.c",
  "test/boot_journal/test_powercut.c",
  "test/boot_journal/test_campaign.c",
  "test/boot_journal/test_full.c",
  "test/boot_journal/flash_model.c",
  "test/boot_journal/fixtures.c",
  "test/boot_journal/oracle.c",
  "test/boot_journal/core/boot_record.c",
  "test/boot_journal/core/boot_journal.c"
) | ForEach-Object { Join-Path $root $_ }

& $cc -std=c11 -Wall -Wextra -Werror @includes @sources -o $exe
if ($LASTEXITCODE -ne 0) {
  Write-Host "COMPILE FAILED"
  exit 1
}

& $exe $Profile
exit $LASTEXITCODE
