# Runs all host tests of the firmware (GCC required).
# Usage: powershell -ExecutionPolicy Bypass -File test\run_host_tests.ps1
$ErrorActionPreference = "Stop"

$root = Split-Path -Parent $PSScriptRoot
$inc  = Join-Path $root "Inc"
$cc   = "gcc"

$tests = @(
  @{ Name = "frame_parser";   Src = "Src/frame_parser.c";   Test = "test/frame_parser_test.c" },
  @{ Name = "dma_ring";       Src = "Src/dma_ring.c";       Test = "test/dma_ring_test.c" },
  @{ Name = "control_safety"; Src = "Src/control_safety.c"; Test = "test/control_safety_test.c" },
  @{ Name = "arm_session";    Src = "Src/arm_session.c";    Test = "test/arm_session_test.c" },
  @{ Name = "crc16";          Src = "Src/crc16.c";          Test = "test/crc16_test.c" }
)

$failed = 0
foreach ($t in $tests) {
  Write-Host ("=== " + $t.Name + " ===")
  $exe = Join-Path $root ("test/" + $t.Name + "_test.exe")
  & $cc -Wall -Wextra -I $inc (Join-Path $root $t.Test) (Join-Path $root $t.Src) -o $exe
  if ($LASTEXITCODE -ne 0) {
    Write-Host "COMPILE FAILED"
    $failed++
    continue
  }
  & $exe
  if ($LASTEXITCODE -ne 0) {
    $failed++
  } else {
    Remove-Item $exe -ErrorAction SilentlyContinue
  }
}

if ($failed -ne 0) {
  Write-Host "$failed test(s) failed"
  exit 1
}

# Boot journal host model (T1-T6), kept as a separate call so the five sets
# above keep their own executables and output.
Write-Host "=== boot_journal (Quick) ==="
& powershell -NoProfile -ExecutionPolicy Bypass -File (Join-Path $PSScriptRoot "run_boot_journal_tests.ps1") -Profile Quick
if ($LASTEXITCODE -ne 0) {
  Write-Host "boot journal tests failed"
  exit 1
}

Write-Host "All host tests passed"
