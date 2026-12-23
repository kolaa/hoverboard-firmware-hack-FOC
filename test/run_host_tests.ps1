# Runs the minimal host test set for the remaining firmware modules (GCC required).
# Usage: powershell -ExecutionPolicy Bypass -File test\run_host_tests.ps1 [-Filter board_]
param([string]$Filter = "")
$ErrorActionPreference = "Stop"

$root = Split-Path -Parent $PSScriptRoot
$inc  = Join-Path $root "Inc"
$cc   = "gcc"

# Each entry: Test = main source, Src = extra sources, Inc = extra include dirs,
# Cflags = extra compiler flags, Args = arguments passed to the executable.
$tests = @(
  @{ Name = "frame_parser";   Src = @("Src/frame_parser.c");   Test = "test/frame_parser_test.c" },
  @{ Name = "dma_ring";       Src = @("Src/dma_ring.c");       Test = "test/dma_ring_test.c" },
  @{ Name = "control_safety"; Src = @("Src/control_safety.c"); Test = "test/control_safety_test.c" },
  @{ Name = "arm_session";    Src = @("Src/arm_session.c");    Test = "test/arm_session_test.c" },
  @{ Name = "crc16";          Src = @("Src/crc16.c");          Test = "test/crc16_test.c" },
  @{ Name = "board_profile_st"; Src = @("Src/board_profile.c");
     Test = "test/board_profile_test.c"; Inc = @("test/hal_model");
     Cflags = @("-DVARIANT_USART", "-DBOARD_PROFILE_USART_ST_RC", "-DTIMER_FLAGS_HOST_MODEL") },
  @{ Name = "board_profile_gd"; Src = @("Src/board_profile.c");
     Test = "test/board_profile_test.c"; Inc = @("test/hal_model");
     Cflags = @("-DVARIANT_USART", "-DBOARD_PROFILE_USART_GD_RE") },
  @{ Name = "board_safety";    Src = @("Src/board_safety.c");
     Test = "test/board_safety_test.c" },
  @{ Name = "board_safety_diag"; Src = @("Src/board_safety.c");
     Test = "test/board_safety_diag_test.c"; Cflags = @("-DBOARD_DIAGNOSTIC_IMAGE=1") },
  @{ Name = "power_recovery"; Src = @("Src/power_recovery.c");
     Test = "test/power_recovery_test.c" },
  @{ Name = "board_startup_profile";
     Src = @("Src/board_startup.c", "Src/board_profile.c");
     Test = "test/board_startup_profile_test.c"; Inc = @("test/hal_model");
     Cflags = @("-DVARIANT_USART", "-DBOARD_PROFILE_USART_ST_RC", "-DTIMER_FLAGS_HOST_MODEL",
                "-ffunction-sections", "-fdata-sections", "-Wl,--gc-sections") },
  @{ Name = "startup_rx";     Src = @("Src/frame_parser.c", "Src/control_rx.c");
     Test = "test/startup_rx_test.c" },
  @{ Name = "config_snapshot"; Src = @("Src/config_snapshot.c");
     Test = "test/config_snapshot_test.c" },
  @{ Name = "config_flash_read"; Src = @("Src/config_flash_read.c", "Src/board_profile.c",
                                         "test/eeprom_host/flash_model.c");
     Test = "test/config_flash_read_test.c"; Inc = @("test/hal_model");
     Cflags = @("-DVARIANT_USART", "-DBOARD_PROFILE_USART_ST_RC", "-DTIMER_FLAGS_HOST_MODEL") },
  @{ Name = "config_store"; Src = @("Src/config_store.c", "Src/config_snapshot.c",
                                    "Src/config_flash_read.c", "Src/board_profile.c",
                                    "test/eeprom_host/flash_model.c");
     Test = "test/config_store_test.c"; Inc = @("test/hal_model");
     Cflags = @("-DVARIANT_USART", "-DBOARD_PROFILE_USART_ST_RC", "-DTIMER_FLAGS_HOST_MODEL") },
  @{ Name = "arm_intent";     Src = @("Src/arm_intent.c");
     Test = "test/arm_intent_test.c" },
  @{ Name = "power_output";   Src = @("Src/power_output.c");
     Test = "test/power_output_test.c" },
  @{ Name = "b2_integration"; Src = @("Src/control_safety.c", "Src/power_output.c", "Src/board_safety.c", "Src/arm_intent.c");
     Test = "test/b2_integration_test.c" }
)

$failed = 0
foreach ($t in $tests) {
  if ($Filter -and ($t.Name -notlike "*$Filter*")) { continue }
  Write-Host ("=== " + $t.Name + " ===")
  $exe = Join-Path $root ("test/" + $t.Name + "_test.exe")
  $args = @("-Wall", "-Wextra", "-I", $inc)
  if ($t.Inc)    { foreach ($i in $t.Inc)    { $args += @("-I", (Join-Path $root $i)) } }
  if ($t.Cflags) { $args += $t.Cflags }
  $args += (Join-Path $root $t.Test)
  foreach ($s in $t.Src) { $args += (Join-Path $root $s) }
  $args += @("-o", $exe)
  & $cc @args
  if ($LASTEXITCODE -ne 0) {
    Write-Host "COMPILE FAILED"
    $failed++
    continue
  }
  if ($t.Args) { & $exe @($t.Args) } else { & $exe }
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

Write-Host "All host tests passed"
