# Runs all host tests of the firmware (GCC required).
# Usage: powershell -ExecutionPolicy Bypass -File test\run_host_tests.ps1 [-Filter board_]
param([string]$Filter = "")
$ErrorActionPreference = "Stop"

$root = Split-Path -Parent $PSScriptRoot
$inc  = Join-Path $root "Inc"
$cc   = "gcc"

# Each entry: Test = main source, Src = extra sources, Inc = extra include dirs,
# Cflags = extra compiler/linker flags, Args = arguments passed to the executable.
$tests = @(
  @{ Name = "frame_parser";   Src = @("Src/frame_parser.c");   Test = "test/frame_parser_test.c" },
  @{ Name = "dma_ring";       Src = @("Src/dma_ring.c");       Test = "test/dma_ring_test.c" },
  @{ Name = "control_safety"; Src = @("Src/control_safety.c"); Test = "test/control_safety_test.c" },
  @{ Name = "arm_session";    Src = @("Src/arm_session.c");    Test = "test/arm_session_test.c" },
  @{ Name = "crc16";          Src = @("Src/crc16.c");          Test = "test/crc16_test.c" },
  # B0 defect reproductions. They are expected to be RED until the matching
  # fix step (MOE ownership B2, EEPROM B3-B4, ADC clock B5).
  @{ Name = "moe_model";      Src = @("Src/setup.c", "test/hal_model/hal_model.c");
     Test = "test/moe_model_test.c"; Inc = @("test/hal_model");
     Cflags = @("-DVARIANT_USART", "-ffunction-sections", "-fdata-sections", "-Wl,--gc-sections") },
  @{ Name = "adc_clock_model"; Src = @();
     Test = "test/adc_clock_model_test.c"; Args = @($root) },
  @{ Name = "eeprom_host";     Src = @("Src/eeprom.c", "test/eeprom_host/flash_model.c");
     Test = "test/eeprom_host_test.c"; Inc = @("test/hal_model");
     Cflags = @("-DEEPROM_LEGACY_ENABLE") },
  @{ Name = "config_inspector"; Src = @("Src/config_inspector.c");
     Test = "test/config_inspector_test.c" },
  @{ Name = "config_flash_read"; Src = @("Src/config_flash_read.c", "Src/board_profile.c",
                                         "test/eeprom_host/flash_model.c");
     Test = "test/config_flash_read_test.c"; Inc = @("test/hal_model");
     Cflags = @("-DVARIANT_USART", "-DBOARD_PROFILE_USART_ST_RC", "-DTIMER_FLAGS_HOST_MODEL") },
  @{ Name = "config_snapshot"; Src = @("Src/config_snapshot.c", "test/boot_journal/flash_model.c");
     Test = "test/config_snapshot_test.c"; Inc = @("test/boot_journal") },
  @{ Name = "config_store_st"; Src = @("Src/config_store.c", "Src/config_snapshot.c", "Src/config_inspector.c", "Src/config_flash_read.c",
                                       "Src/board_profile.c", "test/eeprom_host/flash_model.c");
     Test = "test/config_store_test.c"; Inc = @("test/hal_model");
     Cflags = @("-DVARIANT_USART", "-DBOARD_PROFILE_USART_ST_RC", "-DTIMER_FLAGS_HOST_MODEL") },
  @{ Name = "config_store_gd"; Src = @("Src/config_store.c", "Src/config_snapshot.c", "Src/config_inspector.c", "Src/config_flash_read.c",
                                       "Src/board_profile.c", "test/eeprom_host/flash_model.c");
     Test = "test/config_store_test.c"; Inc = @("test/hal_model");
     Cflags = @("-DVARIANT_USART", "-DBOARD_PROFILE_USART_GD_RE", "-DTIMER_FLAGS_HOST_MODEL") },
  @{ Name = "config_store_transpotter"; Src = @("Src/config_store.c", "Src/config_snapshot.c", "Src/config_inspector.c", "Src/config_flash_read.c",
                                                "Src/board_profile.c", "test/eeprom_host/flash_model.c");
     Test = "test/config_store_transpotter_test.c"; Inc = @("test/hal_model");
     Cflags = @("-DVARIANT_TRANSPOTTER", "-DBOARD_PROFILE_USART_ST_RC", "-DTIMER_FLAGS_HOST_MODEL") },
  @{ Name = "config_store_adc"; Src = @("Src/config_store.c", "Src/config_snapshot.c", "Src/config_inspector.c", "Src/config_flash_read.c",
                                       "Src/board_profile.c", "test/eeprom_host/flash_model.c");
     Test = "test/config_store_legacy_variant_test.c"; Inc = @("test/hal_model");
     Cflags = @("-DVARIANT_ADC", "-DBOARD_PROFILE_USART_ST_RC", "-DTIMER_FLAGS_HOST_MODEL") },
  @{ Name = "config_store_dual"; Src = @("Src/config_store.c", "Src/config_snapshot.c", "Src/config_inspector.c", "Src/config_flash_read.c",
                                        "Src/board_profile.c", "test/eeprom_host/flash_model.c");
     Test = "test/config_store_legacy_variant_test.c"; Inc = @("test/hal_model");
     Cflags = @("-DVARIANT_USART", "-DDUAL_INPUTS", "-DBOARD_PROFILE_USART_ST_RC", "-DTIMER_FLAGS_HOST_MODEL") },
  @{ Name = "config_store_hovercar"; Src = @("Src/config_store.c", "Src/config_snapshot.c", "Src/config_inspector.c", "Src/config_flash_read.c",
                                            "Src/board_profile.c", "test/eeprom_host/flash_model.c");
     Test = "test/config_store_hovercar_test.c"; Inc = @("test/hal_model");
     Cflags = @("-DVARIANT_HOVERCAR", "-DBOARD_PROFILE_USART_ST_RC", "-DTIMER_FLAGS_HOST_MODEL") },
  @{ Name = "config_store_b4_usart"; Src = @("Src/config_store.c", "Src/config_snapshot.c", "Src/config_inspector.c", "Src/config_flash_read.c",
                                             "Src/board_profile.c", "test/eeprom_host/flash_model.c");
     Test = "test/config_store_b4_test.c"; Inc = @("test/hal_model");
     Cflags = @("-DVARIANT_USART", "-DBOARD_PROFILE_USART_ST_RC", "-DTIMER_FLAGS_HOST_MODEL") },
  @{ Name = "config_store_b4_transpotter"; Src = @("Src/config_store.c", "Src/config_snapshot.c", "Src/config_inspector.c", "Src/config_flash_read.c",
                                                   "Src/board_profile.c", "test/eeprom_host/flash_model.c");
     Test = "test/config_store_b4_test.c"; Inc = @("test/hal_model");
     Cflags = @("-DVARIANT_TRANSPOTTER", "-DBOARD_PROFILE_USART_ST_RC", "-DTIMER_FLAGS_HOST_MODEL") },
  # B1 profile contract, compiled once per profile.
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
  @{ Name = "startup_rx";     Src = @("Src/frame_parser.c", "Src/control_rx.c");
     Test = "test/startup_rx_test.c" },
  @{ Name = "arm_intent";     Src = @("Src/arm_intent.c");
     Test = "test/arm_intent_test.c" },
  @{ Name = "transpotter_control";
     Src = @("Src/power_output_runtime.c", "Src/power_output.c", "Src/board_safety.c", "Src/arm_intent.c", "Src/transpotter_control.c", "test/hal_model/hal_model.c");
     Test = "test/transpotter_control_test.c"; Inc = @("test/hal_model");
     Cflags = @("-DVARIANT_TRANSPOTTER", "-DBOARD_PROFILE_USART_ST_RC", "-DTIMER_FLAGS_HOST_MODEL",
                "-ffunction-sections", "-fdata-sections", "-Wl,--gc-sections") },
  @{ Name = "power_output";   Src = @("Src/power_output.c");
     Test = "test/power_output_test.c" },
  @{ Name = "b2_integration"; Src = @("Src/control_safety.c", "Src/power_output.c", "Src/board_safety.c", "Src/arm_intent.c");
     Test = "test/b2_integration_test.c" },
  @{ Name = "gpio_order";     Src = @("Src/setup.c", "Src/board_startup.c", "Src/board_profile.c", "Src/board_safety.c", "test/hal_model/hal_model.c");
     Test = "test/gpio_order_test.c"; Inc = @("test/hal_model");
     Cflags = @("-DVARIANT_USART", "-DBOARD_PROFILE_USART_ST_RC", "-DTIMER_FLAGS_HOST_MODEL",
                "-ffunction-sections", "-fdata-sections", "-Wl,--gc-sections") },
  @{ Name = "moe_owner_hw";   Src = @("Src/power_output_runtime.c", "Src/power_output.c", "Src/board_safety.c", "Src/board_startup.c", "Src/board_profile.c", "test/hal_model/hal_model.c");
     Test = "test/moe_owner_hw_test.c"; Inc = @("test/hal_model");
     Cflags = @("-DVARIANT_USART", "-DBOARD_PROFILE_USART_ST_RC", "-DTIMER_FLAGS_HOST_MODEL") },
  @{ Name = "moe_owner_diag"; Src = @("Src/power_output_runtime.c", "Src/power_output.c", "Src/board_safety.c", "Src/board_startup.c", "Src/board_profile.c", "test/hal_model/hal_model.c");
     Test = "test/moe_owner_hw_test.c"; Inc = @("test/hal_model");
     Cflags = @("-DVARIANT_USART", "-DBOARD_PROFILE_USART_ST_RC", "-DTIMER_FLAGS_HOST_MODEL", "-DBOARD_DIAGNOSTIC_IMAGE=1") },
  @{ Name = "moe_clear_fail"; Src = @("Src/power_output_runtime.c", "Src/power_output.c", "Src/board_safety.c", "Src/board_startup.c", "Src/board_profile.c", "test/hal_model/hal_model.c");
     Test = "test/moe_owner_hw_test.c"; Inc = @("test/hal_model");
     Cflags = @("-DVARIANT_USART", "-DBOARD_PROFILE_USART_ST_RC", "-DTIMER_FLAGS_HOST_MODEL", "-DPOWER_OUTPUT_TEST_HOOKS") },
  @{ Name = "power_stage";    Src = @("Src/board_startup.c", "Src/board_profile.c", "Src/board_safety.c", "Src/power_stage.c", "test/hal_model/hal_model.c");
     Test = "test/power_stage_test.c"; Inc = @("test/hal_model");
     Cflags = @("-DVARIANT_USART", "-DBOARD_PROFILE_USART_ST_RC", "-DTIMER_FLAGS_HOST_MODEL",
                "-ffunction-sections", "-fdata-sections", "-Wl,--gc-sections") },
  # Independent HS/LS levels and a confirmed per-MCU semantics choice.
  @{ Name = "power_stage_levels"; Src = @("Src/board_startup.c", "Src/board_profile.c", "Src/board_safety.c", "Src/power_stage.c", "test/hal_model/hal_model.c");
     Test = "test/power_stage_test.c"; Inc = @("test/hal_model");
     Cflags = @("-DVARIANT_USART", "-DBOARD_PROFILE_USART_ST_RC", "-DTIMER_FLAGS_HOST_MODEL",
                "-DPOWER_STAGE_HS_GATE_OFF_LEVEL=0", "-DPOWER_STAGE_LS_GATE_OFF_LEVEL=1",
                "-ffunction-sections", "-fdata-sections", "-Wl,--gc-sections") },
  @{ Name = "power_stage_semantics"; Src = @("Src/board_startup.c", "Src/board_profile.c", "Src/board_safety.c", "Src/power_stage.c", "test/hal_model/hal_model.c");
     Test = "test/power_stage_test.c"; Inc = @("test/hal_model");
     Cflags = @("-DVARIANT_USART", "-DBOARD_PROFILE_USART_ST_RC", "-DTIMER_FLAGS_HOST_MODEL",
                "-DPOWER_STAGE_HW_CONFIRMED=1",
                "-DPOWER_STAGE_CONFIRMED_OUTPUT_SEMANTICS=POWER_STAGE_SEMANTICS_POLARITY_APPLIED",
                "-ffunction-sections", "-fdata-sections", "-Wl,--gc-sections") },
  @{ Name = "startup_clock";   Src = @("Src/board_startup.c", "Src/board_profile.c", "Src/board_safety.c", "test/hal_model/hal_model.c");
     Test = "test/startup_clock_test.c"; Inc = @("test/hal_model");
     Cflags = @("-DVARIANT_USART", "-DBOARD_PROFILE_USART_ST_RC", "-DTIMER_FLAGS_HOST_MODEL",
                "-ffunction-sections", "-fdata-sections", "-Wl,--gc-sections") }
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

if (-not $Filter) {
  # M07 trace checks that are PowerShell scripts rather than C executables.
  $self = (Get-Process -Id $PID).Path
  foreach ($scriptName in @("moe_elf_tests.ps1", "moe_elf_mutation_test.ps1", "config_no_write_tests.ps1", "config_snapshot_mutation_tests.ps1")) {
    Write-Host ("=== " + [IO.Path]::GetFileNameWithoutExtension($scriptName) + " ===")
    & $self -NoProfile -File (Join-Path $PSScriptRoot $scriptName)
    if ($LASTEXITCODE -ne 0) { $failed++ }
  }
}

if ($failed -ne 0) {
  Write-Host "$failed test(s) failed"
  exit 1
}

if ($Filter) {
  Write-Host "Filtered run ($Filter): done"
  exit 0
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
