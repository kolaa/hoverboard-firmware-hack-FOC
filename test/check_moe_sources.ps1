# Source-level MOE audit: no MOE/AOE set outside the single owner, including
# full-register writes, LL macros, headers, drivers and assembly.
# Usage: powershell -File test/check_moe_sources.ps1 [-SrcDir Src] [-IncDir Inc]
param([string]$SrcDir = "Src", [string]$IncDir = "Inc")
$ErrorActionPreference = "Stop"

$violations = @()
function Add-Violation([string]$msg) { $script:violations += $msg }

function Test-Line([string]$file, [int]$n, [string]$line) {
  $l = $line.Trim()
  if ($l.StartsWith('//') -or $l.StartsWith('*') -or $l.StartsWith('/*')) { return }

  # Any assignment to BDTR that sets MOE/AOE (full write or |=).
  if ($line -match 'BDTR\s*(\|=|=)' -and $line -match '(MOE|AOE)') {
    $isClear = $line -match '&='
    if (-not $isClear) {
      if ($file -ne 'power_output_runtime.c') {
        Add-Violation "${file}:${n}: MOE/AOE set outside the owner: $l"
      } elseif ($line -match 'AOE') {
        Add-Violation "${file}:${n}: AOE set by the owner: $l"
      }
    }
  }

  # Forbidden enable entry points and LL/vendor equivalents.
  if ($line -match 'HAL_TIM(Ex)?_PWMN?_Start\s*\(') { Add-Violation "${file}:${n}: HAL PWM start" }
  if ($line -match '__HAL_TIM_MOE_ENABLE') { Add-Violation "${file}:${n}: __HAL_TIM_MOE_ENABLE" }
  if ($line -match 'LL_TIM_EnableAllOutputs') { Add-Violation "${file}:${n}: LL_TIM_EnableAllOutputs" }
  if ($line -match 'TIM_CtrlPWMOutputs') { Add-Violation "${file}:${n}: TIM_CtrlPWMOutputs" }
  if ($line -match 'timer_primary_output_config') { Add-Violation "${file}:${n}: GD timer_primary_output_config" }
}

foreach ($f in Get-ChildItem $SrcDir -Filter *.c) {
  $n = 0
  foreach ($line in (Get-Content $f.FullName)) { $n++; Test-Line $f.Name $n $line }
}
foreach ($f in Get-ChildItem $IncDir -Filter *.h) {
  $n = 0
  foreach ($line in (Get-Content $f.FullName)) { $n++; Test-Line $f.Name $n $line }
}

# Driver headers/sources outside the two HAL TIM files must not gain MOE sets.
if (Test-Path "Drivers") {
  Get-ChildItem Drivers -Recurse -Include *.c, *.h | ForEach-Object {
    if ($_.Name -in @('stm32f1xx_hal_tim.c', 'stm32f1xx_hal_tim_ex.c', 'stm32f1xx_hal_tim.h', 'stm32f103xe.h')) { return }
    $n = 0
    foreach ($line in (Get-Content $_.FullName)) {
      $n++
      if ($line -match 'BDTR\s*(\|=|=)' -and $line -match '(MOE|AOE)' -and $line -notmatch '&=') {
        Add-Violation ("Drivers/{0}:{1}: MOE/AOE set: {2}" -f $_.Name, $n, $line.Trim())
      }
    }
  }
}

# Assembly must not touch BDTR/MOE either.
Get-ChildItem -Recurse -Include *.s, *.S -ErrorAction SilentlyContinue | ForEach-Object {
  if ($_.FullName -match '\\\.pio\\') { return }
  $n = 0
  foreach ($line in (Get-Content $_.FullName)) {
    $n++
    if ($line -match '\b(BDTR|MOE)\b') {
      Add-Violation ("{0}:{1}: assembly touches BDTR/MOE: {2}" -f $_.Name, $n, $line.Trim())
    }
  }
}

if ($violations.Count) {
  foreach ($v in $violations) { Write-Host "FAIL: $v" }
  exit 1
}
Write-Host "MOE source audit passed: only power_output_runtime.c sets MOE"
