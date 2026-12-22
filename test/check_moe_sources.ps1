# Source-level MOE audit: no MOE/AOE set outside the single owner, including
# full-register writes, SET_BIT, LL/vendor macros, headers, drivers and assembly.
# Paths are resolved against the repository root, not the current directory.
# Usage: powershell -File test/check_moe_sources.ps1 [-Root .] [-SrcDir Src] [-IncDir Inc]
param(
  [string]$Root = (Split-Path -Parent $PSScriptRoot),
  [string]$SrcDir = "Src",
  [string]$IncDir = "Inc"
)
$ErrorActionPreference = "Stop"

function Resolve-UnderRoot([string]$p) {
  if ([IO.Path]::IsPathRooted($p)) { return $p }
  return (Join-Path $Root $p)
}
$srcPath = Resolve-UnderRoot $SrcDir
$incPath = Resolve-UnderRoot $IncDir
$drvPath = Resolve-UnderRoot "Drivers"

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
  # SET_BIT / MODIFY_REG / WRITE_REG-style write to BDTR.
  if ($line -match '(SET_BIT|MODIFY_REG|WRITE_REG)\s*\([^,]*BDTR') {
    if ($line -notmatch '&=') { Add-Violation "${file}:${n}: BDTR write helper: $l" }
  }
  # Numeric MOE (0x8000) / AOE (0x1000) masks, unless it is a clear.
  if ($line -match 'BDTR' -and $line -match '(0x8000|0x1000|32768|4096)' -and $line -notmatch '&=') {
    if ($line -match '(0x1000|4096)') {
      Add-Violation "${file}:${n}: numeric AOE write (never allowed): $l"
    } elseif ($file -ne 'power_output_runtime.c') {
      Add-Violation "${file}:${n}: numeric MOE write: $l"
    }
  }

  # Forbidden enable entry points and LL/vendor equivalents.
  if ($line -match 'HAL_TIM(Ex)?_PWMN?_Start\s*\(') { Add-Violation "${file}:${n}: HAL PWM start" }
  if ($line -match '__HAL_TIM_MOE_ENABLE') { Add-Violation "${file}:${n}: __HAL_TIM_MOE_ENABLE" }
  if ($line -match 'LL_TIM_EnableAllOutputs') { Add-Violation "${file}:${n}: LL_TIM_EnableAllOutputs" }
  if ($line -match 'TIM_CtrlPWMOutputs') { Add-Violation "${file}:${n}: TIM_CtrlPWMOutputs" }
  if ($line -match 'timer_primary_output_config') { Add-Violation "${file}:${n}: GD timer_primary_output_config" }
  if ($line -match 'TIMER_CCHP' -and $line -match 'POEN') { Add-Violation "${file}:${n}: GD TIMER_CCHP POEN" }
}

# A wrong -Root must not silently pass: all expected directories must exist
# and the source/header sets must be non-empty.
foreach ($d in @($srcPath, $incPath, $drvPath)) {
  if (-not (Test-Path -LiteralPath $d -PathType Container)) {
    Write-Host "FAIL: expected directory not found: $d"
    exit 1
  }
}
$srcFiles = @(Get-ChildItem $srcPath -Filter *.c)
$incFiles = @(Get-ChildItem $incPath -Filter *.h)
if ($srcFiles.Count -eq 0) { Write-Host "FAIL: no C sources in $srcPath"; exit 1 }
if ($incFiles.Count -eq 0) { Write-Host "FAIL: no headers in $incPath"; exit 1 }

foreach ($f in $srcFiles) {
  $n = 0
  foreach ($line in (Get-Content $f.FullName)) { $n++; Test-Line $f.Name $n $line }
}
foreach ($f in $incFiles) {
  $n = 0
  foreach ($line in (Get-Content $f.FullName)) { $n++; Test-Line $f.Name $n $line }
}

# Drivers: same enable patterns, except the known HAL TIM implementation files.
Get-ChildItem $drvPath -Recurse -Include *.c, *.h | ForEach-Object {
  if ($_.Name -in @('stm32f1xx_hal_tim.c', 'stm32f1xx_hal_tim_ex.c', 'stm32f1xx_hal_tim.h',
                    'stm32f1xx_hal_tim_ex.h', 'stm32f1xx_ll_tim.c', 'stm32f1xx_ll_tim.h',
                    'stm32f103xe.h')) { return }
  $n = 0
  foreach ($line in (Get-Content $_.FullName)) { $n++; Test-Line $_.Name $n $line }
}

# Assembly anywhere in the repository must not touch BDTR/MOE.
Get-ChildItem $Root -Recurse -Include *.s, *.S -ErrorAction SilentlyContinue | ForEach-Object {
  if ($_.FullName -match '[\\/](\.pio|\.git|build)[\\/]') { return }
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
