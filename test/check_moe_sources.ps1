# Source-level MOE audit: no MOE set outside the single owner.
# Usage: powershell -File test/check_moe_sources.ps1 [-SrcDir Src]
param([string]$SrcDir = "Src")
$ErrorActionPreference = "Stop"

$violations = @()
Get-ChildItem $SrcDir -Filter *.c | ForEach-Object {
  $file = $_.Name
  $n = 0
  foreach ($line in (Get-Content $_.FullName)) {
    $n++
    if ($line -match '^\s*(//|\*)') { continue }
    if ($line -match 'BDTR\s*\|=' -and $line -match 'MOE') {
      if ($file -ne 'power_output_runtime.c') { $violations += "${file}:${n}: MOE set: $($line.Trim())" }
    }
    if ($line -match '__HAL_TIM_MOE_ENABLE') { $violations += "${file}:${n}: __HAL_TIM_MOE_ENABLE" }
    if ($line -match 'HAL_TIM(Ex)?_PWMN?_Start\s*\(') { $violations += "${file}:${n}: HAL PWM start" }
  }
}

if ($violations.Count) {
  foreach ($v in $violations) { Write-Host "FAIL: $v" }
  exit 1
}
Write-Host "MOE source audit passed: only power_output_runtime.c sets MOE"
