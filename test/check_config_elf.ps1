# B3: production ELF must not link legacy EEPROM write/format/unlock symbols.
# Usage: powershell -File test/check_config_elf.ps1 -Elf .pio/build/USART_ST_RC/firmware.elf
param([Parameter(Mandatory = $true)][string]$Elf)
$ErrorActionPreference = "Stop"

$elfPath = (Resolve-Path $Elf).Path
function Find-Tool([string]$name, [string]$fallback) {
  $cmd = Get-Command $name -ErrorAction SilentlyContinue
  if ($cmd) { return $cmd.Source }
  if (Test-Path $fallback) { return $fallback }
  return $null
}
$nm = Find-Tool 'arm-none-eabi-nm' 'D:\.platformio\packages\toolchain-gccarmnoneeabi\bin\arm-none-eabi-nm.exe'
if (-not $nm) { Write-Host "FAIL: arm-none-eabi-nm not found"; exit 1 }

$lines = & $nm $elfPath
if ($LASTEXITCODE -ne 0) { Write-Host "FAIL: nm cannot read $elfPath"; exit 1 }

$forbidden = '\b(EE_Init|EE_WriteVariable|EE_Format|HAL_FLASH_Unlock|HAL_FLASHEx_Erase|HAL_FLASH_Program)\b'
$bad = @($lines | Select-String -Pattern $forbidden)
if ($bad.Count -gt 0) {
  foreach ($b in $bad) { Write-Host "FAIL: legacy write symbol linked: $($b.Line.Trim())" }
  exit 1
}
if (-not ($lines | Select-String -Pattern '\bconfig_store_load\b')) {
  Write-Host "FAIL: config_store_load is not linked in $elfPath"
  exit 1
}
Write-Host "EEPROM ELF check passed: no legacy write/format/unlock symbol in $elfPath"
