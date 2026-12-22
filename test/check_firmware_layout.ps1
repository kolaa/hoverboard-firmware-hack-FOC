# Post-build ELF layout check for the 64 KiB application region and the
# 48 KiB RAM budget. Usage:
#   powershell -File test/check_firmware_layout.ps1 -Elf .pio/build/VARIANT_USART/firmware.elf
param([Parameter(Mandatory = $true)][string]$Elf)
$ErrorActionPreference = "Stop"

$elfPath = (Resolve-Path $Elf).Path
$readelf = Get-Command arm-none-eabi-readelf -ErrorAction SilentlyContinue
if (-not $readelf) {
  $candidate = "D:\.platformio\packages\toolchain-gccarmnoneeabi\bin\arm-none-eabi-readelf.exe"
  if (Test-Path $candidate) { $readelf = $candidate } else { throw "arm-none-eabi-readelf not found" }
} else { $readelf = $readelf.Source }

$flashBase = 0x08000000
$flashAppEnd = 0x08010000      # first EEPROM page
$ramBase = 0x20000000
$ramEnd = 0x2000C000           # 48 KiB

$failed = 0
$lines = & $readelf -lW $elfPath
$inLoad = $false
foreach ($line in $lines) {
  if ($line -match '^\s*LOAD\s') {
    $t = $line.Trim() -split '\s+'
    # LOAD off vaddr paddr filesz memsz flg align
    $vaddr  = [Convert]::ToUInt64($t[2], 16)
    $paddr  = [Convert]::ToUInt64($t[3], 16)
    $filesz = [Convert]::ToUInt64($t[4], 16)
    $memsz  = [Convert]::ToUInt64($t[5], 16)
    if ($filesz -eq 0) { continue }
    if ($paddr -lt $flashBase -or ($paddr + $filesz) -gt $flashAppEnd) {
      Write-Host ("FAIL: LOAD at 0x{0:X8} size 0x{1:X} is outside the 64 KiB application region" -f $paddr, $filesz)
      $failed++
    } else {
      Write-Host ("ok:   LOAD 0x{0:X8}..0x{1:X8} inside the application region" -f $paddr, ($paddr + $filesz - 1))
    }
    if ($vaddr -ge $ramBase) {
      if (($vaddr + $memsz) -gt $ramEnd) {
        Write-Host ("FAIL: RAM segment 0x{0:X8} size 0x{1:X} exceeds 48 KiB" -f $vaddr, $memsz)
        $failed++
      } else {
        Write-Host ("ok:   RAM 0x{0:X8}..0x{1:X8} inside 48 KiB" -f $vaddr, ($vaddr + $memsz - 1))
      }
    }
  }
}

if ($failed) { Write-Host "$failed layout check(s) failed"; exit 1 }
Write-Host "firmware layout passed: $elfPath"
