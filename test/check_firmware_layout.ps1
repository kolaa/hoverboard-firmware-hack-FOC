# Post-build ELF layout check for the 64 KiB application region and the
# 48 KiB RAM budget. Usage:
#   powershell -File test/check_firmware_layout.ps1 -Elf .pio/build/VARIANT_USART/firmware.elf
param([Parameter(Mandatory = $true)][string]$Elf)
$ErrorActionPreference = "Stop"
. (Join-Path $PSScriptRoot "firmware_layout_lib.ps1")

$elfPath = (Resolve-Path $Elf).Path
$readelfCmd = Get-Command arm-none-eabi-readelf -ErrorAction SilentlyContinue
if ($readelfCmd) {
  $readelf = $readelfCmd.Source
} elseif (Test-Path "D:\.platformio\packages\toolchain-gccarmnoneeabi\bin\arm-none-eabi-readelf.exe") {
  $readelf = "D:\.platformio\packages\toolchain-gccarmnoneeabi\bin\arm-none-eabi-readelf.exe"
} else {
  throw "arm-none-eabi-readelf not found"
}

$header = & $readelf -hW $elfPath
if ($LASTEXITCODE -ne 0) { Write-Host "FAIL: readelf cannot read $elfPath"; exit 1 }

$class = ($header | Select-String '^\s*Class:\s*(.+)$').Matches.Groups[1].Value.Trim()
$machine = ($header | Select-String '^\s*Machine:\s*(.+)$').Matches.Groups[1].Value.Trim()
$type = ($header | Select-String '^\s*Type:\s*(.+)$').Matches.Groups[1].Value.Trim()
$entryLine = ($header | Select-String '^\s*Entry point address:\s*(0x[0-9a-fA-F]+)').Matches
$entry = if ($entryLine) { [Convert]::ToUInt64($entryLine.Groups[1].Value, 16) } else { 0 }

$program = & $readelf -lW $elfPath
if ($LASTEXITCODE -ne 0) { Write-Host "FAIL: readelf cannot read program headers of $elfPath"; exit 1 }

$segments = @()
foreach ($line in $program) {
  if ($line -match '^\s*LOAD\s') {
    $t = $line.Trim() -split '\s+'
    $segments += [pscustomobject]@{
      Vaddr  = [Convert]::ToUInt64($t[2], 16)
      Paddr  = [Convert]::ToUInt64($t[3], 16)
      Filesz = [Convert]::ToUInt64($t[4], 16)
      Memsz  = [Convert]::ToUInt64($t[5], 16)
    }
  }
}

# Initial MSP: first word of the vector table (little-endian byte order as
# printed by readelf).
$msp = 0
$vectorDump = & $readelf -x .isr_vector $elfPath
if ($LASTEXITCODE -eq 0) {
  $dataLine = $vectorDump | Where-Object { $_ -match '^\s*0x[0-9a-fA-F]+\s+([0-9a-fA-F]{8})\s' } | Select-Object -First 1
  if ($dataLine -match '^\s*0x[0-9a-fA-F]+\s+([0-9a-fA-F]{8})\s') {
    $w = $Matches[1]
    $msp = [Convert]::ToUInt64($w.Substring(6,2) + $w.Substring(4,2) + $w.Substring(2,2) + $w.Substring(0,2), 16)
  }
}

$errors = @()
$errors += Test-LayoutHeader -Class $class -Machine $machine -Type $type -Entry $entry
$errors += Test-LayoutSegments -Segments $segments -Entry $entry -Msp $msp

foreach ($s in $segments) {
  if ($s.Filesz -gt 0) {
    Write-Host ("LOAD 0x{0:X8} file=0x{1:X} mem=0x{2:X} -> 0x{3:X8}" -f $s.Paddr, $s.Filesz, $s.Memsz, ($s.Vaddr + $s.Memsz - 1))
  }
}
Write-Host ("entry=0x{0:X8} MSP=0x{1:X8}" -f $entry, $msp)

if ($errors.Count) {
  foreach ($e in $errors) { Write-Host "FAIL: $e" }
  exit 1
}
Write-Host "firmware layout passed: $elfPath"
