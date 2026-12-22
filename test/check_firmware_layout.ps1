# Post-build ELF layout check for the 64 KiB application region and the
# 48 KiB RAM budget. Usage:
#   powershell -File test/check_firmware_layout.ps1 -Elf .pio/build/VARIANT_USART/firmware.elf
param([Parameter(Mandatory = $true)][string]$Elf)
$ErrorActionPreference = "Stop"
. (Join-Path $PSScriptRoot "firmware_layout_lib.ps1")

$elfPath = (Resolve-Path $Elf).Path

function Find-Tool([string]$name, [string]$fallback) {
  $cmd = Get-Command $name -ErrorAction SilentlyContinue
  if ($cmd) { return $cmd.Source }
  if (Test-Path $fallback) { return $fallback }
  return $null
}
$readelf = Find-Tool 'arm-none-eabi-readelf' 'D:\.platformio\packages\toolchain-gccarmnoneeabi\bin\arm-none-eabi-readelf.exe'
$objcopy = Find-Tool 'arm-none-eabi-objcopy' 'D:\.platformio\packages\toolchain-gccarmnoneeabi\bin\arm-none-eabi-objcopy.exe'
if (-not $readelf) { Write-Host "FAIL: arm-none-eabi-readelf not found"; exit 1 }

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
    # Flags can be "R E" (two tokens); the last token is the alignment.
    $flags = ($t[6..($t.Count - 2)] -join ' ')
    $segments += [pscustomobject]@{
      Vaddr      = [Convert]::ToUInt64($t[2], 16)
      Paddr      = [Convert]::ToUInt64($t[3], 16)
      Filesz     = [Convert]::ToUInt64($t[4], 16)
      Memsz      = [Convert]::ToUInt64($t[5], 16)
      Executable = ($flags -match 'E')
    }
  }
}

# Both vector words must come from the loaded image, not from e_entry.
$msp = $null
$resetVector = $null
$imageBaseOk = $false
if ($segments.Count -gt 0) {
  $minAddr = ($segments | Measure-Object -Property Vaddr -Minimum).Minimum
  $imageBaseOk = ($minAddr -eq 0x08000000)
}

if ($objcopy -and $imageBaseOk) {
  $binPath = Join-Path ([IO.Path]::GetTempPath()) ("layout_" + [guid]::NewGuid().ToString('N') + ".bin")
  & $objcopy -O binary $elfPath $binPath
  if ($LASTEXITCODE -eq 0 -and (Test-Path $binPath)) {
    $bytes = [IO.File]::ReadAllBytes($binPath)
    if ($bytes.Length -ge 8) {
      $msp = [BitConverter]::ToUInt32($bytes, 0)
      $resetVector = [BitConverter]::ToUInt32($bytes, 4)
    }
    Remove-Item $binPath -ErrorAction SilentlyContinue
  }
}
if ($null -eq $msp -or $null -eq $resetVector) {
  # Hex-dump fallback, tolerant of addresses printed without 0x.
  $vectorDump = & $readelf -x .isr_vector $elfPath
  if ($LASTEXITCODE -eq 0) {
    $msp = Read-VectorWordFromHexDump -Lines $vectorDump -WordIndex 0
    $resetVector = Read-VectorWordFromHexDump -Lines $vectorDump -WordIndex 1
  }
}
if ($null -eq $msp -or $null -eq $resetVector) {
  Write-Host "FAIL: cannot read the initial MSP and reset vector from $elfPath"
  exit 1
}

$errors = @()
$errors += Test-LayoutHeader -Class $class -Machine $machine -Type $type -Entry $entry
$errors += Test-LayoutSegments -Segments $segments -Msp $msp
$errors += Test-Vectors -Msp $msp -ResetVector $resetVector -Entry $entry -Segments $segments

foreach ($s in $segments) {
  if ($s.Memsz -gt 0) {
    Write-Host ("LOAD v=0x{0:X8} p=0x{1:X8} file=0x{2:X} mem=0x{3:X} exec={4}" -f $s.Vaddr, $s.Paddr, $s.Filesz, $s.Memsz, $s.Executable)
  }
}
Write-Host ("entry=0x{0:X8} MSP=0x{1:X8} reset=0x{2:X8}" -f $entry, $msp, $resetVector)

if ($errors.Count) {
  foreach ($e in $errors) { Write-Host "FAIL: $e" }
  exit 1
}
Write-Host "firmware layout passed: $elfPath"
