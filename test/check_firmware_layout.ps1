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
      Offset     = [Convert]::ToUInt64($t[1], 16)
      Vaddr      = [Convert]::ToUInt64($t[2], 16)
      Paddr      = [Convert]::ToUInt64($t[3], 16)
      Filesz     = [Convert]::ToUInt64($t[4], 16)
      Memsz      = [Convert]::ToUInt64($t[5], 16)
      Executable = ($flags -match 'E')
    }
  }
}

$errors = @()

# The vector table must be file-backed at PHYSICAL 0x08000000..0x08000007 and
# its VMA must equal its LMA. The words are read directly from the ELF file at
# the computed offset, never from a section dump or from e_entry.
$vectorSeg = $null
foreach ($s in $segments) {
  if ($s.Filesz -ge 8 -and $s.Paddr -le 0x08000000 -and (0x08000000 + 8) -le ($s.Paddr + $s.Filesz)) {
    $vectorSeg = $s
    break
  }
}

$msp = $null
$resetVector = $null
if ($null -eq $vectorSeg) {
  $errors += "no file-backed PT_LOAD covers physical 0x08000000..0x08000007"
} else {
  if ($vectorSeg.Vaddr -ne $vectorSeg.Paddr) {
    $errors += ("vector-table segment VMA 0x{0:X8} != LMA 0x{1:X8}" -f $vectorSeg.Vaddr, $vectorSeg.Paddr)
  }
  $fileOffset = $vectorSeg.Offset + (0x08000000 - $vectorSeg.Paddr)
  $elfBytes = [IO.File]::ReadAllBytes($elfPath)
  if (($fileOffset + 8) -le $elfBytes.Length) {
    $msp = [BitConverter]::ToUInt32($elfBytes, [int]$fileOffset)
    $resetVector = [BitConverter]::ToUInt32($elfBytes, [int]$fileOffset + 4)
  } else {
    $errors += "vector words lie outside the ELF file"
  }
}

$errors += Test-LayoutHeader -Class $class -Machine $machine -Type $type -Entry $entry
$errors += Test-LayoutSegments -Segments $segments -Msp $(if ($null -ne $msp) { $msp } else { 0 })
if ($null -ne $msp -and $null -ne $resetVector) {
  $errors += Test-Vectors -Msp $msp -ResetVector $resetVector -Entry $entry -Segments $segments
}

foreach ($s in $segments) {
  if ($s.Memsz -gt 0) {
    Write-Host ("LOAD v=0x{0:X8} p=0x{1:X8} file=0x{2:X} mem=0x{3:X} exec={4}" -f $s.Vaddr, $s.Paddr, $s.Filesz, $s.Memsz, $s.Executable)
  }
}
if ($null -ne $msp -and $null -ne $resetVector) {
  Write-Host ("entry=0x{0:X8} MSP=0x{1:X8} reset=0x{2:X8}" -f $entry, $msp, $resetVector)
} else {
  Write-Host ("entry=0x{0:X8} MSP/reset could not be read" -f $entry)
}

if ($errors.Count) {
  foreach ($e in $errors) { Write-Host "FAIL: $e" }
  exit 1
}
Write-Host "firmware layout passed: $elfPath"
