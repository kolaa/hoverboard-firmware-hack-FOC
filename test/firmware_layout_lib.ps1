# Pure layout checks shared by check_firmware_layout.ps1 and its host test.
# No file or tool access here.

$script:FlashBase   = 0x08000000
$script:FlashAppEnd = 0x08010000      # first EEPROM page
$script:RamBase     = 0x20000000
$script:RamEnd      = 0x2000C000      # 48 KiB

function Test-LayoutHeader {
  param([string]$Class, [string]$Machine, [string]$Type, [uint64]$Entry)
  $errors = @()
  if ($Class -ne 'ELF32') { $errors += "not ELF32: $Class" }
  if ($Machine -ne 'ARM') { $errors += "not ARM: $Machine" }
  if ($Type -notmatch 'EXEC|DYN') { $errors += "not an executable: $Type" }
  if ($Entry -lt $script:FlashBase -or $Entry -ge $script:FlashAppEnd) {
    $errors += ("entry 0x{0:X8} outside the application region" -f $Entry)
  }
  if (($Entry -band 1) -eq 0) { $errors += "entry is not a Thumb address (LSB 0)" }
  return $errors
}

function Test-LayoutSegments {
  param($Segments, [uint64]$Msp)
  $errors = @()
  $loads = 0

  foreach ($s in $Segments) {
    if ($s.Memsz -eq 0) { continue }
    $loads++
    if ($s.Filesz -gt 0) {
      if ($s.Paddr -lt $script:FlashBase -or ($s.Paddr + $s.Filesz) -gt $script:FlashAppEnd) {
        $errors += ("Flash LOAD 0x{0:X8}+0x{1:X} outside the 64 KiB application region" -f $s.Paddr, $s.Filesz)
      }
    }
    if ($s.Vaddr -ge $script:RamBase) {
      if (($s.Vaddr + $s.Memsz) -gt $script:RamEnd) {
        $errors += ("RAM segment 0x{0:X8}+0x{1:X} exceeds 48 KiB" -f $s.Vaddr, $s.Memsz)
      }
    }
  }

  if ($loads -eq 0) { $errors += "no non-empty LOAD segment" }

  if ($Msp -le $script:RamBase -or $Msp -gt $script:RamEnd) {
    $errors += ("initial MSP 0x{0:X8} outside (RAM_BASE, RAM_END]" -f $Msp)
  }
  if (($Msp -band 7) -ne 0) { $errors += ("initial MSP 0x{0:X8} is not 8-byte aligned" -f $Msp) }

  return $errors
}

function Test-Vectors {
  param([uint64]$Msp, [uint64]$ResetVector, [uint64]$Entry, $Segments)
  $errors = @()

  if ($Msp -le $script:RamBase -or $Msp -gt $script:RamEnd) {
    $errors += ("MSP 0x{0:X8} outside (RAM_BASE, RAM_END]" -f $Msp)
  }
  if (($Msp -band 7) -ne 0) { $errors += ("MSP 0x{0:X8} is not 8-byte aligned" -f $Msp) }
  if (($ResetVector -band 1) -eq 0) { $errors += ("reset vector 0x{0:X8} has no Thumb bit" -f $ResetVector) }
  if ($ResetVector -ne $Entry) {
    $errors += ("reset vector 0x{0:X8} does not match the ELF entry 0x{1:X8}" -f $ResetVector, $Entry)
  }

  $handler = $ResetVector -band 0xFFFFFFFE
  $inExec = $false
  foreach ($s in $Segments) {
    if (($s.Memsz -eq 0) -or ($s.Filesz -eq 0)) { continue }
    if (-not $s.Executable) { continue }
    if ($handler -ge $s.Vaddr -and $handler -lt ($s.Vaddr + $s.Filesz)) { $inExec = $true }
  }
  if (-not $inExec) {
    $errors += ("reset handler 0x{0:X8} is not inside an executable LOAD with file data" -f $handler)
  }
  return $errors
}

# First word of a readelf hex dump, tolerant of an address printed with or
# without the 0x prefix. $Lines is the raw readelf -x output.
function Read-VectorWordFromHexDump {
  param($Lines, [int]$WordIndex = 0)
  foreach ($line in $Lines) {
    if ($line -match '^\s*(?:0x)?[0-9a-fA-F]+\s+((?:[0-9a-fA-F]{8}\s*)+)') {
      $words = $Matches[1].Trim() -split '\s+'
      if ($WordIndex -lt $words.Count) {
        $w = $words[$WordIndex]
        return [Convert]::ToUInt64($w.Substring(6,2) + $w.Substring(4,2) + $w.Substring(2,2) + $w.Substring(0,2), 16)
      }
    }
  }
  return $null
}
