# Host test for firmware_layout_lib.ps1 (no readelf, no board).
$ErrorActionPreference = "Stop"
. (Join-Path $PSScriptRoot "firmware_layout_lib.ps1")

$script:failures = 0
function Expect {
  param([bool]$Cond, [string]$What)
  if ($Cond) { Write-Host "ok:   $What" }
  else { Write-Host "FAIL: $What"; $script:failures++ }
}

$good = @(
  [pscustomobject]@{ Vaddr = 0x08000000; Paddr = 0x08000000; Filesz = 0x1000; Memsz = 0x1000; Executable = $true },
  [pscustomobject]@{ Vaddr = 0x20000000; Paddr = 0x08001000; Filesz = 0x100;  Memsz = 0x200;  Executable = $false }
)
Expect ((@(Test-LayoutHeader -Class 'ELF32' -Machine 'ARM' -Type 'EXEC (Executable file)' -Entry 0x08000101).Count -eq 0)) "valid header accepted"
Expect ((@(Test-LayoutSegments -Segments $good -Msp 0x2000C000).Count -eq 0)) "valid layout accepted"

# B1-12: zero FileSiz must not escape the RAM check.
$ramOverflow = @([pscustomobject]@{ Vaddr = 0x2000BFF0; Paddr = 0x08000000; Filesz = 0; Memsz = 0x1000; Executable = $false })
$e = @(Test-LayoutSegments -Segments $ramOverflow -Msp 0x2000C000)
Expect (($e -join ';') -match 'RAM segment') "zero-FileSiz RAM overflow rejected"

$flashOverflow = @([pscustomobject]@{ Vaddr = 0x08000000; Paddr = 0x0800FFF0; Filesz = 0x20; Memsz = 0x20; Executable = $true })
$e = @(Test-LayoutSegments -Segments $flashOverflow -Msp 0x2000C000)
Expect (($e -join ';') -match 'Flash LOAD') "Flash overflow rejected"

$e = @(Test-LayoutSegments -Segments @() -Msp 0x2000C000)
Expect (($e -join ';') -match 'no non-empty LOAD') "empty program rejected"

$e = @(Test-LayoutHeader -Class 'ELF32' -Machine 'ARM' -Type 'EXEC' -Entry 0x08000100)
Expect (($e -join ';') -match 'Thumb') "even entry rejected"
$e = @(Test-LayoutHeader -Class 'ELF32' -Machine 'ARM' -Type 'EXEC' -Entry 0x08020001)
Expect (($e -join ';') -match 'outside') "entry outside the app region rejected"

$e = @(Test-LayoutSegments -Segments $good -Msp 0x2000D000)
Expect (($e -join ';') -match 'outside') "MSP outside SRAM rejected"
$e = @(Test-LayoutSegments -Segments $good -Msp 0x2000C004)
Expect (($e -join ';') -match 'aligned') "unaligned MSP rejected"
$e = @(Test-LayoutSegments -Segments $good -Msp 0x20000000)
Expect (($e -join ';') -match 'outside') "MSP equal to RAM base rejected"

# B1-13: both vector words, Thumb bit, executable segment and entry match.
Expect ((@(Test-Vectors -Msp 0x2000C000 -ResetVector 0x08000101 -Entry 0x08000101 -Segments $good).Count -eq 0)) "valid vectors accepted"
$e = @(Test-Vectors -Msp 0x2000C000 -ResetVector 0x00000000 -Entry 0x08000101 -Segments $good)
Expect (($e -join ';') -match 'Thumb') "reset vector without Thumb bit rejected"
$e = @(Test-Vectors -Msp 0x2000C000 -ResetVector 0x08000103 -Entry 0x08000101 -Segments $good)
Expect (($e -join ';') -match 'does not match') "reset vector differing from entry rejected"
$e = @(Test-Vectors -Msp 0x2000C000 -ResetVector 0x08002001 -Entry 0x08002001 -Segments $good)
Expect (($e -join ';') -match 'executable') "handler outside executable file data rejected"
$e = @(Test-Vectors -Msp 0x20000000 -ResetVector 0x08000101 -Entry 0x08000101 -Segments $good)
Expect (($e -join ';') -match 'MSP') "MSP equal to RAM base rejected by vector check"

# Tolerant hex-dump parsing (address with and without 0x).
$dumpA = @("Hex dump of section '.isr_vector':", "  0x08000000 00c00020 01010008 00000000 00000000")
$dumpB = @("Hex dump of section '.isr_vector':", "  08000000 00c00020 01010008 00000000 00000000")
Expect ((Read-VectorWordFromHexDump -Lines $dumpA -WordIndex 0) -eq 0x2000C000) "0x-prefixed MSP parsed"
Expect ((Read-VectorWordFromHexDump -Lines $dumpB -WordIndex 0) -eq 0x2000C000) "unprefixed MSP parsed"
Expect ((Read-VectorWordFromHexDump -Lines $dumpA -WordIndex 1) -eq 0x08000101) "reset vector parsed"

Expect ((@(Test-LayoutHeader -Class 'ELF64' -Machine 'ARM' -Type 'EXEC' -Entry 0x08000101).Count -gt 0)) "ELF64 rejected"
Expect ((@(Test-LayoutHeader -Class 'ELF32' -Machine 'Advanced Micro Devices X86-64' -Type 'EXEC' -Entry 0x08000101).Count -gt 0)) "non-ARM rejected"
Expect ((@(Test-LayoutHeader -Class 'ELF32' -Machine 'ARM' -Type 'REL (Relocatable file)' -Entry 0x08000101).Count -gt 0)) "non-executable rejected"

if ($script:failures -ne 0) { Write-Host "$script:failures layout test(s) failed"; exit 1 }
Write-Host "firmware layout tests passed"
