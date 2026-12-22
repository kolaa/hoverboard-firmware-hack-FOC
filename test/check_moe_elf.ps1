# M07: no implicit MOE enable may be linked into the firmware.
# Usage: powershell -File test/check_moe_elf.ps1 -Elf .pio/build/VARIANT_USART/firmware.elf
param([Parameter(Mandatory = $true)][string]$Elf)
$ErrorActionPreference = "Stop"
. (Join-Path $PSScriptRoot "moe_elf_lib.ps1")

$elfPath = (Resolve-Path $Elf).Path
function Find-Tool([string]$name, [string]$fallback) {
  $cmd = Get-Command $name -ErrorAction SilentlyContinue
  if ($cmd) { return $cmd.Source }
  if (Test-Path $fallback) { return $fallback }
  return $null
}
$nm = Find-Tool 'arm-none-eabi-nm' 'D:\.platformio\packages\toolchain-gccarmnoneeabi\bin\arm-none-eabi-nm.exe'
$objdump = Find-Tool 'arm-none-eabi-objdump' 'D:\.platformio\packages\toolchain-gccarmnoneeabi\bin\arm-none-eabi-objdump.exe'
if (-not $nm -or -not $objdump) { Write-Host "FAIL: ARM binutils not found"; exit 1 }

$nmLines = & $nm $elfPath
if ($LASTEXITCODE -ne 0) { Write-Host "FAIL: nm cannot read $elfPath"; exit 1 }
$disasm = & $objdump -d $elfPath
if ($LASTEXITCODE -ne 0) { Write-Host "FAIL: objdump cannot read $elfPath"; exit 1 }

$errors = @()
$errors += Test-MoeSymbols -NmLines $nmLines
$calls = @(Find-HalStartCalls -Lines $disasm)
if ($calls.Count) { $errors += ("$($calls.Count) HAL PWM start call(s) in the disassembly") }
$masks = @(Find-MoeMaskWrites -Lines $disasm)
if ($masks.Count) { $errors += ("$($masks.Count) numeric MOE/AOE write(s) outside the owner") }

if ($errors.Count) {
  foreach ($e in $errors) { Write-Host "FAIL: $e" }
  exit 1
}
Write-Host "MOE ELF check passed: no HAL PWM start is linked in $elfPath"
