# B1-13 negative tests: patch copies of a real ELF and require the checker to
# reject them. No board access.
param([string]$Elf = ".pio/build/USART_ST_RC/firmware.elf")
$ErrorActionPreference = "Stop"

$checker = Join-Path $PSScriptRoot "check_firmware_layout.ps1"
if (-not (Test-Path $Elf)) { Write-Host "FAIL: missing ELF $Elf"; exit 1 }
$elfPath = (Resolve-Path $Elf).Path

$readelfCmd = Get-Command arm-none-eabi-readelf -ErrorAction SilentlyContinue
$readelf = if ($readelfCmd) { $readelfCmd.Source }
           elseif (Test-Path "D:\.platformio\packages\toolchain-gccarmnoneeabi\bin\arm-none-eabi-readelf.exe") { "D:\.platformio\packages\toolchain-gccarmnoneeabi\bin\arm-none-eabi-readelf.exe" }
           else { $null }
if (-not $readelf) { Write-Host "FAIL: arm-none-eabi-readelf not found"; exit 1 }

# File offset of 0x08000000 inside the ELF.
$vectorOffset = $null
foreach ($line in (& $readelf -lW $elfPath)) {
  if ($line -match '^\s*LOAD\s') {
    $t = $line.Trim() -split '\s+'
    $vaddr = [Convert]::ToUInt64($t[2], 16)
    $paddr = [Convert]::ToUInt64($t[3], 16)
    $filesz = [Convert]::ToUInt64($t[4], 16)
    $offset = [Convert]::ToUInt64($t[1], 16)
    if ($vaddr -le 0x08000000 -and (0x08000000 -lt ($vaddr + $filesz))) {
      $vectorOffset = $offset + (0x08000000 - $vaddr)
      break
    }
  }
}
if ($null -eq $vectorOffset) { Write-Host "FAIL: no LOAD contains 0x08000000"; exit 1 }

$pwshCmd = Get-Command pwsh -ErrorAction SilentlyContinue
$powershellCmd = Get-Command powershell -ErrorAction SilentlyContinue
$powershell = if ($pwshCmd) { $pwshCmd.Source } elseif ($powershellCmd) { $powershellCmd.Source } else { $null }
if (-not $powershell) { Write-Host "FAIL: neither pwsh nor powershell found"; exit 1 }
function Invoke-Checker([string]$path) {
  # A failing checker writes to stderr; do not let PS 5 turn that into a
  # terminating NativeCommandError.
  $prev = $ErrorActionPreference
  $ErrorActionPreference = "Continue"
  & $powershell -NoProfile -ExecutionPolicy Bypass -File $checker -Elf $path 2>&1 | Out-Null
  $code = $LASTEXITCODE
  $ErrorActionPreference = $prev
  return $code
}

$original = [IO.File]::ReadAllBytes($elfPath)
$msp = [BitConverter]::ToUInt32($original, $vectorOffset)
$reset = [BitConverter]::ToUInt32($original, $vectorOffset + 4)
Write-Host ("vector words: MSP=0x{0:X8} reset=0x{1:X8}" -f $msp, $reset)

$failures = 0
function Expect {
  param([string]$What, [int]$Code, [bool]$MustFail)
  if (($Code -ne 0) -eq $MustFail) { Write-Host "ok:   $What (exit $Code)" }
  else { Write-Host "FAIL: $What (exit $Code)"; $script:failures++ }
}

$tmp = Join-Path ([IO.Path]::GetTempPath()) ("elfcheck_" + [guid]::NewGuid().ToString('N') + ".elf")

Expect "unmodified ELF accepted" (Invoke-Checker $elfPath) $false

$patched = $original.Clone()
[BitConverter]::GetBytes([uint32]0x20000000).CopyTo($patched, $vectorOffset)
[IO.File]::WriteAllBytes($tmp, $patched)
Expect "MSP=0x20000000 rejected" (Invoke-Checker $tmp) $true

$patched = $original.Clone()
[BitConverter]::GetBytes([uint32]0x00000000).CopyTo($patched, $vectorOffset + 4)
[IO.File]::WriteAllBytes($tmp, $patched)
Expect "reset vector=0x00000000 rejected" (Invoke-Checker $tmp) $true

Remove-Item $tmp -ErrorAction SilentlyContinue
$mainC = Join-Path (Split-Path -Parent $PSScriptRoot) "Src/main.c"
Expect "non-ELF file rejected" (Invoke-Checker $mainC) $true

if ($failures -ne 0) { Write-Host "$failures ELF checker test(s) failed"; exit 1 }
Write-Host "ELF checker negative tests passed"
