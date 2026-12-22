# M07 ELF-level negative: rebuild a test copy with one hidden HAL start and
# require check_moe_elf.ps1 to reject the resulting ELF. No board access.
param([switch]$Keep)
$ErrorActionPreference = "Stop"

$root = Split-Path -Parent $PSScriptRoot
$tmp = Join-Path ([IO.Path]::GetTempPath()) ("moe_mut_" + [guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $tmp -Force | Out-Null
Copy-Item (Join-Path $root "Src") $tmp -Recurse
Copy-Item (Join-Path $root "Inc") $tmp -Recurse
Copy-Item (Join-Path $root "platformio.ini") $tmp
Copy-Item (Join-Path $root "STM32F103RCTx_FLASH.ld") $tmp

$setup = Join-Path $tmp "Src/setup.c"
$text = Get-Content $setup -Raw
$anchor = "  __HAL_TIM_ENABLE(&htim_left);    /* gated slave */"
if (-not $text.Contains($anchor)) { throw "injection anchor not found" }
$text = $text.Replace($anchor, $anchor + "`n  HAL_TIM_PWM_Start(&htim_right, TIM_CHANNEL_1);   /* hidden MOE enable */")
[IO.File]::WriteAllText($setup, $text)

Write-Host "building the mutated test copy..."
& pio run -e VARIANT_USART -d $tmp 2>&1 | Select-Object -Last 3
if ($LASTEXITCODE -ne 0) { throw "mutated build failed" }

$elf = Join-Path $tmp ".pio/build/VARIANT_USART/firmware.elf"

# Use the current PowerShell executable (pwsh on Linux CI, powershell.exe on
# Windows); -ExecutionPolicy is Windows-only.
$self = (Get-Process -Id $PID).Path
if (-not $self) {
  $pwshCmd = Get-Command pwsh -ErrorAction SilentlyContinue
  $powershellCmd = Get-Command powershell -ErrorAction SilentlyContinue
  $self = if ($pwshCmd) { $pwshCmd.Source } elseif ($powershellCmd) { $powershellCmd.Source } else { $null }
}
if (-not $self) { throw "no PowerShell executable found" }
$selfArgs = @("-NoProfile", "-File", (Join-Path $PSScriptRoot "check_moe_elf.ps1"), "-Elf", $elf)
if ($env:OS -eq 'Windows_NT') { $selfArgs = @("-NoProfile", "-ExecutionPolicy", "Bypass") + $selfArgs }

$prev = $ErrorActionPreference
$ErrorActionPreference = "Continue"
& $self @selfArgs 2>&1 | Select-Object -Last 3
$code = $LASTEXITCODE
$ErrorActionPreference = $prev

if (-not $Keep) { Remove-Item $tmp -Recurse -Force }
if ($code -eq 0) { Write-Host "FAIL: hidden HAL start in a rebuilt ELF was not detected"; exit 1 }
Write-Host "ok:   hidden HAL start in a rebuilt ELF is detected"
