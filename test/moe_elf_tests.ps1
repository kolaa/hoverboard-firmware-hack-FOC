# Host tests for the M07 MOE trace checks (no board).
$ErrorActionPreference = "Stop"
. (Join-Path $PSScriptRoot "moe_elf_lib.ps1")

$script:failures = 0
function Expect {
  param([bool]$Cond, [string]$What)
  if ($Cond) { Write-Host "ok:   $What" }
  else { Write-Host "FAIL: $What"; $script:failures++ }
}

$good = @(
  "08000100 <MX_TIM_Init>:",
  " 8000102:  f000 f800  bl  8000304 <HAL_TIM_PWM_Init>"
)
$hidden = @(
  "08000100 <MX_TIM_Init>:",
  " 8000102:  f000 f800  bl  8000304 <HAL_TIM_PWM_Start>"
)
$hiddenN = @(
  "08000100 <MX_TIM_Init>:",
  " 8000102:  f000 f800  bl  8000304 <HAL_TIMEx_PWMN_Start>"
)
Expect ((@(Find-HalStartCalls -Lines $good)).Count -eq 0) "clean disassembly accepted"
Expect ((@(Find-HalStartCalls -Lines $hidden)).Count -eq 1) "hidden HAL_TIM_PWM_Start detected"
Expect ((@(Find-HalStartCalls -Lines $hiddenN)).Count -eq 1) "hidden HAL_TIMEx_PWMN_Start detected"

$nmGood = @("08005918 T PowerOutput_FocStep", "080043b0 T board_startup_clock_verify")
$nmBad  = @("08005918 T PowerOutput_FocStep", "08001100 T HAL_TIM_PWM_Start")
Expect ((@(Test-MoeSymbols -NmLines $nmGood)).Count -eq 0) "clean symbol table accepted"
Expect ((@(Test-MoeSymbols -NmLines $nmBad)).Count -gt 0) "linked HAL_TIM_PWM_Start detected"

function Invoke-Script([string]$script, [string[]]$scriptArgs) {
  $current = (Get-Process -Id $PID).Path
  $prev = $ErrorActionPreference
  $ErrorActionPreference = "Continue"
  & $current -NoProfile -ExecutionPolicy Bypass -File $script @scriptArgs 2>&1 | Out-Null
  $code = $LASTEXITCODE
  $ErrorActionPreference = $prev
  return $code
}

$root = Split-Path -Parent $PSScriptRoot
$srcAudit = Join-Path $PSScriptRoot "check_moe_sources.ps1"
Expect ((Invoke-Script $srcAudit @("-SrcDir", (Join-Path $root "Src"))) -eq 0) "real sources pass the MOE audit"

# Test copy with one hidden MOE set: the check must fail.
$tmp = Join-Path ([IO.Path]::GetTempPath()) ("moe_src_" + [guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $tmp | Out-Null
Copy-Item (Join-Path $root "Src/*.c") $tmp
Add-Content (Join-Path $tmp "util.c") "void hidden_moe(void) { TIM1->BDTR |= TIM_BDTR_MOE; }"
Expect ((Invoke-Script $srcAudit @("-SrcDir", $tmp)) -ne 0) "hidden MOE set in a test copy is rejected"
Remove-Item $tmp -Recurse -Force

$elf = Join-Path $root ".pio/build/VARIANT_USART/firmware.elf"
if (Test-Path $elf) {
  $elfCheck = Join-Path $PSScriptRoot "check_moe_elf.ps1"
  Expect ((Invoke-Script $elfCheck @("-Elf", $elf)) -eq 0) "real ELF passes the MOE check"
} else {
  Write-Host "skip: no built ELF for the M07 ELF check"
}

if ($script:failures -ne 0) { Write-Host "$script:failures MOE trace test(s) failed"; exit 1 }
Write-Host "MOE trace tests passed"
