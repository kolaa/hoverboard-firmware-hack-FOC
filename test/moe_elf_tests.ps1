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

$numericHidden = @(
  "08000100 <MX_TIM_Init>:",
  " 8000102:  ea43 0300  orr.w r3, r3, #32768"
)
$numericOwner = @(
  "08005918 <PowerOutput_FocStep>:",
  " 8005920:  ea43 0300  orr.w r3, r3, #32768"
)
Expect ((@(Find-MoeMaskWrites -Lines $numericHidden)).Count -eq 1) "numeric MOE mask outside the owner detected"
Expect ((@(Find-MoeMaskWrites -Lines $numericOwner)).Count -eq 0) "MOE mask inside the owner accepted"

$nmGood = @("08005918 T PowerOutput_FocStep", "080043b0 T board_startup_clock_verify")
$nmBad  = @("08005918 T PowerOutput_FocStep", "08001100 T HAL_TIM_PWM_Start")
Expect ((@(Test-MoeSymbols -NmLines $nmGood)).Count -eq 0) "clean symbol table accepted"
Expect ((@(Test-MoeSymbols -NmLines $nmBad)).Count -gt 0) "linked HAL_TIM_PWM_Start detected"

function Invoke-Script([string]$script, [string[]]$scriptArgs) {
  $current = (Get-Process -Id $PID).Path
  $argList = @("-NoProfile", "-File", $script) + $scriptArgs
  if ($env:OS -eq 'Windows_NT') { $argList = @("-NoProfile", "-ExecutionPolicy", "Bypass") + $argList }
  $prev = $ErrorActionPreference
  $ErrorActionPreference = "Continue"
  & $current @argList 2>&1 | Out-Null
  $code = $LASTEXITCODE
  $ErrorActionPreference = $prev
  return $code
}

$root = Split-Path -Parent $PSScriptRoot
$srcAudit = Join-Path $PSScriptRoot "check_moe_sources.ps1"
Expect ((Invoke-Script $srcAudit @("-Root", $root, "-SrcDir", "Src", "-IncDir", "Inc")) -eq 0) "real sources pass the MOE audit"

# An existing but wrong root must fail instead of silently passing.
$wrongRoot = Join-Path ([IO.Path]::GetTempPath()) ("moe_wrong_" + [guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $wrongRoot | Out-Null
Expect ((Invoke-Script $srcAudit @("-Root", $wrongRoot, "-SrcDir", "Src", "-IncDir", "Inc")) -ne 0) "an existing but wrong root is rejected"
Remove-Item $wrongRoot -Recurse -Force

# Test copies with one hidden write: each form must fail the audit.
$tmp = Join-Path ([IO.Path]::GetTempPath()) ("moe_src_" + [guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $tmp | Out-Null
New-Item -ItemType Directory -Path (Join-Path $tmp "Src") -Force | Out-Null
New-Item -ItemType Directory -Path (Join-Path $tmp "Inc") -Force | Out-Null
New-Item -ItemType Directory -Path (Join-Path $tmp "Drivers/HAL") -Force | Out-Null
Copy-Item (Join-Path $root "Src/*.c") (Join-Path $tmp "Src")
Copy-Item (Join-Path $root "Inc/*.h") (Join-Path $tmp "Inc")
$utilPath = Join-Path $tmp "Src/util.c"
$utilOrig = Get-Content $utilPath -Raw
$testArgs = @("-Root", $tmp, "-SrcDir", "Src", "-IncDir", "Inc")

Add-Content $utilPath "void hidden_moe(void) { TIM1->BDTR = TIM_BDTR_MOE; }"
Expect ((Invoke-Script $srcAudit $testArgs) -ne 0) "hidden full-register MOE write in a test copy is rejected"
[IO.File]::WriteAllText($utilPath, $utilOrig)

Add-Content $utilPath "void hidden_aoe(void) { TIM1->BDTR |= TIM_BDTR_AOE; }"
Expect ((Invoke-Script $srcAudit $testArgs) -ne 0) "hidden AOE write in a test copy is rejected"
[IO.File]::WriteAllText($utilPath, $utilOrig)

Add-Content $utilPath "void hidden_aoe_num(void) { TIM1->BDTR |= 0x1000u; }"
Expect ((Invoke-Script $srcAudit $testArgs) -ne 0) "hidden numeric AOE write in a test copy is rejected"
[IO.File]::WriteAllText($utilPath, $utilOrig)

Add-Content $utilPath "void hidden_moe_num(void) { TIM1->BDTR |= 0x8000u; }"
Expect ((Invoke-Script $srcAudit $testArgs) -ne 0) "hidden numeric MOE write in a test copy is rejected"
[IO.File]::WriteAllText($utilPath, $utilOrig)

Add-Content $utilPath "void hidden_modify(void) { MODIFY_REG(TIM1->BDTR, 0, TIM_BDTR_MOE); }"
Expect ((Invoke-Script $srcAudit $testArgs) -ne 0) "hidden MODIFY_REG MOE write in a test copy is rejected"
[IO.File]::WriteAllText($utilPath, $utilOrig)

$ownerPath = Join-Path $tmp "Src/power_output_runtime.c"
$ownerOrig = Get-Content $ownerPath -Raw
Add-Content $ownerPath "void hidden_owner_aoe(void) { TIM1->BDTR |= 0x1000u; }"
Expect ((Invoke-Script $srcAudit $testArgs) -ne 0) "hidden numeric AOE in the owner is rejected"
[IO.File]::WriteAllText($ownerPath, $ownerOrig)

Add-Content $utilPath "void hidden_ll(void) { LL_TIM_EnableAllOutputs(TIM1); }"
Expect ((Invoke-Script $srcAudit $testArgs) -ne 0) "hidden LL enable in a test copy is rejected"
[IO.File]::WriteAllText($utilPath, $utilOrig)

Add-Content (Join-Path $tmp "Inc/defines.h") "#define HIDDEN_MOE __HAL_TIM_MOE_ENABLE"
Expect ((Invoke-Script $srcAudit $testArgs) -ne 0) "hidden MOE macro in a header is rejected"

# Drivers are scanned with the same patterns, and the path is root-relative:
# run from an unrelated directory to prove it does not depend on the cwd.
$drv = Join-Path $tmp "Drivers/HAL/hidden_driver.c"
Set-Content $drv "void hidden_driver(void) { SET_BIT(TIM1->BDTR, TIM_BDTR_MOE); }"
Push-Location ([IO.Path]::GetTempPath())
$drvSetBit = Invoke-Script $srcAudit $testArgs
Pop-Location
Expect ($drvSetBit -ne 0) "hidden SET_BIT MOE in a Drivers source is rejected from any cwd"

Set-Content $drv "void hidden_driver(void) { LL_TIM_EnableAllOutputs(TIM1); }"
Expect ((Invoke-Script $srcAudit $testArgs) -ne 0) "hidden LL enable in a Drivers source is rejected"
Remove-Item $tmp -Recurse -Force

$elf = Join-Path $root ".pio/build/VARIANT_USART/firmware.elf"
if (Test-Path $elf) {
  $elfCheck = Join-Path $PSScriptRoot "check_moe_elf.ps1"
  Expect ((Invoke-Script $elfCheck @("-Elf", $elf)) -eq 0) "real ELF passes the MOE check"
} else {
  Write-Host "skip: no built ELF for the M07 ELF check"
}

# B2-07: the Transpotter image must link the common MOE request path.
$transElf = Join-Path $root ".pio/build/VARIANT_TRANSPOTTER/firmware.elf"
if (Test-Path $transElf) {
  $nmCmd = Get-Command arm-none-eabi-nm -ErrorAction SilentlyContinue
  $nm = if ($nmCmd) { $nmCmd.Source } elseif (Test-Path "D:\.platformio\packages\toolchain-gccarmnoneeabi\bin\arm-none-eabi-nm.exe") { "D:\.platformio\packages\toolchain-gccarmnoneeabi\bin\arm-none-eabi-nm.exe" } else { $null }
  if ($nm) {
    $nmLines = & $nm $transElf
    $missing = @(Test-RequiredSymbols -NmLines $nmLines -Names @('PowerOutput_Request', 'power_output_request'))
    Expect ($missing.Count -eq 0) ("Transpotter ELF links the MOE request path" + $(if ($missing.Count) { " (missing: " + ($missing -join ', ') + ")" } else { "" }))
  }
} else {
  Write-Host "skip: no Transpotter ELF"
}

if ($script:failures -ne 0) { Write-Host "$script:failures MOE trace test(s) failed"; exit 1 }
Write-Host "MOE trace tests passed"
