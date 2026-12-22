# B3: source/path audit for the read-only EEPROM work.
# Fails if unlock/erase/program/format or legacy write calls return to the
# production sources, if the legacy eeprom.c is not isolated, or if the
# startup/poweroff/debug/calibration paths stop using the read-only store.
# The negative mutations prove that each check is sensitive to a reintroduced
# defect. No board access.
param([string]$Root = (Split-Path -Parent $PSScriptRoot))
$ErrorActionPreference = "Stop"

function Get-ConfigViolations([string]$root) {
  $script:cfgViolations = @()
  function Add([string]$msg) { $script:cfgViolations += $msg }

  $srcPath = Join-Path $root "Src"
  $incPath = Join-Path $root "Inc"
  if (-not (Test-Path -LiteralPath $srcPath -PathType Container)) {
    return @("expected directory not found: $srcPath")
  }
  if (-not (Test-Path -LiteralPath $incPath -PathType Container)) {
    return @("expected directory not found: $incPath")
  }
  $srcFiles = @(Get-ChildItem -LiteralPath $srcPath -Filter *.c)
  if ($srcFiles.Count -eq 0) { return @("no C sources in $srcPath") }

  $forbidden = @(
    @{ Name = "HAL_FLASH_Unlock";   Pattern = 'HAL_FLASH_Unlock\s*\(' },
    @{ Name = "HAL_FLASH_Program";  Pattern = 'HAL_FLASH_Program\s*\(' },
    @{ Name = "HAL_FLASHEx_Erase";  Pattern = 'HAL_FLASHEx_Erase\s*\(' },
    @{ Name = "EE_Init";            Pattern = '\bEE_Init\s*\(' },
    @{ Name = "EE_WriteVariable";   Pattern = '\bEE_WriteVariable\s*\(' },
    @{ Name = "EE_Format";          Pattern = '\bEE_Format\s*\(' },
    @{ Name = "FLASH register";     Pattern = '\bFLASH\s*->\s*(CR|KEYR|AR|SR)\b' }
  )

  foreach ($f in $srcFiles) {
    if ($f.Name -eq 'eeprom.c') { continue }
    $n = 0
    foreach ($line in (Get-Content -LiteralPath $f.FullName)) {
      $n++
      $trim = $line.Trim()
      if ($trim.StartsWith('//') -or $trim.StartsWith('*') -or $trim.StartsWith('/*')) { continue }
      foreach ($p in $forbidden) {
        if ($line -match $p.Pattern) {
          Add ("{0}:{1}: forbidden {2} in production source: {3}" -f $f.Name, $n, $p.Name, $trim)
        }
      }
    }
  }

  $legacy = Join-Path $srcPath "eeprom.c"
  if (-not (Test-Path -LiteralPath $legacy -PathType Leaf)) {
    Add "Src/eeprom.c is missing; the B0 negative reproduction must be preserved"
  } else {
    $text = Get-Content -LiteralPath $legacy -Raw
    $guard = [regex]::Match($text, '#if\s+defined\s*\(\s*EEPROM_LEGACY_ENABLE\s*\)|#ifdef\s+EEPROM_LEGACY_ENABLE')
    $eeInit = [regex]::Match($text, '\bEE_Init\s*\(')
    if (-not $guard.Success) { Add "Src/eeprom.c is not guarded by EEPROM_LEGACY_ENABLE" }
    elseif ($eeInit.Success -and $eeInit.Index -lt $guard.Index) {
      Add "Src/eeprom.c declares EE_Init before the EEPROM_LEGACY_ENABLE guard"
    }
  }

  $runner = Join-Path $root "test/run_host_tests.ps1"
  if (-not (Test-Path -LiteralPath $runner -PathType Leaf)) {
    Add "test/run_host_tests.ps1 is missing"
  } elseif ((Get-Content -LiteralPath $runner -Raw) -notmatch 'EEPROM_LEGACY_ENABLE') {
    Add "the host runner does not enable the legacy EEPROM negative test"
  }

  function Read-Source([string]$relative) {
    $path = Join-Path $root $relative
    if (-not (Test-Path -LiteralPath $path -PathType Leaf)) { return $null }
    return (Get-Content -LiteralPath $path -Raw)
  }

  $util = Read-Source "Src/util.c"
  if ($null -eq $util) { Add "Src/util.c is missing" }
  else {
    if ($util -notmatch 'config_store_load\s*\(') { Add "configLoad no longer uses config_store_load" }
    if ($util -notmatch 'config_store_get_usart_snapshot\s*\(') { Add "configLoad no longer publishes the validated USART snapshot" }
    if ($util -notmatch 'void\s+saveConfig\s*\([^)]*\)\s*\{[\s\S]*?config_store_save_legacy\s*\(') {
      Add "saveConfig no longer calls the explicit save rejection"
    }
    if ($util -notmatch 'void\s+poweroff\s*\([^)]*\)\s*\{[\s\S]*?saveConfig\s*\(') {
      Add "poweroff no longer goes through saveConfig (write rejection)"
    }
    if ($util -notmatch 'adcCalibLim\s*\(' -or $util -notmatch 'updateCurSpdLim\s*\(') {
      Add "calibration/limit update paths are missing"
    }
    if ($util -notmatch 'inp_cal_valid\s*\|\|\s*cur_spd_valid') {
      Add "calibration/limit save path no longer reaches the rejection branch"
    }
    if ($util -notmatch 'saveValue_valid') {
      Add "Transpotter distance save path no longer reaches the rejection branch"
    }
  }

  $comms = Read-Source "Src/comms.c"
  if ($null -eq $comms) { Add "Src/comms.c is missing" }
  else {
    if ($comms -notmatch 'saveAllParamVal\s*\([^)]*\)\s*\{[\s\S]*?config_store_save_legacy\s*\(') {
      Add "debug SAVE no longer calls the explicit save rejection"
    }
    if ($comms -notmatch 'getParamInitInt\s*\([^)]*\)\s*\{[\s\S]*?config_store_debug_value\s*\(') {
      Add "debug read no longer uses the read-only RAM snapshot"
    }
  }

  $main = Read-Source "Src/main.c"
  if ($null -eq $main) { Add "Src/main.c is missing" }
  else {
    if ($main -notmatch 'configLoad\s*\(') { Add "main no longer calls configLoad" }
    if ($main -notmatch 'config_store_arm_allowed\s*\(') { Add "main does not apply the configuration ARM gate" }
  }

  return $script:cfgViolations
}

function Expect([bool]$cond, [string]$what) {
  if ($cond) { Write-Host "ok:   $what" }
  else { Write-Host "FAIL: $what"; $script:failures++ }
}

$script:failures = 0
$real = @(Get-ConfigViolations $Root)
Expect ($real.Count -eq 0) "production sources pass the read-only EEPROM audit"
foreach ($v in $real) { Write-Host "      $v" }

$tmp = Join-Path ([IO.Path]::GetTempPath()) ("cfg_audit_" + [guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $tmp -Force | Out-Null
Copy-Item (Join-Path $Root "Src") $tmp -Recurse
Copy-Item (Join-Path $Root "Inc") $tmp -Recurse
New-Item -ItemType Directory -Path (Join-Path $tmp "test") -Force | Out-Null
Copy-Item (Join-Path $Root "test/run_host_tests.ps1") (Join-Path $tmp "test/run_host_tests.ps1")

$utilPath = Join-Path $tmp "Src/util.c"
$commsPath = Join-Path $tmp "Src/comms.c"
$legacyPath = Join-Path $tmp "Src/eeprom.c"
$utilOrig = Get-Content -LiteralPath $utilPath -Raw
$commsOrig = Get-Content -LiteralPath $commsPath -Raw
$legacyOrig = Get-Content -LiteralPath $legacyPath -Raw

Add-Content -LiteralPath $utilPath "`nvoid hidden_unlock(void) { HAL_FLASH_Unlock(); }`n"
Expect ((@(Get-ConfigViolations $tmp)).Count -gt 0) "reintroduced HAL_FLASH_Unlock is rejected"
[IO.File]::WriteAllText($utilPath, $utilOrig)

Add-Content -LiteralPath $commsPath "`nvoid hidden_erase(void) { HAL_FLASHEx_Erase(0, 0); }`n"
Expect ((@(Get-ConfigViolations $tmp)).Count -gt 0) "reintroduced HAL_FLASHEx_Erase is rejected"
[IO.File]::WriteAllText($commsPath, $commsOrig)

Add-Content -LiteralPath $utilPath "`nvoid hidden_ee(void) { EE_Init(); }`n"
Expect ((@(Get-ConfigViolations $tmp)).Count -gt 0) "reintroduced EE_Init/format is rejected"
[IO.File]::WriteAllText($utilPath, $utilOrig)

$utilNoStore = $utilOrig.Replace("config_store_load()", "EE_Init()")
if ($utilNoStore -eq $utilOrig) { throw "config_store_load injection anchor not found" }
[IO.File]::WriteAllText($utilPath, $utilNoStore)
Expect ((@(Get-ConfigViolations $tmp)).Count -gt 0) "startup reverting to EE_Init is rejected"
[IO.File]::WriteAllText($utilPath, $utilOrig)

$legacyUnguarded = $legacyOrig.Replace("#ifdef EEPROM_LEGACY_ENABLE", "#if 1")
if ($legacyUnguarded -eq $legacyOrig) { throw "legacy guard injection anchor not found" }
[IO.File]::WriteAllText($legacyPath, $legacyUnguarded)
Expect ((@(Get-ConfigViolations $tmp)).Count -gt 0) "un-isolated legacy eeprom.c is rejected"
[IO.File]::WriteAllText($legacyPath, $legacyOrig)

Remove-Item $tmp -Recurse -Force

if ($script:failures -ne 0) {
  Write-Host "$($script:failures) read-only EEPROM audit check(s) failed"
  exit 1
}
Write-Host "read-only EEPROM source/path audit passed"
