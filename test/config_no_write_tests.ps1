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
    $lines = @(Get-Content -LiteralPath $f.FullName)
    $n = 0
    $insideGuard = $false
    $guardDepth = 0
    foreach ($line in $lines) {
      $n++
      $trim = $line.Trim()
      if ($f.Name -eq 'eeprom.c') {
        if (-not $insideGuard) {
          if ($trim -match '^#\s*(ifdef\s+EEPROM_LEGACY_ENABLE|if\s+defined\s*\(\s*EEPROM_LEGACY_ENABLE\s*\))') {
            $insideGuard = $true
            $guardDepth = 1
            continue
          }
        } else {
          if ($trim -match '^#\s*(if|ifdef|ifndef)\b') { $guardDepth++; continue }
          if ($trim -match '^#\s*endif\b') {
            $guardDepth--
            if ($guardDepth -eq 0) { $insideGuard = $false }
            continue
          }
          if ($trim -match '^#\s*else\b' -and $guardDepth -eq 1) {
            $insideGuard = $false
            continue
          }
          continue
        }
      }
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
    if ($util -notmatch 'config_store_get_transpotter_distance\s*\(') { Add "configLoad no longer publishes the validated Transpotter distance" }
    if ($util -match 'CONFIG_STORE_STATUS_LEGACY_CANDIDATE') {
      Add "configLoad still gates snapshot application on the legacy status"
    }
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
    if ($util -match 'uint16_t\s+VirtAddVarTab\s*\[') {
      Add "util.c duplicates the virtual address table owned by config_store.c"
    }
  }

  $configStore = Read-Source "Src/config_store.c"
  if ($null -eq $configStore) { Add "Src/config_store.c is missing" }
  elseif ($configStore -notmatch 'const\s+uint16_t\s+VirtAddVarTab\s*\[') {
    Add "config_store.c no longer owns the single virtual address table"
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
    if ($main -notmatch 'board_safety_latch\s*\(\s*BOARD_DIAG_CONFIG_INVALID\s*\)') {
      Add "CONFIG_INVALID no longer latches the diagnostic reason"
    }
    if ($main -notmatch 'if\s*\(\s*!configLoad\s*\(\s*\)\s*\)\s*\{[\s\S]*?configInvalidServiceLoop\s*\(') {
      Add "configLoad failure no longer enters the safe diagnostic service loop"
    }
    if ($main -notmatch 'configInvalidServiceLoop\s*\([^)]*\)\s*\{[\s\S]*?sendDiagnostics\s*\(' -or
        $main -notmatch 'configInvalidServiceLoop\s*\([^)]*\)\s*\{[\s\S]*?sendArmStateIfChanged\s*\(') {
      Add "CONFIG_INVALID diagnostic/DISARM frames are missing"
    }
    if ($main -notmatch 'configInvalidServiceLoop\s*\([^)]*\)\s*\{[\s\S]*?HAL_GPIO_WritePin\s*\(\s*LED_PORT\s*,\s*LED_PIN') {
      Add "CONFIG_INVALID service loop has no LED indication"
    }
    if ($main -notmatch 'DIAG_FAULT_CONFIG_INVALID') {
      Add "diagnostics frame no longer reports CONFIG_INVALID"
    }
  }

  return $script:cfgViolations
}

function Get-BuildSourceViolations([string]$root) {
  $script:buildViolations = @()
  $srcDir = Join-Path $root "Src"
  $make = Join-Path $root "Makefile"
  if (-not (Test-Path -LiteralPath $make -PathType Leaf)) {
    $script:buildViolations += "Makefile is missing"
  } else {
    $makeText = Get-Content -LiteralPath $make -Raw
    if (Test-Path -LiteralPath $srcDir -PathType Container) {
      foreach ($f in (Get-ChildItem -LiteralPath $srcDir -Filter *.c)) {
        $need = "Src/$($f.Name)"
        if ($makeText -notmatch [regex]::Escape($need)) {
          $script:buildViolations += "Makefile is missing $need"
        }
      }
    }
    if ($makeText -notmatch [regex]::Escape('Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_iwdg.c')) {
      $script:buildViolations += "Makefile is missing stm32f1xx_hal_iwdg.c"
    }
  }
  $proj = Join-Path $root "MDK-ARM/mainboard-hack.uvprojx"
  if (-not (Test-Path -LiteralPath $proj -PathType Leaf)) {
    $script:buildViolations += "MDK-ARM/mainboard-hack.uvprojx is missing"
  } else {
    try {
      [xml]$xml = Get-Content -LiteralPath $proj -Raw
      $targets = @($xml.Project.Targets.Target)
      if ($targets.Count -eq 0) { $script:buildViolations += "Keil project has no targets" }
      $srcNames = @()
      if (Test-Path -LiteralPath $srcDir -PathType Container) {
        $srcNames = @(Get-ChildItem -LiteralPath $srcDir -Filter *.c | ForEach-Object { $_.Name })
      }
      foreach ($t in $targets) {
        $names = @($t.Groups.Group | ForEach-Object { $_.Files.File } | ForEach-Object { $_.FileName })
        foreach ($need in $srcNames) {
          if ($names -notcontains $need) {
            $script:buildViolations += ("Keil target {0} is missing {1}" -f $t.TargetName, $need)
          }
        }
      }
    } catch {
      $script:buildViolations += "Keil project is not valid XML: $($_.Exception.Message)"
    }
  }
  return $script:buildViolations
}

function Expect([bool]$cond, [string]$what) {
  if ($cond) { Write-Host "ok:   $what" }
  else { Write-Host "FAIL: $what"; $script:failures++ }
}

$script:failures = 0
$real = @(Get-ConfigViolations $Root)
Expect ($real.Count -eq 0) "production sources pass the read-only EEPROM audit"
foreach ($v in $real) { Write-Host "      $v" }
$realBuild = @(Get-BuildSourceViolations $Root)
Expect ($realBuild.Count -eq 0) "Makefile and every Keil target include the new config sources"
foreach ($v in $realBuild) { Write-Host "      $v" }

$tmp = Join-Path ([IO.Path]::GetTempPath()) ("cfg_audit_" + [guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path $tmp -Force | Out-Null
Copy-Item (Join-Path $Root "Src") $tmp -Recurse
Copy-Item (Join-Path $Root "Inc") $tmp -Recurse
Copy-Item (Join-Path $Root "Makefile") $tmp
Copy-Item (Join-Path $Root "MDK-ARM") $tmp -Recurse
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

Add-Content -LiteralPath $utilPath "`nvoid hidden_program(void) { HAL_FLASH_Program(0, 0, 0); }`n"
Expect ((@(Get-ConfigViolations $tmp)).Count -gt 0) "reintroduced HAL_FLASH_Program is rejected"
[IO.File]::WriteAllText($utilPath, $utilOrig)

Add-Content -LiteralPath $utilPath "`nvoid hidden_reg(void) { FLASH->CR = 0; }`n"
Expect ((@(Get-ConfigViolations $tmp)).Count -gt 0) "reintroduced direct FLASH register write is rejected"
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

$legacyBeforeGuard = "void hidden_before_guard(void) { HAL_FLASH_Unlock(); }`n" + $legacyOrig
[IO.File]::WriteAllText($legacyPath, $legacyBeforeGuard)
Expect ((@(Get-ConfigViolations $tmp)).Count -gt 0) "unguarded write before the eeprom.c guard is rejected"
[IO.File]::WriteAllText($legacyPath, $legacyOrig)

$legacyAfterGuard = $legacyOrig + "`nvoid hidden_after_guard(void) { HAL_FLASHEx_Erase(0, 0); }`n"
[IO.File]::WriteAllText($legacyPath, $legacyAfterGuard)
Expect ((@(Get-ConfigViolations $tmp)).Count -gt 0) "unguarded erase after the eeprom.c guard is rejected"
[IO.File]::WriteAllText($legacyPath, $legacyOrig)

$makePath = Join-Path $tmp "Makefile"
$makeOrig = Get-Content -LiteralPath $makePath -Raw
$makeBroken = $makeOrig.Replace("Src/config_store.c \", "")
if ($makeBroken -eq $makeOrig) { throw "Makefile mutation anchor not found" }
[IO.File]::WriteAllText($makePath, $makeBroken)
Expect ((@(Get-BuildSourceViolations $tmp)).Count -gt 0) "Makefile missing config_store.c is rejected"
[IO.File]::WriteAllText($makePath, $makeOrig)

$projPath = Join-Path $tmp "MDK-ARM/mainboard-hack.uvprojx"
$projOrig = Get-Content -LiteralPath $projPath -Raw
$projBroken = $projOrig -replace '<FileName>config_store\.c</FileName>\s*<FileType>1</FileType>\s*<FilePath>\.\.\\Src\\config_store\.c</FilePath>\s*</File>\s*', ''
if ($projBroken -eq $projOrig) { throw "Keil project mutation anchor not found" }
[IO.File]::WriteAllText($projPath, $projBroken)
Expect ((@(Get-BuildSourceViolations $tmp)).Count -gt 0) "Keil target missing config_store.c is rejected"
[IO.File]::WriteAllText($projPath, $projOrig)

$mainPath = Join-Path $tmp "Src/main.c"
$mainOrig = Get-Content -LiteralPath $mainPath -Raw
$mainBroken = $mainOrig.Replace("configInvalidServiceLoop();", "board_startup_fail(BOARD_DIAG_CONFIG_INVALID);")
if ($mainBroken -eq $mainOrig) { throw "main diagnostic loop injection anchor not found" }
[IO.File]::WriteAllText($mainPath, $mainBroken)
Expect ((@(Get-ConfigViolations $tmp)).Count -gt 0) "removing the CONFIG_INVALID diagnostic loop is rejected"
[IO.File]::WriteAllText($mainPath, $mainOrig)

$utilStatusBroken = $utilOrig.Replace("if (config_store_get_usart_snapshot(&snap))",
    "if (config_store_get_usart_snapshot(&snap) || config_store_status() == CONFIG_STORE_STATUS_LEGACY_CANDIDATE)")
if ($utilStatusBroken -eq $utilOrig) { throw "util snapshot status injection anchor not found" }
[IO.File]::WriteAllText($utilPath, $utilStatusBroken)
Expect ((@(Get-ConfigViolations $tmp)).Count -gt 0) "gating new-format snapshot application on legacy status is rejected"
[IO.File]::WriteAllText($utilPath, $utilOrig)

Remove-Item $tmp -Recurse -Force

if ($script:failures -ne 0) {
  Write-Host "$($script:failures) read-only EEPROM audit check(s) failed"
  exit 1
}
Write-Host "read-only EEPROM source/path audit passed"
