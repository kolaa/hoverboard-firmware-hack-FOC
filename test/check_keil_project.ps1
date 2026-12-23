# Validates the Keil project XML, targets, referenced paths, defines and include paths.
$ErrorActionPreference = "Stop"

$root = Split-Path -Parent $PSScriptRoot
$projPath = Join-Path $root "MDK-ARM/mainboard-hack.uvprojx"
$optPath  = Join-Path $root "MDK-ARM/mainboard-hack.uvoptx"
$mdkDir   = Join-Path $root "MDK-ARM"
$pioPath  = Join-Path $root "platformio.ini"
$makePath = Join-Path $root "Makefile"

[xml]$proj = Get-Content -Raw $projPath
$optRaw    = Get-Content -Raw $optPath
[xml]$opt  = $optRaw
$pioText   = Get-Content -Raw $pioPath
$makeText  = Get-Content -Raw $makePath

$targets = @($proj.Project.Targets.Target | ForEach-Object { [string]$_.TargetName })
$expected = @("VARIANT_USART", "USART_ST_RC")
if ((($targets | Sort-Object) -join ",") -ne (($expected | Sort-Object) -join ",")) {
  throw "Unexpected Keil targets: $($targets -join ', ')"
}

$optTargets = @($opt.ProjectOpt.Target | ForEach-Object { [string]$_.TargetName })
if ((($optTargets | Sort-Object) -join ",") -ne (($expected | Sort-Object) -join ",")) {
  throw "Unexpected Keil option targets: $($optTargets -join ', ')"
}

if ($optRaw -match 'GD32') {
  throw "Keil option file still references a GD32 device/flash algorithm"
}
$flashEntries = @($opt.SelectNodes("//TargetDriverDllRegistry/SetRegEntry/Name") |
                  ForEach-Object { [string]$_.InnerText } |
                  Where-Object { $_ -match 'FLM' })
foreach ($entry in $flashEntries) {
  if ($entry -notmatch 'STM32F103RC' -or $entry -notmatch 'STM32F10x_512\.FLM') {
    throw "Unexpected Keil flash algorithm entry: $entry"
  }
}
if ($flashEntries.Count -lt 1) {
  throw "No STM32F103RC flash algorithm configured in Keil option file"
}

$paths = @($proj.SelectNodes("//FilePath") | ForEach-Object { [string]$_.InnerText })
$missing = @()
foreach ($p in $paths) {
  $rel = $p -replace '\\', '/'
  $full = [IO.Path]::GetFullPath((Join-Path $mdkDir $rel))
  if (-not (Test-Path -LiteralPath $full)) { $missing += $p }
}
if ($missing.Count -gt 0) {
  throw "Missing Keil file references: $($missing -join ', ')"
}

$refNames = @($proj.SelectNodes("//FileName") | ForEach-Object { [string]$_.InnerText })
$srcNames = @(Get-ChildItem (Join-Path $root "Src") -Filter *.c | ForEach-Object { $_.Name })
$missingSrc = @($srcNames | Where-Object { $refNames -notcontains $_ })
if ($missingSrc.Count -gt 0) {
  throw "Src files missing from Keil project: $($missingSrc -join ', ')"
}

function Get-PioEnvDefines([string]$envName) {
  $pattern = "(?ms)^\[env:$([regex]::Escape($envName))\]\s*(.*?)(?=^\[|\z)"
  $m = [regex]::Match($pioText, $pattern)
  if (-not $m.Success) { throw "PlatformIO env not found: $envName" }
  $body = $m.Groups[1].Value
  $result = @()
  $ext = [regex]::Match($body, '(?m)^extends\s*=\s*env:(\S+)')
  if ($ext.Success) { $result += Get-PioEnvDefines $ext.Groups[1].Value }
  foreach ($dm in [regex]::Matches($body, '-D\s*([A-Za-z_][A-Za-z0-9_]*(?:=\S+)?)')) {
    $result += $dm.Groups[1].Value
  }
  return @($result | Sort-Object -Unique)
}

# Include paths expected by the firmware build (same set as PlatformIO's
# framework include directories).
$makeIncludes = @()
$ci = [regex]::Match($makeText, '(?ms)^C_INCLUDES\s*=\s*(.*?)(?=^[A-Za-z_][A-Za-z0-9_]*\s*=|\z)')
if ($ci.Success) {
  foreach ($im in [regex]::Matches($ci.Groups[1].Value, '-I\s*([^\s\\]+)')) {
    $makeIncludes += ($im.Groups[1].Value -replace '\\', '/')
  }
}
$makeIncludes = @($makeIncludes | Sort-Object -Unique)
if ($makeIncludes.Count -eq 0) { throw "Could not parse Makefile C_INCLUDES" }

foreach ($t in $proj.Project.Targets.Target) {
  $name = [string]$t.TargetName
  $defines = @($t.SelectNodes(".//Define") | ForEach-Object { [string]$_.InnerText } |
               Where-Object { $_.Trim() -ne "" })
  if ($defines.Count -ne 1) { throw "Expected one non-empty Define block for $name" }
  $keilDefines = @($defines[0] -split ',' | ForEach-Object { $_.Trim() } |
                   Where-Object { $_ -ne "" } | Sort-Object -Unique)
  $pioDefines = @(Get-PioEnvDefines $name)
  if (($keilDefines -join ",") -ne ($pioDefines -join ",")) {
    throw "Defines mismatch for ${name}: Keil=[$($keilDefines -join ',')] PlatformIO=[$($pioDefines -join ',')]"
  }

  $incPaths = @($t.SelectNodes(".//IncludePath") | ForEach-Object { [string]$_.InnerText } |
                Where-Object { $_.Trim() -ne "" })
  if ($incPaths.Count -lt 1) { throw "No IncludePath found for $name" }
  $keilIncludes = @()
  foreach ($entry in ($incPaths -join ';') -split ';') {
    $v = $entry.Trim() -replace '\\', '/'
    if ($v -ne "") {
      if ($v.StartsWith("../")) { $v = $v.Substring(3) }
      $keilIncludes += $v
    }
  }
  $keilIncludes = @($keilIncludes | Sort-Object -Unique)
  if (($keilIncludes -join ";") -ne ($makeIncludes -join ";")) {
    throw "Include paths mismatch for ${name}: Keil=[$($keilIncludes -join ';')] expected=[$($makeIncludes -join ';')]"
  }
}

$uniquePaths = @($paths | Sort-Object -Unique)
Write-Host "Keil project OK: $($targets.Count) targets, $($uniquePaths.Count) unique file references, all $($srcNames.Count) Src/*.c included, defines match PlatformIO, include paths match Makefile"
