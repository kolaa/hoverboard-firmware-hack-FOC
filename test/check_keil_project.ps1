# Validates the Keil project XML, target list and all referenced file paths.
$ErrorActionPreference = "Stop"

$root = Split-Path -Parent $PSScriptRoot
$projPath = Join-Path $root "MDK-ARM/mainboard-hack.uvprojx"
$optPath  = Join-Path $root "MDK-ARM/mainboard-hack.uvoptx"
$mdkDir   = Join-Path $root "MDK-ARM"

[xml]$proj = Get-Content -Raw $projPath
[xml]$opt  = Get-Content -Raw $optPath

$targets = @($proj.Project.Targets.Target | ForEach-Object { [string]$_.TargetName })
$expected = @("VARIANT_USART", "USART_ST_RC")
if ((($targets | Sort-Object) -join ",") -ne (($expected | Sort-Object) -join ",")) {
  throw "Unexpected Keil targets: $($targets -join ', ')"
}

$optTargets = @($opt.ProjectOpt.Target | ForEach-Object { [string]$_.TargetName })
if ((($optTargets | Sort-Object) -join ",") -ne (($expected | Sort-Object) -join ",")) {
  throw "Unexpected Keil option targets: $($optTargets -join ', ')"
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

$uniquePaths = @($paths | Sort-Object -Unique)
Write-Host "Keil project OK: $($targets.Count) targets, $($uniquePaths.Count) unique file references, all $($srcNames.Count) Src/*.c included"
