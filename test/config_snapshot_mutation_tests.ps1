# B4 E10 sensitivity: deliberately reintroduce three defects into a temporary
# copy of config_snapshot.c and require the snapshot test suite to fail.
# No board access.
$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot
$tmp = Join-Path ([IO.Path]::GetTempPath()) ("cfg_snap_mut_" + [guid]::NewGuid().ToString('N'))
New-Item -ItemType Directory -Path (Join-Path $tmp "Src") -Force | Out-Null
New-Item -ItemType Directory -Path (Join-Path $tmp "Inc") -Force | Out-Null
New-Item -ItemType Directory -Path (Join-Path $tmp "test/boot_journal") -Force | Out-Null
Copy-Item (Join-Path $root "Src/config_snapshot.c") (Join-Path $tmp "Src/config_snapshot.c")
Copy-Item (Join-Path $root "Inc/config_snapshot.h") (Join-Path $tmp "Inc/config_snapshot.h")
Copy-Item (Join-Path $root "test/config_snapshot_test.c") (Join-Path $tmp "test/config_snapshot_test.c")
Copy-Item (Join-Path $root "test/boot_journal/flash_model.c") (Join-Path $tmp "test/boot_journal/flash_model.c")
Copy-Item (Join-Path $root "test/boot_journal/flash_model.h") (Join-Path $tmp "test/boot_journal/flash_model.h")

$srcPath = Join-Path $tmp "Src/config_snapshot.c"
$exe = Join-Path $tmp "config_snapshot_test.exe"
$orig = Get-Content -LiteralPath $srcPath -Raw

function Build-And-Run([string]$rootDir, [string]$exePath) {
  $prev = $ErrorActionPreference
  $ErrorActionPreference = "Continue"
  & gcc -Wall -Wextra -I (Join-Path $rootDir "Inc") -I (Join-Path $rootDir "test/boot_journal") `
      (Join-Path $rootDir "test/config_snapshot_test.c") `
      (Join-Path $rootDir "Src/config_snapshot.c") `
      (Join-Path $rootDir "test/boot_journal/flash_model.c") `
      -o $exePath 2>&1 | Out-Null
  $compile = $LASTEXITCODE
  $run = 1
  if ($compile -eq 0) {
    & $exePath *> $null
    $run = $LASTEXITCODE
  }
  $ErrorActionPreference = $prev
  return @{ Compile = $compile; Run = $run }
}

$base = Build-And-Run $tmp $exe
if ($base.Compile -ne 0 -or $base.Run -ne 0) {
  Write-Host "FAIL: baseline config snapshot test did not pass"
  Remove-Item $tmp -Recurse -Force
  exit 1
}
Write-Host "ok:   baseline config snapshot test passes"

$mutations = @(
  @{ Name = "equal/gap generations accepted"; From = 'if (diff != 1u) {'; To = 'if (0 && diff != 1u) {' },
  @{ Name = "early commit without body verification"; From = 'if (memcmp(work_pages[target_page], image_buf, commit_offset) != 0) return CONFIG_SAVE_IO_ERROR;'; To = 'if (0 && memcmp(work_pages[target_page], image_buf, commit_offset) != 0) return CONFIG_SAVE_IO_ERROR;' },
  @{ Name = "source page erased instead of target"; From = 'if (io->erase_page(io->ctx, target_page) != CONFIG_IO_OK) {'; To = 'if (io->erase_page(io->ctx, source_page) != CONFIG_IO_OK) {' }
)

$failed = 0
foreach ($m in $mutations) {
  if (-not $orig.Contains($m.From)) {
    Write-Host "FAIL: mutation anchor not found: $($m.Name)"
    $failed++
    continue
  }
  [IO.File]::WriteAllText($srcPath, $orig.Replace($m.From, $m.To))
  $r = Build-And-Run $tmp $exe
  if ($r.Compile -ne 0) {
    Write-Host "FAIL: mutation did not compile ($($m.Name))"
    $failed++
  } elseif ($r.Run -eq 0) {
    Write-Host "FAIL: defect was not detected: $($m.Name)"
    $failed++
  } else {
    Write-Host "ok:   defect makes the test red: $($m.Name)"
  }
}

[IO.File]::WriteAllText($srcPath, $orig)
Remove-Item $tmp -Recurse -Force
if ($failed -ne 0) { exit 1 }
Write-Host "config snapshot mutation tests passed"
