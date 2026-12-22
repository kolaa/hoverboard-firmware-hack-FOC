# B1: compile-time profile rejection tests.
# Every negative case must make the compiler fail; the two positive cases must
# compile. No board access.
$ErrorActionPreference = "Stop"
$root = Split-Path -Parent $PSScriptRoot
$inc  = Join-Path $root "Inc"
$hal  = Join-Path $root "test/hal_model"
$probe = Join-Path ([IO.Path]::GetTempPath()) "board_profile_probe.c"
$obj   = Join-Path ([IO.Path]::GetTempPath()) "board_profile_probe.o"
Set-Content -Path $probe -Value '#include "board_profile.h"
int probe(void) { return (int)board_profile_get()->id; }'

$base = @("-DVARIANT_USART", "-I", $hal, "-I", $inc, "-c", $probe, "-o", $obj)

$cases = @(
  @{ Name = "no profile";              Flags = @();                                         MustFail = $true },
  @{ Name = "two profiles";            Flags = @("-DBOARD_PROFILE_USART_ST_RC", "-DBOARD_PROFILE_USART_GD_RE"); MustFail = $true },
  @{ Name = "unknown wiring variant";  Flags = @("-DBOARD_PROFILE_USART_ST_RC", "-DBOARD_VARIANT=2"); MustFail = $true },
  @{ Name = "debug forces propulsion"; Flags = @("-DBOARD_PROFILE_USART_ST_RC", "-DDEBUG_FORCE_MOTORS"); MustFail = $true },
  @{ Name = "GD profile with ST headers"; Flags = @("-DBOARD_PROFILE_USART_GD_RE", "-DSTM32F103xE"); MustFail = $true },
  @{ Name = "GD profile with variant 1";  Flags = @("-DBOARD_PROFILE_USART_GD_RE", "-DBOARD_VARIANT=1"); MustFail = $true },
  @{ Name = "ST profile";              Flags = @("-DBOARD_PROFILE_USART_ST_RC");            MustFail = $false },
  @{ Name = "GD profile alone";        Flags = @("-DBOARD_PROFILE_USART_GD_RE");            MustFail = $false }
)

$failed = 0
foreach ($c in $cases) {
  # Native stderr is an error record in PowerShell 5, so do not stop on it.
  $prev = $ErrorActionPreference
  $ErrorActionPreference = "Continue"
  & gcc @base @($c.Flags) 2>$null
  $code = $LASTEXITCODE
  $ErrorActionPreference = $prev
  $built = ($code -eq 0)
  $ok = if ($c.MustFail) { -not $built } else { $built }
  if ($ok) {
    Write-Host ("ok:   {0} ({1})" -f $c.Name, $(if ($c.MustFail) { "rejected" } else { "built" }))
  } else {
    Write-Host ("FAIL: {0} ({1})" -f $c.Name, $(if ($c.MustFail) { "was accepted" } else { "did not build" }))
    $failed++
  }
}
Remove-Item $probe, $obj -ErrorAction SilentlyContinue
if ($failed -ne 0) { Write-Host "$failed profile case(s) failed"; exit 1 }
Write-Host "profile negative tests passed"
