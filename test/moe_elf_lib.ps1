# Pure helpers for the M07 MOE trace check.

# Returns every line that calls a HAL PWM start function (which sets MOE).
function Find-HalStartCalls {
  param($Lines)
  $hits = @()
  foreach ($l in $Lines) {
    if ($l -match 'HAL_TIM(Ex)?_PWMN?_Start') { $hits += $l.Trim() }
  }
  return $hits
}

# Returns ORR sites that set the numeric MOE mask (0x8000) outside the MOE
# owner functions. Function context comes from objdump labels. The AOE mask
# 0x1000 is not distinguishable from unrelated bit operations in a stripped
# disassembly, so AOE is covered by the source audit instead.
function Find-MoeMaskWrites {
  param($Lines)
  $hits = @()
  $fn = ''
  foreach ($l in $Lines) {
    if ($l -match '^[0-9a-fA-F]+\s+<([^>]+)>:') { $fn = $Matches[1]; continue }
    if ($l -match '\borr' -and $l -match '#(32768|0x8000)\b') {
      if ($fn -notlike 'PowerOutput_*' -and $fn -notlike 'moe_write_both*' -and $fn -ne 'FaultStopMotors') {
        $hits += ("{0}: {1}" -f $fn, $l.Trim())
      }
    }
  }
  return $hits
}

# nm output: named symbols must be present (used to prove a variant links the
# MOE request path instead of it being garbage-collected).
function Test-RequiredSymbols {
  param($NmLines, [string[]]$Names)
  $errors = @()
  foreach ($n in $Names) {
    if (-not ($NmLines | Select-String -Pattern ("\b" + [regex]::Escape($n) + "\b"))) {
      $errors += "$n is missing"
    }
  }
  return $errors
}

# nm output: HAL start symbols must be absent, the MOE owner must be present.
function Test-MoeSymbols {
  param($NmLines)
  $errors = @()
  if ($NmLines | Select-String -Pattern '\bHAL_TIM_PWM_Start\b')  { $errors += "HAL_TIM_PWM_Start is linked" }
  if ($NmLines | Select-String -Pattern '\bHAL_TIMEx_PWMN_Start\b') { $errors += "HAL_TIMEx_PWMN_Start is linked" }
  if (-not ($NmLines | Select-String -Pattern '\bPowerOutput_FocStep\b')) { $errors += "PowerOutput_FocStep is missing" }
  return $errors
}
