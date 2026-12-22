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

# nm output: HAL start symbols must be absent, the MOE owner must be present.
function Test-MoeSymbols {
  param($NmLines)
  $errors = @()
  if ($NmLines | Select-String -Pattern '\bHAL_TIM_PWM_Start\b')  { $errors += "HAL_TIM_PWM_Start is linked" }
  if ($NmLines | Select-String -Pattern '\bHAL_TIMEx_PWMN_Start\b') { $errors += "HAL_TIMEx_PWMN_Start is linked" }
  if (-not ($NmLines | Select-String -Pattern '\bPowerOutput_FocStep\b')) { $errors += "PowerOutput_FocStep is missing" }
  return $errors
}
