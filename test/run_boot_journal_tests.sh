#!/usr/bin/env bash
# Host boot-journal tests for Linux/GCC (reference environment).
#
#   ./test/run_boot_journal_tests.sh quick      # -O2, fast subset (default)
#   ./test/run_boot_journal_tests.sh campaign   # -O2, exhaustive feasible subset
#   ./test/run_boot_journal_tests.sh full       # -O2, plan Full; exits 3 while the
#                                              #      program16 mask manifest is incomplete
#   ./test/run_boot_journal_tests.sh sanitize   # ASan/UBSan build, campaign
#
# The sanitizer run sets ASAN_OPTIONS=halt_on_error=1 and
# UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1.
#
# The script fails on compiler errors, on a sanitizer diagnostic, on a missing
# sanitizer runtime/probe and on a run that reported no suites. On hosts
# without ASan/UBSan it prints SANITIZER_UNAVAILABLE and exits 2; it never
# substitutes a non-sanitized build for the sanitizer profile.
set -u

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CC="${CC:-gcc}"
MODE="${1:-quick}"
OUT="$ROOT/test/boot_journal/build"

INC=(-I "$ROOT/test/boot_journal" -I "$ROOT/test/boot_journal/core")
SRC=(
  "$ROOT/test/boot_journal/runner.c"
  "$ROOT/test/boot_journal/test_flash_model.c"
  "$ROOT/test/boot_journal/test_record.c"
  "$ROOT/test/boot_journal/test_recovery.c"
  "$ROOT/test/boot_journal/test_powercut.c"
  "$ROOT/test/boot_journal/test_campaign.c"
  "$ROOT/test/boot_journal/test_full.c"
  "$ROOT/test/boot_journal/flash_model.c"
  "$ROOT/test/boot_journal/fixtures.c"
  "$ROOT/test/boot_journal/oracle.c"
  "$ROOT/test/boot_journal/core/boot_record.c"
  "$ROOT/test/boot_journal/core/boot_journal.c"
)

if ! command -v "$CC" >/dev/null 2>&1; then
  echo "gcc not found in PATH"
  exit 2
fi
"$CC" --version | head -n 1
mkdir -p "$OUT"

# Runs one profile and rejects a run that silently reported no suites, skipped
# tests, or passed without RESULT PASS.
run_profile() {
  local exe="$1"
  local profile="$2"
  local log="${3:-$OUT/run_$profile.txt}"
  "$exe" "$profile" 2>&1 | tee "$log"
  local rc=${PIPESTATUS[0]}
  local suites
  suites=$(grep -c 'failure(s)' "$log" || true)
  if [ "$suites" -lt 5 ]; then
    echo "INCOMPLETE: only $suites suites reported"
    return 4
  fi
  if ! grep -q 'SKIPPED: 0' "$log"; then
    echo "INCOMPLETE: skipped tests are not allowed"
    return 4
  fi
  if [ "$rc" -eq 0 ] && ! grep -q 'RESULT PASS' "$log"; then
    echo "INCOMPLETE: no RESULT PASS"
    return 4
  fi
  return "$rc"
}

build_and_run() {
  local profile="$1"
  local exe="$OUT/runner_$profile"
  "$CC" -std=c11 -O2 -Wall -Wextra -Werror "${INC[@]}" "${SRC[@]}" -o "$exe" || return 1
  run_profile "$exe" "$profile"
}

# Two separate negative probes: each sanitizer must actually fire on this
# host before the real run is trusted.
check_sanitizers() {
  local asan_flags=(-O1 -g -fno-omit-frame-pointer -fsanitize=address -fno-sanitize-recover=all)
  local ubsan_flags=(-O1 -g -fno-omit-frame-pointer -fsanitize=undefined -fno-sanitize-recover=all)
  cat > "$OUT/asan_probe.c" <<'EOF'
#include <stdlib.h>
int main(void) { volatile char *p = malloc(1); p[1] = 1; free((void *)p); return 0; }
EOF
  cat > "$OUT/ubsan_probe.c" <<'EOF'
#include <limits.h>
int main(void) { volatile int x = INT_MAX; x = x + 1; return x; }
EOF
  if ! "$CC" "${asan_flags[@]}" "$OUT/asan_probe.c" -o "$OUT/asan_probe" >/dev/null 2>&1; then
    echo "SANITIZER_UNAVAILABLE: cannot build the ASan probe"
    return 2
  fi
  local out
  local rc
  out=$("$OUT/asan_probe" 2>&1)
  rc=$?
  if [ "$rc" -eq 0 ] || ! printf '%s' "$out" | grep -q 'AddressSanitizer'; then
    echo "SANITIZER_UNAVAILABLE: the ASan probe did not report an error"
    return 2
  fi
  if ! "$CC" "${ubsan_flags[@]}" "$OUT/ubsan_probe.c" -o "$OUT/ubsan_probe" >/dev/null 2>&1; then
    echo "SANITIZER_UNAVAILABLE: cannot build the UBSan probe"
    return 2
  fi
  out=$("$OUT/ubsan_probe" 2>&1)
  rc=$?
  if [ "$rc" -eq 0 ] || ! printf '%s' "$out" | grep -q 'runtime error'; then
    echo "SANITIZER_UNAVAILABLE: the UBSan probe did not report an error"
    return 2
  fi
  return 0
}

case "$MODE" in
  quick)
    build_and_run Quick
    ;;
  campaign)
    build_and_run Campaign
    ;;
  full)
    build_and_run Full
    ;;
  full-all)
    n="${FULL_SEGMENTS:-64}"
    "$CC" -std=c11 -O2 -Wall -Wextra -Werror "${INC[@]}" "${SRC[@]}" -o "$OUT/runner_full_seg" || exit 1
    for ((i = 0; i < n; i++)); do
      "$OUT/runner_full_seg" Full "$i" "$n" || exit $?
    done
    "$OUT/runner_full_seg" Full aggregate "$n"
    ;;
  sanitize)
    check_sanitizers || exit $?
    flags=(-O1 -g -fno-omit-frame-pointer -fsanitize=address,undefined -fno-sanitize-recover=all)
    "$CC" -std=c11 "${flags[@]}" -Wall -Wextra -Werror "${INC[@]}" "${SRC[@]}" -o "$OUT/runner_san" || exit 1
    log="$OUT/run_sanitize.txt"
    export ASAN_OPTIONS=halt_on_error=1
    export UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1
    run_profile "$OUT/runner_san" Campaign "$log"
    rc=$?
    unset ASAN_OPTIONS UBSAN_OPTIONS
    if grep -Eq 'AddressSanitizer|runtime error|UndefinedBehaviorSanitizer' "$log"; then
      echo "SANITIZER DIAGNOSTIC - FAIL"
      exit 1
    fi
    exit "$rc"
    ;;
  *)
    echo "usage: $0 [quick|campaign|full|sanitize]"
    exit 2
    ;;
esac
