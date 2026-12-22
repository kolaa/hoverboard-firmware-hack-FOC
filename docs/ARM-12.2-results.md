# ARM-12.2 results (host boot journal model, T1-T7)

Status: host model complete through T6; T7 integration done; **Full is
implemented and passes, both optimized and under ASan/UBSan**.

## Tested revision and flags

- Revision: `2484237` on `arm-12.2-host-model`.
- Windows (PowerShell profiles): MinGW-w64 GCC 15.2.0, `-std=c11 -Wall -Wextra -Werror`.
- Linux (WSL2, `run_boot_journal_tests.sh`): Ubuntu GCC 15.2.0, `-std=c11 -O2 -Wall -Wextra -Werror`.
- Sanitizer build: `-O1 -g -fno-omit-frame-pointer -fsanitize=address,undefined -fno-sanitize-recover=all`, with `ASAN_OPTIONS=halt_on_error=1` and `UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1`. Two separate negative probes (ASan heap overflow, UBSan signed overflow) must fire before the run is trusted.
- Seeds: the campaign uses seeds 1..100 with `rng = seed*2654435761u + 1` and fixed corruption/mask constants, so every run is reproducible.

## What ran

| Command | Result | Time |
|---|---|---|
| `run_boot_journal_tests.ps1 -Profile Quick` | PASS | 2.7 s |
| `run_boot_journal_tests.ps1 -Profile Campaign` | PASS | 4.1 s |
| `runner.exe Full` (64 segments already present) | PASS | aggregate < 1 s |
| 64 x `runner.exe Full <i> 64` | 0 failures | 251.9 s total |
| `run_host_tests.ps1` | PASS (5 existing suites + boot journal Quick) | - |
| `bash run_boot_journal_tests.sh quick` | PASS | - |
| `bash run_boot_journal_tests.sh sanitize` | PASS under ASan+UBSan (Campaign) | 7.1 s |
| `bash run_boot_journal_tests.sh full-all` | PASS, 64 segments + aggregate | 152.6 s |
| `bash run_boot_journal_tests.sh sanitize-full` (8 workers) | PASS under ASan+UBSan, 64 segments + aggregate | 66.1 s |

Linux elapsed times not measured are shown as `-`.

## Full manifest

- Total experiences: **4,279,928** (matches the plan estimate exactly), hash `7F3F9E54`.
- The hash folds every captured operation (kind, page, offset, value) of all seven traces, so segment checkpoints from another build or op sequence are rejected.
- Outcome classes: ok = 2,559,483, expected lockout = 1,720,445, mismatches = 0.
- 64 segments, each 66,873 or 66,874 experiences; aggregation rejects a missing segment, a hash mismatch, a gap/overlap, a mismatch count or an experience total that differs from the manifest.
- Per-trace outcome counts (independently recomputed and matching the plan): F00 474,636; F01 476,932; F03 346,048; F04 951,300; F05 824,224; F06 888,576; F11 318,212.
- Each trace builds a base image, captures the real program16/erase trace of a clean run, and enumerates every reachable program16 outcome `O` with `(O & T) == T` for both mirror copies, skipping halfwords already FFFF.

## Coverage

- 7 literal reference records; 16/16 mirror pairs; P subcases; holes; F00-F12.
- Transfer sweeps with real erase of non-empty A and B: every read error, every program16, every erase with 2,058 masks (all 1,025 halfword prefixes and suffixes, `0x00`, `0xAA`, header/commit/CRC damage, seeded sparse masks) plus a plain erase.
- 1,024 single-bit corruptions in Campaign (4 regions x 256 bits).
- 100 seeds x 100 boots with uniqueness history (strictly increasing, no duplicates), service failures and double faults, at least 300 publications.
- Counterexample capture is wired into the campaign and unit-tested with an injected mismatch.
- Injections in Full: one experience per reachable program16 outcome on each reference trace, including every commit outcome.

## Sensitivity (eight intentional defects from the plan)

| Defect | How it is covered | Red demonstrated this round |
|---|---|---|
| publish after commit 0 | post-commit readback barrier test | yes (weakened readback -> 8 failures) |
| repeat last V/V | uniqueness history, F09 | assertions only |
| repeat V/P | pair table, F08 | assertions only |
| erase active page | source-unchanged checks, J4 guard | assertions only |
| transfer step 62 | range/adjacency checks, manifest counts | assertions only |
| trust damaged mirror | 16-pair V/X, corruption sweep | assertions only |
| wrap 0xFFFFFFFE | F11/F11b, uint64 arithmetic | yes (weakened bound -> 2 failures) |
| permanent LOCKOUT | Full ok count 2,559,483 and campaign minimum publications | assertions only |

"Assertions only" means the defect would be caught by an existing exact check,
but it was not individually re-introduced in this round; the acceptance item
"all eight intentional defects detected" is therefore not fully demonstrated.

## Replay

Not implemented. `runner` rejects `Replay`; the plan's Replay profile
(one counterexample reproduced from `expected.json`) remains to be done.

## Sanitizers

ASan/UBSan are unavailable natively on Windows/MinGW (SANITIZER_UNAVAILABLE).
The Linux environment reached through bash runs them successfully: both the
instrumented Campaign and the instrumented Full manifest pass.

Independent WSL Ubuntu verification (2026-12-22, GCC 15.2.0, same code as
`2484237`):

```text
$ bash test/run_boot_journal_tests.sh sanitize
flash_model: PASS (0 failure(s))
record: PASS (0 failure(s))
recovery: PASS (0 failure(s))
powercut: PASS (0 failure(s))
campaign: PASS (0 failure(s))
RESULT PASS

$ bash test/run_boot_journal_tests.sh sanitize-full
FULL MANIFEST COMPLETE: 4279928 experiences (ok=2559483 lockout=1720445), hash 7F3F9E54
RESULT PASS
```

## Limitations

- Single-fault model. Arbitrary rollback of the whole image, a coordinated loss
  of both mirrors and unstable reads cannot be excluded with four pages.
- No physical STM32 Flash, no power supply, no BOR/brown-out behaviour.
- The erase mask family is not all 2^16384 bit subsets and is not claimed to be.

## Reproduce

```powershell
powershell -NoProfile -File test/run_boot_journal_tests.ps1 -Profile Quick
powershell -NoProfile -File test/run_boot_journal_tests.ps1 -Profile Campaign
powershell -NoProfile -File test/run_host_tests.ps1
```

```bash
bash test/run_boot_journal_tests.sh quick
bash test/run_boot_journal_tests.sh full-all       # 64 segments then aggregate
bash test/run_boot_journal_tests.sh sanitize      # needs ASan/UBSan
bash test/run_boot_journal_tests.sh sanitize-full # instrumented 64 segments
```
