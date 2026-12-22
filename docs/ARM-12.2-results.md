# ARM-12.2 results (host boot journal model, T1-T7)

Status: **host model complete through T6; T7 integration done; the plan's full
acceptance is INCOMPLETE** because the exhaustive `program16` mask manifest of
the Full profile is not implemented.

## Environment

| Where | Compiler | Notes |
|---|---|---|
| Windows (PowerShell profiles) | MinGW-w64 GCC 15.2.0, x86_64-w64-mingw32 | no ASan/UBSan runtime (SANITIZER_UNAVAILABLE) |
| Linux (WSL2, `test/run_boot_journal_tests.sh`) | Ubuntu GCC 15.2.0 | ASan and UBSan present and verified by two negative probes |

## What ran

| Command | Result | Time |
|---|---|---|
| `test/run_boot_journal_tests.ps1 -Profile Quick` | PASS (5 suites) | 2.7 s |
| `test/run_boot_journal_tests.ps1 -Profile Campaign` | PASS (5 suites, exhaustive feasible subset) | 4.1 s |
| `test/run_boot_journal_tests.ps1 -Profile Full` | **INCOMPLETE**, exit 3 | - |
| `test/run_host_tests.ps1` | PASS (5 existing suites + boot journal Quick) | - |
| `bash test/run_boot_journal_tests.sh quick` | PASS | - |
| `bash test/run_boot_journal_tests.sh campaign` | PASS | - |
| `bash test/run_boot_journal_tests.sh full` | **INCOMPLETE**, exit 3 | - |
| `bash test/run_boot_journal_tests.sh sanitize` | PASS under ASan+UBSan | - |

## Coverage (Campaign / sanitizer profile)

- 7 literal reference records (encode, decode, validation).
- All 16 mirror-pair states plus the P subcases, holes, F00-F12 fixtures.
- Transfer sweeps with real erase of non-empty A and B: every read error, every
  `program16` (partial and no-change, plus complete-but-failed on commit
  halfwords), every erase with 2,058 mask outcomes (all 1,025 halfword prefixes
  and suffixes, 0x00, 0xAA, header/commit/CRC damage, seeded sparse masks) plus a
  plain successful erase. Power-cut recovery is classified independently.
- 1,024 single-bit corruptions (every bit of the header and last record, both
  mirrors).
- 100 seeds x 100 boots of the deterministic series with uniqueness history,
  plus service failures and double faults. Minimum 300 publications required.
- Counterexample capture is wired into the campaign and unit-tested with an
  injected mismatch.

Quick is the same suite with sampled masks (10 erase outcomes, every 8th bit,
16 seeds x 40 boots) and is not a substitute for Campaign.

## What was NOT run / not covered

- **Full is INCOMPLETE.** The plan's Full enumerates every reachable
  `program16` outcome of the reference traces, estimated at 4,279,928 outcomes
  for the seven traces. That manifest is not implemented; the runner prints
  `FULL MANIFEST: INCOMPLETE` and exits 3 instead of claiming PASS. The
  acceptance checklist item "Quick, Full, existing sets and a sanitizer build
  passed" is therefore not met, although Quick, Campaign and the sanitizer
  build are.
- No physical STM32 Flash, no power supply, no BOR or brown-out behaviour. The
  model covers a single fault; arbitrary rollback of the whole image, a
  coordinated loss of both mirrors and unstable reads cannot be excluded with
  four pages.
- The erase mask family is not all 2^16384 bit subsets, and is not claimed to be.

## Reproduce

```powershell
powershell -NoProfile -File test/run_boot_journal_tests.ps1 -Profile Quick
powershell -NoProfile -File test/run_boot_journal_tests.ps1 -Profile Campaign
powershell -NoProfile -File test/run_host_tests.ps1
```

```bash
bash test/run_boot_journal_tests.sh quick
bash test/run_boot_journal_tests.sh campaign
bash test/run_boot_journal_tests.sh sanitize   # needs ASan/UBSan
bash test/run_boot_journal_tests.sh full       # exits 3 (INCOMPLETE) today
```
