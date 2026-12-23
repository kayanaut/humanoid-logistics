# Checks on the frozen Gate 2 tree

The tree of the Gate 2 campaigns is the working tree of 2026-12-23, copied before the campaigns started. `src/` and `scripts/` of the copy and of the repository are identical, except for the README of `hl_monitoring`.

## Simulator tests (2026-12-23, 08:58–09:07)

```
Finished <<< hl_gz_plugins [0.04s]
Finished <<< hl_control [0.04s]
Finished <<< hl_bringup [8min 47s]
build/hl_bringup/test_results/hl_bringup/test_controller_ownership_runtime.xunit.xml: 1 test, 0 errors, 0 failures, 0 skipped
build/hl_bringup/test_results/hl_bringup/test_estop_during_pick.xunit.xml: 2 tests, 0 errors, 0 failures, 0 skipped
build/hl_bringup/test_results/hl_bringup/test_mcap_roundtrip.xunit.xml: 1 test, 0 errors, 0 failures, 0 skipped
build/hl_bringup/test_results/hl_bringup/test_moveit_execution.xunit.xml: 1 test, 0 errors, 0 failures, 0 skipped
build/hl_bringup/test_results/hl_bringup/test_pd_step_response.xunit.xml: 1 test, 0 errors, 0 failures, 0 skipped
build/hl_bringup/test_results/hl_bringup/test_planar_base.xunit.xml: 3 tests, 0 errors, 0 failures, 0 skipped
Summary: 15 tests, 0 errors, 0 failures, 0 skipped
```

## Local CI before the freeze

```
Summary: 1008 tests, 0 errors, 0 failures, 30 skipped
CI: all checks passed
Local CI: PASSED
```

CI runs every test without the label `simulator`. The log does not name the 30 skipped tests; the CI run of 2026-12-07 skipped ten `cppcheck` checks.
