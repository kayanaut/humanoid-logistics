# Local CI run, 2026-12-07

Command: `scripts/ci/run_local.sh` (clean copy of the final working tree, image `humanoid-logistics/ci:jazzy`).

```text
=== package versions
The image matches docker/versions.lock.
=== rosdep
All system dependencies have been satisfied
=== colcon build
Summary: 16 packages finished [1min 42s]
=== colcon test (label != simulator)
Summary: 16 packages finished [42.9s]
=== test results
Summary: 275 tests, 0 errors, 0 failures, 10 skipped
CI: all checks passed
Local CI: PASSED
```

Skipped: 10 `cppcheck` checks in `hl_control` (4) and `hl_gz_plugins` (6), skipped by `ament_cppcheck` because of cppcheck 2.13.0 performance issues.
