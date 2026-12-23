# Contributing

Contributions are welcome when they come with tests and evidence, because every claim in this project must be reproducible. Open an issue first for anything larger than a small fix, so that the change fits the [architecture](docs/architecture.md) and the current phase of the [roadmap](docs/roadmap.md).

## 1. Set up the container once

The host needs Linux, Docker, an NVIDIA GPU with the NVIDIA container toolkit, and an X11 session. Everything else runs in the pinned container.

```bash
scripts/dev.sh image     # build the development image (about 6 GB)
scripts/dev.sh build     # build the workspace; downloads the walking policy and checks its SHA-256
```

The [runbook](docs/runbooks/dev_environment.md) explains daily work, isolation settings and known problems.

## 2. A pull request passes the same checks as CI

| Command | When to run it | Time |
|---|---|---|
| `scripts/dev.sh test` | always: unit tests and linters of all packages | under 1 min after a build |
| `scripts/dev.sh ci` | before you open the pull request: the CI job on a clean copy | about 3 min |
| `scripts/dev.sh sim-test hl_bringup` | when you change the model, the PD plugin, controllers or launch files | about 20 min |

CI runs the first two on GitHub. Simulator tests need a GPU, so state in the pull request that you ran them and attach their result.

## 3. Code follows the ROS 2 conventions the linters check

- Packages use the `hl_` prefix and follow the layout in [architecture §11](docs/architecture.md).
- Every source file starts with the Apache-2.0 header `Copyright 2026 The humanoid-logistics authors`; `ament_copyright` checks it.
- C++ and Python follow the `ament_lint_common` rules: `uncrustify`, `cpplint`, `flake8` and `pep257`.
- Every joint keeps exactly one owning controller. A change that adds a controller must say which joints it claims.
- A new dependency gets a row in the [dependency register](docs/dependency_register.md) before it enters the code, with its version and license.
- A change that adds a hazard or a safety control updates the [hazard log](docs/safety/hazard_log.md).

## 4. Commits and documents state the outcome first

Write each commit subject as `Type: what changed`, in at most 72 characters and without a full stop. Use one of these types: `Add`, `Update`, `Fix`, `Remove`, `Docs`, `Refactor`, `Test` or `Build`.

```text
Fix: freeze controller starts from the measured pose after a reset
```

Make one logical change per commit. Explain why in the body when the subject cannot carry the reason.

Documents open with their conclusion, and headings state points rather than topics. Give every number its unit, and back every result with evidence that a reader can re-run.

## 5. Every contribution is licensed under Apache-2.0

By opening a pull request, you agree that your contribution is licensed under the [Apache License 2.0](LICENSE), as its section 5 describes. Do not add code or assets under licenses that conflict with Apache-2.0.
