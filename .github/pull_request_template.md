**What changes and why.** One or two sentences; link the issue.

**Checks.**

- [ ] `scripts/dev.sh test` passes
- [ ] `scripts/dev.sh ci` passes on a clean copy
- [ ] Simulator tests ran, if the model, PD plugin, controllers or launch files changed: `scripts/dev.sh sim-test hl_bringup`
- [ ] New dependencies are in `docs/dependency_register.md`
- [ ] New hazards or safety controls are in `docs/safety/hazard_log.md`
- [ ] Docs that describe the changed behaviour are updated

**Evidence.** Test output, a screenshot or measured numbers, with units.
