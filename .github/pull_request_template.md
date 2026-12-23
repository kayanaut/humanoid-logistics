**What changes and why.** One or two sentences; link the issue.

**Checks.**

- [ ] `scripts/dev.sh test` passes
- [ ] `scripts/dev.sh ci` passes on a clean copy
- [ ] Simulator tests ran, if the model, PD plugin, controllers or launch files changed: `scripts/dev.sh sim-test hl_bringup`
- [ ] New dependencies are in `docs/dependency_register.md`
- [ ] New hazards or safety controls are in `docs/safety/hazard_log.md`
- [ ] Docs that describe the changed behaviour are updated
- [ ] `python3 scripts/ci/check_docs.py` passes

**Gate pull requests only.** A gate closes when its documents match its evidence ([roadmap §2](../docs/roadmap.md#2-how-to-read-this-roadmap)).

- [ ] The README results row states the gate result and links the report
- [ ] The roadmap summary (§1) and the phase section record the result
- [ ] The hazard log has a new version, reviewed for the gate
- [ ] The architecture status line names the gate
- [ ] A release note exists in `docs/releases/` for the tag

**Evidence.** Test output, a screenshot or measured numbers, with units.
