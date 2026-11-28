# Contributing

* **Read `STATUS.md` first.** The repo is mid-merge: picking lives on
  `merge/classical-pick`, feeder/distributor/orchestrator/classifier on `main`.
  Branch from the one you are changing and name it in the PR.
* **Work on feature branches**, never directly on `main` or
  `merge/classical-pick`. Open a PR; say what you ran (`pytest`,
  `tools/validate_taught.py`, `--dry-run`, or a real pick) — hardware results
  go in the PR body with the date.
* **Keep the safety guards.** Nothing may bypass `UnsafePoseError` in
  `autosort/analytic.py`, the hover/envelope checks, `recal.py`'s refusal
  limits, `motion.move_smooth()`, or the orchestrator's `InterlockError`
  checks in `orchestrator/hw.py`. A guard that gets in the way is tuned in
  `config.yaml` with a measurement, not removed. Never skip or quarantine a
  test to get green.
* **Never commit secrets.** No Kasa login, Hugging Face tokens, Tailscale
  details or Wi-Fi credentials — the shaker reads `KASA_USER` / `KASA_PASS`
  from the environment. `taught.json`, `cameras_override.json` and the LeRobot
  calibration are machine-local and gitignored; share taught grids only as
  dated `taught_backup_*.json`.
* Numbers you measure on the rig (grid LOOCV, stall bands, pick success,
  classifier accuracy) go into `STATUS.md` with the date, so the next person
  knows what is current.
* No new firmware, no Arduino, no conveyor code: every actuator is a servo on
  one of the two buses or the smart plug.
