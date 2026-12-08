# Contributing

**Read `STATUS.md` first** — what is measured, what is a placeholder, and which
branch holds the picking stack that has run on hardware.

* **Work on a feature branch**, not on `main` or `merge/classical-pick`. Open a
  pull request and say what you ran: `pytest`, `python run.py --sim`, or a real
  run on the rig. Hardware results go in the body with the date.
* **Keep the guards.** `Config.validate()` in `autosort/config.py` refuses a
  run that would move the machine into itself, and `cycle.py` will not place a
  piece on the ramp until the ramp is clear. A guard that gets in the way is
  retuned in `config.yaml` with a measurement, not deleted. Never skip a test
  to get green.
* **Measure, do not guess.** Anything in `config.yaml` marked `MEASURE` is a
  placeholder. `docs/CALIBRATION.md` says how to read each one off the machine.
  Numbers you take on the rig go in `STATUS.md` with the date.
* **No secrets.** No Hugging Face tokens, no Tailscale details, no Wi-Fi
  credentials. The camera reference photo and anything under `models/` and
  `runs/` is machine-local and gitignored.
* **Every actuator is a servo.** No firmware, no Arduino, no conveyor.
