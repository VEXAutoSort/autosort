# Status

_Last updated 2026-12-07. Repo `VEXAutoSort/autosort`, default branch `main`._

What is built, what is measured, and what is still a placeholder. Numbers here
are dated, because most of them were taken on a rig that has since changed.

## The rig

| part | what it is | driven by |
|---|---|---|
| Arm | SO-ARM101 follower, 6 Feetech STS3215 on their own bus (ids 1–6) | `autosort/hardware/arm.py`, LeRobot `SO101Follower` |
| Overhead camera | Arducam B0495, AR0234 global shutter, 960×600, fixed-focus M12 | `autosort/vision/camera.py` |
| Bucket | servo id 7, tips a dose of pieces onto the tray | `autosort/hardware/mechanisms.py` |
| Tray | servo id 10, vibrates the dose apart | same |
| Ramp | rotate id 8, lower id 9; turns to a bin and drops the piece in | same |

Servos 7–10 share one bus; the arm has its own. Everything runs on a headless
Linux box reached over Tailscale.

**Dead, do not look for it:** the belt conveyor, the Arduino + RAMPS + stepper
feeder, the Arduino serial router, and the Kasa smart plug that used to run the
shaker. The tray is a servo now. None of that code is in the repo.

## Branches

`main` is the current machine: bucket, tray, arm, ramp, one run script.

`merge/classical-pick` still holds the picking stack that has actually run on
hardware — homography from a taught grid, placo IK, ArUco drift correction,
contact-stopped descent, and about seventy commits of field tuning. `main`'s
`hardware/arm.py` is a plain top-down IK that has not been on the rig. Folding
the tuned picker in is the next real piece of work and the numbers below are the
reason: they were measured with that stack, not this one.

## Measured

| what | number | when |
|---|---|---|
| Taught-grid accuracy, offline LOOCV | 37 points, 6.3 mm mean / 5.9 median / 13.2 mm worst; 37/37 pass the grasp and hover guards | 2026-09-09 |
| Analytic solver vs the interpolation it replaced | 7.5 mm mean / 14.4 worst against 43.7 / 72.2 — about 6× better | 2026-08 |
| Field picks | 10/10 on a stall-calibration run; an earlier one-of-each run went 4/4 on pieces it detected, and missed nylocks and thin screws until the area floor came down from 300 px to 60 | 2026-08-05, 2026-09-09 |
| Gripper | software closed sits 13 ticks past the point the fingers touch | 2026-09-09 |
| Contact sensing | tracking lag is about 1° in free motion and 5° or more on contact, which is what makes contact-stopped descent possible | 2026-09-09 |
| Where the error comes from | the STS3215 dead zone, 10 counts or about 3.8 mm, plus load-dependent backlash of 0.6–1.3°, accounts for most of the 6.3 mm | research |
| Classification | gear and shaft collar taught, correct on every drop in testing; `px_per_mm` 3.17. No accuracy figure on a labelled set yet | 2026-10-25 |
| Full cycle | 40 tests pass, runs end to end in simulation. Zero hardware runs | 2026-12-07 |
| Throughput | 6.8 s per piece with the arm and ramp overlapped against 8.9 s sequential, from the configured timings in simulation. Not a hardware measurement | 2026-12-07 |

## What works

* Measure-and-match classification of a piece on a white stage, on real parts.
* The full cycle in simulation: `python run.py --sim`.
* Servo bring-up and calibration from one CLI: scan, where, torque, move, jog.
* Classical picking from a taught grid, on hardware, on `merge/classical-pick`.

## What is not done

* **The tuned picker is not on `main`.** See Branches.
* **Every servo angle in `config.yaml` is a placeholder.** They are marked
  `MEASURE`; `docs/CALIBRATION.md` says how to fill each one in.
* **No classifier accuracy number.** Two of about thirty catalog rows have been
  checked against real parts. The rest come from published VEX dimensions.
* **The ramp and distributor CAD is still being revised**, so the bin angles
  cannot be measured yet.
* Nylocks and thin screws sit near the detection floor at this camera height.
  Thin axles and washers are deferred until contact sensing is on.
* Two touching pieces cannot be refused at the grasp stage — a silhouette does
  not distinguish them from one odd part. The classifier catches it downstream
  and sends it to the reject bin.

## Next, in order

1. Fold the `merge/classical-pick` picking stack into `main`.
2. Calibrate servos 7–10 and fill in `config.yaml`.
3. Run five pieces on hardware, then a hundred, and put the real rate above.
4. Record classifier accuracy on a labelled set: one of each part, ten poses.

## Running it

```bash
python run.py --sim                       # whole cycle, no hardware
python run.py -n 5                        # five real pieces
python -m pytest tests                    # 40 tests, no hardware
python -m autosort.hardware.bus scan      # which servos answer
python scripts/preview_classify.py        # live measurement and match
```

Logs go to `runs/<timestamp>/`.
