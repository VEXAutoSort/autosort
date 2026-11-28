# AutoSort — project status

_Last updated 2026-11-28. Repo: **`VEXAutoSort/autosort`** on GitHub, default branch **`main`**._

Read this first. The code is split across **two branches that have not been
merged yet** — see "Branches" below before you open a PR, or you will build on
the wrong half.

## Hardware (current rig, on the RTX 5090 Linux box, headless, reached over Tailscale)

| part | what | driven by |
|---|---|---|
| **SO-ARM101** follower arm (6× Feetech STS3215, IDs 1–6) | the picker | LeRobot `SO101Follower` over its own Waveshare bus adapter (`/dev/serial/by-id/usb-1a86_USB_Single_Serial_5A7A058741-if00`) |
| **Overhead camera** — Arducam B0495 (AR0234 global shutter, 960×600, YUYV, fixed-focus M12) | finds pieces, and will classify the piece in the cup | OpenCV / LeRobot; exposure locked by `vision-tools/2_lock_camera_linux.sh` |
| **Wrist camera** — Innomaker (640×480, YUYV; MJPEG is corrupt through hubs) | held-piece check at the inspect pose | LeRobot |
| **Vibrating tray feeder** — bucket doser (servo **ID 7**) tips parts onto a tray ~150 mm above the table; a sealed 12 V shaker on a **TP-Link Kasa HS103 smart plug** (192.168.1.38, ON/OFF only, knob ≈30 %) spreads them | the feeder | `machine/machine.py` (`scservo_sdk` on the second Waveshare adapter, `python-kasa` for the plug) |
| **Distributor** — ring gear through a ≈3.26:1 pinion (servo **ID 8**), 7 bins, plus a cup tipper (servo **ID 9**) that empties the drop cup down the ramp into the aimed bin | the sorter | `machine/machine.py` |
| Classification camera | the overhead camera looking at the cup (`cameras.classify_camera: overhead`, `cup_roi`) | `orchestrator/vision.py` |

**Retired / never built — treat as dead code:** the belt conveyor, the Arduino
+ RAMPS + steppers + break-beam feeder (none of it is in this repo any more), and
the Arduino serial **rotating-arm router** — `autosort/router.py` on both
branches speaks `G<angle>\n` to a controller that does not exist. Its job is now
the distributor on the machine bus. `router.enabled: false` in the pipeline
config; the orchestrator never imports it.

## Branches

| branch | what it holds | state |
|---|---|---|
| **`merge/classical-pick`** (6c9438c, 2026-09-10) | **The picking stack that actually runs on the rig**: `autosort/analytic.py` (homography + IK solver), `autosort/taught.py`, `autosort/motion.py`, `autosort/recal.py`, `autosort/arm.py` (classical pick, guards, contact-stopped descent), `autosort/pipeline.py`, `autosort/perception.py` (piece profiles, exclude zones), `tools/` (teach, validate, markers, focus, wrist, webui), `urdf/so101_nomesh.urdf`, `pick.sh`, `docs/research_pick_accuracy_2026-09-09.md`, three dated `taught_backup_*.json`. ~70 commits of field tuning. Pinned to **lerobot 0.6.0 + placo**. | Runs on hardware. No tests dir. Classifier/router disabled. |
| **`main`** (845b75d, 2026-10-25) | **The machine layer + orchestrator**: `machine/machine.py` (bucket / distributor / cup servos, shaker, `jog`), `orchestrator/` (full bucket→shake→count→pick→classify→aim→dump state machine with interlocks and a simulator), `autosort/classification/` (measure-in-mm, snap-to-catalog classifier — working on real parts), `tests/` (117 tests, no hardware). Still carries the **old** `autosort/arm.py` + `autosort/grasp.py` (pre-taught-grid geometric pick) that `orchestrator/arm.py` wraps. Pinned to **lerobot 0.5.2**. | Orchestrator never run on hardware; bucket servo answered on the bus 2026-10-25, positions not yet recorded. |

They diverged at `fc20ec7` and conflict in `autosort/arm.py`, `autosort/config.py`,
`autosort/pipeline.py`, `config.yaml`, `pyproject.toml`, `.gitignore`, `README.md`,
and `autosort/classifier.py` (deleted on `main` in favour of `classification/`).
**TODO #1 below is to merge them.** Until then: picking work goes on
`merge/classical-pick`; feeder/distributor/orchestrator/classifier work goes on
`main`; branch from whichever you are changing and say so in the PR.

Things that live only on the GPU box (gitignored, back them up before any rig change):
`taught.json` (the live taught grid — commit a dated `taught_backup_*.json` after
every re-teach), `cameras_override.json` (by-id camera paths), `markers_ref.json`
(ArUco reference), the LeRobot calibration
`~/.cache/huggingface/lerobot/calibration/robots/so_follower/follower_arm.json`.
Taught joints are only valid under the calibration they were recorded with.

## Picking pipeline (`merge/classical-pick`)

```
overhead frame ─► perception.py ─► target pixel ─► recal.py (ArUco drift fix) ─►
analytic.py: homography H (pixel → table x,y) ─► z from the taught tilted plane ─►
IK on the URDF (damped least squares from the taught seed) ─► SAFETY GUARDS ─►
motion.py (speed-limited interpolation) ─► arm.py: hover → descend → close → lift →
inspect (fingers decide empty / one / two) → box_drop → home
```

Key files: `autosort/analytic.py` (solver + guards), `autosort/arm.py` (pick
sequence), `autosort/pipeline.py` (the loop), `config.yaml` (every tunable, with
the measured numbers in comments), `taught.json` (grid + poses; written by
`tools/teach.py`), `machine/machine.py` (feeder + distributor, on `main`).

**Homography.** No camera calibration step: the taught grid IS the calibration.
Forward kinematics turns each taught grasp pose into the gripper's real (x, y, z);
paired with that point's pixel it fits H by least squares (≥4 points; a
division-model distortion `k` is only fitted with ≥10 points), plus a tilted
z-plane. `recal.py` cancels camera drift each cycle by mapping current ArUco
corners back to the reference capture.

**IK.** placo on `urdf/so101_nomesh.urdf`, damped least squares seeded from the
interpolated taught pose (wrist_roll / gripper held), so the claw arrives in the
taught configuration rather than wandering the 5-DOF null space. Elongated pieces
(aspect ≥ 1.4) get wrist_roll rotated across them (`orient_roll_offset_deg: 90`,
validated 2026-08-05).

**Safety guards** (`UnsafePoseError`; a refused pick returns False and the arm
never moves — keep every one of these):
* pixel outside the top frame → hard refuse (the distortion model would otherwise fold a far pixel back into the work area)
* grasp `z` offset clamped to [−10, +20] mm so a config typo cannot drive the fingertips into the table
* **envelope guard**: a solved joint set far outside the taught envelope means the solve went wrong → refuse
* **hover guards**: the hover must reach the lift and stay laterally within a few mm of the grasp point; it tries 8, 6 then 5 cm lift and refuses if none passes
* **drift correction refuse** (`recal.py`): fewer than `min_markers` visible or an implied shift > `max_correction_px` (40 px = the camera was moved) → skip the cycle
* **finger authority**: empty / one / two pieces is decided from gripper stall position, not the camera; a two-piece grab releases over the pile
* every scripted move goes through `motion.move_smooth()` (bounded speed); a taught `clear` waypoint, if present, routes every move over the tray rim
* `contact_stop_deg` (tracking error = fingertips met the tray) is implemented but **off** (`descend_steps: 1`, `contact_stop_deg: null`) until the tray exists

## Last measured numbers

| what | number | when / where |
|---|---|---|
| Taught grid, offline LOOCV (`tools/validate_taught.py`) | **37 points, 6.3 mm mean / 5.9 median / 13.2 mm max**, joint drift 1.4° mean, **37/37 pass grasp+hover guards**, absurd inputs refused. Raw 40-point teach was 7.1 / 22.9 before dropping 3 outliers. Top corners carry ~12 mm. | 2026-09-09, GPU-box calibration |
| Previous rig (Mac), same validator | 40 points, 4.7 mm mean / 14.4 max, drift 1.3° | 2026-08-07 grid |
| Analytic vs old interpolation | 7.5 mm mean / 14.4 worst vs 43.7 / 72.2 — ~6× better | 2026-08 |
| Field picks | **10/10** (stall-threshold calibration run); first one-of-each run **4/4 on detected pieces** but nylocks + screws were not detected (area floor 300 → 60 fixed that); 7 measured gear picks on the GPU box set the gear stall band 13.9–14.4 | 2026-08-05, 2026-08-07, 2026-09-09 |
| Gripper | software "closed" = 13 ticks past finger touch (touch raw 1531, closed 1518) | 2026-09-09 probe |
| Contact sensing | free-motion tracking lag ≈1°, contact ≥5° | 2026-09-09 `touchdown_probe` |
| Error budget | STS3215 dead zone (10 counts ≈ 3.8 mm) + load-dependent backlash (0.6–1.3° ≈ 2.7–5.7 mm) explain most of the mean error — see `docs/research_pick_accuracy_2026-09-09.md` | research |
| Classifier (`main`, measure-and-match) | "working on real parts: gear and collar taught, shadow rejection"; `px_per_mm 3.17`. **No numeric accuracy recorded yet** — TODO. | 2026-10-25 |
| Orchestrator (`main`) | 117 unit tests pass (state machine, interlocks, distributor multi-turn math, arm config mapping). **0 hardware runs.** | 2026-10-25 |

## What works

* Classical pick on a flat table from the taught grid: detect → solve → guards → pick → inspect → drop → home, in `--step` or `--continuous` mode, headless over SSH (`pick.sh`).
* Offline validation of a taught grid with no hardware (`tools/validate_taught.py`).
* Browser live view for every interactive tool on the headless box (`tools/webui.py`, port 8765).
* Piece profiles (area/aspect/colour windows + per-piece stall bands) for sprocket, gear, hs_axle_lock, spacers, shaft_collar, nylock, screws.
* Measure-and-match classification of a piece on a white stage (gear, collar, standoff, screw, nut, spacer) — `main`.
* Machine bus layer: servo scan / jog / move, distributor multi-turn math (unit-tested), shaker burst over the smart plug — `main`.
* Full sorting cycle in simulation (`python -m orchestrator.run --sim`) — `main`.

## What's broken / not done

* **The two branches are not merged** (see above). `orchestrator/arm.py` wraps the *old* `autosort/arm.py` geometric grasp; after the merge it must wrap the classical pick instead (`Arm.pick_classical` + `box_drop`), and the pipeline's `Classifier` import must move to `autosort.classification`.
* **LeRobot pin mismatch**: picking stack needs 0.6.0 (+ placo); `orchestrator/requirements.txt` says 0.5.2. Standardise on 0.6.0.
* **Vibrating tray not commissioned**: grid must be re-taught *on the tray* (new plane), `pile_roi` / `exclude_zones` / piece area windows re-tuned, `clear` pose taught, contact-stopped descent re-enabled and tuned.
* **Feeder / distributor calibration**: `orchestrator/config.yaml` still has `null` for bucket rest/pour, cup hold/dump, distributor bin-0, and the Kasa login env vars; the real-run guard refuses to start until they are set (`CALIBRATION.md`). Step-mode direction bit on ID 8 unverified on hardware.
* **Classifier in the cup**: never run on the cup; `cup_roi` unset; the ONNX/YOLO backend has no model (the measure-and-match backend is the one that works).
* Small parts: nylocks and thin screws detect marginally at this camera height; thin axles and washers deferred (need touch-down sensing).
* Top-corner accuracy ~12 mm on the current grid; research doc ranks the fixes (dark matte mat + re-tape ArUcos, settle-and-re-command loop, TCP circle-fit, TPU V-notch jaw).
* `markers_ref.json` (ArUco reference) is not captured on the current rig, so drift correction is inert.

## Open TODOs (in order)

1. Merge `merge/classical-pick` into `main` (keep the branch's `autosort/*`, main's `autosort/classification/`, `machine/`, `orchestrator/`, `tests/`; rewrite `orchestrator/arm.py` onto `Arm.pick_classical`; one `config.yaml`; lerobot 0.6.0). Validate with `tools/validate_taught.py` + `pytest` + one `pick.sh --step` on the rig.
2. Calibrate IDs 7/8/9 and the shaker (`CALIBRATION.md`), fill `orchestrator/config.yaml`, run `--skip-arm --max-parts 3`.
3. Build the tray; re-teach the grid on it; re-tune perception; re-enable contact-stopped descent.
4. Capture the ArUco reference on the current rig (`tools/capture_markers.py`) so drift correction is live.
5. Record classifier accuracy on a labelled set of real parts (one of each, 10 poses) and write the number here.
6. Research-doc items #1–#4 for pick accuracy; then touch-down sensing for thin parts.

## How to run and test each part

Picking (`merge/classical-pick`, on the GPU box, venv `~/autosort-train/.venv`):
```bash
python tools/validate_taught.py            # offline: LOOCV, guards, reach sector — no hardware, run before every rig session
python tools/teach.py [--web]              # re-teach the grid / poses (browser view http://<box>:8765)
python tools/select_cameras.py             # after any camera replug
python tools/focus_tune.py top             # lens focus
./pick.sh                                  # one pick per Enter (step mode); ./pick.sh --continuous
python run.py --dry-run                    # whole loop, no hardware
```
Logs: `/tmp/autosort_debug/run_*.log`; refused picks save a debug frame.

Feeder / distributor / orchestrator (`main`):
```bash
python -m pytest tests                     # 117 tests, no hardware
python -m orchestrator.run --dry-run       # full cycle in simulation, zero delays
python machine/machine.py --port /dev/ttyACMn scan        # expect [7, 8, 9] on the machine bus (the arm's bus shows [1..6])
python machine/machine.py --port /dev/ttyACMn jog 7       # arrow keys; SPACE records positions
KASA_USER=... KASA_PASS=... python machine/machine.py shake 1.0
python -m orchestrator.run --skip-arm --max-parts 3       # feeder + distributor, no arm (needs CALIBRATION.md values)
```
Logs: `runs/<timestamp>/run.log` + `log.csv`; `touch runs/<timestamp>/ESTOP` stops everything safely.

Classifier (`main`):
```bash
python scripts/calibrate_scale.py          # px/mm
python scripts/preview_classify.py --index <overhead>   # live: measurement, match, distance, margin; `r` prints a catalog row
```
