# Bench checklist

One pass, in this order, to take the machine from a fresh build to a real run.
Write each number in the right-hand column as you get it, then type them into
`config.yaml`. Budget an hour the first time.

Only one program can hold the servo bus, so close anything else that has it open.

---

## 1. Ports and servos — 5 min

```bash
bash scripts/find_ports.sh
```

Two serial ports. The one whose scan answers `[7, 8, 9, 10]` is the mechanism
bus; the one that answers `[1..6]` is the arm.

```bash
python -m autosort.hardware.bus --port <MECH-PORT> scan
```

| | value |
|---|---|
| `arm.port` | |
| `bus.port` — the mechanism bus | |

All four of 7, 8, 9, 10 must answer. If one is missing, reseat its daisy-chain
connector before going further — a servo that answers intermittently will waste
the rest of this hour.

---

## 2. Arm link lengths — 10 min

Ruler, arm powered off. Pivot centre to pivot centre.

| | value |
|---|---|
| `ik.link_1` — shoulder pivot to elbow pivot | |
| `ik.link_2` — elbow pivot to wrist pivot | |
| `ik.tool_len` — wrist pivot to gripper tip, jaws closed | |
| `ik.base_height` — shoulder pivot above the tray surface | |

A millimetre or two out is fine. Ten is not.

---

## 3. Camera scale — 10 min

Mount the camera, focus it, **lock the focus ring**. Do not touch focus after
this — on an M12 lens, focusing changes magnification as well as sharpness, and
every number below it goes stale.

```bash
python scripts/list_cameras.py
python scripts/calibrate_scale.py --length 24.26
```

Put a US quarter on the tray (24.26 mm, tight tolerance, no calipers needed).
The script writes `px_per_mm` into `config.yaml` itself.

| | value |
|---|---|
| `camera.device` — the by-id path, from `list_cameras.py` | |
| `camera.index` — the fallback | |
| `camera.px_per_mm` | written automatically |

Then check the two regions hold the right things and nothing else:

```bash
python scripts/preview_classify.py
```

| | value |
|---|---|
| `camera.tray_roi` | |
| `camera.ramp_roi` | |

---

## 4. Tray geometry — 5 min

Two ruler measurements, from the arm's base.

| | value |
|---|---|
| base to the tray's **near edge**, straight out | |
| tray centre **left (+) or right (−)** of the base | |

Put these two into the matrix in `config.yaml`; that gets most of the
accuracy before you click anything.

---

## 5. Homography — 10 min

```bash
python scripts/calibrate_homography.py
```

Edit `TRAY_POINTS` at the top of the script to your tray's four corners in the
arm's frame (+x straight out, +y to the left), using the two numbers from step 4.
Then click those four corners in the same order.

It prints a residual per corner. **Under a millimetre or two, or do it again** —
a sloppy click here is the gripper missing by a centimetre later.

| | value |
|---|---|
| `camera.homography` | paste the matrix |
| worst residual | |

Set `camera.homography_calibrated: true` only once this is done.

---

## 6. Servo angles — 15 min

Jog each one, SPACE to record, `q` to quit. It prints everything you recorded.

```bash
python -m autosort.hardware.bus jog 7     # bucket
python -m autosort.hardware.bus jog 10    # tray
python -m autosort.hardware.bus jog 8     # ramp rotate
python -m autosort.hardware.bus jog 9     # ramp lower
```

| | value |
|---|---|
| `tray.shake_deg` / `shake_hz` — raise until pieces separate, lower if they walk off | |
| `bucket.closed_deg` — holds the pieces back | |
| `bucket.open_deg` — a dose falls out and then stops | |
| `ramp.level_deg` — flat enough to hold a piece still | |
| `ramp.lowered_deg` — least tilt that still slides a piece off | |
| `ramp.bins` × 7 — ramp parked over each bin | |

For `lowered_deg`, use your **lightest** part. The heavy ones slide at any tilt;
a nylon spacer is what decides this number.

For `open_deg`, count what actually comes out and set `bucket.dose_pieces` to
that, rather than leaving 15 and hoping.

---

## 7. Arm poses — 10 min

Teleoperate the arm into each pose and read the joint angles off the follower.

| | value |
|---|---|
| `arm.poses.home` — clear of everything | |
| `arm.poses.tray_hover` — above the tray, gripper open | |
| `arm.poses.ramp_place` — over the ramp, at release height | |

---

## 7b. Measured timings — 10 min, no calibration needed

Worth doing even before step 5, because it needs nothing calibrated. This drives
the real bucket, tray and ramp and times each operation, then (with `--with-arm`)
times the arm's pose moves.

```bash
python scripts/measure_timings.py --with-arm
```

Clear the tray and the ramp first; the arm moves with an empty gripper.

| | value |
|---|---|
| `bucket.open_s` | |
| `tray.vibrate_s` / `nudge_s` | |
| `ramp.deg_per_s` | |
| `arm.timing.move_s` / `grip_s` | |
| implied seconds per piece | |

That turns the cycle budget from assumed into measured. It is still not a sorted
run — step 8 is.

---

## 8. First run

```bash
python -m pytest tests
python run.py --sim
python run.py -n 5
```

Watch all five. What to look for, in order of what usually goes wrong:

- gripper arrives **centred** on the piece — if not, the homography is off
- gripper closes on **one** piece, not two — if not, raise `tray.vibrate_s`
- piece sits still on the ramp while the camera reads it — if not, `ramp.level_deg`
- piece actually slides off — if not, `ramp.lowered_deg`
- it lands in the **right** bin — if not, that bin's angle

Fix whatever failed, re-run five. Only then:

```bash
python run.py -n 200
```

| | value |
|---|---|
| pieces sorted | |
| correct bin | |
| seconds per piece | |
| pieces per hour | |

The report prints the last two. That line is the number worth quoting, because
you will have measured it.
