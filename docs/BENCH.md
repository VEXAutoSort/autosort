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

Two serial ports. The one whose scan answers `[7, 8, 9]` is the mechanism
bus; the one that answers `[1..6]` is the arm. The tray is not on either: its
motor is on a Kasa smart plug.

```bash
python -m autosort.hardware.bus --port <MECH-PORT> scan
```

| | value |
|---|---|
| `arm.port` | |
| `bus.port` — the mechanism bus | |

All three of 7, 8, 9 must answer. If one is missing, reseat its daisy-chain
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

A millimetre or two out is fine. Ten is not. Where the shoulder sits is fitted in
step 5b, not measured.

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

## 4. Tray placement and marks — 10 min

Square the tray to the arm: its sides parallel to the arm's straight-out line.
Then measure from the arm's **pan axis** (the vertical axis it swivels on).

| | value |
|---|---|
| `tray.center_mm` — tray centre `[out, left(+)/right(−)]` | |

The SO-101 only reaches the whole 138 mm floor with the gripper pointing straight
down if the tray centre is within about 140–165 mm of the pan axis; out to about
180–200 mm it tilts the gripper up to 20° for the far corners. `pytest` checks
whatever you enter.

Put masking tape on the floor and mark the 3x3 grid that `scripts/calibrate_ik.py`
prints (50 mm apart around the centre) with a fine pen. Steps 5 and 5b both use
these marks.

---

## 5. Homography — 10 min

```bash
python scripts/calibrate_homography.py
```

Click the nine marks from step 4 in the order printed. It prints a residual per
mark. **Under a millimetre or two, or do it again** — a sloppy click here is the
gripper missing by a centimetre later.

| | value |
|---|---|
| `camera.homography` | paste the matrix |
| worst residual | |

Set `camera.homography_calibrated: true` only once this is done.

---

## 5b. Teach the arm the tray — 10 min

```bash
python scripts/calibrate_ik.py --verify
```

Joints go limp, gripper shuts. Jaw tips on each mark, gripper about vertical,
ENTER. Then turn the wrist as it asks. It fits the joint signs and offsets, writes
them into `config.yaml` and sets `arm.ik.calibrated: true`; `--verify` then hovers
over every mark so you can see the result.

| | value |
|---|---|
| rms miss | |
| worst mark | |

Under 2 mm rms. Over that, re-teach the marks it flags.

---

## 6. Servo angles — 15 min

Jog each one, SPACE to record, `q` to quit. It prints everything you recorded.

```bash
python -m autosort.hardware.bus jog 7     # bucket
python -m autosort.hardware.bus jog 8     # ramp rotate
python -m autosort.hardware.bus jog 9     # ramp lower
```

| | value |
|---|---|
| `bucket.closed_deg` — holds the pieces back | |
| `bucket.open_deg` — a dose falls out and then stops | |
| `ramp.level_deg` — flat enough to hold a piece still | |
| `ramp.lowered_deg` — least tilt that still slides a piece off | |
| `ramp.bins` × 7 — ramp parked over each bin | |

The tray: `python -m autosort.hardware.shaker pulse 3` with a dose of nylon
spacers on it. Knob at about 40%.

To tune it by hand, `python scripts/tray_tap.py`: Enter fires the stuck-pick
shake a real run does when the arm misses or pieces are stacked, `d` fires the
dose shake, and `+ - ] [ n` change the timings for that session. Stack a few
pieces, tap, and see whether they come apart without jumping the wall.

The first run asks for the Kasa app login and which plug is the tray's. It keeps
the plug's MAC address and a hash of the login in `~/.config/autosort/shaker.json`
on that computer, and `run.py` uses the same file, so do this once before a real run.

| | value |
|---|---|
| plug logged in on this computer — `python scripts/tray_tap.py --login` | |
| `tray.pulse_on_s` / `pulse_off_s` / `dose_pulses` — pile spreads, nothing jumps the wall | |

For `lowered_deg`, use your **lightest** part. The heavy ones slide at any tilt;
a nylon spacer is what decides this number.

For `open_deg`, count what actually comes out and set `bucket.dose_pieces` to
that, rather than leaving 15 and hoping.

---

## 7. Arm poses — 10 min

`python scripts/calibrate_ik.py --poses` frees the joints; pose the arm by hand and
press ENTER for each. It prints the lines to paste.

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
| tray dose / nudge pulses | |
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
- gripper closes on **one** piece, not two — if not, raise `tray.dose_pulses`
- nothing leaves the tray while it shakes — if it does, lower the knob or
  lengthen `tray.pulse_off_s`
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
