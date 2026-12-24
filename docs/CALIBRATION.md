# Calibration

The build-specific values in `config.yaml` belong to one build. This is how to
read each one off the machine. Sections 1 to 3 are the servo bus and the tray's smart plug;
section 4 is the camera and teaching the arm the tray.

Close anything else that has the bus open first — only one program can hold it.

## 1. Find the servos

```bash
python -m autosort.hardware.bus --port /dev/ttyUSB0 scan
```

Expect three ids: bucket 7, ramp rotate 8, ramp lower 9. The tray is not on the
bus: its motor is switched by a Kasa smart plug (`tray.driver: kasa`). If an id is
missing, check its daisy-chain connector before anything else.

## 2. Read a position

Every angle in `config.yaml` is found the same way: put the mechanism where you
want it, then read the angle off the servo.

**Jog it from the keyboard.** This is the one to use, and it works over SSH.

```bash
python -m autosort.hardware.bus jog 7
#   left / right  nudge by the step      [ / ]  halve / double the step
#   t             torque off to move it by hand, again to hold
#   SPACE         record this angle (all of them print again on quit)
```

Walk the bucket to where it just holds the pieces back, press SPACE, and that
number is `bucket.closed_deg`.

**Or move it by hand.** Free the servo and watch the angle while you move it.

```bash
python -m autosort.hardware.bus torque 7 off     # the servo goes limp
python -m autosort.hardware.bus where 7          # prints the angle ~10x/s
python -m autosort.hardware.bus torque 7 on      # hold it again when done
```

**Mind the wrap.** Angles run 0–360 and the servo takes the short way round, so a
pair that straddles zero goes the wrong way: closed at 352 and open at 40 sends
the bucket backwards through the whole turn. If a pair straddles zero, shift the
servo's horn on its output so the working range sits in the middle instead.

## 3. The numbers to collect

**`bucket.closed_deg` / `bucket.open_deg`.** Closed is the bucket sitting level.
Open is far enough that roughly `dose_pieces` fall out in `open_s` seconds and
then stop. Tip it by hand, read both. Then check it:

```bash
python -m autosort.hardware.bus move 7 <closed>
python -m autosort.hardware.bus move 7 <open>
```

Count what actually comes out and set `dose_pieces` to that, rather than leaving
15 and hoping.

**`ramp.level_deg` / `ramp.lowered_deg`.** Level is the ramp flat enough to hold a
piece still while the camera measures it. Lowered is the smallest tilt where a
piece reliably slides off. Use the heaviest and the lightest part you sort; the
light ones need more tilt.

**`ramp.bins`.** One angle per bin. Park the ramp over each bin in turn and read
the angle. The order in `config.yaml` does not matter, but keep `unknown` as a
real bin you can reach, because every piece the classifier is unsure about goes
there.

**`ramp.deg_per_s`.** Time a full sweep from the first bin to the last and divide.
This only sets how long the cycle waits for the move, so being 20% out costs
throughput, not correctness.

**The tray's pulses.** The knob on the motor's adapter sets how hard it shakes
(start about 40%); `config.yaml` only sets the rhythm. Bench it without the rest
of the machine:

```bash
python scripts/tray_tap.py --login                  # once per computer: finds the plug, remembers it
python -m autosort.hardware.shaker pulse 3          # config timings
python -m autosort.hardware.shaker pulse 3 --on 0.5 --off 1.0
python -m autosort.hardware.shaker off              # if a crash ever leaves it running
```

The tray shakes only when nothing is clear to grab or a pick failed, not when a
dose drops in. Stack a few of your lightest parts (nylon spacers) and tap Enter in
`tray_tap.py`. Raise `pulse_on_s` or `nudge_pulses` until a pile comes apart; lower
them if anything jumps the wall. The plug switches in well under 0.1 s, but the
motor needs a moment to spin up, so if a short pulse does nothing, lengthen it.
Each pulse is one click of the plug's relay, so do not set it to pulse continuously.

**`arm.poses`.** `python scripts/calibrate_ik.py --poses` frees the joints, you
pose the arm, it prints each pose in the right units. `home` is clear of
everything, `tray_hover` is above the tray with the gripper open, `ramp_place` is
over the ramp at the height where the piece is released.

**`arm.ik`.** Measure `link_1`, `link_2` and `tool_len` with a ruler, pivot
centre to pivot centre. Everything else in `arm.ik` is fitted on the machine by
`scripts/calibrate_ik.py` (section 4).

## 4. The camera

```bash
python scripts/list_cameras.py        # index, and the sizes it really gives you
python scripts/calibrate_scale.py --length 24.26
```

A US quarter is 24.26 mm and minted to a tight tolerance, so it works as a
reference without calipers. The script writes `px_per_mm` into `config.yaml`.

Do this after the camera is in its final position and the lens is focused and
locked. Focusing an M12 lens moves it relative to the sensor, which changes the
magnification as well as the sharpness, so refocusing silently invalidates the
scale.

**The tray marks.** Both the camera and the arm are calibrated against one 3x3
grid of marks on the tray floor, 50 mm apart around `tray.center_mm`. Put masking
tape on the floor and mark the nine points with a fine pen, measured from the
arm's pan axis (+x straight out, +y to the left). Because both calibrations use
the same marks, a millimetre of ruler error moves the camera's idea of a point and
the arm's idea of it together, so it cancels instead of adding up.

**`camera.homography`** maps tray pixels to millimetres in the arm's frame:

```bash
python scripts/calibrate_homography.py
```

Click the nine marks in the order printed. It fits all nine and prints a residual
for each; one mark far off the rest is a mis-click or a mis-measured mark. Paste
the matrix, then set `homography_calibrated: true`. Until that flag is set, a
hardware run refuses to start.

**`arm.ik`** — teaching the arm the tray:

```bash
python scripts/calibrate_ik.py --verify
```

The joints go limp and the gripper shuts. Put the jaw tips on each mark, gripper
about vertical, press ENTER; then turn the wrist as asked so it learns the roll.
It fits each joint's sign and offset plus where the shoulder really is, prints the
miss at every mark, writes `arm.ik` into `config.yaml` and sets
`arm.ik.calibrated: true`. Aim for under 2 mm rms. `--verify` then hovers the
gripper over each mark so you can see it. The taught points are saved in `data/`,
and `--from <file>` refits them without the arm.

Redo it whenever the tray, the arm, or the arm's lerobot calibration changes. The
weight of a dose should not need it. The springs sink about 4 mm under the motor
and plate, so a 50 to 100 g dose should add roughly half a millimetre (an
estimate: check it by laying 100 g on the plate and measuring with a ruler), and
`grasp_z` sits 1.5 mm below the floor so the sprung plate takes up the
difference. Calibrate with any ballast weights already fitted, since those do move
the plate.

**`camera.tray_roi` / `camera.ramp_roi`** are fractions of the frame,
`[x0, y0, x1, y1]`. Run `scripts/preview_classify.py` and adjust until each region
holds its mechanism and nothing else.

**`camera.diff_threshold`** is how many grey levels a pixel must differ from the
empty-machine photo to count as part of a piece. Too low and shadows get measured
as part of the piece; too high and pale parts disappear. Start at 60.

## 5. Check it

```bash
python run.py --sim        # the cycle, with your timings
python run.py -n 5         # five real pieces
```

Watch the first five rather than starting a hundred.
