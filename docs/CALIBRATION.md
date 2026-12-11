# Calibration

The build-specific values in `config.yaml` belong to one build. This is how to
read each one off the machine. Nothing here needs the arm; it is all the servo bus
and the camera.

Close anything else that has the bus open first — only one program can hold it.

## 1. Find the servos

```bash
python -m autosort.hardware.bus --port /dev/ttyUSB0 scan
```

Expect four ids: bucket 7, ramp rotate 8, ramp lower 9, tray 10. If one is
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

**`tray.vibrate_s`.** Drop a dose and watch. Long enough that pieces separate,
short enough that they do not walk off the tray. `nudge_s` is the shorter shake
used after a failed pick.

**`arm.poses`.** Teleoperate the arm into each pose and read the joint angles off
the follower. `home` is clear of everything, `tray_hover` is above the tray with
the gripper open, `ramp_place` is over the ramp at the height where the piece is
released.

**`arm.ik`.** Measure the arm with a ruler: shoulder pivot to elbow, elbow to
wrist pivot, wrist pivot to gripper tip, and the shoulder pivot's height above the
tray. These only have to be right to a millimetre or two.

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

**`camera.homography`** maps tray pixels to millimetres in the arm's own frame.
Put four markers on the tray, measure each from the arm base, and run:

```bash
python scripts/calibrate_homography.py
```

Paste the matrix it prints, then set `homography_calibrated: true`. Until that
flag is set, a hardware run refuses to start.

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
