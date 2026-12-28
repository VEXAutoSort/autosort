# VEX AutoSort

A robotic sorting machine that puts loose VEX hardware back into the right bins.

Our robotics lab is constantly covered in gears, screws, spacers and standoffs,
and we lose a couple of hours every week sorting them back where they belong.
Over 20,000 VEX teams around the world deal with the same mess. Industrial
sorters exist, but they're huge, expensive, and built for one kind of part.
AutoSort is meant to be small and cheap enough that a normal team could actually
keep one in their lab.

The idea carries over to anything that comes in a known set of sizes: LEGO
bricks, nuts and bolts in a home workshop or makerspace, and eventually mixed
recycling.

**Team** — Henry, Aditya, Vihaan, Prahlad · [vexautosort.com](https://vexautosort.com)

## How it works

```
bucket tips a dose onto the tray
  -> tray pulses its vibration motor to spread the pieces apart
    -> SO-101 picks one and sets it on the ramp
      -> overhead camera measures it and names it
        -> ramp turns to that bin and lowers, and the piece slides in
```

The arm and the ramp run at the same time. Once the arm has set a piece down the
ramp gets on with classifying and dropping it, while the arm goes back for the
next one. Only the handoff has to wait, since the ramp must be empty before the
arm can let go onto it.

```
arm    |--pick--||place|--pick--||place|--pick--|
ramp             |---dispatch---||---dispatch---|
```

The arm is the slow stage by a wide margin, so a faster arm is where most of
any speedup would come from.

## Why stages instead of one model

The first version was a single Action Chunking Transformer doing the whole job.
We recorded 200 teleoperated demonstrations of picking up one gear and dropping
it in one box, and it still kept missing, because the arm blocked the overhead
camera halfway through the pick. Planning the whole motion from the first frame
fixed that, and the gear went in the box.

It wasn't going to scale, though. Twenty part types into twenty bins would have
been thousands of demonstrations, and when a run failed there was nothing to look
at, because perception, grasping and placement were all the same weights. Seeing
how Ambi Robotics splits AmbiSort into picking, scanning and routing is what made
us rebuild it in stages.

Splitting it up means each stage can be built and tested on its own. Singulation
and dropoff turned out to be mechanical problems, not learning problems. Nothing
here is learned, because nothing yet has to be.

The old datasets and policies are at
[huggingface.co/VEXAutoSort](https://huggingface.co/VEXAutoSort), with notes in
[`archive/act/`](archive/act/README.md).

## Classification

No model, no training set. Every VEX fastener is #8-32 and every gear is 24
diametral pitch, so part sizes land on a known lattice. The camera measures the
piece in millimetres and snaps it to the nearest row of
`autosort/vision/vex_parts.yaml`.

```
frame - photo of the empty machine -> mask -> mm -> nearest row
```

Masking is a difference against the empty-machine photo rather than a threshold,
since a steel screw is as bright as the white surface under it.

A piece comes back `unknown` either because nothing in the table is close or
because two labels fit equally well, and either way it goes to the reject bin.
Some pairs genuinely are the same photograph — a 1/4" standoff on its end and a
low-profile hex nut are both a 6.35 mm hexagon with one hole — so both are in the
table on purpose, and the machine refuses to guess between them.

Two pieces stuck together get caught here rather than at the grasp. A silhouette
can't tell a touching pair from one odd part, so the arm lifts it, the ramp
measures something that matches nothing, and it goes to reject.

Adding a part is one keypress:

```bash
python scripts/preview_classify.py --add gear     # put the part down, press r
python scripts/preview_classify.py --test gear    # drop it 10 times for an accuracy report
```

## Running it

```bash
python run.py --sim           # the whole machine, no hardware
python run.py --sim --fast    # the same without the waits
python run.py                 # the real machine
python run.py -n 20           # stop after 20 pieces
```

Everything tunable is in `config.yaml`. Build-specific values are read off the
machine. [`docs/BENCH.md`](docs/BENCH.md) is the one-pass checklist for a fresh build; [`docs/CALIBRATION.md`](docs/CALIBRATION.md)
explains each value in more detail.

```bash
python scripts/list_cameras.py             # camera index, and the sizes it really gives
python scripts/calibrate_scale.py          # px/mm, written back into config.yaml
python scripts/calibrate_homography.py     # tray pixels -> the arm's millimetres
python scripts/calibrate_ik.py --verify    # teach the arm the same tray marks
python -m autosort.hardware.shaker pulse 3 # the tray's smart-plug motor on its own
python scripts/measure_timings.py          # time the real mechanisms, no calibration needed
python scripts/preview_classify.py         # live measurement, match, distance, margin
python -m autosort.hardware.bus scan       # which servos answer
python -m pytest tests                     # no hardware needed
```

Three calibrations carry everything: `px_per_mm`, the homography, and the arm's
fitted IK. The last two are taught on the same nine marks on the tray floor. Re-measure
`px_per_mm` whenever the camera moves or the lens is refocused, because focusing
an M12 lens changes the magnification along with the sharpness.

## Layout

```
run.py                  the only entry point
config.yaml             every parameter
autosort/
  config.py             load config.yaml, refuse bad combinations before a run
  cycle.py              the run loop and the arm/ramp overlap
  kinematics.py         top-down IK for the SO-101, and the fit that calibrates it
  hardware/
    bus.py              the servo bus the bucket, tray and ramp share
    mechanisms.py       bucket, tray, ramp
    shaker.py           the tray's vibration motor on a Kasa smart plug, pulsed
    arm.py              SO-101: IK, pick, place
    sim.py              a fake machine, so the cycle runs with nothing plugged in
  vision/
    camera.py           the overhead camera and its reference photo
    locate.py           find a piece on the tray and work out how to grab it
    measure.py          mask to millimetres
    catalog.py          the part table and nearest-row matching
    classify.py         name the piece on the ramp, or reject it
    vex_parts.yaml      the part table
archive/act/            notes on the ACT version
scripts/                calibration and preview tools
tests/                  the cycle, the config checks, the measurements
```

## Specification

| | |
|---|---|
| Accuracy target | 90% to the right bin, the rest to reject |
| Part types | gear, standoff, screw, nut, spacer, collar |
| Dose | 15 pieces per bucket tip |
| Arm | SO-101, 5-DOF, overhead camera, no learned policy |
| Bins | 7, including reject |
