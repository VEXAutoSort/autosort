# AutoSort

A machine that sorts loose VEX hardware back into bins.

Our lab fills with gears, screws, standoffs and spacers during build season. Every
couple of weeks the team spent an afternoon putting them back where they belong.
AutoSort does that job instead.

**Team 11101B** — Henry, Aditya, Vihaan, Prahlad

## How it works

```
bucket tips a dose onto the tray
  -> tray vibrates the pieces apart
    -> SO-101 picks one piece and sets it on the ramp
      -> overhead camera measures it and names it
        -> ramp rotates to that bin and lowers, and the piece slides in
```

The arm and the ramp run at the same time. As soon as the arm has set a piece
down, the ramp starts classifying and dispensing it while the arm goes back to the
tray for the next one. The only thing that has to wait is placing onto the ramp,
since the ramp must be clear first.

```
arm    |--pick--||place|--pick--||place|--pick--|
ramp             |---dispatch---||---dispatch---|
```

In simulation, with the timings in `config.yaml`, that overlap takes a piece from
8.9 seconds to 6.8 seconds. Those are not measured on hardware yet.

## Why stages instead of one model

The first version was a single Action Chunking Transformer that did the whole job
end to end. Teaching it to pick up one gear and put it in a box took 50
teleoperated demonstrations. Twenty part types into twenty bins would have taken
thousands, and when a run failed there was no way to tell which part of it had
failed, because perception, grasping and placement all lived in the same weights.

So the job was split into stages that can be built and tested on their own.
Singulation and dropoff are ordinary code and mechanical design. Nothing is
learned unless it has to be, and at the moment nothing has to be.

The datasets and trained policies from the ACT version are kept at
[huggingface.co/VEXAutoSort](https://huggingface.co/VEXAutoSort), with notes in
[`archive/act/`](archive/act/README.md).

## Classification

There is no model and no training set. Every VEX fastener is #8-32 and every gear
is 24 diametral pitch, so part sizes fall on a known lattice. The camera measures
the piece in millimetres and matches it to the nearest entry in
`autosort/vision/vex_parts.yaml`.

```
frame - photo of the empty machine -> mask -> mm measurement -> nearest entry
```

Segmentation is a difference against a reference photo of the empty machine rather
than a threshold on the frame, because a steel screw is as bright as the white
surface under it.

A piece comes back `unknown` in two cases: nothing in the table is close to it, or
two different labels fit equally well. Both go to the reject bin to be dropped
again. Some pairs really are the same photograph, so the system refuses to guess.
A 1/4" standoff standing on end and a low-profile hex nut are both a 6.35 mm
hexagon with one hole, and both are in the table on purpose.

Two pieces stuck together are caught here rather than at the grasp. A silhouette
cannot reliably tell a touching pair from one odd part, so the arm picks it up,
the ramp measures something that matches nothing, and it goes to reject.

Teaching it a new part is one keypress:

```bash
python scripts/preview_classify.py --add gear     # put the part down, press r
python scripts/preview_classify.py --test gear    # drop it 10 times, get an accuracy report
```

## Running it

```bash
python run.py --sim           # the whole machine, no hardware, real timing
python run.py --sim --fast    # the same without the waits, for a quick check
python run.py                 # the real machine
python run.py -n 20           # stop after 20 pieces
```

Every parameter is in `config.yaml`. Values marked `MEASURE` are placeholders
until they are read off the machine; see [`docs/CALIBRATION.md`](docs/CALIBRATION.md).

```bash
python scripts/list_cameras.py        # camera index and the sizes it really gives
python scripts/calibrate_scale.py     # measure px/mm, writes it into config.yaml
python scripts/preview_classify.py    # live view: measurement, match, distance, margin
python -m autosort.hardware.bus       # which servos are answering on the bus
python -m pytest tests                # 26 tests, no hardware needed
```

`px_per_mm` is the one measured constant everything depends on. Re-run
`calibrate_scale.py` whenever the camera moves or the lens is refocused, because
focusing an M12 lens changes the magnification as well as the sharpness.

## Layout

```
run.py                  the only entry point
config.yaml             every parameter for the machine
autosort/
  config.py             load config.yaml, reject bad combinations before a run
  cycle.py              the run loop and the arm/ramp overlap
  hardware/
    bus.py              the servo bus the bucket, tray and ramp share
    mechanisms.py       bucket, tray, ramp
    arm.py              SO-101: inverse kinematics, pick, place
    sim.py              a simulated machine, so the cycle runs with nothing plugged in
  vision/
    camera.py           the overhead camera and its reference photo
    locate.py           find a piece on the tray and work out how to grab it
    measure.py          mask to a millimetre measurement
    catalog.py          the part table and nearest-entry matching
    classify.py         name the piece on the ramp, or reject it
    vex_parts.yaml      the part table
archive/act/            notes on the ACT version this replaced
scripts/                calibration and preview tools
tests/                  the cycle, the config checks, and the measurements
```

## Where it is

Classification works on real parts. Two are taught so far, a metal gear and a
high-strength shaft collar, and both were correct on every drop in testing. About
thirty more rows are seeded from published VEX dimensions and have not been checked
against real parts yet.

The full machine runs end to end in simulation with tests. It has not run end to
end on hardware, the distributor and ramp CAD are still being revised, and the
servo positions in `config.yaml` are placeholders. There is no measured throughput
or reliability figure yet; the target is 100 pieces per run at 90% or better, and
the real number goes here once the machine has done it.

`STATUS.md` has the dated measurements and what is still a placeholder.
`CONTRIBUTING.md` is for anyone working on it.

Parts of this code were written with Claude Code.
