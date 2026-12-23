# B0548 Object Measure

Proof of concept that measures one object with the Arducam RGBD ToF Camera Kit B0548. The camera looks straight down at a flat surface and the program gives the length, width, height and volume of the object on it. It is meant for objects up to 300 mm on each side.

![Sample result from simulated data](docs/demo_result.png)

The picture above comes from simulated data.

## Status

- **Simulated data**: Working. Sizes came out within about 2 mm.
- **Real camera**: Not tested yet.

## Physical setup

- **Camera height**: 850 mm above the surface, pointing straight down.
- **Surface**: Flat, matte and plain. The camera sees about 1060 x 790 mm at this height.
- **Test boxes**: Three boxes of different sizes, measured with a ruler.

## Install

```
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

Do not run Arducam's `Install_dependencies.sh` on the kit. It changes the camera settings of the Pi, which the kit already has set up.

## Use

| Step | Command | What it does |
|---|---|---|
| 1 | `python box_measure.py demo` | Checks the install without a camera |
| 2 | `python box_measure.py setup` | Learns where the empty surface is |
| 3 | `python box_measure.py calibrate --size 200 150 100` | Learns from a box of known size in mm, run once per box |
| 4 | `python box_measure.py measure` | Measures the object |

Add `--truth 250 180 120` to `measure` to log the error to `results.csv`.

Do not move the camera after step 2. If it moves, run step 2 again and then calibrate with `--reset`.

## If the camera does not open

- **Another program**: Close any other camera program first.
- **Camera number**: Try `--device 1`.
- **Saved frames**: Use `--raw <folder>` with frames saved by Arducam's point cloud demo. The top of `box_measure.py` explains how.

## Limits

- **Objects**: One at a time, taller than 10 mm. Shiny, clear or very black objects scan badly.
- **Shape**: The camera only sees from above, so space under an overhang counts as solid.
- **Colour**: Only the depth sensor is used for now.
