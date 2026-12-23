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

## Connect to the kit from a laptop

The camera is wired to the Pi inside the kit, so the program must run on the kit. A laptop is only used to type the commands. Both must be on the same network and SSH must be turned on in the kit.

**1. On the kit, find its address**

```
hostname -I
```

**2. On the laptop, connect to it.** Change the numbers to the address from step 1.

```
ssh pi@192.168.1.50
```

The line should now start with `pi@` and not `PS C:\`. Every command typed here runs on the kit.

## Install on the kit

Check that the line starts with `pi@`. Copy one command at a time, press Enter and wait for it to finish before the next one. Keep them in order and in the same terminal window.

**1. Download the project**

```
git clone https://github.com/Yonugy/arducam
```

**2. Go into the folder**

```
cd arducam
```

**3. Create a separate Python space**

```
python3 -m venv .venv
```

**4. Turn it on.** You should see `(.venv)` at the start of the line after this.

```
source .venv/bin/activate
```

**5. Install the packages.** This one may take a few minutes.

```
pip install -r requirements.txt
```

**6. Check the install.** This does not use the camera.

```
python box_measure.py demo
```

Do not run Arducam's `Install_dependencies.sh` on the kit. It changes the camera settings of the Pi, which the kit already has set up.

## Every time you open a new terminal

Run these two first.

```
cd ~/arducam
```

```
source .venv/bin/activate
```

## Measure an object

**1. Learn the surface.** Clear the surface first. Do not move the camera after this.

```
python box_measure.py setup
```

**2. Learn from a box of known size.** Change the numbers to the real length, width and height in mm. Run it once for each test box.

```
python box_measure.py calibrate --size 200 150 100
```

**3. Measure any object.** The marked picture is saved as `result.png`.

```
python box_measure.py measure
```

**4. Measure and log the error.** Use this when you know the real size. Each run adds a line to `results.csv`.

```
python box_measure.py measure --truth 250 180 120
```

If the camera moves, run `setup` again and then add `--reset` to the first `calibrate` command.

## Get the latest version

Run this inside the `arducam` folder.

```
git pull
```

## Try the demo on a Windows laptop

This is optional. Only `demo` works here because the laptop has no camera. Run these in PowerShell inside the `arducam` folder.

```
python -m venv .venv
```

```
.venv\Scripts\activate
```

```
pip install -r requirements.txt
```

```
python box_measure.py demo
```

## If the camera does not open

- **Another program**: Close any other camera program first.
- **Camera number**: Add `--device 1` to the command, for example `python box_measure.py setup --device 1`. If it works, add it to every `calibrate` and `measure` command too.
- **Saved frames**: Use `--raw <folder>` with frames saved by Arducam's point cloud demo. The top of `box_measure.py` explains how.

## Limits

- **Objects**: One at a time, taller than 10 mm. Shiny, clear or very black objects scan badly.
- **Shape**: The camera only sees from above, so space under an overhang counts as solid.
- **Colour**: Only the depth sensor is used for now.
