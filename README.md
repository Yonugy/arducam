# B0548 Object Measure

Proof of concept that measures one object with the Arducam RGBD ToF Camera Kit B0548. The camera looks down at a flat surface and the program gives the length, width, height and volume of the object on it. It is meant for objects up to 300 mm on each side.

![Live view page with a simulated object](docs/live_view.png)

The picture above shows the live view page with a simulated object.

## Status

- **Simulated data**: Working. Sizes came out within about 2 mm.
- **Real camera**: Opens and shows a live picture at about 11 frames per second. Accuracy not tested yet.

## Physical setup

- **Camera position**: Above the surface and looking down, about 850 mm away. Straight down is best. A slant of up to about 45 degrees also works in simulation, for example 600 mm high and 600 mm back from the object. A camera standing on the same table and looking sideways does not work.
- **Easy way to mount it**: Lay the kit on the edge of a desk with the lens over the edge and pointing at the floor, then put something heavy on it. The object goes on the floor below.
- **Closest distance**: The camera cannot read anything closer than 200 mm. For small objects the camera can be lower, down to about 400 mm above the surface.
- **Surface**: Flat, matte and plain. The camera sees about 1060 x 790 mm from 850 mm away.
- **Test boxes**: Three boxes of different sizes, measured with a ruler.

## Files

Keep these together in one folder named `arducam` on the laptop.

- **live_view.py**: The live view page with the buttons.
- **box_measure.py**: Does the measuring. The live view needs it.
- **requirements.txt**: The Python packages to install.
- **README.md**: This guide.
- **docs**: The picture used in this guide.

## Copy the program to the kit

The camera is wired to the Pi inside the kit, so the program must run on the kit. The laptop and the kit must be on the same network and SSH must be turned on in the kit.

**1. On the kit, find its address**

```
hostname -I
```

**2. On the laptop, open a terminal in the `arducam` folder.** In File Explorer, right click inside the folder and choose Open in Terminal.

**3. Make a folder on the kit.** Change the numbers to the address from step 1, here and in every command below.

```
ssh pi@192.168.1.50 mkdir -p arducam
```

**4. Copy the files**

```
scp box_measure.py live_view.py requirements.txt README.md pi@192.168.1.50:arducam/
```

Do not copy the `.venv` folder. The one made on Windows does not work on the kit.

Without a network, copy the same four files with a USB drive into `/home/pi/arducam` on the kit.

## Connect to the kit from the laptop

```
ssh -L 8000:localhost:8000 pi@192.168.1.50
```

The line should now start with `pi@` and not `PS C:\`. Every command typed here runs on the kit. The `-L` part lets the laptop open the live view page.

## Install on the kit

Do this once. The kit needs internet for step 4. Check that the line starts with `pi@`. Copy one command at a time, press Enter and wait for it to finish before the next one. Keep them in order and in the same terminal window.

**1. Go into the folder**

```
cd ~/arducam
```

**2. Create a separate Python space**

```
python3 -m venv .venv
```

**3. Turn it on.** You should see `(.venv)` at the start of the line after this.

```
source .venv/bin/activate
```

**4. Install the packages.** This one may take a few minutes.

```
pip install -r requirements.txt
```

**5. Check the install.** This does not use the camera.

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

## Live view

This shows what the camera sees and lets you measure from the same page.

**1. Start it on the kit**

```
python live_view.py
```

**2. Open the page in a browser**, on the laptop or on the kit's own screen.

```
http://localhost:8000
```

**3. Use the buttons in order**

- **Learn empty surface**: Clear the surface first. Do not move the camera after this.
- **Calibrate**: Place a box of known size, type its real size and press the button. Repeat with other boxes.
- **Measure**: Place any object and press the button. If you also type its real size, the error is added to `results.csv`.

The left picture is the grey infrared picture from the depth sensor. It is not in colour, but it is the exact view used for measuring. Red areas cannot be measured. Press `Ctrl + C` in the terminal to stop.

To see the colour camera, stop the live view and run Arducam's own `run-rgbd` on the kit's screen.

## Measure without the live view

These commands do the same steps in the terminal. Stop the live view first, because only one program can use the camera.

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

## See the 3D view in RViz

RViz is the 3D viewer that comes with the kit. It shows the camera's points in 3D but does not measure anything.

RViz opens a window, so do this on the kit with a screen, keyboard and mouse connected. The window does not appear on the laptop when you are connected with `ssh`. Stop the live view first, because only one program can use the camera.

**1. Open a new terminal on the kit and load ROS 2.** ROS 2 is the robot software that RViz belongs to. The line should not start with `(.venv)`.

```
ros-setup
```

**2. Start the camera.** Leave this terminal open.

```
ros2 run arducam_rclcpp_rgbd_pointcloud rgbd_pointcloud
```

**3. Open a second terminal on the kit and load ROS 2 again**

```
ros-setup
```

**4. Open RViz**

```
rviz2
```

**5. Show the points.** In RViz, click `Add`, open the `By topic` tab, choose `PointCloud2` and click `OK`.

To stop, close RViz and press `Ctrl + C` in the first terminal. The live view can use the camera again after that.

### If RViz shows nothing

RViz needs the right name in `Fixed Frame`, at the top left under `Global Options`. To find the name, open a third terminal and load ROS 2.

```
ros-setup
```

List what the camera is sending.

```
ros2 topic list -t
```

Find the line that ends with `PointCloud2` and note the name at the start of it. Put that name in place of `/point_cloud` below.

```
ros2 topic echo /point_cloud --once --field header.frame_id
```

Type the name it prints into `Fixed Frame`. If the points are too small to see, open `PointCloud2` in the list on the left and raise `Size (m)` to 0.005.

### If RViz does not open

For a RenderSystem error, Arducam's advice is to switch the display to X11. Run the command below, go to Advanced Options, then Wayland, choose X11 and restart the kit.

```
sudo raspi-config
```

## Update the program on the kit

**1.** Press `Ctrl + C` on the kit to stop the live view.

**2.** On the laptop, open a terminal in the `arducam` folder and copy the files again. This replaces the old ones and keeps your calibration and results.

```
scp box_measure.py live_view.py requirements.txt README.md pi@192.168.1.50:arducam/
```

**3.** Start the live view again on the kit. The old version keeps running until you do.

## Try the demo on a Windows laptop

This is optional. Only made-up data works here because the laptop has no camera. Run these in PowerShell inside the `arducam` folder.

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
python live_view.py --simulate
```

Then open `http://localhost:8000` in the browser. Press `Swap simulated object` to change what is on the surface.

## If the camera does not open

- **Another program**: Close any other camera program first.
- **Camera number**: Add `--device 1` to the command, for example `python live_view.py --device 1`.
- **Saved frames**: Use `--raw <folder>` with frames saved by Arducam's point cloud demo. The top of `box_measure.py` explains how.

## Limits

- **Objects**: One at a time, taller than 10 mm. Shiny, clear or very black objects scan badly.
- **Shape**: The camera only sees from above, so space under an overhang counts as solid.
- **Colour**: Only the depth sensor is used for now.
