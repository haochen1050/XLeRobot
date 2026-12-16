# Table alignment for the 3-omniwheel XLeRobot

Drives the base to a taught pose in front of a table using an AprilTag and the head RealSense, in short pulses that
each end in a verified stop. Ported from AlohaMini. The code is in `software/src/table_alignment`.

How it works, the code layout, host-PC notes and troubleshooting: [OVERVIEW.md](../../../OVERVIEW.md).

Runs on the XLeRobot at the DGX with a fixed Orbbec camera (`--no-head`) and a tag cube. It has not been run with
the head motors or a RealSense yet. On a new setup the steps below are also the bring-up: do them in order, and
don't skip the sign check. Results so far are in [OVERVIEW.md](../../../OVERVIEW.md#status).

Software stopping is not an emergency stop. Keep a hand on the base power whenever it is on.

## Install

```bash
pip install -e software/plugins/xlerobot_table_alignment
cd software/examples/table_alignment
```

Stop teleoperation first: these scripts need the motor ports and the camera to themselves. Calibration and logs go
to `outputs/table_alignment/` under the current directory, so always run from the same folder.

Defaults are `--port /dev/ttyACM1` for the wheels and `--head-port /dev/ttyACM0` for the head. The numbers can swap
between boots. Both scripts check by motor ID before writing anything, and tell you if the port is the wrong one.

Stow the arms first. Nothing here commands them, and the base moves whether or not they hold torque.

## 1. Wheel directions

On clear floor, away from the table:

```bash
python wheels.py --pulse-test
python wheels.py
```

Each key is one 0.3 s pulse. `W` must go forward, `A` left and `Q` counter-clockwise from above. If a direction is
wrong, **stop**: the alignment depends on these signs.

While here, check that each key moves the base at all and in a straight line. The cart's casters must swivel before
it tracks, and short pulses may stall (see Tuning).

## 2. Head pose

Stand the robot about where it will stop at the table. Point the head so the tag is well inside the image, then:

```bash
python table_perception.py snapshot   # saves outputs/table_alignment/snapshot.png with detected tags drawn
python head_pose.py capture
```

**Fixed camera, no head motors:** skip `head_pose.py` and add `--no-head` to `calibrate-extrinsics`, `teach` and
`align_to_table.py`. Nothing then checks that the camera has not moved, so redo steps 3 and 5 if it is bumped.

The head now holds this pose, and it stays held after the script exits. Everything after this is valid only at this
pose. If you capture again, redo steps 3 and 5. `head_pose.py goto` slowly returns to it after a power cycle, and
`head_pose.py check` shows how far off it is.

## 3. Camera calibration

```bash
python table_perception.py realsense-intrinsics
```

With an Orbbec camera (such as a Femto Bolt) instead, give the V4L2 device and its mode before the subcommand on
every call, and read its factory calibration with `orbbec-intrinsics` (needs `pip install --no-deps pyorbbecsdk2`
and the SDK's udev rules):

```bash
python table_perception.py --camera /dev/video8 --size 1280x720 --fourcc MJPG orbbec-intrinsics
```

Lay the tag flat on the floor where the head camera sees it, with its printed top pointing away from the robot.
Measure from the base centre (the middle of the three omniwheels) to the tag centre:

```bash
python table_perception.py calibrate-extrinsics --tag-x 0.60 --tag-y 0.0
```

Check the printed camera position against a tape measure. A tag standing upright facing the robot also works
(`--tag-mount vertical --tag-z <centre height>`), but flat is more accurate: any lean of the holder goes into the
camera pitch. Nothing is saved if the median reprojection is over 2 px, which usually means the wrong `--tag-mount`.

## 4. Tag on the table

```bash
python table_perception.py watch --tag-edge-offset 0.3 --tag-yaw-deg -90
```

`--tag-edge-offset` is the tag centre's distance in from the table's front edge. Move the robot by hand: distance,
lateral and heading errors must change in the expected direction.

With a tag cube instead of a single tag (13 cm cube, 10 cm tags), use `--tag-mount cube` in `watch`, `teach` and
`align_to_table.py`; `--tag-edge-offset` is then the cube centre's distance from the front edge. The cube can
stand on the table or on a holder: its height doesn't matter.

`--cube-faces` says which tag is on which face and how it is turned. The default is the lab's cube:
`top=5,front=2,left=3,right=1,back=0` (tag 4 on the bottom). `@TURN` is how far the tag is turned counter-clockwise, seen
from outside the cube, from printed top up (for the top tag, from printed top pointing right as seen from the
front). To check a layout, face the cube, run `watch`, and turn the cube a quarter turn at a time: the readings
should stay the same apart from the heading.

## 5. Teach the target

Park the robot by hand exactly where it should end up, then:

```bash
python table_perception.py teach --tag-edge-offset 0.3 --tag-yaw-deg -90
```

## 6. Align

One axis at a time from a small offset, then all together:

```bash
python align_to_table.py --tag-edge-offset 0.3 --tag-yaw-deg -90 --axes heading --dry-run
python align_to_table.py --tag-edge-offset 0.3 --tag-yaw-deg -90 --axes heading
python align_to_table.py --tag-edge-offset 0.3 --tag-yaw-deg -90 --axes lateral
python align_to_table.py --tag-edge-offset 0.3 --tag-yaw-deg -90 --axes distance
python align_to_table.py --tag-edge-offset 0.3 --tag-yaw-deg -90 --axes heading,lateral,distance --note spot1
```

For a round table, add `--table-radius 0.3`. Measure the robot before orbiting: the keep-out radius defaults to table
radius + 0.40 m, which assumes nothing reaches further than 0.30 m from the base centre. That is the bare cart, so if
the arms stick out further, set `--keepout-radius`.

`--retries N` starts again, up to N times, after a fault that left the base stopped. It never retries after Ctrl-C,
an unconfirmed stop or a moved head. Each attempt writes its own log. A run that often needs retries has a cause
worth finding: check the fault reasons with `align_report.py`.

`align_report.py` tabulates the trial logs.

## Tuning

- `--min-linear-speed` (0.01 m/s) and `--min-heading-speed` (3 deg/s). The defaults converged on the XLeRobot at
  the DGX. Raise them if small corrections do nothing: if alignment faults with an error that does not shrink, try
  this first.
- Head tolerance: 6 ticks (about 0.5 deg), `DEFAULT_TOLERANCE_TICKS` in `head.py`. Set on AlohaMini and not yet
  checked here. Raise it only if the head holds still but the check still faults.
