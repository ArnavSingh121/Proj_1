# Proj_1: UAV Mapping and Localization System

CS 4800 (Software Engineering), Cal Poly Pomona.

A drone estimates its position and builds a 3D map of its surroundings with RTAB-Map
(RGB-D SLAM). In simulation, PX4 + Gazebo Harmonic stream the drone's camera, IMU and odometry
into ROS 2. On the real drone, a Jetson runs the same mapping with a Stereolabs ZED camera.

| Folder | What |
|---|---|
| [`sim/`](sim) | Simulation: custom drone models, launch, bridge and RTAB-Map scripts |
| [`jetson/`](jetson) | Real drone: install script and launch files for the Jetson + ZED |
| [`zed_usb/`](zed_usb) | The real ZED on a laptop without an NVIDIA GPU (CPU depth, same topics as on the drone) |
| [`tools/`](tools) | Flight recorder and replay; save, reload and monitor the occupancy map; camera viewer (works with all three setups) |
| [`tests/`](tests) | Test suite (`make test`), no simulator or camera needed |
| [`laptop/`](laptop) | One-command scripts for the whole stack on a laptop, and the demo guide |
| [`Makefile`](Makefile) | One-command install and run targets for both (`make help`) |

## Environment

- Ubuntu 22.04, ROS 2 Humble
- PX4-Autopilot built from source, Gazebo Harmonic 8.x
- RTAB-Map, OctoMap server, MAVROS, QGroundControl 5.0.8

> Use `ros-humble-ros-gzharmonic`, **not** the default `ros-humble-ros-gz-bridge`.
> The default one is built for Gazebo Fortress: the topics show up but no data flows.

## Install dependencies (simulation, on a laptop)

The [Makefile](Makefile) installs everything on a fresh Ubuntu 22.04 machine.
It skips steps that are already done, so it is safe to re-run.

```bash
make check   # see what is installed / missing (changes nothing)
make deps    # install everything (asks for sudo; PX4 build takes a while)
make help    # list individual targets (ros, gazebo, slam, px4, models, qgc, ...)
```

PX4 is cloned to `~/PX4-Autopilot` at the commit we validated (`PX4_REF` in the Makefile).
Use a different folder with `make deps PX4_DIR=/path/to/PX4-Autopilot`.

An existing `~/PX4-Autopilot` is left on whatever version it is on. `make check` prints that
version; to move it to the validated one:

```bash
cd ~/PX4-Autopilot && git fetch origin && git checkout 2c47a16f563b86d895b394a0f3dd8848b0ccdd78 \
  && git submodule update --init --recursive && make px4_sitl
```

QGroundControl is pinned to v5.0.8: newer releases need Ubuntu 24.04 and do not start on 22.04.

## One-time setup: install our drone models into PX4

Our drone needs custom Gazebo models, in [`sim/models/`](sim/models):

| Model | Change |
|---|---|
| `x500_depth` | Adds the OdometryPublisher plugin (ground-truth odometry, 3D) and a 3D lidar. The odometry goes to `/ground_truth/odometry_with_covariance`: on its default topic PX4 would read it as external vision, i.e. be handed the true position |
| `OakD-Lite` | 640x480 RGB + depth at 15 Hz (30 is more than Gazebo can render here), frame id `camera_optical_frame`; RGB field of view matches the depth camera (1.274 rad) so the two images line up pixel for pixel |
| `lidar_3d` | 3D lidar model (not in stock PX4) |
| `depot` | Warehouse building, shelves and crates of the `default_warehouse` world (not in stock PX4; Open Robotics, from Gazebo Fuel) |
| `person` | Standing person, placed 3 times in `default_warehouse` (not in stock PX4; Marina Kollmitz, from Gazebo Fuel) |

The same step copies our worlds, in [`sim/worlds/`](sim/worlds), into PX4's `Tools/simulation/gz/worlds/`.

`make deps` installs them. To re-copy them by hand (originals are backed up as `*.orig`):

```bash
make models   # same as ./sim/install_models.sh ~/PX4-Autopilot
```

## Running the simulation

Terminal 1 starts PX4 + Gazebo. The first start can take a minute or two. On a laptop with an NVIDIA
GPU (driver working, `nvidia-smi` runs) Gazebo renders on it; `GPU=integrated make sim` keeps the
default GPU. Without that, a hybrid-graphics laptop renders on the integrated GPU and the sim crawls.

```bash
make sim      # same as ./sim/launch_sim.sh ~/PX4-Autopilot
make qgc-run  # QGroundControl (another terminal); connects to the sim by itself
```

Terminal 2 starts the Gazebo → ROS 2 bridge. Leave it running.
`make bridge` and `make rtabmap` use [`sim/fastdds.xml`](sim/fastdds.xml), a Fast DDS profile with shared memory:
with `ROS_LOCALHOST_ONLY=1` alone, the 1 MB camera images go over UDP and reach RTAB-Map at a few Hz.

```bash
make bridge   # same as ./sim/bridge.sh
```

Terminal 3 starts RTAB-Map (RGB-D SLAM with its own visual odometry) and its viewer.
Fly the drone (QGroundControl, or `commander takeoff` in the PX4 shell) to build the map.
PX4 refuses to arm until QGroundControl is connected; `make sim NO_GCS=true` lets `commander takeoff`
work without it (sim only: it also turns off the return-home failsafe on GCS link loss).
After a crash, `make reset-drone` puts the drone back upright at its start point, disarmed, without
restarting anything (Gazebo's own reset button deletes the drone; then only restarting `make sim` helps).
To fly with a gamepad and move the camera with it, see [Flying with a gamepad](#flying-with-a-gamepad);
with an RC radio, [Flying with an RC radio](#flying-with-an-rc-radio-radiomaster).

```bash
make rtabmap  # same as ./sim/rtabmap.sh; map database: ~/.ros/rtabmap.db (reset each start)
```

Options (all can be combined):

| Option | What |
|---|---|
| `make rtabmap ODOMETRY=sim` | Use Gazebo's simulated odometry (`/uav/odom`) instead of RTAB-Map's visual odometry. It is ground truth, so use `visual` (default) when measuring localization accuracy |
| `make rtabmap LIDAR=true` | Also feed the simulated 3D lidar (`/uav/lidar/points`) to RTAB-Map; the occupancy grid then uses both lidar and depth |
| `make rtabmap NEW_MAP=false` | Reload the map in `~/.ros/rtabmap.db` and keep mapping, instead of starting over |
| `make rtabmap RATE=1` | Map updates per second (default `2`; odometry always runs at the camera rate). `1` is lighter on the CPU, e.g. on battery. `0` adds every camera frame: about 3.6 GB of database in 20 minutes, and the viewer stalls |
| `make rtabmap VIZ=false` | No RTAB-Map viewer window. The viewer keeps every point cloud in memory (about 5 GB after 25 minutes) and can run a 16 GB machine out of memory on a long flight; the map is built the same. Watch progress with `make coverage` or RViz instead |
| `make rtabmap RAY_TRACING=true` | Mark free space along each depth ray while mapping (`Grid/RayTracing`), so the live 3D map (`/rtabmap/octomap_full`) tells free from unknown, as other groups' planners need. `make save-octomap` already does this when exporting; this makes the live map match |

Terminal 4 starts MAVROS, which links ROS 2 to PX4. The flight recorder (below) needs it to see the drone
arm and disarm. It runs on sim time ([`sim/mavros.launch.py`](sim/mavros.launch.py)), because otherwise its
time sync with PX4 keeps resetting while the sim runs slower than real time.

```bash
make mavros
```

Whatever the mode, [`sim/odom_relay.py`](sim/odom_relay.py) checks the simulated odometry: samples with
NaN values, a non-unit quaternion, time going backwards or an impossible jump are dropped (with a
warning) instead of being passed on, and it warns when odometry stops arriving and when it resumes.
Visual odometry restarts right away when it loses track (`Odom/ResetCountdown 1`) instead of stalling.

### Saving, reloading and monitoring the map

```bash
make save-map OUT=~/maps/warehouse          # current 2D occupancy grid -> warehouse.pgm + warehouse.yaml
make load-map MAP=~/maps/warehouse.yaml     # publish it again on /map (latched) for other components
make rtabmap NEW_MAP=false                  # or continue the full RTAB-Map map from its database
make map-monitor                            # log map growth (known/occupied/free cells) to ~/.ros/map_growth.csv
make coverage                               # live top-down view: how much of the warehouse is mapped, where is left
```

### Sending the 3D map to other groups (OctoMap `.bt`)

```bash
make save-octomap OUT=~/maps/warehouse      # ~/.ros/rtabmap.db -> ~/maps/warehouse_octomap.bt (+ .ply)
```

Run it after stopping `make rtabmap` (Ctrl+C), which writes the rest of the map to the database when it
stops, and before the next `make rtabmap`, which starts the database over (unless `NEW_MAP=false`).
`DB=...` exports another database. It never overwrites a saved map: pick a new `OUT` for each export. Send the `.bt`: 5 cm cells, in RTAB-Map's `map` frame (the drone's
start pose, z up, meters), readable as a plain `OcTree` by octovis, `octomap_server` or the OctoMap
library (its header says `ColorOcTree`, but `.bt` files hold occupancy only). The `_octomap.ply` next to
it shows the same cells as a point cloud for MeshLab or CloudCompare.

To look at a `.bt`, `make view-octomap OUT=~/maps/warehouse` (or `OUT=` the `.bt` file itself) ([`tools/view_octomap.sh`](tools/view_octomap.sh),
or `./tools/view_octomap.sh file.bt`) opens it in RViz: the occupied cells colored by height (purple at
the floor to red at the top), a 1 m grid and the start pose. Tick **Free cells** to see the free space too.
Closing RViz stops it. For the full map in color, with the camera images and the drone's path, open the
database instead: `rtabmap-databaseViewer ~/.ros/rtabmap.db`, then Edit → View 3D map. The export ray-traces free space
(`Grid/RayTracing`): without it, only the floor would be free and everything else unknown.

When visual odometry loses track, RTAB-Map starts a new map in the same database; the export covers only
the last one. For a complete map, fly slowly and turn gently, or map with `ODOMETRY=sim`.

The `.pgm` + `.yaml` pair is the standard ROS `map_server` format, so nav2's map server can load it too.
`coverage` ([`tools/coverage_monitor.py`](tools/coverage_monitor.py)) is for flying a complete map: on
each map update it redraws a top-down picture of the warehouse in 1 m blocks, shaded by how much of each
block's floor RTAB-Map's 2D map has seen (blank: not yet), with the drone as `@@` and the share of the
floor seen. Fly to the blank blocks. Inside crates and shelves stays unknown, so it never reaches 100%.
It turns red if RTAB-Map starts a new map (odometry lost track): fly over mapped ground so RTAB-Map
recognizes it and links the maps back up, as `make save-octomap` exports only what is linked to the newest
map. On a long flight, run `make rtabmap VIZ=false`: the viewer alone can fill 16 GB of memory. It knows the warehouse's walls, so it fits the sim's `default_warehouse` only.
`map-monitor` adds a row per map update, which shows the map growing during a flight and lets runs
be compared. On the Jetson or with `zed-usb`, run the same scripts with `python3 tools/<script>.py`
(drop `use_sim_time`).

### Flying with a gamepad

The sticks fly the drone through QGroundControl; `make camera` moves the view with the buttons
QGroundControl leaves free. Any Xbox-style pad works (tested with a PowerA Xbox Series X wired pad).

One-time setup, per person (stored in your own QGroundControl settings, not in the repo):

1. Plug the pad in, then start QGroundControl (`make qgc-run`). If the pad does not show up, restart
   QGroundControl with the pad connected.
2. Vehicle Configuration → **Joystick** (the page only appears while a pad is connected and the sim is
   running): turn on **Enable joystick input**, pick **RC Mode 2**, and run **Calibration**.
3. On the General tab, check the sliders: left stick up moves only Throttle, left/right only Yaw,
   right stick up/down only Pitch, left/right only Roll. If not, calibrate again.

No pad? Application Settings → Fly View → **Virtual Joystick** gives on-screen sticks instead.

Flying (RC Mode 2):

- Take off with `commander takeoff` in the PX4 shell or from QGroundControl, then set the flight mode
  to **Position**: the drone holds its place and height when the sticks are centered. In Hold,
  Takeoff or Mission mode PX4 flies itself and ignores the sticks.
- Left stick: up/down climbs/descends, left/right turns (at most 60 deg/s, see `launch_sim.sh`).
  Right stick: forward/back and sideways.
- Fly slowly and turn gently: fast turns make RTAB-Map's visual odometry lose track.
- Crashed or flipped: `make reset-drone`. Not Gazebo's reset button, which deletes the drone.

Camera, in another terminal next to the sim (`make camera`):

| Pad | Gazebo view |
|---|---|
| D-pad left / right | Orbit around the drone |
| D-pad up / down | Camera higher / lower |
| RT / LT | Zoom in / out (press harder: faster) |
| Y | Back to the start view |
| X | First person on/off: a window with the drone's own RGB camera (what RTAB-Map sees, 15 Hz). Esc or Q in the window also closes it; its close button does not |

- The Gazebo view camera itself cannot look forward from the drone, hence the separate window.
- It reads the first gamepad plugged in and skips RC radios (see below). Several pads plugged in?
  Pick yours: `python3 sim/camera_orbit.py --device /dev/input/js1`.
- Pads with another layout (PlayStation, ...) may number their buttons differently; the script
  expects the Xbox layout of the Linux `xpad` driver (D-pad axes 6/7, triggers 2/5, X/Y buttons 2/3).
- If you assigned QGroundControl actions to the D-pad, triggers, X or Y, both programs react to the
  same press: clear them under Joystick → Button Assignment.

### Flying with an RC radio (Radiomaster)

An EdgeTX or OpenTX radio (tested with a Radiomaster Pocket) plugged in over USB and set to **USB
Joystick (HID)** mode works too, but not with the gamepad's settings. QGroundControl's SDL reads the
radio as a gamepad whose left trigger is the throttle and whose right stick includes a switch, so with
the Xbox layout QGroundControl gives every new joystick, the drone turns or flies by itself. The radio
needs its own setup; QGroundControl keeps settings per joystick name, so the gamepad's are not touched.

1. Plug the radio in and pick **USB Joystick (HID)** on its screen.
2. Close QGroundControl, then run `make qgc-radio` (`sim/qgc_radio.py`). It writes the radio's layout
   to `~/.config/QGroundControl/QGroundControl.ini` (previous copy: `QGroundControl.ini.bak`) and makes
   it the active joystick. QGroundControl must be closed, as it writes its settings back when it exits.
3. Start QGroundControl (`make qgc-run`); turn on **Enable joystick input** if needed, then check the
   sliders on the Joystick page as for the pad. Running QGroundControl's **Calibration** with the radio
   gives the same result.

Flying is the same as with the pad (RC Mode 2, **Position** mode), except the throttle stick does not
spring back: keep it in the middle to hold height. After QGroundControl starts, move the throttle stick
once: until it moves, QGroundControl reads it as fully down. PX4 reads the radio through QGroundControl as a
joystick, so its switches do nothing (no arming or flight-mode switch): use QGroundControl for those.

`make camera` skips the radio: its switches are on the axes a pad uses for the D-pad and would turn the
view nonstop. Plug in a gamepad too to move the camera; QGroundControl keeps flying with the radio.

### Every flight is recorded, with its map

Nobody has to start or save anything. `make rtabmap` and `make jetson` also run
[`tools/flight_recorder.py`](tools/flight_recorder.py), which follows PX4's armed state:

| When | What happens |
|---|---|
| Arm | New folder `~/flight_recordings/<date>_<time>/`; a ros bag starts recording; the map restarts at the takeoff point |
| Flying | The 2D map is written to the folder every 30 s, so a crash still leaves a map |
| Disarm | The bag is closed, the full map is saved and `~/flight_recordings/latest` points to the folder |

Each folder holds:

| File | What |
|---|---|
| `bag/` | The recording: camera, IMU, odometry and our outputs (`RECORD_TOPICS` in the launch files) |
| `map.pgm` + `map.yaml` | 2D occupancy map (ROS `map_server` format) |
| `cloud.ply` | 3D point cloud (MeshLab, CloudCompare) |
| `poses.txt` | The path flown |
| `rtabmap.db` | The full RTAB-Map map (`rtabmap-databaseViewer`) |
| `flight.json` | Status, start and end time, map size, recording length and size |

```bash
make load-map MAP=~/flight_recordings/latest/map.yaml   # serve the newest map on /map
make replay-flight                                      # replay the newest flight through RTAB-Map
make replay-flight FLIGHT=2026-11-10_14-03-22 SPEED=2   # or a given one, faster
```

Replaying needs no sim, drone or camera and maps into `<flight>/replay.db`, never changing the recorded
map. It replays drone flights on a laptop too. Arming without moving keeps its folder but leaves `latest`
alone. To turn recording off: `./sim/rtabmap.sh flight_recorder:=false`. A simulated camera records
about 40 MB/s (2 GB a minute). With less than 3 GB free, the recording stops by itself; the map is
still saved at landing.

`make reset-drone` disarms the drone, so the recorder treats it as a landing: that flight and its map are
saved, and the next takeoff starts a new folder and a new map.

On the Jetson, `make jetson-autostart ZED_MODEL=zed2i` starts everything at power-on.

### Scoring a flight against the ground truth

```bash
make evaluate                        # the newest recorded flight
make evaluate FLIGHT=all             # every flight, one row each, to compare repeated runs
make evaluate FLIGHT="2026-11-10_14-03-22 2026-11-10_14-20-05"
```

[`tools/evaluate_flight.py`](tools/evaluate_flight.py) reads a flight's recording (no sim needed) and compares
RTAB-Map's estimate with the simulator's true pose (`/uav/odom`) at the same instants:

| Measure | What |
|---|---|
| odometry ATE (m) | Visual odometry (`/rtabmap/odom`) after the best rigid fit onto the truth (it starts in its own frame): RMSE, mean, max |
| heading (deg) | RMS heading error after the same fit |
| drift (%) | Aligned at takeoff only: how far off the estimate is at landing, per distance flown |
| tracked (%) | Odometry messages with a pose; how often and how long it lost track |
| map ATE (m) | RTAB-Map's optimized keyframe poses (`poses.txt`, saved from its database at landing), loop closures included: the pose other components get from the map |
| map (m²) | Known, free and occupied area of the saved 2D map, and the share of the warehouse it has seen |

It writes `evaluation.json` and `trajectory.csv` (true and estimated position per sample) into the flight's
folder. With `--check` it fails a flight that misses the limits in [`tools/flight_eval.py`](tools/flight_eval.py)
(`LIMITS`; each can be changed on the command line, see `--help`). A drone flight has no ground truth: only its
tracking and map are scored. Fly with `ODOMETRY=visual` (the default): with `ODOMETRY=sim` RTAB-Map is handed the
true pose and there is no odometry to score.

### Automated test in the simulation

```bash
make sim-test            # one flight, ~5 minutes
make sim-test RUNS=3     # three flights of the same route, compared
make sim-test GUI=true   # also show Gazebo's window
```

[`sim/sim_test.sh`](sim/sim_test.sh) needs nothing else running: it starts PX4 + Gazebo (no window), the
bridge, RTAB-Map (no viewer) and MAVROS on a ROS domain of its own (42), and flies a fixed route with nobody at
the controls ([`sim/sim_test_flight.py`](sim/sim_test_flight.py): Offboard mode through MAVROS). The route
([`sim/flight_route.py`](sim/flight_route.py)) is a 6 x 5 m rectangle in the open floor west and south of the
start, 1.5 m up, at 0.4 m/s, turning on the spot at 15 deg/s at each corner and ending back at the start, so
every run is the same scenario. The flight recorder records each run as usual; then every run is scored with
`make evaluate`'s `--check`, everything is stopped, and the exit code says pass or fail.

Results go to `~/sim_tests/<date>_<time>/`: `report.txt` (the table and the verdict), `flights/` (one
recorded flight per run, with its map and evaluation) and `logs/`. The recordings leave out the camera images
(`record_camera:=false`, ~2 GB a minute less), so they can be scored but not replayed.

### Looking at what the camera sees

`make view-camera` ([`tools/view_camera.sh`](tools/view_camera.sh)) shows the camera's color image with
its depth image below, in one tall resizable window (1100 px high; `python3 tools/camera_view.py
--ros-args -p height:=900` for another size), at the rate they arrive (shown in the corner), live or while
a recording is replayed. Next to RTAB-Map's viewer, which shows only the frames it keeps for the map
(one or two a second), it shows the recording as it really plays:

```bash
laptop/replay_map.sh halls     # terminal 1: replay a recording through RTAB-Map
make view-camera               # terminal 2: the same recording, every frame
make view-camera CAMERA=sim    # the simulated camera instead of the ZED
```

- `CAMERA=zed` (the default) shows the ZED's topics, whoever publishes them: `make jetson`,
  `make zed-usb`, `make replay-flight` or `laptop/replay_map.sh` of a ZED recording, or a plain
  `ros2 bag play <bag folder> --loop`. `CAMERA=sim` shows the simulated camera from `make bridge`.
- Depth is colored red (0.3 m and closer) through green to blue (10 m and farther); black has no depth.
  A strip along one side is normal for stereo depth: only one lens sees it.
- It uses the terminal's `ROS_DOMAIN_ID` and `ROS_LOCALHOST_ONLY`, which must match the camera's or
  replay's (the laptop scripts use 1 and 1). If no images arrive within a few seconds, it says so.
- In RTAB-Map's viewer, the scattered green and yellow dots are the visual odometry's features, colored
  as in its Odometry view's legend (green: matched to the previous frames, yellow: not matched, red:
  rejected).

### Worlds

The default world is `default_warehouse`, supplied by the professor, in
[`sim/worlds/default_warehouse.sdf`](sim/worlds/default_warehouse.sdf). It is not in stock PX4, and
neither are the `depot` and `person` models it includes: `make models` installs all three. If one is
missing, Gazebo logs `Unable to find uri[model://...]` and `make sim` waits forever at "Waiting for Gazebo world".

Any other world works by passing the same `WORLD` to `make sim` and `make bridge`:

```bash
WORLD=walls make sim
WORLD=walls make bridge
```

## ROS 2 topics

Inputs, from the bridge:

| Topic | Type | What |
|---|---|---|
| `/uav/depth/image` | `sensor_msgs/Image` | Depth image, meters (32-bit float) |
| `/uav/depth/camera_info` | `sensor_msgs/CameraInfo` | Depth intrinsics (fx = fy = 432.5, cx = 320, cy = 240) |
| `/uav/points` | `sensor_msgs/PointCloud2` | 3D point cloud (frame `camera_optical_frame`) |
| `/uav/rgb/image` | `sensor_msgs/Image` | Color image |
| `/uav/rgb/camera_info` | `sensor_msgs/CameraInfo` | Color intrinsics (same as depth) |
| `/uav/lidar/points` | `sensor_msgs/PointCloud2` | 3D lidar, 16 beams, 0.9-100 m (frame `lidar_link`) |
| `/uav/odom` | `nav_msgs/Odometry` | **Ground truth** (`x500_depth_0/odom` → `x500_depth_0/base_footprint`) |
| `/uav/imu` | `sensor_msgs/Imu` | IMU |
| `/clock` | `rosgraph_msgs/Clock` | Sim time |

From [`sim/odom_relay.py`](sim/odom_relay.py), which `make rtabmap` starts:

| Topic | Type | What |
|---|---|---|
| `/uav/odom_checked` | `nav_msgs/Odometry` | `/uav/odom` with invalid samples dropped, frames `odom` → `base_link`, covariance filled in. Used by `ODOMETRY=sim` |

Outputs, from RTAB-Map:

| Topic | Type | What |
|---|---|---|
| `/rtabmap/odom` | `nav_msgs/Odometry` | Estimated pose (visual odometry; not published with `ODOMETRY=sim`) |
| `/rtabmap/localization_pose` | `geometry_msgs/PoseWithCovarianceStamped` | Pose in the map |
| `/rtabmap/mapPath` | `nav_msgs/Path` | Trajectory |
| `/rtabmap/map` | `nav_msgs/OccupancyGrid` | 2D occupancy map, 5 cm cells |
| `/rtabmap/cloud_map` | `sensor_msgs/PointCloud2` | 3D point-cloud map |
| `/rtabmap/octomap_full` | `octomap_msgs/Octomap` | 3D occupancy map (OctoMap) |

Frames: `map` → `odom` → `base_link` → `camera_optical_frame`. Anything closer than 0.3 m to the
camera is ignored (`Grid/RangeMin`, `Vis/MinDepth`), so the drone's own parts are never mapped.

Quick check that data is flowing:

```bash
ros2 topic hz /uav/points
ros2 topic echo /uav/odom --once
ros2 topic hz /rtabmap/odom
```

## Using the real ZED on a laptop (no NVIDIA GPU)

The ZED SDK needs an NVIDIA GPU, but the camera itself is a plain USB (UVC) stereo camera.
[`zed_usb/`](zed_usb) reads it directly, rectifies it with the camera's factory calibration
(downloaded once from Stereolabs by serial number into `~/.local/share/zed/settings/`), computes
depth on the CPU (OpenCV SGBM), and publishes the **same topics as the ZED ROS 2 wrapper**, so
RTAB-Map runs in the same RGB-D setup as on the drone.

```bash
make zed-usb              # camera upright
make zed-usb FLIP=true    # camera upside down (images turned, left/right swapped)
```

- Like the sim, it uses [`sim/fastdds.xml`](sim/fastdds.xml) (shared memory): over UDP the images reach
  RTAB-Map late and in bursts once the CPU is busy, odometry loses track and the map splits into pieces.
- Depth is classic stereo matching, not the SDK's neural depth: expect holes on plain walls/ceilings.
- VGA (672x376), about 30 Hz out of the publisher and 15 Hz into RTAB-Map. No IMU (that needs the SDK).
- The publisher's node is `zed_usb` (the wrapper's is `/zed/zed_node`), with the wrapper's topics. It
  refuses to start if the real ZED wrapper already publishes depth, so the two never mix.
- If the camera keeps disconnecting every few seconds while idle, USB autosuspend is the cause
  (it is stable while streaming). Disable it for Stereolabs devices once:
  `echo 'ACTION=="add", SUBSYSTEM=="usb", ATTR{idVendor}=="2b03", ATTR{power/control}="on"' | sudo tee /etc/udev/rules.d/99-zed-no-autosuspend.rules && sudo udevadm control --reload`
- Only VGA over a USB 2 link: for USB 3, use a USB 3 port and try flipping the USB-C plug.
- Mapping a place and saving it: [`laptop/map.sh`](laptop/map.sh) `<name>` maps into `maps/<name>.db`
  (running it again continues the same map) and records the camera to a bag; `laptop/save_map.sh <name>`,
  run before stopping, writes `maps/<name>_<time>/` (database, `map.pgm` + `map.yaml`, `cloud.ply`,
  `poses.txt`); `laptop/replay_map.sh <name>` replays the bag. `maps/` is not committed. A recording
  someone else made replays the same way once its folder is in `maps/` under that name, e.g.
  `maps/halls_bag_20261105-164556/` for `laptop/replay_map.sh halls`. To look at one without mapping:
  `ros2 bag play <bag folder> --loop` and `make view-camera`.
- Walking tips: hold the camera level and upright at the start (no IMU, so that defines "up"), move
  slowly, avoid pointing at blank walls, and walk back over the route at least once: when tracking is
  lost the map restarts in a new piece, and pieces join where you revisit a place.
- Camera problems never stop the publisher: it waits for an unplugged camera, reconnects after a USB
  reset, skips garbled frames, and retries the calibration download until the network is back.
  The launch file also restarts it if it ever exits.

## Running on the drone (Jetson + ZED)

The drone runs the same RTAB-Map mapping on its Jetson, with a Stereolabs ZED camera instead of
the simulated one, and MAVROS to talk to PX4. Files are in [`jetson/`](jetson):

| File | What |
|---|---|
| `install.sh` | Installs ROS 2 Humble, RTAB-Map, MAVROS, the ZED SDK, and builds the ZED ROS 2 wrapper |
| `zed_rtabmap.launch.py` | ZED camera → RTAB-Map, plus MAVROS |
| `zed_params.yaml` | ZED settings: publishes only RGB, depth, IMU and odometry |
| `run.sh` | Starts `zed_rtabmap.launch.py` |

Needs **JetPack 6** (L4T 36.3 or 36.4, Ubuntu 22.04): ROS 2 Humble packages are only built for 22.04.
`install.sh` reads the L4T version and picks the matching ZED SDK and wrapper
(L4T 36.4 → SDK 5.5 + wrapper v5.5.0, L4T 36.3 → SDK 5.2 + wrapper v5.2.2).
The ZED SDK needs the Jetson's NVIDIA GPU, so it is installed and built on the Jetson itself.

On the Jetson:

```bash
git clone https://github.com/ArnavSingh121/Proj_1.git && cd Proj_1
make jetson-check                 # what is installed / missing (changes nothing)
make jetson-deps                  # install everything (asks for sudo; the ZED wrapper build takes a while)
make jetson ZED_MODEL=zed2i       # use your model: zed, zedm, zed2, zed2i, zedx, zedxm, ...
make jetson-verify                # while it runs: depth comes from the ZED SDK and every bridge has data
```

- The ZED SDK keeps its AI module: in SDK 5 every depth mode is neural (`NEURAL_LIGHT` is used).
  Object detection, body tracking, spatial mapping and streaming are off in `zed_params.yaml`.
- ZED X / ZED X Mini (GMSL) also need Stereolabs' ZED Link driver, installed separately.
- Odometry comes from the ZED (visual-inertial). To use RTAB-Map's own instead:
  `ZED_MODEL=zed2i ./jetson/run.sh use_zed_odometry:=false`.
- PX4 is reached on the Jetson UART (TELEM2) at `/dev/ttyTHS1:921600`. For USB:
  `ZED_MODEL=zed2i ./jetson/run.sh fcu_url:=/dev/ttyACM0:57600`.
- Anything closer than 0.3 m to the camera is ignored (ZED `depth.min_depth` and RTAB-Map
  `Grid/RangeMin` / `Vis/MinDepth`), so the drone's own props and legs don't end up in the map.
- To watch the map from a laptop, use the same `ROS_DOMAIN_ID` on both and run `rtabmap_viz` there,
  or start with `rtabmap_viz:=true` if the Jetson has a screen.
- A ZED recording (`.svo2`, e.g. from ZED Explorer) can stand in for the camera, on any machine with the
  ZED SDK: `ZED_MODEL=zed2i ./jetson/run.sh svo_path:=$HOME/data/halls.svo2`. Everything runs on the
  recording's clock; MAVROS and the flight recorder stay off.

## Work in progress

| File | State |
|---|---|
| [`jetson/verify.py`](jetson/verify.py) (`make jetson-verify`) | Not yet run on a Jetson |
| [`tools/px4_vision_bridge.py`](tools/px4_vision_bridge.py) | Sends RTAB-Map's pose to PX4 as vision. Tried in the sim only; the PX4 settings file it needs doesn't exist yet |

## Tests

```bash
make test
```

It needs no sudo, network, camera or running simulation, and takes a few seconds. It checks:

- that the models, launch files, ZED settings and scripts agree with each other, and what the
  scripts and Makefile targets would run;
- the ZED USB publisher: calibration, depth, messages, and that camera failures (missing camera,
  failed or garbled reads, a USB disconnect, an offline or corrupt calibration download) are
  waited out instead of crashing it;
- that invalid or missing simulated odometry is detected and dropped (`sim/sensor_checks.py`);
- that maps survive a save/reload round trip and their statistics track incremental growth (`tools/`);
- that the camera viewer reads the right topics, decodes images and colors depth right (`tools/camera_tools.py`);
- that flights are scored right against the ground truth, and that the sim test's route is the same every
  time, slow enough and clear of the shelves (`tools/flight_eval.py`, `sim/flight_route.py`).

`make sim-test` is the end-to-end test in the simulation (see above); it takes a few minutes and needs the
whole simulation stack.

See [`tests/README.md`](tests/README.md) for details.

## Troubleshooting

| Problem | Fix |
|---|---|
| `make sim` stays at "Waiting for Gazebo world" | The world file is missing (see [Worlds](#worlds)), or its `<world name>` differs from its file name |
| PX4 refuses to arm: "Found 0 compass" in a custom world | A world with its own `<plugin>` list skips PX4's defaults: add the `gz-sim-magnetometer-system` and `gz-sim-air-speed-system` plugins |
| ROS 2 topics show up but no data arrives | The Fortress bridge is installed: use `ros-humble-ros-gzharmonic`. Or build ros_gz (humble branch, `GZ_VERSION=harmonic`) and run `ROS_OVERLAY=<ws>/install/setup.bash make bridge` |
| New terminals see no ROS 2 topics after the Wi-Fi changed | Restart the simulation, bridge and RTAB-Map |
| QGroundControl: "GLIBC_2.38 not found" | That is QGC 5.1+; `make qgc` installs v5.0.8 |
