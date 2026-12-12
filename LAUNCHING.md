# Launch the Raphael full demo

The full demo simulates the MoviEd robot patrolling a multi-zone facility with two Livox LiDARs. It builds a 2D occupancy grid, a 3D point cloud and a coverage map, and it measures clear widths at five stations. RViz shows the CAD model and the width markers. After one lap (about 65 seconds), the survey saves itself automatically.

Requirements: Ubuntu 22.04, ROS 2 Humble, colcon and rosdep.

## Quick start (copy the whole block)

Paste this into a new terminal. It stops any demo that is still running, clears the old `~/ros2_ws` overlay that `~/.bashrc` sources, builds this workspace and starts the full demo with RViz.

```bash
pkill -INT -f 'ros2 launch raphael_lidar_bringup' ; sleep 2
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
cd ~/raphael_ws
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro humble -y
colcon build --symlink-install
source install/local_setup.bash
ros2 daemon stop
ros2 launch raphael_lidar_bringup raphael_full_demo.launch.py \
  survey_output:="$HOME/raphael_ws/survey_runs/demo"
```

Wait for `Saved survey to .../survey_runs/demo/<timestamp>-<id>`, then press Ctrl+C. The robot keeps patrolling after the save, so the RViz view stays live until you stop it.

Each run folder contains:

| File | Content |
| --- | --- |
| `occupancy.pgm` + `.yaml` | 2D occupancy map (Nav2 map format) |
| `coverage_gaps.pgm` + `.yaml` | Cells the LiDARs have and have not seen |
| `cloud.ply` | 3D voxel cloud (8 cm voxels) |
| `facility_widths.csv` | Measured clear width at each station, beside the nominal value |
| `trajectory.csv` | Robot poses over the run |
| `snapshot.json` | Map revision, frame and point counts |

Expected widths: central spine 3.78 m, spine protrusion 3.44 m, lab aisle 3.23 m, south pinch 3.41 m and south corridor 2.96 m. Each measurement should be within about 1 cm.

## Useful options

Append these to the `ros2 launch` line.

| Option | Effect |
| --- | --- |
| `use_rviz:=false` | Headless run, for SSH or a terminal without a desktop |
| `scene_mode:=corridor` | Legacy corridor scene, which writes `corridor_width.csv` (2.40 m nominal, 2.10 m pinch) |
| `ros_domain_id:=91` | Use another ROS domain (default 87) so two demos can run at once without interfering |
| `voxel_limit:=600000` | Raise the 3D cloud cap (default 400 000; one facility lap uses about 260 000) |
| `slam:=true` | Also run SLAM Toolbox (requires `ros-humble-slam-toolbox`) |

Only one demo can run on a ROS domain at a time. If you start a second one on the same domain, it stops itself after about 2 seconds with `Another Raphael demo is already running on ROS_DOMAIN_ID=87`, and it saves nothing. The first demo keeps running. Two simulators on one domain would make the robot jump between two positions in RViz. The first line of the quick-start block stops any old demo for you.

## If RViz looks wrong

- **Robot jumps back and forth, walls appear twice, or a survey saves within seconds of launch:** a second demo is running on the same domain. Run `pkill -INT -f 'ros2 launch raphael_lidar_bringup'` and start again.
- **`antialiasing` schema error in the VS Code Snap terminal:** run the block in the system Terminal. The launch file already points RViz at the system GSettings schemas, which fixes most cases.
- **`GLSL link result: active samplers with a different type...` at startup:** a harmless message from the Intel Mesa driver about RViz's map shader. The map still renders correctly.
- **The 3D facility map refreshes in steps:** this is expected. The full cloud republishes every 2 seconds to keep RViz smooth; the live scan and robot pose update continuously.

## Inspect a running demo

The demo uses Fast DDS, localhost-only discovery and ROS domain 87. Match those settings in a second terminal:

```bash
unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
cd ~/raphael_ws
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=87
ros2 node list
ros2 topic list
ros2 service call /raphael/survey/save std_srvs/srv/Trigger '{}'
```

The save service writes an extra snapshot as soon as occupancy, coverage and cloud data exist.

## Live twin (real robot, display-only)

The live twin shows the real robot in RViz: the CAD model moving on the robot's odometry, both Livox clouds fused with the robot's own body cropped out, detected objects as labelled boxes, an odometry trail and a text overlay (`Battery 92 % | v 0.00 m/s ω 0.00 rad/s | cmd v 0.00 ω 0.00`). The overlay is green, orange or red by battery level, and turns grey with `odom stale` when odometry stops. It only listens: none of its nodes may publish on `/raphael/cmd_vel`, `/raphael/teleop/cmd_vel`, `/raphael/drive_train/cmd_vel`, `/raphael/move_enable` or `/raphael/initialpose`. A publisher on any of these topics is refused at creation, and the launch file rejects remappings that point at them. The RViz config has no Pose Estimate or Goal tools.

Run it from a **normal GNOME terminal, not the VS Code snap terminal**. RViz started from the snap terminal inherits the snap's GLib environment and crashes with `trap int3` in libglib.

Connect the laptop to the robot (laptop 192.168.24.100), then:

```bash
cd ~/raphael_ws
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp   # both already set by ~/.bashrc
export ZENOH_CONFIG_OVERRIDE="mode='client';connect/endpoints=['tcp/192.168.24.82:7447']"
ros2 launch raphael_lidar_bringup raphael_live_twin.launch.py
```

The launch never sets the RMW, so the Zenoh settings must come from the shell. Check the laptop clock first (`date -u` against the robot). The overlay copes with a clock offset, but RViz drops TF and clouds that are more than a few seconds off.

| Option | Effect |
| --- | --- |
| `use_rviz:=false` | Headless: everything except the RViz window |
| `fusion:=false` | Don't fuse the clouds or filter out the robot body (on by default). Turns off detection too |
| `detect:=false` | Don't detect objects (on by default) |
| `mapping:=true` | Build and save a map while you drive the robot (see "Build and save a map" below). Needs `fusion:=true` |
| `map_output:=/path` | Folder for saved maps (default `~/raphael_maps`) |
| `perception_file:=/path/to.yaml` | Other body-filter and detector parameters (default `config/live_perception.yaml`) |
| `imu_frame:=true` | Publish a placeholder identity TF `raphael_livox_rf_laser -> livox_frame` (the IMU frame). TODO: replace with the measured IMU extrinsic |
| `extrinsics_file:=/path/to.yaml` | Use another file with a `live.lidar` mount |

### LiDAR mount: floor estimate plus driving calibration

The robot publishes **both** clouds (front .57 and rear .58) in one frame, `raphael_livox_rf_laser`. The twin therefore publishes exactly one static transform, `raphael_base_link -> raphael_livox_rf_laser`, from the `live` profile in `src/raphael_lidar_bringup/config/extrinsics.yaml`. Never add a separate rear transform.

The shipped mount was calibrated on 2026-12-10: the LiDAR sits at the **front-left corner** (x 0.242 m, y +0.155 m, 0.273 m up), mounted upside down and **turned 43.5° to the left**, despite the "rf" in the frame name. With the earlier placeholder (centre line, yaw 0) the twin was rotated 43.5° against the real robot: it seemed to drive diagonally, and SLAM maps came out distorted. **Maps saved before this fix should be made again.**

To re-calibrate after the sensor is moved:

1. **Floor estimate (height, roll, pitch):** park the robot on a flat floor with clear floor around it, and keep it still. In a terminal configured as above, run:

   ```bash
   timeout -s KILL 60 ros2 run raphael_lidar_bringup estimate_lidar_mount.py
   ```

   It reads 20 front clouds and one IMU stream (read-only), fits the floor with RANSAC and prints the LiDAR height, roll and pitch, whether the sensor is upside down, and a check against the IMU's gravity. It prints a YAML snippet and edits nothing. Options: `--clouds`, `--max-range`, `--threshold`, `--imu-topic ''`.
2. **Driving calibration (x, y, yaw):** start the live twin (it provides the fused scan), then run the check and drive the robot with its teleop: about 2 m straight ahead, turn on the spot about 90°, about 2 m straight again, twice if there is room:

   ```bash
   timeout -s KILL 200 ros2 run raphael_lidar_bringup raphael_heading_check --seconds 180
   ```

   It only listens. It compares odometry with 2D scan matching of the fused scan and prints three checks, each with its cause:
   - `ODOMETRY`: the robot moves away from the heading it reports. The fault is on the robot (IMU or gyro yaw).
   - `LIDAR MOUNT` / `MEASURED MOUNT`: the mount in `extrinsics.yaml` is off. It prints the measured x, y and yaw to copy into `live.lidar`.
   - `TURN SCALE`: odometry over- or under-reports turns. The fault is on the robot (gyro or wheel-base calibration).
3. Copy height, roll, pitch and `upside_down` from step 1, and x, y and yaw from step 2, into `live.lidar`, and relaunch (`--symlink-install` needs no rebuild). `upside_down: true` adds π to the roll, so `rpy` holds only the small residual tilt. Re-run step 2 afterwards: the LiDAR motion direction should be within about 2°.

### Robot body filter and object detection

`raphael_lidar_fusion` moves both clouds into `raphael_base_link` and drops every point inside the robot box (`self_filter_min` / `self_filter_max` in `config/live_perception.yaml`). The box covers the robot's deck, wheels and LiDAR brackets: x ±0.36, y ±0.36, z up to 0.45 m. Without the filter, more than half the rear LiDAR's points are the robot itself. RViz shows the result as "LiDAR (body filtered)". The raw clouds are still there as "Front/Rear LiDAR raw", switched off.

`raphael_object_detector` finds things that stick out of the floor. It accumulates 0.3 s of the filtered cloud in `raphael_odom`, removes the floor (robust to glossy-floor reflections and gentle ramps), clusters the rest and measures each cluster. A tracker then follows each object from frame to frame. Each object keeps an id (`#12`). An object appears only after it is seen in 3 frames, which drops short-lived noise, and it stays on screen through up to 3 missed frames (0.3 s), because the sparse Livox pattern misses small objects now and then. Without that, boxes blink. Boxes are smoothed, and the class and the top-hidden flag are majority votes over the last 8 frames. A shown class changes only when another one has more votes, so labels don't flicker (`track_*` parameters in `config/live_perception.yaml`):

| Output | Content |
| --- | --- |
| `/raphael/perception/objects` | `vision_msgs/Detection3DArray`: oriented box, size, class id, score |
| `/raphael/perception/object_markers` | RViz boxes with outlines, and labels such as `#12 obstacle 0.66×0.59×0.53 m, 4.2 m` ("Detected objects" display) |
| `/raphael/perception/obstacle_points` | The points of each reported object, in its colour ("Obstacle points (coloured by object)" display) |

The class is a **size category, not object recognition**: `wall` (at least 2 m long, at most 0.4 m thick), `structure` (shelves, cabinets, columns), `person-sized`, `low obstacle` (under 0.25 m: thresholds, cables, ramp side drop-offs) and `obstacle`. Telling a chair from a box needs a trained model or a camera.

**Colours in RViz:** each class has its own colour: `person-sized` magenta, `obstacle` orange, `low obstacle` yellow, `wall` blue and `structure` violet. Neighbouring objects of the same class get lighter or darker shades. An object's box, outline, label and points all share its colour. The body-filtered cloud is drawn in neutral grey, so the detections stand out.

**Field of view:** the Livox units are mounted upside down at 0.27 m, so their highest ray is only 7.3° above horizontal. The robot cannot see anything above about 0.4 m at 1 m, 0.66 m at 3 m and 0.9 m at 5 m. An object that reaches this limit is reported with class id `…/top-hidden` and a height of `≥…`: the true height is unknown. `person-sized` can only be confirmed more than about 6 m away. Overhanging obstacles at head height are invisible.

### Build and save a map

```bash
ros2 launch raphael_lidar_bringup raphael_live_twin.launch.py mapping:=true
```

Then drive the robot slowly through the whole area with its own teleop. The twin never drives the robot. Two nodes build the map while you drive:

- `slam_toolbox` turns the fused LiDAR scan into a 2D occupancy map and corrects wheel-odometry drift by scan matching. It runs in the `/raphael/twin` namespace with its own frame `raphael_twin_map`, so it cannot clash with a map or localization on the robot. It publishes only `raphael_twin_map -> raphael_odom` on `/tf`, plus its map on `/raphael/twin/map`.
- `raphael_twin_mapper` adds the 3D map (body-filtered cloud, 5 cm voxels; a voxel must be seen twice, which drops dust and glossy-floor mirror points) and the driven path.

RViz then uses `raphael_twin_map` as its fixed frame and shows "SLAM map", "3D map" (green, lighter higher up; the floor is left out of the display so it doesn't bury the 2D map, but `cloud.ply` keeps it) and "Mapped path".

The map is saved to `~/raphael_maps/map_<UTC time>/`: automatically every 10 s (`autosave_period_s`), when you stop the launch with Ctrl+C, and on request. A save takes well under a second. The slam_toolbox pose graph grows to tens of MB, so autosaves write it at most once a minute (`posegraph_period_s`); a manual save always writes it:

```bash
timeout -s KILL 15 ros2 service call /raphael/twin/save_map std_srvs/srv/Trigger
```

Each save overwrites the files of the same run atomically:

| File | Content |
| --- | --- |
| `map.pgm`, `map.yaml` | 2D occupancy map, nav2 `map_server` format |
| `cloud.ply` | 3D map in `raphael_twin_map`, coloured green: dark at the floor, light at 2.5 m (open with CloudCompare or MeshLab) |
| `trajectory.csv` | Robot poses in `raphael_twin_map` |
| `passages.csv`, `passages.png` | Clear width of every passage, hallway and doorway: `TOO NARROW` / red below 0.90 m, `ok` / blue otherwise (see "Passage widths" below) |
| `map_info.json` | Mapped area (m²), 3D point count, distance driven, passages checked and too narrow |
| `slam_posegraph.posegraph`, `.data` | slam_toolbox pose graph, to continue the map or localize in it later (at most a minute old; the final Ctrl+C save does not rewrite it) |

#### Passage widths (red = narrower than 0.90 m)

While the map grows, `raphael_twin_mapper` checks the 2D map every 5 s for the clear width of passages, hallways and doorways. RViz ("Passage widths" display) draws a bar across each one with its width: **red** with `0.78 m < 0.90` and the narrow stretch filled in red when it is narrower than 0.90 m, **blue** when it is wide enough. The terminal also warns when the number of narrow passages changes.

How it works: a passage is a neck in the free space with walls on two opposite sides, measured face to face at its narrowest point. It is only reported when it is a real bottleneck. A gap you can simply walk around within 2.5 m, such as a bollard or crate beside a wall, is skipped, while a door between two rooms is always checked. Gaps under 0.40 m (behind furniture, or SLAM leaks at wall junctions) and gaps between small blobs such as chair legs are ignored. Necks wider than 1.60 m are not listed. Unexplored areas never produce a measurement.

Accuracy: about ±0.05 m (one map cell). A SLAM map draws walls slightly thick, so 0.10 m is added to every width. This correction was measured on the simulated facility, where slam_toolbox widths read 0.07–0.14 m narrow, and it matched the true doorway widths to within 0.01 m. It has not been checked against a tape measure on the real robot yet, so measure one real door by tape and adjust `passage_width_correction` if needed. Other parameters: `passage_required_width` (0.90), `passage_check_max` (1.60), `passage_period_s` (5).

Check any saved map afterwards, including the demo's `occupancy.yaml`:

```bash
ros2 run raphael_lidar_bringup raphael_check_passages ~/raphael_maps/map_<time>/map.yaml
```

It prints every passage and writes `map_passages.csv` and `map_passages.png` next to the map. Options: `--required 0.90`, `--check-max 1.60`, `--correction 0.10` (use 0 for an exact, hand-drawn map). It exits with status 1 when a passage is too narrow, so it can be used in scripts.

Tips for a good map: drive slowly (under 0.5 m/s) and turn slowly. Pass through each area once with clear floor around the robot, and finish by driving back past the start so slam_toolbox can close the loop. The 3D map keeps each point where the robot was believed to be at that moment; a loop closure corrects the 2D map but not points already stored. People walking through for several frames remain in the 3D map. slam_toolbox parameters are in `config/live_mapping.yaml`.

Under `rmw_zenoh_cpp` the `ros2` command line ignores SIGTERM, so wrap checks in `timeout -s KILL <seconds>`, for example `timeout -s KILL 10 ros2 topic hz /raphael/twin/overlay`.

## Run the tests

```bash
python3 -m pytest -q src/raphael_lidar_bringup/test src/raphael_perception_3d/test \
  src/raphael_autonomy/test src/raphael_fleet_supervisor/test \
  src/raphael_accessibility_audit/test src/raphael_realtime_ui/test
```

Run this after sourcing the workspace. `colcon test` does not run these pytest suites.

## Other launch modes

- Moving-room visualization only: `ros2 launch raphael_lidar_bringup raphael_rviz.launch.py demo:=true survey:=false`
- Physical robot passive survey: `raphael_rviz.launch.py demo:=false survey:=true slam:=false`, in a terminal configured for the robot's ROS graph. See the [sim-to-real survey guide](src/raphael_lidar_bringup/docs/sim_to_real_audit.md).
- Fleet watchdog, coverage advisor and browser dashboard: see the [continuous operation guide](src/raphael_lidar_bringup/docs/continuous_operation.md).
- Ctrl+C can print `process has died ... exit code -2` for `robot_state_publisher` and `pointcloud_to_laserscan`. These are upstream C++ nodes that received the terminal's SIGINT twice. The message is harmless, and the survey is already saved.
