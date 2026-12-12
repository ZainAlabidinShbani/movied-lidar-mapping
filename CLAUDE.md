# Raphael workspace

ROS 2 Humble colcon workspace for the MoviEd robot (codename Raphael), which carries two Livox LiDARs. The main deliverable is an offline full demo: a simulated facility patrol that produces an occupancy map, a 3D cloud, coverage and clear-width measurements. LAUNCHING.md has the user-facing launch instructions; keep it in sync with launch-argument changes.

## Environment pitfalls

- `~/.bashrc` sources `~/ros2_ws/install/setup.bash`. That old overlay contains stale copies of `raphael_lidar_bringup`, `raphael_autonomy`, `raphael_perception_3d` and `raphael_fleet_supervisor`, which shadow this workspace. Before building, testing or launching, run `unset AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH`, or use `env -i HOME=$HOME PATH=/usr/bin:/bin bash -c '...'`. Then source `/opt/ros/humble/setup.bash` and `install/local_setup.bash`.
- Verify the overlay with `ros2 pkg prefix raphael_lidar_bringup`. The result must be under `~/raphael_ws/install`.
- Pillow is 9.0.1 (Ubuntu 22.04), which has no `Image.Resampling`. Use `getattr(Image, "Resampling", Image)`.
- `colcon test` runs 0 tests for these ament_python packages. Use pytest directly (the command is in LAUNCHING.md).

## Build, test, run

```bash
colcon build --symlink-install
python3 -m pytest -q src/*/test
ros2 launch raphael_lidar_bringup raphael_full_demo.launch.py use_rviz:=false ros_domain_id:=91 survey_output:=/tmp/demo
```

- In demo mode the launch sets Fast DDS, `ROS_LOCALHOST_ONLY=1` and `ROS_DOMAIN_ID` (launch arg `ros_domain_id`, default 87).
- When testing alongside a demo the user may have running, always pass a different `ros_domain_id`. Two demos on one domain cross-talk, and the latched `/raphael/survey/run_complete` triggers an instant save in the newer one.
- One facility lap takes about 64 s. The survey auto-saves about 1.5 s after `run_complete`. A healthy run saves about 66 s after launch with roughly 258k voxels.
- To stop a background launch, start it with `setsid` and send `kill -INT -- -<pgid>`. `pgrep -f` and `pkill -f` also match your own shell's command line, so kill by PID or PGID instead.
- `scan_demo` exits if another `raphael_scan_demo` node is on its domain (checked 2 s after start), and `on_exit=Shutdown` then stops the launch. `survey_report` refuses to save while two simulators are visible.

## RViz smoothness (keep these when changing the demo)

- The simulator publishes `odom->base_link` at 50 Hz. Clouds publish at 10 Hz from a second callback group on a two-thread executor, because ray casting takes ~45 ms. Each cloud tick also publishes a TF at the cloud's own stamp. The RViz camera follows `base_link`, so a slow pose rate shows as judder.
- `patrol_pose` blends heading within 0.15 m of each polyline vertex; straight sections hold the exact segment heading.
- `lidar_fusion` merges only front and rear clouds with matching stamps (`sync_tolerance_s`, `partner_wait_s`). Merging a stale frame doubles walls.
- `survey_mapper` grows the occupancy window in 4 m blocks (RViz rebuilds the map texture on every resize) and republishes the full cloud at most every `cloud_publish_period_s` (2 s). `VoxelCloud.points()` is cached when `min_hits == 1`.
- On Humble, an exception raised inside a `MultiThreadedExecutor` callback is swallowed. To stop a node from a callback, use `self.context.try_shutdown()`.
- Screen capture (Wayland session, RViz runs on XWayland): `xwd -id` on the RViz frame window garbles the GL area into false RGB stripes, because the frame and GL surface use different visuals. Capture the unnamed GL grandchild window instead, and convert with a 24/32-bpp XWD decoder. Hardware rendering on the Intel iGPU (Mesa iris) is correct.

## Layout

- `src/raphael_lidar_bringup`: the main package.
  - Launch files: `raphael_full_demo.launch.py` wraps `raphael_rviz.launch.py`, which holds the node graph.
  - Nodes: `scan_demo` (simulator), `survey_mapper` (grid, voxels, save service), `survey_report` (width markers, auto-save, `write_snapshot`) and `lidar_fusion`. All node mains go through `node_runner.run()` for a clean Ctrl+C.
  - `facility_map.py` holds the facility geometry, `FACILITY_STATIONS` (nominal widths) and the patrol route.
  - Live twin (real robot, display-only): `raphael_live_twin.launch.py`, `twin_overlay`, `rviz/raphael_live.rviz`, the `live` profile in `config/extrinsics.yaml` (one TF `raphael_base_link -> raphael_livox_rf_laser`; the robot publishes both clouds in that frame), `scripts/estimate_lidar_mount.py` (z, roll, pitch) and `raphael_heading_check` (`heading_check.py`: x, y, yaw by hand-eye calibration while the robot is driven; also tells a LiDAR mount error from an odometry heading or turn-scale fault). The calibrated LiDAR is at the front-left corner (y > 0) turned +43.5°, despite the frame name `rf`. Nodes that may run on the robot graph subclass `safety.DisplayOnlyNode`, which refuses publishers on robot command topics. Decode Livox clouds with `cloud_utils.cloud_xyz`, not `read_points_numpy` (it asserts on mixed field types). Wrap `ros2` CLI calls in `timeout -s KILL` under Zenoh. Tests that create nodes force a local Fast DDS domain so they never join the robot graph.
  - Live perception: `lidar_fusion` (base-frame mode, `self_filter_*` robot box) → `object_detector` (`object_detection.py`: quantile ground + percentile neighbourhood, so glossy-floor mirror points and gentle ramps don't fake objects; grid clustering; size classes). Parameters in `config/live_perception.yaml`. The inverted Livox sees only 7.3° above horizontal, so heights are lower bounds when `top_visible` is false. The floor behind the robot reads up to 13 cm low at 5–8 m (rear on-board extrinsic or a real slope; unresolved).
  - Live mapping (`mapping:=true`): `slam_toolbox` in namespace `/raphael/twin` with its own frame `raphael_twin_map` (`config/live_mapping.yaml`; never use the robot's `map` frame or `/map` topic), plus `twin_mapper` (`live_map.VoxelMap`, saves to `~/raphael_maps/map_<UTC>/` on autosave, `/raphael/twin/save_map` and Ctrl+C).
  - Passage widths: `passages.py` (distance-transform necks between opposite walls, bottleneck test, SLAM `width_correction` 0.10 m calibrated on the simulated facility), used by `twin_mapper` (`/raphael/twin/passages`, `passages.csv/png`) and the `raphael_check_passages` CLI.
- `src/raphael_survey_interfaces`: the `SurveyScene` message.
- `src/raphael_accessibility_audit`: ADA/ISO audit reports from saved snapshots.
- `src/raphael_perception_3d`, `raphael_autonomy`, `raphael_fleet_supervisor`, `raphael_realtime_ui`: supporting libraries and tools.
- `src/pointcloud_to_laserscan`: vendored upstream package (a git checkout). Do not modify it.
- `src/raphael_corridor_example`: the checked-in legacy corridor snapshot, used as a test fixture.
- `survey_runs/`: user run output. Tests must not depend on it.

## Measurement notes

- Widths use the 0.35–1.25 m height slice. `wall_position` returns the nearest face of the closest supported point band (5% quantile), not the band median. Protrusions and shelves merge with the wall behind them into one band.
- Ground-truth check: ray-cast `raycast_facility` from each station centre along its span axis.
