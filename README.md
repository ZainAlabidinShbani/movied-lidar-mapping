# MoviEd LiDAR Mapping (Raphael)

[![CI](https://github.com/ZainAlabidinShbani/movied-lidar-mapping/actions/workflows/ci.yml/badge.svg)](https://github.com/ZainAlabidinShbani/movied-lidar-mapping/actions/workflows/ci.yml)
[![ROS 2 Humble](https://img.shields.io/badge/ROS%202-Humble-22314E?logo=ros)](https://docs.ros.org/en/humble/)
[![Python 3.10](https://img.shields.io/badge/python-3.10-3776AB?logo=python&logoColor=white)](https://www.python.org/)
[![License: Apache-2.0](https://img.shields.io/badge/license-Apache--2.0-blue.svg)](LICENSE)

**MoviEd LiDAR Mapping** (codename Raphael) is a ROS 2 Humble workspace for the **MoviEd** mobile robot, which carries two Livox LiDARs. The robot drives through a building and builds three things: a 2D occupancy map, a 3D point cloud and a coverage map. It also measures the **clear width of corridors, aisles and doorways**, so you can check whether a building is wheelchair accessible.

The workspace includes a full **offline demo**. You need no robot and no sensors: a simulated MoviEd patrols a multi-zone facility, and the demo saves a complete survey after one lap of about 65 seconds.

<p align="center">
  <img src="docs/images/raphael_survey_demo.png" width="32%" alt="3D voxel cloud over the 2D occupancy map in RViz">
  <img src="docs/images/raphael_rviz_demo.png" width="32%" alt="Occupancy map with the front and rear Livox scans">
  <img src="docs/images/raphael_survey_coverage.png" width="32%" alt="LiDAR coverage heatmap">
</p>
<p align="center"><em>Left to right: the 3D voxel cloud over the 2D occupancy map, the front (orange) and rear (blue) Livox scans, and the coverage heatmap.</em></p>

## Features

- **Dual-LiDAR fusion.** Merges the front and rear Livox clouds only when their timestamps match, which avoids doubled walls, and crops the robot's own body out of the cloud.
- **Survey mapping.** Builds a 2D occupancy grid (Nav2 map format), a 3D voxel cloud (`.ply`), a coverage-gap map and the robot's trajectory.
- **Clear-width measurement.** Measures widths in the 0.35–1.25 m height band at named stations. In the simulated facility, each width is within about 1 cm of ground truth.
- **Passage check.** Finds every neck in a map between two opposite walls, and flags passages narrower than 0.90 m. It works on live SLAM maps and on saved maps (`raphael_check_passages`).
- **Accessibility audit.** Turns saved surveys into ADA/ISO-style HTML and PDF reports.
- **Live twin of the real robot.** Shows the real robot in RViz, with its CAD model, fused clouds, tracked 3D objects, battery and velocity. It is **display-only**: its nodes refuse to publish on the robot's command topics.
- **Live mapping.** Runs `slam_toolbox` in its own namespace and frame, plus a 3D voxel mapper, and autosaves maps while you drive.
- **Calibration tools.** Estimates the LiDAR mount from the floor (height, roll, pitch) and by hand-eye calibration while driving (x, y, yaw). The tools also tell a mount error apart from an odometry fault.

## Quick start

Requirements: Ubuntu 22.04, [ROS 2 Humble](https://docs.ros.org/en/humble/Installation.html), `colcon` and `rosdep`.

```bash
# Clone with the vendored pointcloud_to_laserscan submodule
git clone --recurse-submodules https://github.com/ZainAlabidinShbani/movied-lidar-mapping.git
cd movied-lidar-mapping

source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro humble -y
colcon build --symlink-install
source install/local_setup.bash

# Run the full simulated facility survey with RViz
ros2 launch raphael_lidar_bringup raphael_full_demo.launch.py \
  survey_output:="$PWD/survey_runs/demo"
```

Wait for `Saved survey to .../survey_runs/demo/<timestamp>-<id>`, then press Ctrl+C. To run without a display, add `use_rviz:=false`.

> [!NOTE]
> If your `~/.bashrc` sources another ROS overlay that contains packages with the same names, unset `AMENT_PREFIX_PATH COLCON_PREFIX_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH` before you build. See [LAUNCHING.md](LAUNCHING.md) for details.

### Survey output

| File | Content |
| --- | --- |
| `occupancy.pgm` + `.yaml` | 2D occupancy map (Nav2 map format) |
| `coverage_gaps.pgm` + `.yaml` | Cells the LiDARs have and have not seen |
| `cloud.ply` | 3D voxel cloud (8 cm voxels, about 258 000 voxels per lap) |
| `facility_widths.csv` | Measured clear width at each station, beside the nominal width |
| `trajectory.csv` | Robot poses over the run |
| `snapshot.json` | Map revision, frame and point counts |

Expected widths: central spine 3.78 m, spine protrusion 3.44 m, lab aisle 3.23 m, south pinch 3.41 m and south corridor 2.96 m.

## Architecture

```mermaid
flowchart LR
    SIM["scan_demo<br/>(simulator) or real Livox x2"] -->|front / rear PointCloud2| FUS[lidar_fusion]
    SIM -->|odom → base_link TF| MAP
    FUS -->|merged cloud| MAP[survey_mapper]
    FUS --> P2L[pointcloud_to_laserscan]
    P2L -->|LaserScan| SLAM[slam_toolbox<br/>optional]
    MAP -->|grid, voxels, coverage| REP[survey_report]
    REP -->|width markers, auto-save| OUT[(survey run folder)]
    OUT --> AUD[raphael_accessibility_audit]
    FUS --> DET[object_detector]
    MAP --> RV[RViz]
    DET --> RV
```

## Packages

| Package | Description |
| --- | --- |
| [`raphael_lidar_bringup`](src/raphael_lidar_bringup) | Main package: launch files, simulator, LiDAR fusion, survey mapper and report, live twin, object detection, live mapping, passage widths and calibration tools |
| [`raphael_survey_interfaces`](src/raphael_survey_interfaces) | `SurveyScene` message for typed survey snapshots |
| [`raphael_accessibility_audit`](src/raphael_accessibility_audit) | ADA/ISO accessibility reports from saved snapshots |
| [`raphael_perception_3d`](src/raphael_perception_3d) | Persistent geometry primitives |
| [`raphael_autonomy`](src/raphael_autonomy) | Coverage goal selection and Nav2 configuration |
| [`raphael_fleet_supervisor`](src/raphael_fleet_supervisor) | Read-only lifecycle health and charging watchdog |
| [`raphael_realtime_ui`](src/raphael_realtime_ui) | FastAPI and WebSocket telemetry gateway with a React dashboard |
| [`raphael_corridor_example`](src/raphael_corridor_example) | Reference corridor survey, used as a test fixture |
| [`pointcloud_to_laserscan`](https://github.com/ros-perception/pointcloud_to_laserscan) | Upstream package, included as a git submodule (`humble` branch) |

### Command-line tools

| Command | Purpose |
| --- | --- |
| `ros2 run raphael_lidar_bringup raphael_check_passages <map.yaml>` | Measure every passage in a saved map. Exits with status 1 if any passage is too narrow |
| `ros2 run raphael_lidar_bringup estimate_lidar_mount.py` | Estimate the LiDAR height, roll and pitch from the floor |
| `ros2 run raphael_lidar_bringup raphael_heading_check` | Calibrate the LiDAR x, y and yaw while the robot is driven |
| `ros2 run raphael_accessibility_audit generate_audit_report` | Build an accessibility report from a saved survey |
| `ros2 run raphael_autonomy coverage_advisor` | Suggest the next coverage goal |
| `ros2 run raphael_fleet_supervisor fleet_watchdog` | Read-only health and charging supervision |

## Launch modes

| Mode | Command |
| --- | --- |
| Full offline demo | `ros2 launch raphael_lidar_bringup raphael_full_demo.launch.py` |
| Legacy corridor scene | `... raphael_full_demo.launch.py scene_mode:=corridor` |
| Live twin of the real robot | `ros2 launch raphael_lidar_bringup raphael_live_twin.launch.py` |
| Live twin with SLAM mapping | `... raphael_live_twin.launch.py mapping:=true` |
| Replay a recorded survey | `ros2 launch raphael_lidar_bringup replay_survey.launch.py` |

[LAUNCHING.md](LAUNCHING.md) documents every launch argument, the robot network setup, calibration and troubleshooting.

## Testing

```bash
source /opt/ros/humble/setup.bash && source install/local_setup.bash
python3 -m pytest -q src/*/test
```

The suite has 115 tests. Run them with pytest directly: `colcon test` finds no tests in these `ament_python` packages. Tests that create ROS nodes use a local Fast DDS domain, so they never join a robot's graph.

## Documentation

- [LAUNCHING.md](LAUNCHING.md): launch reference, live twin, calibration and mapping
- [Sim-to-real survey guide](src/raphael_lidar_bringup/docs/sim_to_real_audit.md)
- [Continuous operation guide](src/raphael_lidar_bringup/docs/continuous_operation.md): fleet watchdog, coverage advisor and dashboard

## Known limitations

- The Livox units are mounted upside down at 0.27 m, so their highest ray is 7.3° above horizontal. Object heights are lower bounds when the object's top is out of view.
- Object classes come from size (`wall`, `structure`, `person-sized`, `obstacle`, `low obstacle`). The detector does not recognize objects.
- The 0.10 m SLAM width correction was calibrated in simulation and has not yet been checked with a tape measure on the real robot.

## Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md).

## License

Released under the [Apache License 2.0](LICENSE). The vendored `pointcloud_to_laserscan` submodule keeps its upstream BSD license.
