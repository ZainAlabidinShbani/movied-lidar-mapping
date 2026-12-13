# Raphael technical reference

[Project overview](../README.md) | [Launch guide](../LAUNCHING.md) | [Contributing](../CONTRIBUTING.md)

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
| [`raphael_lidar_bringup`](../src/raphael_lidar_bringup) | Main package: launch files, simulator, LiDAR fusion, survey mapper and report, live twin, object detection, live mapping, passage widths and calibration tools |
| [`raphael_survey_interfaces`](../src/raphael_survey_interfaces) | `SurveyScene` message for typed survey snapshots |
| [`raphael_accessibility_audit`](../src/raphael_accessibility_audit) | ADA/ISO accessibility reports from saved snapshots |
| [`raphael_perception_3d`](../src/raphael_perception_3d) | Persistent geometry primitives |
| [`raphael_autonomy`](../src/raphael_autonomy) | Coverage goal selection and Nav2 configuration |
| [`raphael_fleet_supervisor`](../src/raphael_fleet_supervisor) | Read-only lifecycle health and charging watchdog |
| [`raphael_realtime_ui`](../src/raphael_realtime_ui) | FastAPI and WebSocket telemetry gateway with a React dashboard |
| [`raphael_corridor_example`](../src/raphael_corridor_example) | Reference corridor survey, used as a test fixture |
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

[LAUNCHING.md](../LAUNCHING.md) documents every launch argument, the robot network setup, calibration and troubleshooting.

## Testing

```bash
source /opt/ros/humble/setup.bash && source install/local_setup.bash
python3 -m pytest -q src/*/test
```

Run them with pytest directly: `colcon test` finds no tests in these `ament_python` packages. Tests that create ROS nodes use a local Fast DDS domain, so they never join a robot's graph.

## Survey views in RViz

The simulator can show the voxel cloud over the floor plan, the individual sensor scans and the coverage map.

| 3D survey | Front and rear scans | Coverage |
| --- | --- | --- |
| ![Voxel cloud over occupancy map](images/raphael_survey_demo.png) | ![Orange and blue scans](images/raphael_rviz_demo.png) | ![Coverage heatmap](images/raphael_survey_coverage.png) |
