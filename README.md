# MoviEd | Mapping indoor accessibility with dual LiDAR

[![CI](https://github.com/ZainAlabidinShbani/movied-lidar-mapping/actions/workflows/ci.yml/badge.svg)](https://github.com/ZainAlabidinShbani/movied-lidar-mapping/actions/workflows/ci.yml) [![License: Apache-2.0](https://img.shields.io/badge/license-Apache--2.0-blue.svg)](LICENSE)

**How much room is left to pass when furniture narrows a corridor?** Raphael uses two Livox LiDARs on the MoviEd robot to map indoor spaces, measure clear widths and show where the sensors missed an area. A facilities team can use the survey to decide where to take a closer look.

**[Download the split-screen demo (MP4, 2 min 17 s)](https://github.com/ZainAlabidinShbani/movied-lidar-mapping/releases/download/movied-demo/movied-camera-and-lidar.mp4)** | [All recordings](https://github.com/ZainAlabidinShbani/movied-lidar-mapping/releases/tag/movied-demo) | [Run the simulation](#run-the-simulation)

<table>
<tr>
<td width="47%" rowspan="2"><a href="https://github.com/ZainAlabidinShbani/movied-lidar-mapping/releases/download/movied-demo/movied-camera-and-lidar.mp4"><img src="docs/images/demo/camera-and-map.jpg" width="100%" alt="At 0:50 the robot passes stacked chairs beside a doorway, with the corresponding LiDAR map above the camera view"></a></td>
<td width="53%"><a href="https://github.com/ZainAlabidinShbani/movied-lidar-mapping/releases/download/movied-demo/movied-lidar-digital-twin.webm"><img src="docs/images/demo/lidar-scan.jpg" width="100%" alt="LiDAR returns fan out around the robot between rows of obstacles in the digital twin"></a></td>
</tr>
<tr><td><a href="https://github.com/ZainAlabidinShbani/movied-lidar-mapping/releases/download/movied-demo/movied-robot-camera.mp4"><img src="docs/images/demo/robot-view.jpg" width="100%" alt="The robot camera looks past a coat rack toward an open room"></a></td></tr>
</table>

At **0:50** in the split-screen recording, look for the stacked chairs beside the yellow door. Compare their position with the edge of the open floor above. Select either image on the right to download the [digital twin](https://github.com/ZainAlabidinShbani/movied-lidar-mapping/releases/download/movied-demo/movied-lidar-digital-twin.webm) or the [robot camera recording](https://github.com/ZainAlabidinShbani/movied-lidar-mapping/releases/download/movied-demo/movied-robot-camera.mp4).

## What the survey measures

In the [simulated corridor example](src/raphael_corridor_example/corridor_width.csv), the clear width falls from **2.40 m to 2.10 m** at a protrusion, then returns to 2.40 m. That 30 cm difference is visible in the measurements even though the corridor stays open.

| Question | How Raphael answers it |
| --- | --- |
| Where can the robot see? | It aligns the front and rear scans by timestamp, removes returns from the robot itself and builds a 2D floor plan and a 3D point cloud. |
| Where does the route narrow? | It measures clear width at survey stations. A separate passage check flags gaps below a configurable threshold of 0.90 m by default. |
| Where should we go back? | A coverage map highlights unseen areas. Saved surveys can feed HTML and PDF accessibility reports. |

**What still needs validation**

 The 0.10 m correction for SLAM passage widths still needs validation against physical measurements. The low-mounted sensors can miss overhead obstacles. Verify flagged locations on site before drawing accessibility conclusions.

## Run the simulation

The offline demo surveys a multi-zone facility in about **65 seconds**. It needs no robot or sensors. The scene differs from the room in the recordings.

Use Ubuntu 22.04, [ROS 2 Humble](https://docs.ros.org/en/humble/Installation.html), `colcon` and `rosdep` in a fresh terminal.

```bash
# Clone with the vendored pointcloud_to_laserscan submodule
git clone --recurse-submodules https://github.com/ZainAlabidinShbani/movied-lidar-mapping.git ~/raphael_ws
cd ~/raphael_ws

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

### Inspect the result

Open `facility_widths.csv` in the saved run folder. Compare the central spine (about 3.78 m) with the protrusion (about 3.44 m). The [launch guide](LAUNCHING.md) lists all five stations.

| File | Content |
| --- | --- |
| `occupancy.pgm` + `.yaml` | 2D occupancy map (Nav2 map format) |
| `coverage_gaps.pgm` + `.yaml` | Cells the LiDARs have and have not seen |
| `cloud.ply` | 3D voxel cloud (8 cm voxels, about 258 000 voxels per lap) |
| `facility_widths.csv` | Measured clear width at each station, beside the nominal width |
| `trajectory.csv` | Robot poses over the run |
| `snapshot.json` | Map revision, frame and point counts |

## Explore the workspace

| Guide | What it covers |
| --- | --- |
| [Launch and troubleshooting](LAUNCHING.md) | RViz, live robot telemetry, SLAM, replay and calibration |
| [Architecture and packages](docs/architecture.md) | ROS 2 data flow, package roles, commands and tests |
| [Simulation to field validation](src/raphael_lidar_bringup/docs/sim_to_real_audit.md) | How to compare the survey with physical measurements |
| [Continuous operation](src/raphael_lidar_bringup/docs/continuous_operation.md) | Coverage planning, watchdog and dashboard |
| [Contributing](CONTRIBUTING.md) | Development setup and pull requests |

## License

Released under the [Apache License 2.0](LICENSE). The vendored `pointcloud_to_laserscan` submodule keeps its upstream BSD license.
