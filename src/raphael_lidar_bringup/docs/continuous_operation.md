# Continuous MoviEd survey deployment

The workspace includes a read-only lifecycle watchdog, battery policy, coverage viewpoint publisher, voxel evidence accumulator, five geometry measurement operators and example Nav2 configuration. Start with replay and a stationary hardware session. A verified drive interface, measured footprint and stopping distances, site configuration, docking hardware and an installed Nav2/STVL overlay are required to commission autonomous motion. The existing corridor demo remains an independent regression.

## Package boundaries

| Package | Responsibility |
| --- | --- |
| `raphael_lidar_bringup` | ROS mode, drivers and adapters, clocks, calibrated TF, RViz and legacy survey outputs. |
| `raphael_perception_3d` | Separate per-sensor navigation clouds, deskewed dual-sensor fusion for audit, moving tracks, structural evidence and five geometry estimators. In this workspace, `SurfaceEvidence` implements persistence over per-observation hit, clear and tracked-transient voxel sets. |
| `raphael_autonomy` | Nav2 configuration and adapters, coverage planning and BehaviorTree.CPP mission executive. `coverage_advisor` publishes reachable observation positions next to gaps using `choose_target` and timestamped TF. |
| `raphael_fleet_supervisor` | Health and lifecycle coordination, battery policy, dock action adapter, recovery and systemd process supervision. The included lifecycle node monitors Livox acquisition and battery/dock contact freshness and emits diagnostic decisions. |
| `raphael_realtime_ui` | Read-only FastAPI/React dashboard source. Use an authenticated site proxy to serve and authorize it. Existing RViz remains available to operators. |
| `raphael_survey_interfaces` and `raphael_accessibility_audit` (planned) | Typed audit events, approved-rule evaluation and evidence/reporting. This preserves the schema and measurement contracts in the workspace instructions. |

## Motion and clutter integration

1. Preserve the authoritative architectural map and store its revision. Build the global Nav2 costmap from the approved static map and inflation. Build the local rolling costmap in `odom` with STVL and inflation. The [example fragment](../../raphael_autonomy/config/nav2_stvl_local.example.yaml) is a mark-only profile with voxel decay. Its radius and heights are placeholders. Replace them with a commissioned footprint and swept vertical envelope, including loads. Use a valid footprint for every motion source.
2. Feed STVL two per-sensor, timestamped `PointCloud2` streams with correct sensor origins and self-filtered returns. Preserve moving returns in the navigation branch. A third stream fused about `base_link` cannot represent the actual clearing origins. The installed sensor envelope is −45° to +7° vertically, 360° azimuth before occlusion. Begin with temporal decay and validate clearance around moving and stopped obstacles. If adding STVL frustum clearing sources, validate the pinned plugin's sensor model against the actual elevation bounds. Reject clearance through unobserved, occupied, or occluded cells. Costmap expiry alone never authorizes entry into unobserved space. [STVL setup](https://ros-navigation.github.io/mkdocs.nav2.org/rolling/tutorials/general_tutorials/navigation2_with_stvl/) · [STVL implementation](https://github.com/SteveMacenski/spatio_temporal_voxel_layer)
3. Match the planner/controller to the vendor-verified chassis kinematics. Use MPPI with the matching motion model and footprint-aware critics. Tune speed, acceleration, lookahead and obstacle cost using measured stopping behavior, sensor delay and controller loop jitter. For a compatible base, test RPP with Smac Hybrid-A* using a measured minimum turning radius. Compare commanded steering and cross-track error in a straight corridor, a 90° turn and a narrow doorway. Evaluate both forward and reverse visibility before allowing reverse. [Nav2 tuning guide](https://docs.nav2.org/tuning/index.html)
4. Remap every motion source into the example [twist_mux configuration](../../raphael_autonomy/config/twist_mux.yaml), with Twist input appropriate to the pinned Humble versions. Route mux output through collision checking and a dedicated final drive gateway. The gateway must fail closed on missing hardware permit, latency limit, missing health, stale command or invalid values, and explicitly publish all-zero Twist while inhibited. Only that gateway may publish to the vendor command input. The vendor controller must stop independently on gateway loss. The hardware E-stop remains a direct controller override with a mirrored high-priority ROS lock. Process restarts and stale-lock recovery require explicit rearm. Sensor timing/TF fail-closed checks also apply during docking. [Humble twist_mux](https://index.ros.org/p/twist_mux/) · [Humble Collision Monitor implementation](https://api.nav2.org/nav2-humble/html/collision__monitor__node_8cpp_source.html)

## Dynamic tracks and geometry

Use per-point deskew and acquisition-time TF. Associate residual clusters against the approved structural map by nearest distance and velocity gating. Track centroids and extents in `odom` using a constant-velocity Kalman filter and assignment with bounded gates. Keep occluded tracks until their timeout and avoid treating absent samples as negative evidence. For structural evidence, trace valid rays from each actual sensor origin to the first valid hit, exclude transient clusters and their shadow, and update one bounded per-region voxel index per unique observation. Persistent changes remain candidates until repeated independent viewpoints confirm them. A stationary cart, stopped pedestrian or changed door state may remain ambiguous and should enter review. `SurfaceEvidence` is the voxel update primitive. Point-cloud preprocessing, ray traversal, track association and multi-view provenance still need ROS adapters. The geometry library provides the five measurement operators below for pre-associated inputs, with seeded plane fitting. End-to-end feature detection and rule evaluation still need integration.

| Analyzer | Implementation contract |
| --- | --- |
| Corridor | Thin observed free space to a medial axis, cast normals at route stations and refine both wall contacts with robust raw-cloud plane fits. Report width profile, minimum and persistent pinch length. |
| Door | Detect gaps in wall segments and narrow throats, fit both jambs and determine door leaf and stop when visible. Measure at the rule-defined door state, check the swept envelope separately and leave ambiguous state for review. |
| Protrusions | Fit local floor and wall, voxel-cluster positive wall-normal distances in height slices, then estimate raw-cloud maximum projection and lower edge within the approved rule profile. Use 0.27–2.03 m only as a site/demo mask when that band is specified, with no inference for unobserved height bands. |
| Ramps | Use IMU gravity alignment, RANSAC and a robust refit for contiguous ground planes. For `z = ax + by + c`, report `100 [a,b] · t` and `100 [a,b] · n` for the route tangent and transverse unit vectors. Keep landings and joins separate. |
| Thresholds | Accumulate stationary or deskewed close-range profiles over time, gate isolated candidate edges with height-support morphology and preserve both tread modes. Fit raw points to piecewise floor regions, then compute the height difference at the shared edge and fit bevel grade if visible. Verify bias and uncertainty on 0–30 mm gauges before accepting a sub-20 mm decision. |

Publish RViz markers and typed findings with map/floor/revision, uncertainty and evidence IDs. Geometry details, profile decisions and report layout are in the [original audit plan](sim_to_real_audit.md).

## Executive, docking and watchdog

- Use a BehaviorTree.CPP executive separate from Nav2's navigation tree. Priority order is safety hold, low-battery dock/charge, active rescan, coverage, then scheduled patrol. Select viewpoints with a reachable, footprint-filtered Nav2 mask and the existing coverage states projected to the same grid origin, resolution and yaw. Track coverage by approved floor, polygon, height band and revision. A floor with no reachable candidate can still have unobserved regions. Achieve 100% only when all required observations are evidenced. Keep a coverage-blocked state for unreachable or temporarily occupied regions.
- Persist the active mission ID, goal, map revision and scan progress before cancelling the current action. Wait for acknowledgement from Nav2 and verify the stop before dispatching the docking route. Profile `sensor_msgs/BatteryState` to fractional SoC, charging-current polarity and fresh measured dock contact. Below 20% requests docking. Approach a registered staging pose, refine the dock pose using a calibrated fiducial or LiDAR feature and use the dock controller with footprint checks. Confirm contact and charging current over a measured dwell interval. At >90% with verified charge evidence, request undock, confirm contact cleared, then replan and resume the stored survey. Timeout and limited retry paths end in a safe hold. The included watchdog is advisory, with `~/acknowledge_undock` for the verified executive handshake. ROS 2 Humble baseline lacks the Jazzy docking action; integrate the vendor API or a reviewed, pinned Humble-compatible adapter. [Nav2 actions by distribution](https://api.nav2.org/actions/)
- Lifecycle manager configures adapters before estimators and activates planners only on valid localization, transform and input checks. Current watchdog launch starts unconfigured. Extend diagnostics with map/odom consistency, repeated landmark innovation, covariance and Nav2 progress/action heartbeat. Frozen data or lost localization inhibits velocity before cancellation. Costmap clear requires fresh sensor inputs and a stationary robot. Backup requires an independently observed clear reverse swept volume and commissioning. Relocalization runs stationary. Use bounded retries and backoff with persistent fault records. Restart failed processes via systemd, then require health convergence and appropriate lifecycle transitions before resuming. Keep the final motion gateway and physical stop independent of the restart policy.
- Deploy systemd from a least-privilege site account, with a pinned ROS environment file, restart backoff/rate limits, signal handling, and bounded journal and bag retention. The included `raphael-fleet-watchdog.service` example runs the diagnostics-only launcher. Set the site service account, `RAPHAEL_OVERLAY_SETUP`, `RAPHAEL_WATCHDOG_PARAMS` (absolute paths) and approved middleware settings in its environment file. Test foreground launch before installing the unit. Add `WatchdogSec` only when the process actually emits systemd watchdog notifications. Network interruption, reboot and lost storage must preserve a recoverable checkpoint or end in a safe hold.

### Run the diagnostics-only watchdog

Run the build and overlay setup from the Raphael workspace root. See the [launch guide](../../../LAUNCHING.md) for a clean Humble environment.

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select raphael_fleet_supervisor raphael_autonomy raphael_perception_3d
source install/setup.bash
ros2 launch raphael_fleet_supervisor watchdog.launch.py mode:=hardware
```

With the same ROS middleware and discovery settings, in another shell run:

```bash
ros2 lifecycle set /fleet_watchdog configure
ros2 lifecycle set /fleet_watchdog activate
ros2 topic echo /raphael/fleet/diagnostics
```

Configure `params_file` with the verified battery and contact topics when their names differ. The node stays in hold when either LiDAR is stale, battery state is unavailable or contact is unknown. Use `mode:=replay` on an isolated graph with bag clock and the matching sensor topics. Start a fresh lifecycle session for each bag so point acquisition stamps remain chronological.

### Run the advisory coverage node

```bash
ros2 run raphael_autonomy coverage_advisor --ros-args \
  -p use_sim_time:=false
```

The node consumes the published global Nav2 costmap, `/raphael/survey/coverage_states` and a site-approved, transient-local `/raphael/survey/scope` occupancy grid in a common frame. A scope value of 100 selects a cell and costmap value 0 denotes uninflated free space. The node corrects for cropping, differing grid resolutions and origin yaw, then publishes `/raphael/survey/next_viewpoint` when a reachable gap is found. The output is advisory. Consumers must expire stale goals. This first adapter measures 2D observed-ground coverage. Required audit height bands and approval scopes are separate. Use true for an isolated clocked replay.

### Run the deterministic watchdog fixture

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=88
python3 -m pytest -q src/raphael_fleet_supervisor/test/test_recorded_watchdog.py
```

The test writes a temporary SQLite rosbag with a moving front-cloud return and rear stream dropout. It reads the exact timestamps through the watchdog three times, asserts matching decisions and exercises configure, activate, deactivate and cleanup. It checks the test graph for absence of the vendor command topic. Field bag replay, TF-chain assertions on the complete stack and navigation response to the injected return are separate commissioning gates.

## Read-only live dashboard

Keep rosbridge_server or Foxglove bridge bound to a private interface and behind an authenticated gateway. Use a least-privilege read-only robot client. The gateway allowlists pose/TF, occupancy and coverage grids, a downsampled point cloud, dynamic boxes, audit findings, battery and diagnostics. Do not expose ROS publishing, parameter writes, service calls or action submission to dashboard clients. The FastAPI gateway sends bounded, latest-only telemetry and recent findings over a WebSocket. Its finding buffer is in memory. Add the durable evidence cursor before production. In React, render pose and boxes over the map using map origin yaw and timestamped transforms, and show uncertainty, status, evidence age and camera crops. Decouple grids/clouds from high-priority events so large payloads cannot block alerts. Start with poses at 10 Hz, boxes at 5 Hz, clouds at 2 Hz and grids on revision or at capped rate. Measure end-to-end p95 for pose and alert latency with a target under one second at declared bandwidth and client count. [Foxglove live connections](https://docs.foxglove.dev/docs/visualization/connecting/live)


### Build the dashboard locally

Use a machine with Python virtual environments, Node and npm. Run these commands from the Raphael workspace root, with the robot bridge on private loopback or an approved private transport. Run the dashboard gateway as a single worker. Use a same-origin authenticated reverse proxy for non-local access and explicitly set `RAPHAEL_UI_ORIGINS` to the approved HTTPS origin. Keep rosbridge itself off the browser-facing routes.

```bash
python3 -m venv .venv-ui
source .venv-ui/bin/activate
cd src
pip install -r raphael_realtime_ui/requirements.txt
npm --prefix raphael_realtime_ui/frontend install
npm --prefix raphael_realtime_ui/frontend run build
uvicorn raphael_realtime_ui.gateway:app --host 127.0.0.1 --port 8000
```

Open `http://127.0.0.1:8000`. Run the site's read-only-publisher profile for the bridge and telemetry adapters. The project already provides `/map` when SLAM publishes it and `/raphael/fleet/diagnostics` when the watchdog is active. The planned map-referenced adapters publish `/raphael/ui/pose` (PoseStamped), `/raphael/ui/dynamic_boxes` (MarkerArray), `/raphael/ui/cloud_preview` (PointCloud with at most 5,000 points) and `/raphael/ui/findings` (JSON schema payload in String). Render the robot and boxes only when their frames match the map. A finding may carry a same-origin `photo_url` under `/evidence/`, served by the site evidence proxy with authorization and redaction already applied. Pin dependencies with deployment lockfiles, exercise browser access controls, and measure latency end to end before unattended use.

## Commissioning and stress tests

| Phase | Done when |
| --- | --- |
| Offline baseline | Three Python packages build and regression tests pass. Capture a stationary live bag with both raw clouds and TF. A launch test drives lifecycle configure/activate/deactivate/cleanup and asserts no command publisher is present. |
| Deterministic clutter replay | Use a frozen source bag and a seeded injector with a timestamped trajectory for a synthetic crossing person, a paused cart and a door-state change. Inject one source per topic, remove conflicting originals, preserve stamps and origins, and compare merged event order and normalized result data across three runs. Verify static wall widths, transient navigation occupancy and frozen-stream hold. Assert live command endpoints are absent in replay. |
| Supervised navigation | Ground-truth width at ten marked stations with a laser distance meter; compare absolute error and repeatability to predeclared budgets. Run narrow-door and obstacle-crossing trials within the approved speed/clearance envelope. Verify both hardware E-stops, killed gateway, stale sensors, TF loss and controller watchdog with drives inhibited before moving trials. |
| Dock and failover | Run at least ten representative docking cycles including low battery preemption, failed contact, charger loss and reacquisition. Require verified current, >90% release, clear contact and exactly one mission resume. Inject device, planner and restart faults and check stop latency and safe hold against the approved motion protocol. |
| Endurance and rollout | Run a supervised four-hour mixed-traffic trial. Log collisions, interventions, battery transitions, dropped frames, dashboard p95, planner stalls, CPU/RAM and storage. Require zero contacts and motion without permit, bounded resource use and the stated latency target. Extend to scheduled unattended deployment only after a 24-hour soak with accepted fault and safety results. |
