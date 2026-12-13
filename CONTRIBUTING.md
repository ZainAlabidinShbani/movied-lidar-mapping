# Contributing

Thank you for your interest in Raphael. Issues and pull requests are welcome.

## Development setup

1. Install Ubuntu 22.04 and ROS 2 Humble.
2. Clone the repository with its submodule, and build it:

   ```bash
   git clone --recurse-submodules https://github.com/ZainAlabidinShbani/movied-lidar-mapping.git ~/raphael_ws
   cd ~/raphael_ws
   source /opt/ros/humble/setup.bash
   rosdep install --from-paths src --ignore-src --rosdistro humble -y
   colcon build --symlink-install
   source install/local_setup.bash
   ```

3. Run the tests before you open a pull request:

   ```bash
   python3 -m pytest -q src/*/test
   ```

## Guidelines

- Keep [LAUNCHING.md](LAUNCHING.md) in sync with any change to launch arguments.
- Keep the demo smooth in RViz. Read "RViz smoothness" in [CLAUDE.md](CLAUDE.md) before you change publish rates, executors or the mapper.
- Nodes that may run on the real robot's graph must subclass `safety.DisplayOnlyNode`. They must never publish on robot command topics.
- Tests must not depend on `survey_runs/` or on a running robot.
- Do not modify `src/pointcloud_to_laserscan`. It is an upstream submodule.
- When testing next to a running demo, pass a different `ros_domain_id`.

## Pull requests

- Make one logical change per pull request, and describe what you changed and how you tested it.
- Add or update tests for any behaviour you change.
- CI must pass.
