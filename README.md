# AIoT AutoCar Prime

ROS 2 Humble simulation workspace for the AIoT AutoCar Prime engineering model, using Gazebo Fortress. The selected project snapshot is `codex/to-be-continued` at `a5370dc263273894576b4137005d82d4dd853873`.

**Simulator naming:** this project runs **Ignition Gazebo Fortress 6**. “Ignition Gazebo” is the simulator name/CLI family (`ign gazebo`); **Fortress** is the specific release. They are not two different simulator choices here. The mapping and navigation packages both target this same Fortress installation.

## Packages

| Package | Purpose |
|---|---|
| `aiot_autocar_prime_sim` | Vehicle model, sensors, controllers, and basic simulator launch. |
| `aiot_autocar_prime_sim_v3_map` | Gazebo simulation with online SLAM Toolbox mapping. |
| `aiot_autocar_prime_sim_v3_nav` | Gazebo simulation, saved-map localization, and Ackermann-aware Nav2. |

The model is an engineering approximation, not official CAD. Some dimensions and sensor placements are estimates; see each package README for model details.

## Requirements

- Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress (Ignition Gazebo 6)
- Fortress ROS integration: `ros-humble-ros-gz`, `ros-humble-gz-ros2-control`
- Package dependencies listed in each `package.xml` (including Nav2, SLAM Toolbox, controllers, Xacro and RViz)

Do not mix the Fortress packages with the separate Harmonic setup. Install the Fortress integration with:

```bash
sudo apt update
sudo apt install ros-humble-ros-gz ros-humble-gz-ros2-control
```

## Build

From this repository root:

```bash
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Source both setup files in every new terminal before using ROS commands.

## Run navigation

Run the preflight checks, build, start Gazebo/Nav2/RViz, and monitor runtime diagnostics:

```bash
bash scripts/simulation_diagnostics/test_fortress_humble.sh preflight
bash scripts/simulation_diagnostics/test_fortress_humble.sh session nav map:="$PWD/maps/prime_map.yaml"
```

In RViz, set Fixed Frame to `map` if needed, then use **2D Goal Pose** to send a goal. Press Ctrl+C once in the launch terminal to stop the session. Only run one simulator session at a time.

## Control interfaces

The navigation RViz configuration includes the **AutoCar Controls** panel. It provides hold-to-drive forward/reverse/turn buttons, a stop-and-cancel control, and numeric Nav2 goal fields. The existing RViz map and 2D Goal tool remain available.

To start Gazebo, Nav2, and the separate desktop map interface together without opening RViz, run:

```bash
ros2 launch aiot_autocar_desktop desktop_navigation.launch.py
```

This command starts Gazebo Fortress, Nav2, and the desktop app; it does not start RViz. The app displays `/map` and robot pose, accepts navigation goals by click-dragging on the map (position and heading), or by entering coordinates, and provides manual drive buttons. The **Export map (PNG + YAML)** button saves the current map image and its YAML metadata through Nav2 map saver. Manual drive requests cancel an active Nav2 goal and use `/manual_cmd_vel`; the Ackermann relay gives manual input priority while a drive button is held, then returns to Nav2 commands. Idle desktop controls no longer publish zeros over Nav2's `/cmd_vel`. To run only the app against an already running simulation, use `ros2 run aiot_autocar_desktop control`.

### Autonomous bounded exploration

The desktop app includes an autonomous exploration setup mode. It lets you select a circular or rectangular region, set its size and position, then place the robot start point inside the region. The app starts Gazebo Fortress, online SLAM Toolbox, Nav2's navigation stack, and the frontier explorer together. This mode uses SLAM for localization and does not start AMCL. Gazebo's separate GUI is off by default to reduce CPU load; the desktop map stays open, and you can enable the Gazebo window in the setup screen.

Build and start the setup window:

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-up-to aiot_autocar_desktop
source install/setup.bash
ros2 run aiot_autocar_desktop explore
```

In the setup window, choose **Circle** or **Rectangle**, enter the geometric dimensions, choose the region center, and click inside the blue region to place the robot. Click **Start autonomous exploration**. The explorer selects reachable frontiers from the live SLAM map, asks Nav2 to plan to each frontier, and skips a goal when the planned path crosses outside the selected boundary. Use **Switch to navigation mode** to pause frontier exploration and enable map click-drag goals; click-drag from the goal position toward the desired robot heading, as with RViz’s 2D Goal Pose tool. The selected pose is sent to Nav2. Choose **Resume exploration** to return to frontier exploration. The **Export map (PNG + YAML)** button exports the live SLAM map at any time. Closing the desktop app stops the simulation it started.

The explorer uses Nav2's obstacle and footprint costmaps; simulator validation is still needed before relying on the region boundary behavior in a live run.

## Run SLAM mapping

```bash
bash scripts/simulation_diagnostics/test_fortress_humble.sh session mapping
```

Drive the robot to build a map, then save it from a sourced terminal:

```bash
mkdir -p "$HOME/maps"
ros2 run nav2_map_server map_saver_cli -f "$HOME/maps/prime_map" --ros-args -p use_sim_time:=true
```

This produces `prime_map.yaml` and `prime_map.pgm`. Keep them together; the YAML references the image.

## Diagnostics

`scripts/simulation_diagnostics/test_fortress_humble.sh preflight` checks ROS and simulator packages, Xacro expansion, URDF/SDF validity, and source wiring. A `session` also builds, launches, and runs the live monitor. Reports and launch logs are written under `logs/sim_diagnostics/`. A passing build or preflight does not prove successful navigation; test a repeatable Nav2 goal on the target machine.

To check simulator installation:

```bash
source /opt/ros/humble/setup.bash
bash scripts/simulation_diagnostics/detect_simulator.sh
```

## Project documentation

- [Fortress install and diagnostic workflow](SIMULATION_TESTING.md)
- [Core vehicle model](src/aiot_autocar_prime_sim/README.md)
- [SLAM mapping package](src/aiot_autocar_prime_sim_v3_map/README.md)
- [Nav2 package](src/aiot_autocar_prime_sim_v3_nav/README.md)

## Current known limitation

Nav2 path planning and TF timing still need end-to-end validation. The workspace builds and passes preflight, but a successful repeatable navigation goal has not yet been established. Review the Nav2 package guide and diagnostic reports when investigating runtime failures.
