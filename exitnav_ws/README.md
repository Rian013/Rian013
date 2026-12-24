# ExitNav

A mobile robot leads four people through a warehouse while a cart crosses their path. There are four exits. The run ends when the last person is outside.

[![The cyan guide leads four people past the orange cart](src/exitnav/results/evacuation.jpg)](src/exitnav/results/evacuation.mp4)

[Watch the 24-second video](https://github.com/Rian013/Rian013/raw/refs/heads/main/exitnav_ws/src/exitnav/results/evacuation.mp4) · [Report](src/exitnav/report/ExitNav.pdf) · [Planner](src/exitnav/exitnav/core.py) · [ROS nodes](src/exitnav/exitnav/node.py) · [Trial data](src/exitnav/results/trials.csv)

## At the crossing

At four seconds the cart is still beside the route. If the robot keeps going straight, both will reach the same spot one second later. The guide steps west and lets the cart pass. The four followers take the same turn, each one meter behind the previous person.

In the video, the robot reaches the south gate at 17 seconds. If it stopped there, the people behind it would be stuck in the aisle. The guide travels another five meters. The last follower clears the gate by second 22.

The video uses the warehouse geometry from the Gazebo world and positions from the [grid replay](src/exitnav/results/escort.json). Open3D renders the walking motion and cuts down the front racks to keep the group in view. In the Gazebo run the robot uses live scans, odometry and velocity commands. Its path can differ from the replay.

## Gazebo run

The first Gazebo run reached the gate but failed the clearance check. The controller was finishing a move while the cart entered the crossing. It now checks each scan during the move and yields when the cart is ahead and within 1.85 m.

A second problem showed up when the people started walking. Following the next full waypoint caused them to bunch up. The escort controller now interpolates along the path and pauses a follower if the gap ahead drops below 0.68 m.

In the [recorded Gazebo test](https://github.com/Rian013/Rian013/actions/runs/51569631907), the last person cleared the boundary by **24.452 s**. The closest sampled distance from the cart to a member of the group was **1.31 m**. These are observations from one simulation. [Position samples](src/exitnav/results/gazebo_samples.csv) show the guide, cart and followers in Gazebo world coordinates.

The escort node samples the robot’s path from odometry and gives each follower a target along that trail. The simulated people have simple ankle-level collision cylinders below the scan plane. The cart is tall enough to appear in the scan. Walking is animated in the replay. The Gazebo follower models move as rigid bodies.

## What prediction changed

These trials isolate the **robot alone** in a one-second grid simulator. Each planner gets the same 120 combinations of start, speed and crossing time.

| Planner | Arrivals / 120 | Contacts | Mean arrival on 110 shared successes |
|---|---:|---:|---:|
| Static multi-goal A* | 110 | 10 | 15.69 s |
| A* with the latest obstacle position held fixed | 112 | 8 | 16.00 s |
| A* with six seconds of motion prediction | 120 | 0 | 15.91 s |

The sweep combines three starts, two speeds and twenty starting phases on one map. All 120 scenarios are repeated for each policy. No runs timed out. The predictive policy changed its selected exit in four runs. Its smallest measured center separation was 0.8944 m. Contact occurs below 0.60 m.

The shortest-path check uses a separate breadth-first search. It agreed with A* from all 922 open cells. The group test checks the entire interval between steps so it can catch two bodies passing through each other.

## How it chooses an exit

1. **Sense.** A 360-beam, 10 m LiDAR model returns the nearest wall or disk along each ray. Map subtraction rejects known walls, including grazing corner hits. The detector estimates one disk center from the nearest remaining return and its known 0.30 m radius.
2. **Predict.** Successive positions give a velocity estimate capped at 1 m/s per axis. A missed detection clears the forecast. The planner receives no ground-truth actor pose.
3. **Search.** A* uses the minimum Manhattan distance to any open exit. A move or wait takes one tick. Each edge is checked for continuous closest approach against the predicted obstacle segment. Candidates closer than 0.75 m are rejected.
4. **Replan.** Execute the first action and repeat. After six forecast ticks, future occupancy is unknown and only fixed terrain constrains the remaining plan. The returned path minimizes arrival time under this model. Unexpected future motion can change the actual best route.

| Exit ID | Direction | Cell | Static steps from (16,16) when only this exit is open |
|---|---|---|---:|
| 0 | South | (16,31) | 15 |
| 1 | North | (16,0) | 16 |
| 2 | East | (31,15) | 18 |
| 3 | West | (0,17) | 17 |

## Reproduce without ROS or Gazebo

Use Python 3.10 and run from the ExitNav workspace root. Rendering expects the DejaVu Sans Bold system font. The planner itself uses the standard library.

```bash
cd src/exitnav
python3 -m venv .venv
source .venv/bin/activate
python3 -m pip install -r requirements.txt
export PYTHONPATH="$PWD:$PYTHONPATH"
python3 -m unittest test.test_planner -v
python3 -m exitnav.sim
python3 -m exitnav.escort
python3 tools/replay.py
python3 report/paper.py
```

The simulator writes CSV and JSON files to results/. The paper source is a fixed report for the supplied experiment. Update its narrative and charts before using different data.

To render the 3D video, install Open3D 0.19, FFmpeg and the DejaVu fonts. From src/exitnav run `PYTHONPATH=. python3 tools/film.py` with EGL support. An existing video is included so rendering is optional.

## Run it on Ubuntu 22.04

With ROS 2 Humble and its package sources configured, run `bash run.sh --install` from this workspace. This installs Gazebo Classic and the ROS plugins through apt, builds the project, runs the tests and starts the 3D scene. It requires network access and sudo for apt. Later runs use `bash run.sh`. Use `bash run.sh --check` to run without the GUI, or `bash run.sh --build-only` for the local test suite.

## Build and test ROS 2 manually

Use a separate shell with ROS 2 Humble and colcon. Run these commands from the workspace root that contains src/.

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select exitnav
source install/setup.bash
colcon test --packages-select exitnav
colcon test-result --verbose
ros2 pkg executables exitnav
```

## Gazebo Classic integration

The world uses the ROS 2 gazebo_ros plugins for **Gazebo Classic 11**. It uses a holonomic base, ray sensor, moving cart and four follower models. It has no external model downloads. A Gazebo Sim / ros_gz installation uses a different plugin interface.

On an Ubuntu 22.04 ROS 2 Humble installation with the Classic packages available, install the dependencies and start the simulator in the sourced workspace.

```bash
sudo apt install ros-humble-gazebo-ros-pkgs
ros2 launch exitnav exitnav.launch.py
```

For the automated check, close the GUI run first and execute `bash src/exitnav/tools/run_gazebo_check.sh` from the sourced workspace root. It starts a new Gazebo server and records gazebo_trace.json and gazebo_runtime.log.

For manual testing, in a second sourced terminal inspect the scan, robot pose and the selected path. Close the south exit with a complete list of closed IDs. Send an empty array to reopen all four.

```bash
ros2 topic hz /scan
# Stop the rate display with Ctrl+C before the remaining checks.
ros2 topic echo --once /robot/odom
ros2 topic echo --once /exitnav/plan
ros2 topic pub --once /exitnav/closed std_msgs/msg/Int32MultiArray "{data: [0]}"
ros2 topic pub --once /exitnav/closed std_msgs/msg/Int32MultiArray "{data: []}"
```

The controller publishes /robot/cmd_vel at 20 Hz and stops on stale inputs or when all exits close. It finishes the active cell step before selecting a new path unless stopped. Only the crossing driver subscribes to /actor/odom. In RViz use world as the fixed frame and display /exitnav/plan. Grid row y corresponds to Gazebo world coordinate -y.

To rebuild the world from the map, run `PYTHONPATH=. python3 tools/world.py` from src/exitnav before rebuilding with colcon.

## Limits and sources

This is a scripted evacuation drill, not a model of crowd behavior. The planner tracks one cart and does not plan jointly for the whole group. The grid experiment assumes perfect localization and synchronized cell motion. Changes of direction, occlusion and delayed actuation can invalidate the forecast. The implementation is a simulation prototype. Keep its velocity topics disconnected from real robots.

- [Moving AI Lab benchmark](https://movingai.com/benchmarks/mapf/) and [specific map mirror](https://github.com/Kei18/pibt2/blob/faab5b916649549f1cd563df8dbf6e4f6382f631/map/random-32-32-10.map). The exits, physical scale, obstacle and starts are project fixtures. [Map provenance](src/exitnav/maps/SOURCE.md).
- [Hart, Nilsson and Raphael, 1968](https://doi.org/10.1109/TSSC.1968.300136) for A*.
- [Gazebo ROS planar motion](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/ros2/gazebo_plugins/src/gazebo_ros_planar_move.cpp) and [ray sensor](https://github.com/ros-simulation/gazebo_ros_pkgs/blob/ros2/gazebo_plugins/src/gazebo_ros_ray_sensor.cpp) plugin interfaces.
