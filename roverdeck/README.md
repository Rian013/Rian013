# RoverDeck

At four seconds the camera goes black. By the time the tag comes back, the rover is 53 cm away from the center of the drone’s view. The drone catches up, resumes its descent and touches down 2 cm from the center of the pad.

[![A quadrotor tracking a rover with a downward camera](results/preview.jpg)](results/landing.mp4)

[Watch the replay](https://github.com/Rian013/Rian013/raw/refs/heads/main/roverdeck/results/landing.mp4) · [Controller](roverdeck/core.py) · [Benchmark](benchmark.py)

The replay uses positions from a ROS 2 Humble simulation. A [separate Gazebo Classic run](https://github.com/Rian013/Rian013/actions/runs/52240556738) fed rendered images to the same controller and reached the pad in 10.7 simulated seconds. Both runs use a kinematic model. The test measures horizontal error at first contact and leaves out thrust, attitude and landing gear dynamics.

## Why the drone falls behind

A rover moving at 0.68 m/s needs a 34 cm gap for a proportional controller with gain 2/s to match its speed. The landing radius is only 15 cm. Raising the gain helped. Estimating the rover’s velocity and adding it to the command made a bigger difference.

| Controller | Within 15 cm | Outside | Timed out |
| --- | ---: | ---: | ---: |
| Position, gain 2/s | 0 | 17 | 19 |
| Position, gain 5/s | 18 | 18 | 0 |
| Velocity from nine frames + position | 36 | 0 | 0 |
| Kalman velocity + position | 36 | 0 | 0 |

Each row uses the same 36 combinations of forward speed, turn phase and blackout time, with matched random seeds for horizontal drift and pose noise. The Python benchmark uses synthetic images. The two velocity controllers had similar median errors, 5.47 cm for the nine-frame estimate and 5.56 cm for the Kalman filter.

The [detector](roverdeck/vision.py) looks for AprilTag 36h11 ID 7. A level camera with fixed heading lets the pilot project the tag center onto the deck using measured height. The pilot gets the drone’s own position and an image. The simulator keeps the rover coordinates for rendering and scoring.

## Run the demo

From this directory on Ubuntu 22.04 with ROS 2 Humble Desktop, colcon, Ubuntu OpenCV 4.5.4 with ArUco, NumPy and FFmpeg installed, run

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select roverdeck
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=79
(cd results && ros2 run roverdeck mission)
bash render.sh
```

For a live view, start `rviz2 -d sim/deck.rviz` before the mission in a second terminal with the same environment. The mission writes results/flight.csv. The renderer replaces the MP4 and preview.

```bash
python3 -m unittest discover -s test
python3 benchmark.py
```

The benchmark writes results/trials.csv. Each run ends at touchdown or 16 simulated seconds. A blank image clears the track and stops descent. Nine consecutive detections and less than 40 cm estimated offset allow descent again. A missing message stalls the lockstep simulation.

## Gazebo camera test

With Gazebo Classic 11 and the Humble gazebo_ros and gazebo_plugins packages, run the following from this directory in a sourced terminal.

```bash
python3 -m sim.world > /tmp/deck.world
gazebo -s libgazebo_ros_init.so /tmp/deck.world
```

Run `python3 -m sim.gazebo` in another terminal with the same ROS environment. The script moves the models through the state service and waits for camera frames on each step. It saves sample images as gazebo-*.jpg. The 0.85 m virtual camera offset and near clipping plane keep the airframe out of view.

## PX4 message preview

With [px4_msgs release/1.15](https://github.com/PX4/px4_msgs/tree/release/1.15) built and sourced, start `python3 -m sim.px4` before the ROS mission. The adapter publishes velocity setpoints and offboard heartbeats under /roverdeck/px4. It swaps east and north, reverses the vertical sign and stops publishing after 150 ms without a fresh command. Run `python3 -m sim.check_px4` with the adapter alone to check the translation.

The adapter can read local velocity from a running SITL instance. Its output stays separate from PX4 flight inputs. It never arms or changes mode. The landing results above come from the ROS and Gazebo simulations.
