# Rian Archie Fernandes

**Robotics engineering** · Northeastern University · Boston, MA  
[LinkedIn](https://www.linkedin.com/in/rian-archie-fernandes-924729265/) · [Email](mailto:fernandes.ri@northeastern.edu)

I work on robot perception, localization and motion planning. I like taking a system out of simulation and seeing what changes when the camera lags, the sensors drift or a target disappears.

## [PX150 · Real-time object tracking](https://github.com/Rian013/px150-object-tracking)

<a href="https://github.com/Rian013/px150-object-tracking/blob/main/assets/demo.mp4"><img src="https://raw.githubusercontent.com/Rian013/px150-object-tracking/main/assets/demo.gif" width="100%" alt="PincherX-150 gripper following a moving object across a tabletop"></a>

I built a ROS 2 pipeline that lets a five-axis PincherX-150 follow everyday objects across a table. YOLOv8 detects the object in an overhead camera feed. I used ArUco markers to convert pixel coordinates into positions the arm can reach.

If the target disappears for three seconds, the arm returns home and goes to sleep. It wakes up when a new target appears.

[Watch the full demo](https://github.com/Rian013/px150-object-tracking/blob/main/assets/demo.mp4) · [Code and hardware setup](https://github.com/Rian013/px150-object-tracking)

## [GPS and IMU fusion · Boston driving data](https://github.com/Rian013/ekf-gps-imu-fusion)

I mounted a GPS receiver and an IMU on a car and recorded a drive through Boston. The GPS reported once a second. I implemented an extended Kalman filter in ROS 2 to estimate the car’s motion between fixes using **40 Hz IMU readings**.

[Compare the raw GPS and filtered paths](https://github.com/Rian013/ekf-gps-imu-fusion/blob/main/analysis/plot1_trajectory.png) · [Filter implementation](https://github.com/Rian013/ekf-gps-imu-fusion)

## [ExitNav · Multi-exit navigation in Gazebo](https://github.com/Rian013/Rian013/tree/main/exitnav_ws)

[![A robot guides four people past a moving cart toward the south exit](https://raw.githubusercontent.com/Rian013/Rian013/main/exitnav_ws/src/exitnav/results/evacuation.jpg)](https://github.com/Rian013/Rian013/blob/main/exitnav_ws/src/exitnav/results/evacuation.mp4)

The first Gazebo run reached the gate but failed the clearance check. The robot was finishing a move while a cart entered the crossing. I changed the controller to check LiDAR readings mid-step and yield. In the [follow-up run](https://github.com/Rian013/Rian013/actions/runs/51569631907), the guide and all four simulated pedestrians cleared the exit in **24.45 seconds**.

[Watch the 3D replay](https://github.com/Rian013/Rian013/raw/refs/heads/main/exitnav_ws/src/exitnav/results/evacuation.mp4) · [Code](https://github.com/Rian013/Rian013/tree/main/exitnav_ws) · [Report](https://github.com/Rian013/Rian013/blob/main/exitnav_ws/src/exitnav/report/ExitNav.pdf)

## Other experiments

| Project | Result |
| --- | --- |
| [RoverDeck](https://github.com/Rian013/Rian013/tree/main/roverdeck) | A simulated drone loses sight of a moving rover for 0.6 seconds, then [catches up and lands](https://github.com/Rian013/Rian013/raw/refs/heads/main/roverdeck/results/landing.mp4). Tracking the rover’s velocity gave 36 landings in 36 trials. Chasing its position alone gave 18 at the higher gain. |
| [Monocular depth estimation](https://github.com/Rian013/depth-estimation-midas-vs-dav2) | MiDaS had lower depth error on 50 NYU Depth V2 samples. Depth Anything V2 produced sharper edges in the scenes I compared. |
| [Driftbench](https://github.com/Rian013/Rian013/tree/main/driftbench) | With 160 ms of camera delay, predicting the target’s motion reduced simulated tracking error from [28.07 to 19.88 mm](https://github.com/Rian013/Rian013/blob/main/driftbench/REPORT.md). |
| [AisleFlow](https://github.com/Rian013/Rian013/tree/main/aisleflow) | Two of six warehouse robots needed the same cell at the same time. A [two-step detour](https://github.com/Rian013/Rian013/blob/main/aisleflow/results/depot.gif) resolved the conflict. |

**In progress** · 3D LiDAR mapping and pose estimation with LeGO-LOAM.
