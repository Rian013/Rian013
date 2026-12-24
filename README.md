# Rian Archie Fernandes

Robotics engineering · Northeastern University · Boston, MA · [LinkedIn](https://www.linkedin.com/in/rian-archie-fernandes-924729265/) · [Email](mailto:fernandes.ri@northeastern.edu)

I work on perception, localization and motion planning. My projects range from recording GPS and IMU data on the streets of Boston to getting a robot arm to follow a moving object across a table.

## [ExitNav](https://github.com/Rian013/Rian013/tree/main/exitnav_ws) · A robot guide for a warehouse evacuation

[![A cyan robot leads four people around a crossing cart. The floor plan shows the route to the south exit.](https://raw.githubusercontent.com/Rian013/Rian013/main/exitnav_ws/src/exitnav/results/evacuation.jpg)](https://github.com/Rian013/Rian013/blob/main/exitnav_ws/src/exitnav/results/evacuation.mp4)

The robot has to leave room for the people behind it. In the replay, it reaches the door at 17 seconds and keeps moving until everyone is out at 22 seconds. In a separate [Gazebo run](https://github.com/Rian013/Rian013/actions/runs/51569631907), the group took 24.45 seconds.

[Watch the 24-second replay](https://github.com/Rian013/Rian013/raw/refs/heads/main/exitnav_ws/src/exitnav/results/evacuation.mp4) · [ROS 2 and Gazebo](https://github.com/Rian013/Rian013/tree/main/exitnav_ws) · [Report](https://github.com/Rian013/Rian013/blob/main/exitnav_ws/src/exitnav/report/ExitNav.pdf)

## [Tracking a moving object with the PincherX-150](https://github.com/Rian013/px150-object-tracking)

[![PincherX-150 arm tracking an object on a tabletop](https://raw.githubusercontent.com/Rian013/px150-object-tracking/main/assets/demo.gif)](https://github.com/Rian013/px150-object-tracking)

An overhead camera sees the object in pixels. The arm needs a position in its own coordinate frame. I used ArUco markers to map YOLOv8 detections onto the table, then sent the target position to the arm through ROS 2. [Full video](https://github.com/Rian013/px150-object-tracking/blob/main/assets/demo.mp4)

## More projects

| Project | What I looked at |
| --- | --- |
| [GPS and IMU fusion](https://github.com/Rian013/ekf-gps-imu-fusion) | How far does a car travel between GPS fixes? I used a 40 Hz IMU and an extended Kalman filter to fill the gaps between 1 Hz GPS readings. [Boston drive](https://github.com/Rian013/ekf-gps-imu-fusion/blob/main/analysis/plot1_trajectory.png) |
| [Monocular depth estimation](https://github.com/Rian013/depth-estimation-midas-vs-dav2) | MiDaS had lower depth error on 50 indoor samples. Depth Anything V2 gave sharper edges. I compared the depth maps and their 3D point clouds. |
| [Driftbench](https://github.com/Rian013/Rian013/tree/main/driftbench) | With a 160 ms camera delay, smoothing alone barely helped. Predicting where the target had moved cut simulated tracking error from 28.07 to 19.88 mm. [Results](https://github.com/Rian013/Rian013/blob/main/driftbench/REPORT.md) |
| [AisleFlow](https://github.com/Rian013/Rian013/tree/main/aisleflow) | Two of six warehouse robots wanted the same cell at the same time. A two-step detour resolved the conflict. [Replay](https://github.com/Rian013/Rian013/blob/main/aisleflow/results/depot.gif) |

I'm also working on **LeGO-LOAM** for 3D LiDAR mapping and pose estimation.
