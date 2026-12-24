# Rian Archie Fernandes

**Robotics software · Perception · Motion planning**  
Northeastern University · Boston, MA · [LinkedIn](https://www.linkedin.com/in/rian-archie-fernandes-924729265/) · [Email](mailto:fernandes.ri@northeastern.edu)

I build robots that track moving objects, estimate where they are, and plan how to move. I’m especially interested in what happens when a camera falls behind or two robots need the same space.

## [Object tracking with a PincherX-150 arm](https://github.com/Rian013/px150-object-tracking)

<a href="https://github.com/Rian013/px150-object-tracking"><img src="https://raw.githubusercontent.com/Rian013/px150-object-tracking/main/assets/demo.gif" width="100%" alt="A physical PincherX-150 arm following an object across a tabletop"></a>

An overhead camera detects objects with YOLOv8. ArUco markers map detections into the arm’s workspace so the gripper can follow a moving target. If the target disappears for three seconds, the arm returns home and goes to sleep.

[Explore the ROS 2 pipeline](https://github.com/Rian013/px150-object-tracking) · [Watch the full demo](https://github.com/Rian013/px150-object-tracking/blob/main/assets/demo.mp4)

## [ExitNav · Multi-exit A* navigation in ROS 2](https://github.com/Rian013/Rian013/tree/main/exitnav_ws)

<a href="https://github.com/Rian013/Rian013/tree/main/exitnav_ws"><img src="https://raw.githubusercontent.com/Rian013/Rian013/main/exitnav_ws/src/exitnav/results/replay.gif" width="100%" alt="A robot detours behind a moving obstacle on its way to one of four exits"></a>

A simulated LiDAR scan reveals a moving obstacle approaching the shortest route. The planner predicts the crossing and can wait, detour, or choose another exit. In **120 headless scenarios**, predictive A* reached an exit every time. Static A* recorded 10 contacts. The ROS 2 package passed eight tests. Gazebo integration is pending runtime validation.

[Code and setup](https://github.com/Rian013/Rian013/tree/main/exitnav_ws) · [IEEE-style project report](https://github.com/Rian013/Rian013/blob/main/exitnav_ws/src/exitnav/report/ExitNav.pdf) · [Trial data](https://github.com/Rian013/Rian013/blob/main/exitnav_ws/src/exitnav/results/trials.csv)

## Robotics simulations

<table>
<tr>
<td width="50%" valign="top">
<h3><a href="https://github.com/Rian013/Rian013/tree/main/driftbench">Driftbench</a></h3>
<p><strong>Can an arm track a target when the camera is late?</strong></p>
<a href="https://github.com/Rian013/Rian013/blob/main/driftbench/REPORT.md"><img src="https://raw.githubusercontent.com/Rian013/Rian013/main/driftbench/preview.gif" width="100%" alt="Three tracking controllers responding to a camera blackout"></a>
<p>With 160 ms of camera delay, predicting the target’s current position reduced mean tracking RMSE from <strong>28.07 to 19.88 mm</strong> across 30 paired trials.</p>
<p><a href="https://github.com/Rian013/Rian013/tree/main/driftbench">Code</a> · <a href="https://github.com/Rian013/Rian013/blob/main/driftbench/REPORT.md">Report</a> · <a href="https://github.com/Rian013/Rian013/blob/main/driftbench/guide.pdf">PDF guide</a></p>
</td>
<td width="50%" valign="top">
<h3><a href="https://github.com/Rian013/Rian013/tree/main/aisleflow">AisleFlow</a></h3>
<p><strong>How can six robots share a warehouse aisle?</strong></p>
<a href="https://github.com/Rian013/Rian013/blob/main/aisleflow/REPORT.md"><img src="https://raw.githubusercontent.com/Rian013/Rian013/main/aisleflow/results/depot.gif" width="100%" alt="Independent paths collide while coordinated robots reach their goals"></a>
<p>Independent routes collide at tick five. Conflict-based search gets all six robots to their goals in <strong>12 ticks</strong>. A separate solver verified minimum costs on 900 two-robot cases.</p>
<p><a href="https://github.com/Rian013/Rian013/tree/main/aisleflow">Code</a> · <a href="https://github.com/Rian013/Rian013/blob/main/aisleflow/REPORT.md">Report</a> · <a href="https://github.com/Rian013/Rian013/blob/main/aisleflow/guide.pdf">PDF guide</a></p>
</td>
</tr>
</table>

## Localization and 3D vision

### [GPS and IMU fusion on Boston streets](https://github.com/Rian013/ekf-gps-imu-fusion)

I collected driving data around Boston and built an extended Kalman filter in ROS 2. It combines **40 Hz IMU readings with 1 Hz GPS updates** to estimate the vehicle’s path between GPS fixes. [Compare the GPS and filtered trajectories](https://github.com/Rian013/ekf-gps-imu-fusion/blob/main/analysis/plot1_trajectory.png).

### [Monocular depth estimation with MiDaS and Depth Anything V2](https://github.com/Rian013/depth-estimation-midas-vs-dav2)

I compared both models on **50 NYU Depth V2 samples** and projected their depth maps into colored point clouds with Open3D. MiDaS had lower depth error on the indoor samples, while Depth Anything V2 produced sharper edges in my scene comparisons.

## Work in progress

- **LeGO-LOAM** — Building a 3D LiDAR mapping and pose estimation pipeline.

## Tools I use

| Area | Tools |
| --- | --- |
| Robotics and simulation | ROS 2 Humble, Gazebo, Interbotix, Ubuntu |
| Perception and estimation | OpenCV, PyTorch, Open3D, NumPy |
| Programming and hardware | Python, C++, MATLAB, microcontrollers, Allen-Bradley PLCs |
