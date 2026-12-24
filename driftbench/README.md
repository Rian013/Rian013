# Driftbench
**How much does a robot arm miss by when the camera is 160 ms late?**

![Four seconds of combined faults with live tip errors](preview.gif)

A deterministic tabletop tracking lab in Python. Replay the same noisy camera stream through three controllers. Watch a planar arm miss the target, freeze during a blackout and recover. The white ring marks the target. The colored traces show the three tools.

[Project report](REPORT.md) · **[Study guide](guide.pdf)** · [Per-trial results](scores.csv) · [Simulator](bench.py) · [Tests](test_bench.py)

## Try it in one minute

Download the repository and open **index.html** in a browser. Everything runs offline. Select **Lag** and switch between Raw and Predictive. Next, pause **Combined** at 5.50 s. Scrub to 6.20 s and explain why holding still can increase tracking error. The chart averages 30 trials. The live readout shows the instant error for seed 0.

## Results

Mean of 30 trial RMSEs in mm, lower is better. Each trial uses the same 12 s path with a different noise seed. Scoring starts at 1 s and includes every hold.

| Camera | Raw | Filtered | Predictive |
|---|---:|---:|---:|
| Clean | 5.14 | 4.54 | **3.89** |
| Lag | 28.07 | 28.21 | **19.88** |
| Clutter | 11.09 | 5.84 | **4.45** |
| Blackout | 29.29 | 30.85 | **26.71** |
| Combined | 45.03 | 46.26 | **40.49** |

Filtering alone slightly worsens delayed tracking. Adding velocity extrapolation cuts lag-case error by **29.2%** relative to Raw. Under combined faults the reduction is **10.1%**. For seed 15 in Combined, Raw wins against Predictive. Look at individual trials before drawing conclusions.

## Reproduce

Python 3.10, standard library only. Run from the repository root.

```sh
python3 -m unittest -v
python3 bench.py
```

The build overwrites scores.csv and index.html. Edit viewer.html for layout changes. To compare a single-frame restart with the two-frame rule, use a disposable copy of the simulator.

```sh
work=$(mktemp -d)
cp bench.py viewer.html single-frame.patch "$work/"
(cd "$work" && patch -p1 < single-frame.patch && python3 bench.py)
```

The two-frame check reduces the worst observed Combined trial from 61.34 to 48.32 mm, while the mean increases from 40.28 to 40.49 mm. These are different objectives.

## Design

- A 25 Hz camera samples a synthetic moving point. A queue delivers timestamped observations to a 50 Hz controller.
- Raw follows the latest point. Filtered applies an innovation gate and an alpha-beta estimator. Predictive also projects the estimate forward by its age.
- All controllers freeze above 300 ms of sample age. Both estimators require two consistent samples after a capture gap above 400 ms.
- Closed-form inverse kinematics drives two 180 mm links with independent 2 rad/s speed limits. Forward kinematics gives the tool point for scoring.

This is a kinematic simulation with a known synthetic target. It omits torque, contact, acceleration limits, perception inference and calibration error. It sends no robot commands. Generalization to new paths or hardware remains untested.

A useful next experiment is offline evaluation on timestamped ROS 2 detections with independent ground truth. The evaluation workflow connects to [robotics evaluation engineering](https://job-boards.greenhouse.io/mavenrobotics/jobs/5456483008).
