# Driftbench
A camera frame can be accurate and still send the gripper to the wrong place. At 160 ms of delay, the target has already moved.

![Four seconds of combined faults with live tip errors](preview.gif)

I ran three controllers on the same camera stream. Smoothing the detections barely changed the error under delay. Estimating how far the target had moved since capture brought it down from 28.07 to 19.88 mm.

[Project report](REPORT.md) · [Implementation notes](guide.pdf) · [Per-trial results](scores.csv) · [Simulator](bench.py) · [Tests](test_bench.py)

## Replay a missed detection

Download [index.html](https://raw.githubusercontent.com/Rian013/Rian013/main/driftbench/index.html) and open it locally. Pause **Combined** at 5.50 s. The white ring keeps moving while the arm holds its last pose. Advance to 6.20 s to see it reacquire the target. The replay shows seed 0. The bars average 30 runs.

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
