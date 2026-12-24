# Driftbench | Camera faults and tracking error

**When the camera was 160 ms late, projecting the target forward reduced mean tracking RMSE by 29.2% compared with following the latest detection.** Filtering alone slightly increased error. The three controllers saw the same packets in every trial.

![Tracking through a camera blackout](preview.gif)

## Experiment

A planar arm with two 180 mm links follows a target in millimeters. A simulated 25 Hz camera measures the target with 3 mm standard deviation on each axis. Each 50 Hz control tick updates the simulated joints by at most 0.04 radians each. The estimator receives only timestamped measurements. The evaluator compares the resulting tool position with current ground truth.

- **Raw** aims at the last delivered detection.
- **Filtered** rejects large residuals and estimates position and velocity with an alpha-beta filter. It aims at the corrected position at capture time.
- **Predictive** uses the same filter and adds estimated velocity times the age of the observation. At 100 mm/s, a 160 ms delay corresponds to 16 mm of predicted travel.

All policies hold their joints when measurement age exceeds 300 ms. Each run lasts 12 seconds. After one second of warm-up, the evaluator squares 550 tool-to-target distances, averages them and takes the square root. The table averages those trial RMSEs across 30 noise seeds.

## Results

| Camera condition | Raw (mm) | Filtered (mm) | Predictive (mm) | Seeds where Predictive beat Raw |
|---|---:|---:|---:|---:|
| Ordinary noise | 5.14 | 4.54 | 3.89 | 30/30 |
| 160 ms delay | 28.07 | 28.21 | 19.88 | 30/30 |
| 8% false detections after startup | 11.09 | 5.84 | 4.45 | 30/30 |
| 0.9 s blackout | 29.29 | 30.85 | 26.71 | 28/30 |
| All three faults | 45.03 | 46.26 | 40.49 | 27/30 |

Prediction helped most consistently when observations kept arriving. With all faults, the average reduction fell to 10.1%. During a long blackout even the predictive controller freezes while the target keeps moving.

## Recovery experiment

The first design trusted one returning observation after a long gap. A false detection could then become the new reference. The revised estimator waits for two detections within 30 mm and 80 ms of one another after a capture gap longer than 400 ms.

| Combined faults, Predictive | One detection | Two detections |
|---|---:|---:|
| Mean trial RMSE | 40.28 mm | 40.49 mm |
| Worst trial RMSE | 61.34 mm | 48.32 mm |

Confirmation reduced the worst observed error at a small average cost. This is a choice about recovery behavior. Two consistent false points can still fool the estimator.

## Reproduce and inspect

Run the [reproduction commands](README.md#reproduce) inside the driftbench folder. Use [scores.csv](scores.csv) to inspect paired trials. Open the downloaded index.html offline and pause Combined at 5.50 s. Advance past 6.10 s to inspect reacquisition. The live display is one seed, while the bars average all seeds.

These simulations vary the noise on one trajectory. They do not model torque, collision geometry, calibration error or physical actuation delay. A useful follow-up would test held-out trajectories and timestamped robot logs with independent labels.

[23-page implementation guide](guide.pdf) · [Source](bench.py) · [Tests](test_bench.py)
