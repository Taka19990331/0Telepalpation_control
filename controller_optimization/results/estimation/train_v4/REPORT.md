# LuGre-RFOB v4 Q2 evaluation

10,000 trials; fixed parameters for all evaluations.
Training objective: mean per-experiment MSE (equal dataset weight).
v3 optimizer, bounds, estimator hash and warm start verified identical.

| Dataset | Role | v3 RMSE [Nm] | v4 RMSE [Nm] |
|---|---|---:|---:|
| backdrive_20261204_094420_477084 | train | 0.175688690 | 0.181031072 |
| backdrive_20261204_223526_013053 | train | 0.157249712 | 0.164049336 |
| backdrive_20261217_114918_153891 | train | 0.091731737 | 0.088620931 |
| backdrive_20261217_151533_307977 | train | 0.171870224 | 0.134254692 |
| backdrive_20261217_151656_957300 | train | 0.118817968 | 0.110543579 |
| backdrive_20261204_224136_371369 | validation | 0.149638802 | 0.151126364 |
| backdrive_20261217_161709_278347 | test | 0.107843986 | 0.098960256 |

Velocity is the actual fused, filtered, dead-zone velocity consumed by LuGre/RFOB.
Velocity traced from an in-memory instrumented kernel; torque verified bitwise equal to original.
Speed bins use common measured dq, never model-dependent bin membership.
Empty bins are null in CSV; their bar height is zero.
Existing evaluate_split version_comparison_q2.* uses legacy v2 labels for the current split;
use comparison/v3_v4_* for the explicitly identified v3/v4 comparison.
Teacher uses offline noncausal filtering; raw CRC and physical synchronization are not independently verified.
Protected existing files unchanged: 227.

Added files: dataset/splits/train_v4.json; six processed NPZ/metadata files;
processing/evaluate_v4_comparison.py; results/estimation/train_v4/**.
