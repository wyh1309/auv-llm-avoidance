# T11 Scan Convention and Frozen Avoidance Parameters

## Reproduction and evidence

The scan runs were launched sequentially with `world_name:=auv_underwater`,
`headless:=true`, and the existing lidar test obstacle. Forward obstacle centers
were placed at `x = 1.422, 1.922, 2.422 m`, `y = 0`; the side obstacle was at
`x = 0`, `y = 1.0 m`. The measurement tool captured 20 `/scan` frames per
placement. Raw CSVs and per-run launch logs are under
`logs/t11_scan_convention/` (ignored runtime evidence, not Git-tracked).

## Frame and origin

Before the frame correction, `/scan` reported
`auv/base_link/horizontal_lidar`. `tf2_echo odom auv/base_link/horizontal_lidar`
could not resolve that frame: this setup publishes `/odom` as a topic but has no
`odom -> base_link` TF. The robot TF tree did provide `base_link`; after adding
the sensor transform and dedicated scan bridge, `/scan` reports
`horizontal_lidar_sensor`, and `tf2_echo base_link horizontal_lidar_sensor`
measured translation `(0.220, 0.000, 0.130) m` and identity rotation, matching
the SDF sensor pose. The scan distance is therefore sensor-origin referenced,
not hull-surface or model-origin referenced.

For the three forward runs, the expected sensor-origin surface distances are
`x - 0.22 - 0.15 = 1.052, 1.552, 2.052 m`. The table reports the median of all
20 selected-beam readings (including no-return readings as `+inf`), so it is
the requested 20-frame statistic rather than a finite-only statistic. If
no-return readings are instead replaced by `range_max=10.0 m`, the medians are
`1.06221 / 1.56602 / 2.07098 m`, which do not match the table; the table uses
the `+inf` convention.

| Obstacle x (m) | Expected (m) | Index 180 median (m) | Finite / 20 |
|---:|---:|---:|---:|
| 1.422 | 1.052 | 1.064632 | 17 |
| 1.922 | 1.552 | 1.569043 | 17 |
| 2.422 | 2.052 | 2.073880 | 17 |

Least-squares fit `r_meas = a * r_exp + b` gives point estimates
`a = 1.00925` and `b = +0.00283 m`. Within each run, the beam readings drift
approximately 1.7 cm peak-to-peak; the tabulated median is taken near the run
midpoint. An endpoint estimate gives slope uncertainty
`sqrt(2) * 0.009 / 1.0 ~= 0.013`, so report `a = 1.009 +/- 0.013` and
`b = +0.003 +/- 0.009 m`. The three-point fit residual is below 0.0002 m; this
is only the residual of the fitted line, not measurement uncertainty.

The measured-minus-expected deviations grow with range (`+1.3 / +1.7 / +2.2
cm`), consistent with an approximately 0.9% proportional error rather than a
constant offset. The point estimates meet the acceptance limits
(`0.98 <= a <= 1.02`, `|b| <= 0.05 m`), but the upper slope margin is only
`1.02 - 1.009 = 0.011`, smaller than the estimated drift uncertainty; the
acceptance evidence is therefore limited. At `d_safe=1.3 m`, the slope point
estimate corresponds to about 1.2 cm, which does not change the frozen safety
distance.

### Side check and T8 residual

At `x=0, y=1.0 m`, the exact +90-degree beam (index 270) had no returns in all
20 frames. This is geometrically expected: the sensor is offset 0.22 m forward,
so the ray at exactly 90 degrees misses the radius-0.15 m cylinder. The nearest
illuminated beam at 103 degrees (index 283) had a 20-frame median of
`0.874684 m`; ray-cylinder geometry from the sensor origin predicts
`0.874234 m` at that angle. This agrees with sensor-origin measurement and is
far from the approximately 0.66 m hull-side-origin hypothesis. The distinction
matters: the exact 90-degree beam is a no-return, not a 0.85 m observation.

The T8 single sample `1.012664 m` differs from the nominal 1.052 m by
`-0.039336 m`, but the T8 finite index-180 readings changed from 1.066011 m to
1.012664 m over the capture, with fitted drift about `-0.0289 m/s` (`R^2=0.964`).
The T8 20-frame finite median is `1.047155 m`, only `-0.004845 m` from nominal.
Thus the 0.039 m endpoint residual is not a stable constant offset; it is a
time-varying single-frame residual. The old run did not record pose well enough
to identify its exact cause. The independent three-distance fit shows no
comparable fixed bias or scale error.

## Implementation and verification

`measure_horizontal_lidar.py` now accepts obstacle position, bearing, frame
count, and output-directory arguments while retaining the original T8 geometry
defaults (`x=1.422`, `y=0`, forward beam, 20 frames). Its default output is
`logs/t11_scan_convention/default`, not the tracked T8 directory. Before
launching Gazebo it refuses to run if the selected directory already contains
`summary.json`; `--force` explicitly allows overwrite. It writes frame IDs and
raw scan arrays. Each run checks that its own launch log contains the Gazebo
process start record.

The installed Fortress bridge did not apply per-bridge YAML `frame_id` override.
The launch now uses a dedicated `/scan` bridge with
`override_frame_id=horizontal_lidar_sensor`, and publishes the static transform
from `base_link` at `(0.22, 0, 0.13)`. A post-fix run confirmed the new frame ID
and preserved the measured front range (`1.064250 m` median over all 20 frames
for that run).

The frozen `src/auv_control/config/avoidance.yaml` values are `policy_id=1`,
`v_max=0.3 m/s`, `wz_max=0.3 rad/s`, `d_safe=1.3 m`, and
`scan_frame=horizontal_lidar_sensor`. The task-list entry records the measured
envelope basis for `v_max` and the weak-side turn-radius/clearance basis for
`d_safe`. No local avoider or `R(t)` implementation was added.

Build and smoke checks:

- `colcon build --symlink-install --packages-select auv_control auv_description`: passed.
- Python compilation of `measure_horizontal_lidar.py`: passed.
- Controller-disabled headless launch: Gazebo, bridges, and static TF started; `/scan` carried the corrected frame.
- Controller-enabled headless launch in isolated `ROS_DOMAIN_ID=42`: passed; `/cmd_wrench` was received with `force.z=47.6456 N`.
- Output guard check: without `--force`, an existing `summary.json` exited with code 2 and the usage message before launch; with `--force`, a 5-frame smoke completed and reported `frame_id=horizontal_lidar_sensor` (the short-window median was `+inf` because only 2 of 5 obstacle frames had a return).
- `tf2_echo base_link horizontal_lidar_sensor`: confirmed the configured transform. `tf2_echo odom ...` remains unavailable because no `odom` TF frame is published.
- `git diff --check`: passed.
