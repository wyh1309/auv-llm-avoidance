# LLM-Gated Obstacle Avoidance for an Autonomous Underwater Vehicle

Graduation project (2026–2027), Computer Science, Southern University of Science and Technology (SUSTech).

A ROS 2 + Ignition Gazebo Fortress simulation of an autonomous underwater vehicle (AUV): a real-time local avoidance policy runs on board, and a cloud-hosted LLM is consulted only when a hysteresis risk gate decides the local policy needs help.

**Status (2026-12-18):** 117 commits since 2026-10-14. Depth/attitude control, system identification and the L1 local avoidance policy are validated in simulation (T12 accepted). The gated cloud-LLM client (T19R) and the 510-run experiment matrix (T18) are next.

## Repository layout

| Path | Contents |
|---|---|
| `src/auv_control/` | ROS 2 C++ package — `depth_attitude_controller` (depth/attitude PID, 50 Hz), `thruster_allocator` (wrench → thruster allocation), `auv_local_avoider` (L1 avoidance + risk gate); configs, launch files, gtest suites, measurement and system-identification scripts |
| `src/auv_description/` | Robot description (xacro), meshes, Gazebo worlds and launch files |
| `reports/` | Engineering reports: frequency identification, roll decay, velocity response, manoeuvring, lidar scan convention, L1 recovery |
| `docs/` | Twelve weekly reports and design notes (mostly in Chinese) |
| `logs/` | Measurement logs and CSV files referenced by the reports |

## Control stack

1. **Depth & attitude control** — PID loops on depth, roll, pitch and yaw at 50 Hz; the resulting wrench is mapped to thrusters by `thruster_allocator`.
2. **L1 local avoidance** — artificial potential field with a closing-velocity (approach) term, 10 Hz, always on. Parameters are frozen in `src/auv_control/config/avoidance.yaml`.
3. **Hysteresis risk gate** — scores predicted clearance, closing speed and heading error; separate entry/exit thresholds (`R_lo` / `R_hi`) plus a dwell time (`tau_dwell`). Unit-tested with gtest.
4. **Cloud LLM arm (next)** — in cloud modes the vehicle sends a state summary (not a goal) to a SGLang + Qwen3-8B endpoint and receives a bounded advice. Design bounds: 2 s timeout, at most 4 requests in flight, latest reply only; `base_url` / `api_key` come from environment variables (never committed).

## Frozen design parameters (`avoidance.yaml`)

| Parameter | Value | Meaning |
|---|---|---|
| `v_max` / `wz_max` | 0.30 m/s / 0.30 rad/s | velocity and yaw-rate limits |
| `d_safe` | 1.30 m | safety distance |
| `k_r` / `d0` | 0.15 m²/s / 1.30 m | approach-term gain / range |
| `k_psi` / `wz_min_turn` | 0.5 s⁻¹ / 0.10 rad/s | bearing gain / minimum turn rate |
| `v_y_max` | 0.10 m/s | lateral avoidance speed |
| `R_lo` / `R_hi` | 0.36 / 0.47 | hysteresis gate thresholds |
| `tau_dwell` | 0.5 s | dwell time, both directions |
| `cloud_timeout_s` / `max_inflight` | 2.0 s / 4 | cloud-client bounds |
| `base_seed` | 20261225 | base seed for batch experiments |

## Build and run

Prerequisites: Ubuntu 22.04, ROS 2, Ignition Gazebo Fortress, Eigen3, yaml-cpp.

```bash
colcon build --symlink-install
source install/setup.bash

# unit tests
colcon test --packages-select auv_control

# single-obstacle L1 demo (world: auv_scene_obstacle, depth -8 m)
ros2 launch auv_control t12_single_obstacle_demo.launch.py
```

Launch arguments: `headless:=true` (no GUI), `goal_x`, `goal_y` (default goal `(4.5, 0.0)`).

## Development notes

- Commit history follows Conventional Commits and records the diagnosis, change and verification behind each step.
- The project is developed with AI coding assistants (Claude, Codex); co-authorship is recorded in the commit trailers.
- Weekly reports are the graduation-project deliverables and are kept in `docs/week*/`.
