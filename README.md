# Social Navigation for the DEEP Robotics Lite 3

Human-aware navigation for the **Jueying Lite 3** quadruped on **ROS 1 Noetic** and `move_base`. The robot detects people with its RealSense camera, adds asymmetric proxemic costs to the costmap, and adjusts its velocity commands to pass people more politely than a standard planner.

All perception and planning run onboard the **Jetson Orin NX**. The laptop is only used for RViz and rosbag recording.

## Demo

Scenarios used for the physical trials (robot and volunteer both moving).

### Head-on

The robot moves toward its goal while a volunteer walks straight toward it from the opposite direction.

| RViz | Camera |
| :---: | :---: |
| ![Head-on RViz](docs/media/rvis_a.gif) | ![Head-on Camera](docs/media/cam_a.gif) |

### Overtaking

The robot catches up to and passes a volunteer walking slowly in the same direction.

| RViz | Camera |
| :---: | :---: |
| ![Overtaking RViz](docs/media/rvis_b.gif) | ![Overtaking Camera](docs/media/cam_b.gif) |

### Crossing / Group

The robot encounters a volunteer crossing its path perpendicularly or two people standing close together in a group.

| RViz | Camera |
| :---: | :---: |
| ![Crossing group RViz](docs/media/rvis_c.gif) | ![Crossing group Camera](docs/media/cam_c.gif) |

### Multi-person Head-on

The robot moves toward its goal while two or more volunteers walk toward it from the opposite direction.

| RViz | Camera |
| :---: | :---: |
| ![Multi head-on RViz](docs/media/rvis_d.gif) | ![Multi head-on Camera](docs/media/cam_d.gif) |

## System Overview

```text
RealSense RGB-D ──► YOLOv8n (TensorRT FP16) + ByteTrack ──► 3D Kalman tracker ──► /social_nav/tracked_persons
                                                                                      │
LiDAR /scan ──► move_base (global + local costmap + AsymmetricSocialLayer) ◄──────────┤
                        │                                                             │
                   /cmd_vel_nav ──► SFM velocity modifier (optional) ◄────────────────┘
                                          │
                                  Safety filter ──► /cmd_vel
```

| Module | Description |
| :--- | :--- |
| Human tracking | YOLOv8n TensorRT FP16 (~94 FPS engine benchmark), ByteTrack, unaligned depth-to-color projection, constant-velocity Kalman filter. |
| `AsymmetricSocialLayer` | C++ `costmap_2d` plugin. Lethal intimate zone (r ≤ 0.45 m), Gaussian personal zone stretched along the person's motion, passing-side bias, group space between nearby standing people. Soft cost is capped below the inscribed value so the 3 m wide test corridor never deadlocks. |
| SFM modifier | Social Force Model applied to `/cmd_vel_nav`. Toggle with `enable_sfm`. |
| Safety filter | Velocity clamp (0.35 / 0.20 m/s, 0.50 rad/s), acceleration limit, 0.3 s command watchdog, sensor health check, hard brake when a person is inside the intimate zone. |

## Comparison with Default Nav2 / `move_base`

The Lite 3 runs ROS 1 Noetic (`move_base`), which is the direct functional equivalent of default ROS 2 Nav2: both rely on 2D LiDAR costmaps, symmetric obstacle inflation, a Dijkstra/A* global planner, and a local trajectory optimizer. In the experiment below, **Mode A** represents this default baseline.

| Aspect | Default Nav2 / `move_base` (Mode A) | This System (Mode B & C) |
| :--- | :--- | :--- |
| Perception | Treats people as anonymous LiDAR points | YOLOv8n (TensorRT) + ByteTrack + 3D Kalman tracking with velocity and stationary state |
| Costmap | Symmetric circular inflation around obstacles | `AsymmetricSocialLayer` (C++): lethal intimate zone (≤ 0.45 m), velocity-stretched 2D Gaussian personal zone, passing-side bias, and group interaction space |
| Local velocity | Follows shortest feasible plan only | Mode C adds a Social Force Model modifier with FOV weighting, time-to-collision boost, and tangential passing force |
| Safety layer | Generic collision stop only | Dedicated velocity clamp, slew-rate limiter, 0.3 s command watchdog, sensor health check, and intimate-zone hard brake |

## Experiment

36 trials on the real robot (4 scenarios × 3 modes × 3 repetitions) in the open area of the lab (about 6.6 × 3.0 m). The lab was in normal use, so other people were present nearby.

| Mode | Setup |
| :--- | :--- |
| A | Baseline `move_base` (tracker runs passively for logging only) |
| B | Social costmap + safety filter |
| C | Social costmap + SFM + safety filter |

Metrics are computed from rosbags with [`scripts/social_metrics_evaluator.py`](scripts/social_metrics_evaluator.py). Raw data: [`docs/phase5_metrics.csv`](docs/phase5_metrics.csv).

## Results

Mean over 3 repetitions. d_min is the minimum robot–human distance and Personal is the percentage of samples closer than 1.2 m.

| Scenario | Mode | Reached | Time (s) | d_min (m) | Personal (%) | Freeze | Collision |
| :--- | :---: | :---: | ---: | ---: | ---: | :---: | :---: |
| Head-on | A | 3/3 | 21.1 | 0.51 | 15.9 | 0/3 | 1/3 |
| Head-on | B | 3/3 | 28.1 | 1.17 | 15.5 | 2/3 | 0/3 |
| Head-on | C | 3/3 | 20.2 | 0.83 | 7.2 | 0/3 | 0/3 |
| Multi Head-on | A | 3/3 | 23.6 | 0.50 | 39.7 | 0/3 | 0/3 |
| Multi Head-on | B | 2/3* | 27.3 | 0.81 | 32.2 | 0/3 | 0/3 |
| Multi Head-on | C | 3/3 | 28.3 | 1.26 | 23.1 | 0/3 | 0/3 |
| Overtaking | A | 3/3 | 21.0 | 0.89 | 6.6 | 1/3 | 0/3 |
| Overtaking | B | 3/3 | 21.2 | 1.34 | 0.2 | 0/3 | 0/3 |
| Overtaking | C | 1/3* | 28.4 | 0.88 | 17.8 | 0/3 | 0/3 |
| Crossing / Group | A | 3/3 | 26.8 | 0.61 | 19.2 | 1/3 | 0/3 |
| Crossing / Group | B | 3/3 | 22.1 | 1.13 | 8.3 | 1/3 | 0/3 |
| Crossing / Group | C | 3/3 | 28.8 | 1.14 | 8.7 | 0/3 | 0/3 |

\* Unfinished runs (one Multi Head-on Mode B and two Overtaking Mode C trials) were still moving when the 40 s recording ended, so they are counted as not reached.

Collision means d_min < 0.35 m. Freeze means the robot stayed nearly still for at least 4 s while far from the goal.

### Example trajectories

Left panel: robot path and the closest human position. Right panel: robot–human distance over time (dashed lines at 0.45 m and 1.20 m).

| Head-on, Mode A (d_min 0.29 m) | Head-on, Mode C (d_min 0.95 m) |
| :---: | :---: |
| ![Head-on Mode A](docs/phase5_plots/trial_head_on_mode_a_03.png) | ![Head-on Mode C](docs/phase5_plots/trial_head_on_mode_c_03.png) |

| Multi Head-on, Mode A (d_min 0.45 m) | Multi Head-on, Mode C (d_min 1.53 m) |
| :---: | :---: |
| ![Multi Head-on Mode A](docs/phase5_plots/trial_head_on_multi_mode_a_01.png) | ![Multi Head-on Mode C](docs/phase5_plots/trial_head_on_multi_mode_c_01.png) |

### Findings

- **Safety:** The baseline came within 0.29 m of a person in one head-on run. No collision flag occurred with the social costmap (Modes B and C) across 24 trials.
- **Multi-person passing:** In `head_on_multi`, Mode A passed at an average d_min of 0.50 m with 39.7% personal-zone intrusion. Mode C kept 1.26 m (2.5× wider) and cut intrusion to 23.1% while reaching the goal in 3/3 trials.
- **Crossing / group:** d_min roughly doubled (0.61 m → 1.13 m / 1.14 m) with the social costmap.
- **Deadlock avoidance:** Mode C had no freezes in any of the 12 trials. Mode B froze in 3 of 12 and Mode A in 2 of 12.
- **Trade-off:** Social modes produce higher linear jerk (RMS about 5.2–11.3 vs 1.0–5.6 for the baseline) because of the 1.5 Hz global replanning and SFM corrections.

### Limitations

- Only 3 repetitions per condition, so the standard deviations are large and differences are indicative, not statistically conclusive.
- The robot does not reliably pass on the left. The social cost is soft, so the planner sometimes picks the wider side when the lab is crowded. In Indonesian traffic convention, head-on should pass on the left and overtaking on the right. The current bias always favors the robot's left side.
- The RealSense is mounted low and tilted down, so only the legs are visible at close range and tracks are lost more easily below about 1 m. The LiDAR still covers obstacle avoidance in 360°.
- Mode A path ratios below 1.0 come from odometry drift relative to the map goal and should not be read as shorter paths.

## Future Work

- **Dynamic velocity-adaptive ellipse:** `AsymmetricSocialLayer` already stretches its forward Gaussian sigma with human speed (`personal_sigma + velocity_scale * speed`). A natural extension is a full dynamic ellipse that scales both axes with velocity and Kalman covariance (growing faster at high speed and shrinking cleanly when stationary or inside tight corridors).
- **Indonesian passing rule:** Penalize the human's own left side instead of the robot's right side so head-on passes on the left and overtaking passes on the right.
- **Smoother velocity commands:** Add low-pass filtering on SFM outputs to reduce linear jerk RMS during dynamic encounters.
- **Camera–LiDAR fusion & mounting:** Raise the RealSense mount angle and fuse camera tracks with LiDAR leg clustering so people remain tracked below 1 m and outside the camera FOV.
- **More trials & ROS 2 Nav2 port:** Collect larger sample sizes with longer recording windows (≥ 60 s) and port the costmap layer to a ROS 2 Nav2 `Costmap2D` plugin for direct benchmarking against native Nav2.

## Usage

### Build and deploy to the Jetson
```bash
./scripts/deploy_to_jetson.sh --build
```

### Run on the Jetson
```bash
source /opt/ros/noetic/setup.bash && source ~/social_nav_ws/devel/setup.bash

# Dry run: output goes to /cmd_vel_dryrun, legs do not move
roslaunch lite3_social_nav social_nav_overlay.launch run_perception:=true enable_motion:=false enable_sfm:=true

# Real motion (robot standing, Retroid: Smart Sensing -> Navigation, remote in hand)
roslaunch lite3_social_nav social_nav_overlay.launch run_perception:=true enable_motion:=true enable_sfm:=true
```
Use `baseline_nav.launch` for Mode A and `enable_sfm:=false` for Mode B.

### Visualize on the laptop
```bash
./docker/start_dev.sh --live
roslaunch lite3_social_nav laptop_viz.launch reconfigure:=true
```

### Record and evaluate trials
```bash
./scripts/record_trial_bag.sh head_on mode_c 01 40
python3 scripts/social_metrics_evaluator.py bags/trials --csv docs/phase5_metrics.csv --plot-dir docs/phase5_plots
```
Trial protocol: [`docs/phase5_trial_protocol.md`](docs/phase5_trial_protocol.md).

### Tests
```bash
catkin_make run_tests_lite3_social_nav && python3 -m pytest -v tests/
```

## Repository Layout

```text
docker/    ROS 1 Noetic container for the laptop
docs/      Robot audit, trial protocol, metrics, plots
maps/      2D lab map
scripts/   Deploy, bag recording, metrics evaluator
src/       ROS package lite3_social_nav (C++ plugin, Python nodes, config, launch)
tests/     Unit tests
```
