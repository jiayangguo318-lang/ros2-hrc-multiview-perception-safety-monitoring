
# Multi-View Human Perception and Safety Monitoring in ROS 2

Jiayang Guo | Independent Robotics Project

**[Watch the Project Demo on YouTube](https://youtu.be/kXib0_2lyPk)**

Ubuntu 22.04 · ROS 2 Humble · Gazebo Classic · RViz · Python

## 1. Overview

I developed this project to explore multi-view human perception and spatial safety monitoring in a simulated human–robot workspace.

The system consists of a custom 6-DOF robotic arm, a fixed RGB-D camera, and an Eye-in-Hand RGB-D camera mounted on Link5.

The main question was whether a moving camera could complement the fixed camera when human observations were incomplete due to occlusion or limited viewing angles.

I implemented three perception configurations:

- A: Fixed-camera-only perception.
- B: Naive dual-camera point-cloud fusion.
- C: Quality-aware dual-camera fusion.

I then extended the perception pipeline with robot geometry filtering, minimum-distance estimation, and safety-state supervision.

All experiments were conducted in simulation with CPU-based inference.

## 2. System Architecture

```mermaid
flowchart TD
    A["Gazebo Workcell: Robot + Human Actor"]
    B["Fixed RGB-D Camera"]
    C["Eye-in-Hand RGB-D Camera"]
    D["YOLO11n-Seg"]
    E["RGB-D to 3D Point Cloud"]
    F["TF2: Camera to World"]
    G["Multi-View Perception: A / B / C"]
    H["Cloud Selector"]
    I["Robot Geometry Self-Filter"]
    J["Minimum Distance Estimation"]
    K["Safety Supervisor"]

    A --> B
    A --> C
    B --> D
    C --> D
    D --> E
    E --> F
    F --> G
    G --> H
    H --> I
    I --> J
    J --> K
```

### Implementation stages

| Stage | Description |
|---|---|
| 1 | Gazebo workcell, robotic arm, human actor, and RGB-D cameras |
| 2 | YOLO-based human segmentation |
| 3 | RGB-D back-projection and world-frame localization |
| 4 | Comparison of three multi-view perception methods |
| 5 | Robot self-filtering, distance estimation, and safety supervision |

The fixed camera provides a relatively stable global view. The Eye-in-Hand camera offers a changing viewpoint as the robot moves, although valid observations are less continuous.

Stage 3 also includes freshness-based camera selection and fallback. The actual dual-camera fusion is implemented in Stage 4.

### 3D human perception

I used pretrained YOLO11n-Seg for human segmentation, with human-class filtering (`classes=[0]`).

Segmentation masks are combined with depth images and camera intrinsics using approximate time synchronization.

For a pixel $(u,v)$ with depth $Z$, the corresponding camera-frame coordinates are:

$$
X=\frac{(u-c_x)Z}{f_x}
$$

$$
Y=\frac{(v-c_y)Z}{f_y}
$$

TF2 transforms the resulting points into the world frame. Coordinate-wise medians are also calculated for visible-body localization.

The resulting point cloud represents the observed human surface within the segmentation mask. Occluded body regions are not reconstructed.

## 3. Multi-View Fusion Experiments

### Experimental setup

| Method | Description |
|---|---|
| A | Fixed-camera-only baseline |
| B | Naive combination of fixed and wrist point clouds |
| C | Quality-aware fusion with 0.03 m voxels |

Each method was evaluated in three 15-second trials.

### Quality-aware fusion

For Method C, I calculated an observation quality score using detection confidence, coverage, valid-depth ratio, and synchronization quality.

$$
Q_i=(c_i \cdot v_i \cdot d_i \cdot t_i)^{1/4}
$$

where:

- $c_i$: Detection confidence
- $v_i$: Human-mask coverage score
- $d_i$: Valid-depth ratio
- $t_i$: Pair-time score

The coverage and pair-time scores are defined as:

$$
v_i=\frac{coverage_i}{coverage_i+0.02}
$$

$$
t_i=\exp\left(-\frac{\Delta t_{pair}}{0.10}\right)
$$

Normalized camera weights:

$$
W_i=\frac{Q_i}{Q_{fixed}+Q_{wrist}}
$$

Valid observations require at least one detection and 50 valid depth points.

Depth MAD is recorded for diagnosis but is not used in the current weighting formula.

### Experimental results

| Output rate | Method A | Method B | Method C |
|---|---:|---:|---:|
| Fixed world cloud | 3.684 Hz | 2.288 Hz | 2.866 Hz |
| Wrist world cloud | — | 1.266 Hz | 1.422 Hz |
| Raw fused cloud | — | 0.755 Hz | 0.889 Hz |

Values are means across three trials.

![Stage 4 primary output rate](figures/stage4/stage4_primary_output_rate.png)

| Raw fusion metric | Method B | Method C |
|---|---:|---:|
| Mean output rate | 0.755 Hz | 0.889 Hz |
| P50 message age | 463.5 ms | 523.7 ms |
| P95 message age | 536.1 ms | 602.4 ms |

![Stage 4 fusion latency](figures/stage4/stage4_raw_fusion_latency.png)

Method C achieved approximately 17.7% higher raw fusion throughput than Method B. However, its P95 message age also increased by approximately 12.4%.

### Fixed vs. wrist observation quality

| Metric | Fixed | Wrist |
|---|---:|---:|
| Valid-frame ratio | 82.7% | 41.0% |
| Median confidence | 0.4018 | 0.5484 |
| Median human coverage | 3.54% | 23.59% |
| Valid-depth ratio | 89.69% | 97.60% |
| Depth MAD | 0.1974 m | 0.0364 m |
| Median valid points | 2,441 | 17,651 |

| Valid-frame ratio | Human coverage |
|---|---|
| ![Valid frame ratio](figures/stage4/stage4_candidate_c_valid_frame_ratio.png) | ![Human coverage](figures/stage4/stage4_candidate_c_coverage.png) |

| Valid-depth ratio | Detection confidence |
|---|---|
| ![Valid depth ratio](figures/stage4/stage4_candidate_c_depth_valid_ratio.png) | ![Detection confidence](figures/stage4/stage4_candidate_c_confidence.png) |

The wrist camera provided larger human-mask coverage and more valid depth points when the human was visible. The fixed camera maintained a more continuous observation stream.

I also found that dual-camera processing was computationally expensive in the current environment.

Methods B and C use shared inference batching. Their wrist synchronization queue sizes were 5 and 30, respectively, while both used a fixed-camera queue size of 30.

Because these configurations differ, the measured improvement in C cannot be attributed entirely to the fusion algorithm.

## 4. Robot Geometry and Safety Monitoring

### Robot self-filtering

Human segmentation occasionally produces points associated with nearby robot geometry.

To reduce this interference, I implemented a geometry-based self-filter using seven robot-link meshes transformed into the world frame using Gazebo LinkStates.

The filtering pipeline uses DBSCAN clustering, cKDTree neighborhood queries, and Trimesh proximity queries.

| Parameter | Value |
|---|---:|
| Robot meshes | 7 |
| DBSCAN epsilon | 0.12 m |
| DBSCAN minimum samples | 10 |
| Self-distance threshold | 0.020 m |
| Self-ratio threshold | 0.90 |
| Minimum associated links | 3 |
| Mesh query chunk size | 512 points |
| Cloud/LinkStates tolerance | 150 ms |

### Filtering results

A separate chunked diagnostic run recorded 845 frames.

| Metric | Result |
|---|---:|
| Input points | 6,931,970 |
| Removed points | 317,461 |
| Retained points | 6,614,509 |
| Point-weighted removal ratio | 4.58% |
| Frames with removals | 411 |
| Frames without removals | 434 |
| Accounting mismatches | 0 |

![Point-cloud filtering statistics](figures/stage5/stage5_self_filter_statistics.png)

![Representative filtering frames](figures/stage5/stage5_filter_frame_examples.png)

These statistics are from the 845-frame diagnostic run and are separate from the 30-frame observation window and reference-distance experiment.

### Minimum-distance estimation

The remaining visible human points are evaluated against the robot-link meshes to estimate the minimum human-to-robot distance.

The safety supervisor publishes one of four states.

| State | Condition |
|---|---|
| NORMAL | Distance > 0.30 m |
| WARNING | 0.15 m < Distance ≤ 0.30 m |
| STOP | Distance ≤ 0.15 m |
| SENSOR_INVALID | Invalid distance or no valid update for more than 3.0 s |

All four states were observed, and an independent state test passed 5 out of 5 test cases.

A separate diagnostic log contained the following messages:

| State | Message count |
|---|---:|
| NORMAL | 743 |
| WARNING | 2 |
| STOP | 648 |
| SENSOR_INVALID | 958 |

The invalid records included 915 NaN-related messages and 43 timeout-related messages.

These counts describe published messages rather than unique state transitions or operating-time percentages.

![Safety-state message counts](figures/stage5/stage5_safety_state_messages.png)

![Observed distance ranges](figures/stage5/stage5_safety_distance_ranges.png)

### Reference-distance experiment

I conducted a 120-second experiment to compare perception-based distance measurements with a simulation reference.

- Human skeleton links: 31
- Robot meshes: 7
- Valid reference samples: 19
- Valid perception pairs: 15
- Reception-time difference ≤ 0.1 s: 14 of 15 pairs
- Maximum pairing difference: 0.5 s

The reference uses human skeleton links, while the perception pipeline uses visible surface points. Since these distances have different geometric definitions, MAE and RMSE would not provide a meaningful accuracy evaluation in the current experiment.

This test was used to examine the reference-data collection and temporal-pairing workflow.

The current safety supervisor publishes monitoring states only. A closed-loop stopping mechanism and industrial safety validation remain outside the implemented scope.

## 5. Installation and Running the Simulation

### Development environment

| Component | Configuration |
|---|---|
| Operating system | Ubuntu 22.04 |
| Middleware | ROS 2 Humble |
| Simulation | Gazebo Classic |
| Visualization | RViz |
| Robot control | ros2_control |
| Perception | YOLO11n-Seg |
| Coordinate transformation | TF2 |
| Geometry processing | Trimesh, cKDTree, DBSCAN |

The project was developed in VMware using CPU inference.

### Python dependencies

Recorded package versions:

| Package | Version |
|---|---|
| NumPy | 1.26.4 |
| OpenCV | 4.11.0.86 |
| PyTorch | 2.10.0+cpu |
| Ultralytics | 8.4.220 |
| SciPy | 1.8.0 |
| Trimesh | 5.2.2 |

The ROS 2 environment also requires `rclpy`, `cv_bridge`, and the corresponding ROS 2 control and sensor packages.

### Build the workspace

```bash
source /opt/ros/humble/setup.bash

cd ~/Desktop/arm_ws

colcon build --symlink-install

source install/setup.sh
```

Adjust the workspace path to match your local installation.

### YOLO model weights

Download the pretrained `yolo11n-seg.pt` model separately and configure its path in each terminal used for YOLO inference.

```bash
export YOLO_MODEL_PATH="/absolute/path/to/yolo11n-seg.pt"
```

Model weights are not included in this repository.

### Launch the simulation

```bash
source /opt/ros/humble/setup.bash

cd ~/Desktop/arm_ws
source install/setup.sh

ros2 launch arm_package gazebo_workcell.launch.py
```

The launch file loads the Gazebo workcell, robot URDF, Robot State Publisher, robot spawning, and controllers.

It configures `GAZEBO_MODEL_PATH` automatically.

### Perception and fusion scripts

| Component | Script |
|---|---|
| Fixed-camera segmentation | `yolo_person_seg_node.py` |
| Wrist-camera segmentation | `yolo_wrist_person_seg_node.py` |
| Shared dual-camera inference | `yolo_dual_camera_seg_node.py` |
| Fixed RGB-D localization | `rgbd_human_3d_stage4_fixed.py` |
| Wrist RGB-D localization | `rgbd_human_3d_stage4_wrist.py` |
| Multi-view fusion | `stage4_abc_fusion.py` |

### Safety-monitoring scripts

| Component | Script |
|---|---|
| Cloud Selector | `stage5_cloud_selector.py` |
| Robot Self Filter | `stage5_robot_self_filter.py` |
| Safety Supervisor | `stage5_safety_supervisor.py` |

The perception, fusion, and safety nodes are launched separately from the Gazebo workcell. Trial configurations and experimental settings are available in the experiment records.

A unified launch file for the complete pipeline has not yet been implemented.

## 6. Repository Structure

```text
arm_ws/
├── README.md
├── docs/
│   └── project1.md
├── src/
│   ├── arm_package/
│   │   ├── config/
│   │   ├── launch/
│   │   ├── meshes/
│   │   ├── models/
│   │   ├── scripts/
│   │   ├── urdf/
│   │   └── worlds/
│   └── arm_moveit_config/
├── stage4_experiments/
│   └── final_results/
│       ├── A_fixed_camera_416_20261207_165253/
│       ├── B_naive_fusion_416_20261207_162553/
│       └── C_quality_aware_fusion_416_20261207_192558/
├── stage5_experiments/
│   ├── ground_truth_reference/
│   └── diagnostics/
├── figures/
│   ├── stage4/
│   └── stage5/
└── tools/
    ├── plot_stage4_results.py
    └── plot_stage5_results.py
```

Raw experimental records and plotting scripts are included for further examination.

## 7. Limitations and Future Work

There are several aspects of the current implementation that I would like to improve:

- Human perception is limited to visible body regions. Systematic segmentation precision, recall, F1, and IoU evaluations remain incomplete.
- Wrist-camera observations can become intermittent, resulting in inconsistent fusion output.
- The current CPU-based simulation experiences low throughput, message timeouts, and visualization lag. The impact of VMware has not been isolated.
- The reference and perception distance measurements need a consistent geometric definition before calibrated accuracy can be evaluated.
- Further experiments are needed to examine occlusion under controlled motion and viewing conditions.
- Mesh-distance queries and multi-view synchronization need optimization.
- Future work could include uncertainty-aware fusion, physical robot experiments, and validated robot-controller integration.

The main outcome of this project is a working simulation pipeline connecting human perception, multi-view fusion, robot geometry, and spatial safety monitoring, together with experimental observations of its current limitations.

### Related project

My earlier ROS 2 project focused on 6-DOF robotic arm modeling, MoveIt2 integration, motion planning, pick-and-place, and obstacle avoidance.

[Project 1 — ROS 2 Robotic Arm Simulation](docs/project1.md)

---

Jiayang Guo

B.Eng. in Agricultural Mechanization and Automation, Jiangsu University

Research interests: Robotics, Mechatronics, Robot Perception, Motion Planning, and Human–Robot Collaboration.

