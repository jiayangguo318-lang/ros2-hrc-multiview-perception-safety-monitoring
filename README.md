# AI-Enabled Occlusion-Aware Multi-View 3D Spatial Perception and Safety Monitoring for Human–Robot Collaboration

**Author:** Jiayang Guo  
**Project Type:** Independent Robotics Engineering Research Project  
**Research Areas:** Robotics | Mechanical Engineering | Human–Robot Collaboration | 3D Perception | Robot Safety Monitoring

**Development Environment:** Ubuntu 22.04 · ROS 2 Humble · Gazebo Classic · RViz · Python

---

## 1. Project Overview

This project investigates occlusion-aware, multi-view 3D human perception and geometry-aware safety monitoring for human–robot collaboration (HRC).

A simulation-based HRC workcell was developed around a custom 6-DOF robotic manipulator. The sensing system combines:

- A fixed RGB-D camera for global workspace observation.
- An Eye-in-Hand RGB-D camera mounted on the robot's Link5 for viewpoint-dependent local observation.

The perception pipeline integrates pretrained YOLO11n-Seg human segmentation, RGB-D processing, camera-coordinate back-projection, and TF2 transformations to obtain visible-body 3D observations in a common world coordinate frame.

Three multi-view strategies were implemented and experimentally compared:

- Method A: Fixed-camera-only perception.
- Method B: Naive dual-camera point-cloud fusion.
- Method C: Quality-aware, voxel-level weighted fusion.

The resulting human point-cloud observations are passed to a geometry-aware safety-monitoring pipeline. This pipeline uses seven robot-link meshes to identify robot-associated point clusters, estimates the minimum distance from the remaining visible human point cloud to the robot geometry, and publishes four safety-supervision states.

The project focuses on practical integration and experimental evaluation of perception and spatial monitoring within a ROS 2 robotic system. It does not claim industrial safety certification or closed-loop emergency stopping.

## 2. Research Motivation and Questions

In a shared human–robot workspace, a single camera may provide incomplete observations because of occlusion, limited field of view, and changes in the relative positions of the human and robot.

A fixed camera provides a relatively stable global view, while an Eye-in-Hand camera changes its viewpoint with robot motion and can observe local regions that may be unavailable to the fixed camera.

However, combining two views introduces additional challenges:

- Different observation rates and message ages.
- Intermittent visibility and invalid depth measurements.
- Different visible human regions.
- Cross-camera synchronization constraints.
- The need to distinguish robot geometry from human observations.

The project investigates three questions:

**RQ1 — Multi-view perception:**  
How can fixed and Eye-in-Hand RGB-D observations be integrated to represent visible human regions in a common 3D world coordinate frame?

**RQ2 — Quality-aware fusion:**  
How does quality-aware multi-view fusion behave relative to fixed-camera-only perception and naive dual-camera fusion in terms of output throughput, observation quality, and message age?

**RQ3 — Geometry-aware safety monitoring:**  
Can robot-link geometry be used to filter robot-associated points, estimate human-to-robot minimum distance, and provide interpretable safety-supervision states?

## 3. System Architecture

The system is organized into five implementation stages.

```mermaid
flowchart TD
    A["Gazebo HRC Workcell<br/>6-DOF Robot + Human Actor"] 
    B["Fixed RGB-D Camera"]
    C["Link5 Eye-in-Hand RGB-D Camera"]
    D["YOLO11n-Seg<br/>Human Detection and Segmentation"]
    E["RGB-D Localization<br/>Mask + Depth + CameraInfo"]
    F["TF2<br/>Camera to World"]
    G["Stage 4<br/>A / B / C Multi-view Comparison"]
    H["Stage 5 Cloud Selector"]
    I["Robot Geometry Self-filter<br/>7 Robot Meshes"]
    J["Minimum Distance Estimation"]
    K["Safety Supervisor<br/>Four States"]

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

### Camera roles

| Sensor | Role | Main limitation |
|---|---|---|
| Fixed RGB-D | Global workspace observation and single-view baseline | Occlusion and limited viewing angle |
| Wrist RGB-D | Local observation with a changing viewpoint | Intermittent visibility and reduced valid-frame availability |

Both cameras use the Gazebo simulation environment and publish their own RGB-D data.

The Eye-in-Hand camera is mounted on Link5 and changes its viewpoint as the manipulator moves.

### Important distinction

The Stage 3 camera selector and Stage 4 multi-view fusion are different mechanisms.

Stage 3 implements freshness-based source selection and fallback. Stage 4 implements the actual A/B/C multi-view fusion comparison.

## 4. Technical Contributions

The main engineering contributions are:

1. **Integrated HRC simulation workcell:** A custom 6-DOF manipulator, worktable, dynamic human Actor, and two RGB-D sensing viewpoints.

2. **Dual-view AI perception:** Independent fixed-camera and wrist-camera YOLO11n-Seg pipelines.

3. **3D visible-body localization:** Association of segmentation masks with depth and camera intrinsics, followed by camera-to-world TF2 transformation.

4. **Experimental comparison of multi-view methods:** Three configurations evaluated using three 15-second trials each.

5. **Quality-aware fusion:** Observation-quality scoring and 0.03 m voxel-level weighted fusion.

6. **Robot geometry-based self-filtering:** Seven robot meshes, DBSCAN clustering, cKDTree neighborhood queries, and Trimesh proximity queries.

7. **Safety supervision:** Minimum-distance estimation and four-state monitoring with invalid-data handling.

## 5. Implementation: Stage 1–5

### Stage 1 — HRC Simulation Workcell

- Custom 6-DOF robotic arm with a two-finger gripper.
- Gazebo Classic simulation environment.
- Worktable and dynamic human Actor.
- Fixed RGB-D camera.
- Link5-mounted Eye-in-Hand RGB-D camera.
- URDF, STL, sensor frames, and robot-state integration.

### Stage 2 — AI Human Detection and Segmentation

- Pretrained YOLO11n-Seg model.
- Independent fixed-camera and wrist-camera perception nodes.
- Human class filtering (`classes=[0]`).
- Human segmentation masks and visualization outputs.
- CPU-based inference in the VMware environment.

The model was not trained from scratch. The work focuses on integrating pretrained segmentation into a ROS 2 RGB-D perception pipeline.

### Stage 3 — RGB-D 3D Human Localization

The localization pipeline combines:

- YOLO human segmentation masks.
- Depth images.
- CameraInfo and camera intrinsics.
- Approximate time synchronization.
- Pinhole-camera back-projection.
- TF2 camera-to-world transformations.

For a pixel `(u, v)` with depth `Z`:

\[
X = \frac{(u-c_x)Z}{f_x}
\]

\[
Y = \frac{(v-c_y)Z}{f_y}
\]

The resulting visible-body points are summarized using coordinate-wise medians.

The output represents the visible region of the human segmentation mask. It is not a complete human skeleton or full-body surface reconstruction.

A freshness-based source-selection test was also implemented, prioritizing wrist observations and falling back to fixed-camera observations when necessary.

### Stage 4 — Multi-view Fusion and A/B/C Experiments

Three methods were implemented and evaluated.

| Method | Description |
|---|---|
| A — Fixed only | Uses the fixed RGB-D camera as a single-view baseline |
| B — Naive fusion | Combines fixed and wrist visible-body point clouds without quality-based weighting |
| C — Quality-aware fusion | Computes observation-quality scores and performs weighted 0.03 m voxel-level fusion |

All three methods completed three formal 15-second trials.

#### Candidate C quality model

The implemented quality score is:

\[
Q_i =
\left(
c_i \cdot v_i \cdot d_i \cdot t_i
\right)^{1/4}
\]

where:

- \(c_i\): detection confidence.
- \(v_i\): coverage score.
- \(d_i\): valid-depth ratio.
- \(t_i\): pair-time score.

The coverage score is:

\[
v_i = \frac{coverage_i}{coverage_i+0.02}
\]

The pair-time score is:

\[
t_i = \exp\left(-\frac{\Delta t_{pair}}{0.10}\right)
\]

The normalized camera weights are:

\[
W_i = \frac{Q_i}{Q_{fixed}+Q_{wrist}}
\]

The implementation applies validity requirements including at least one detection and at least 50 valid depth points.

Depth MAD is recorded as a diagnostic metric but is not included in the current fusion-weight formula.

#### A/B/C experimental results


| Metric | Method A | Method B | Method C |
|---|---:|---:|---:|
| Fixed World Cloud | 3.684 Hz | 2.288 Hz | 2.866 Hz |
| Wrist World Cloud | — | 1.266 Hz | 1.422 Hz |
| Raw Fused World Cloud | — | 0.755 Hz | 0.889 Hz |

Values are means across three trials. A is a fixed-only baseline, whereas B and C use dual-camera processing.

For the raw fused cloud:

| Metric | Method B | Method C |
|---|---:|---:|
| Mean output rate | 0.755 Hz | 0.889 Hz |
| Mean P50 message age | 463.5 ms | 523.7 ms |
| Mean P95 message age | 536.1 ms | 602.4 ms |

Candidate C increased raw fusion throughput by approximately 17.7% relative to B, while its P95 message age also increased by approximately 12.4%.

This demonstrates a throughput–latency trade-off rather than an across-the-board performance improvement.

#### Candidate C: Fixed versus Wrist observation quality

| Metric | Fixed | Wrist |
|---|---:|---:|
| Valid-frame ratio | 82.7% | 41.0% |
| Median confidence | 0.4018 | 0.5484 |
| Median coverage | 3.54% | 23.59% |
| Valid-depth ratio | 89.69% | 97.60% |
| Depth MAD | 0.1974 m | 0.0364 m |
| Median valid points | 2,441 | 17,651 |

The fixed camera provides more continuous valid observations. When wrist observations are available, they provide larger human-mask coverage, higher valid-depth ratios, and more valid points.

This supports the complementary-viewpoint motivation while highlighting the intermittent availability of wrist observations.

#### Stage 4 quantitative figures

**Primary output throughput**

![Stage 4 primary output rate](figures/stage4/stage4_primary_output_rate.png)

**Raw fusion message age**

![Stage 4 fusion latency](figures/stage4/stage4_raw_fusion_latency.png)

**Candidate C camera-quality analysis**

| Valid-frame ratio | Human coverage |
|---|---|
| ![Valid frame ratio](figures/stage4/stage4_candidate_c_valid_frame_ratio.png) | ![Human coverage](figures/stage4/stage4_candidate_c_coverage.png) |

| Valid-depth ratio | Detection confidence |
|---|---|
| ![Valid depth ratio](figures/stage4/stage4_candidate_c_depth_valid_ratio.png) | ![Detection confidence](figures/stage4/stage4_candidate_c_confidence.png) |

#### Stage 4 experimental comparability

The three configurations do not have identical computational loads.

- A processes one camera.
- B and C process two cameras using shared inference batching.
- The wrist synchronization queue was 5 for B and 30 for C.
- The fixed-camera queue was 30 for both B and C.

Consequently, the B-to-C differences cannot be attributed exclusively to the fusion algorithm.

The results describe the measured system configurations rather than a fully isolated algorithm-only benchmark.

### Stage 5 — Geometry-aware HRC Safety Monitoring

Stage 5 connects the selected human point cloud to robot geometry and safety supervision.

#### Processing pipeline

1. Cloud Selector selects an available human point-cloud source.
2. Robot Self Filter receives human point clouds and Gazebo LinkStates.
3. Seven robot-link meshes are updated in the world frame.
4. DBSCAN clustering and cKDTree neighborhood queries support robot-associated point-cluster identification.
5. Trimesh ProximityQuery performs mesh-distance evaluation in 512-point chunks.
6. The filter publishes the remaining cloud and minimum distance.
7. Safety Supervisor evaluates distance validity and safety thresholds.

#### Robot geometry filtering

| Component | Configuration |
|---|---|
| Robot meshes | 7 |
| DBSCAN epsilon | 0.12 m |
| DBSCAN minimum samples | 10 |
| Self-distance threshold | 0.020 m |
| Self-ratio parameter | 0.90 |
| Minimum associated links | 3 |
| Mesh query chunk | 512 points |
| Cloud/LinkStates tolerance | 150 ms |

The minimum distance is calculated between the remaining visible human point cloud and robot mesh geometry.

It does not represent the exact distance between the complete human body surface and the robot.

#### Additional chunked diagnostic run

An additional self-filter diagnostic log contained 845 parsed frames.

| Metric | Result |
|---|---:|
| Total input points | 6,931,970 |
| Removed points | 317,461 |
| Retained points | 6,614,509 |
| Point-weighted removal ratio | 4.58% |
| Frames with removals | 411 |
| Frames without removals | 434 |
| Accounting mismatches | 0 |

These statistics come from the separate 845-frame chunked diagnostic log. They must not be combined with the separate 30-frame observation window or the Ground Truth reference experiment.

**Point-cloud filtering statistics**

![Stage 5 self-filter statistics](figures/stage5/stage5_self_filter_statistics.png)

**Representative filtering frames**

![Stage 5 filtering examples](figures/stage5/stage5_filter_frame_examples.png)

#### Minimum distance and safety supervision

The Safety Supervisor uses the following thresholds:

| State | Condition |
|---|---|
| NORMAL | Distance above 0.30 m |
| WARNING | Distance at or below 0.30 m and above 0.15 m |
| STOP | Distance at or below 0.15 m |
| SENSOR_INVALID | Invalid distance or no valid update for more than 3.0 s |

Four states were verified:

- NORMAL
- WARNING
- STOP
- SENSOR_INVALID

An independent state test completed 5/5 test cases successfully.

A separate diagnostic log recorded:

| State | Logged messages |
|---|---:|
| NORMAL | 743 |
| WARNING | 2 |
| STOP | 648 |
| SENSOR_INVALID | 958 |

The SENSOR_INVALID records included 915 NaN-related and 43 timeout-related messages.

These are log-message counts, not unique state transitions or percentages of operating time.

**Safety-state message counts**

![Stage 5 safety states](figures/stage5/stage5_safety_state_messages.png)

**Observed distance ranges**

![Stage 5 safety distance ranges](figures/stage5/stage5_safety_distance_ranges.png)

#### Ground Truth reference experiment

A 120-second reference experiment was performed using:

- 31 human skeleton links.
- 7 robot meshes.
- 19 valid reference samples.
- 15 valid perception pairs.
- 14 of 15 paired samples with reception-time differences no greater than 0.1 seconds.
- Maximum recorded pairing difference: 0.5 seconds.

The reference distance was calculated using human skeleton links and robot meshes. The perception distance was calculated using the remaining visible human point cloud and robot meshes.

These two measurements have different geometric definitions and sampling characteristics.

Therefore, MAE and RMSE are not reported as localization or distance accuracy metrics.

The experiment validates the reference-data and temporal-pairing workflow, not a calibrated human-to-robot distance accuracy claim.

## 6. Simulation Environment

| Component | Environment |
|---|---|
| Operating system | Ubuntu 22.04 |
| Middleware | ROS 2 Humble |
| Simulation | Gazebo Classic |
| Visualization | RViz |
| Robot model | Custom 6-DOF manipulator |
| Control integration | ros2_control |
| Perception | YOLO11n-Seg |
| RGB-D processing | Python / OpenCV |
| Coordinate transformations | TF2 |
| Geometry processing | Trimesh / cKDTree / DBSCAN |

The project was developed and evaluated in a VMware-based Ubuntu environment using CPU inference.

## 7. Installation and Dependencies

### ROS 2 workspace

The development workspace is:

```text
arm_ws/
```

The primary package is:

```text
src/arm_package/
```

The project uses ROS 2 Humble, Gazebo Classic, RViz, and the corresponding ROS 2 control and sensor packages.

### Python environment

The recorded development environment includes:

| Package | Observed version |
|---|---|
| NumPy | 1.26.4 |
| OpenCV | 4.11.0.86 |
| PyTorch | 2.10.0+cpu |
| Ultralytics | 8.4.220 |
| SciPy | 1.8.0 |
| Trimesh | 5.2.2 |

These versions describe the development environment and are not a guarantee of compatibility across all systems.

ROS-dependent Python packages such as `rclpy` and `cv_bridge` must be available in the ROS 2 environment.

### YOLO model weights

The project uses pretrained `yolo11n-seg.pt` weights.

The model weights are external dependencies and are not included
in this repository.

Before launching any YOLO segmentation node, configure the
model path through the `YOLO_MODEL_PATH` environment variable:

```bash
export YOLO_MODEL_PATH="/absolute/path/to/yolo11n-seg.pt"
```

Replace the example path with the actual location of your model.
Set this variable in each terminal used to launch a YOLO node.

No modification of the YOLO source files is required.

## 8. How to Run

### 8.1 Build the ROS 2 workspace

```bash
source /opt/ros/humble/setup.bash

cd ~/Desktop/arm_ws

colcon build --symlink-install

source install/setup.sh
```

### 8.2 Launch the HRC simulation workcell

```bash
source /opt/ros/humble/setup.bash

cd ~/Desktop/arm_ws
source install/setup.sh

ros2 launch arm_package gazebo_workcell.launch.py
```

This launch file loads:

- `hrc_workcell.world`
- `6dof_general_arm_camera.urdf`
- Robot State Publisher
- Gazebo Classic
- Robot spawning and controller startup

The workcell launch is separate from the perception and safety-monitoring nodes.

The launch file also configures `GAZEBO_MODEL_PATH`
automatically using the installed package location.
No machine-specific model-path export is required.


### 8.3 Perception and fusion nodes

The perception pipeline uses the following scripts:

| Stage | Script |
|---|---|
| Fixed-camera segmentation | `yolo_person_seg_node.py` |
| Wrist-camera segmentation | `yolo_wrist_person_seg_node.py` |
| Shared dual-camera segmentation | `yolo_dual_camera_seg_node.py` |
| Fixed RGB-D localization | `rgbd_human_3d_stage4_fixed.py` |
| Wrist RGB-D localization | `rgbd_human_3d_stage4_wrist.py` |
| Multi-view fusion | `stage4_abc_fusion.py` |

These nodes are managed separately from the workcell launch.

The experimental A/B/C configuration and the ROS parameters used for each trial are documented in the experiment records. Do not assume that launching Gazebo alone starts the complete perception pipeline.

### 8.4 Stage 5 safety-monitoring nodes

| Component | Script |
|---|---|
| Cloud Selector | `stage5_cloud_selector.py` |
| Robot Self Filter | `stage5_robot_self_filter.py` |
| Safety Supervisor | `stage5_safety_supervisor.py` |

The intended data flow is:

```text
Stage 4 human point cloud
        |
        v
Cloud Selector
        |
        v
Robot Self Filter
        |
        +---- Filtered PointCloud2
        |
        +---- Minimum Distance
                    |
                    v
             Safety Supervisor
                    |
                    v
             Safety State
```

The current project uses separately launched ROS 2 nodes rather than a single unified Stage 1–5 launch command.

## 9. Repository Structure

```text
arm_ws/
├── README.md
├── docs/
│   └── project1.md
│
├── src/
│   ├── arm_package/
│   │   ├── config/
│   │   ├── launch/
│   │   ├── meshes/
│   │   ├── models/
│   │   ├── scripts/
│   │   ├── urdf/
│   │   └── worlds/
│   │
│   └── arm_moveit_config/
│
├── stage4_experiments/
│   └── final_results/
│       ├── A_fixed_camera_416_20261207_165253/
│       ├── B_naive_fusion_416_20261207_162553/
│       └── C_quality_aware_fusion_416_20261207_192558/
│
├── stage5_experiments/
│   ├── ground_truth_reference/
│   └── diagnostics/
│
├── figures/
│   ├── stage4/
│   └── stage5/
│
└── tools/
    ├── plot_stage4_results.py
    └── plot_stage5_results.py
```

## 10. Limitations

The following limitations are important when interpreting the results.

**Perception and localization**

- The system produces visible-body observations rather than complete human-body reconstruction.
- Systematic segmentation Precision, Recall, F1, and IoU benchmarking was not completed.
- No calibrated same-geometry ground truth is available for reporting 3D localization MAE/RMSE.

**Multi-view fusion**

- Fixed and wrist cameras have different observation rates and valid-frame availability.
- The A/B/C configurations have different computational loads.
- The B and C wrist synchronization queues differ.
- Candidate C improved measured raw fusion throughput relative to B, but its message age was also higher.

**Safety monitoring**

- Minimum distance is based on visible human points and robot meshes, not a complete human surface model.
- Ground Truth skeleton-link distances and perception point-cloud distances are not directly equivalent.
- The current safety supervisor publishes a monitoring state; it is not connected to a verified robot emergency-stop mechanism.
- No closed-loop robot stopping or speed reduction has been implemented.
- The system has not been certified for industrial safety applications.

**Computational performance**

- The VMware environment exhibits point-cloud interruptions, message timeouts, and visualization lag.
- The current implementation does not establish stable real-time safety-monitoring performance.
- Existing measurements do not isolate VMware as the sole cause of the performance limitations.

## 11. Future Work

Potential future research directions include:

1. Establishing a consistent geometric reference for calibrated human-to-robot distance evaluation.
2. Evaluating perception and fusion under systematically controlled occlusion and motion conditions.
3. Improving wrist-camera observation continuity and multi-view synchronization.
4. Optimizing mesh proximity queries and point-cloud processing throughput.
5. Investigating uncertainty-aware fusion and more robust observation-quality estimation.
6. Integrating safety supervision with a properly designed robot controller and validated stopping mechanism.
7. Extending the simulation-based pipeline to physical robot experiments.

## 12. Related Project

This repository also contains the earlier independent project:

**ROS2-Based 6-DOF Robotic Arm Simulation with MoveIt2 Pick-and-Place Task**

It focuses on robot modeling, ROS 2 integration, MoveIt2 motion planning, trajectory execution, simulated pick-and-place, and basic collision-aware planning.

The original project description and demonstration link are preserved in:

[Project 1 — Original README](docs/project1.md)

Project 1 provides the robotic-system foundation for the subsequent HRC perception and safety-monitoring work.

## 13. Research Scope

This is an independent, simulation-based robotics engineering research project.

Its main contribution is the integration and experimental investigation of AI-based human perception, multi-view RGB-D spatial observation, robot geometry processing, and safety-state supervision within a ROS 2 HRC workcell.

The results demonstrate implemented engineering capabilities and identify measurable system limitations. They should not be interpreted as proof of industrial safety certification, complete human reconstruction, or calibrated real-world collision prediction.

---

**Author:** Jiayang Guo  
**B.Eng. in Agricultural Mechanization and Automation, Jiangsu University**

Research interests: Robotic Manipulation, Mechatronics, Robot Perception, Motion Planning, Controls, and Human–Robot Collaboration.
