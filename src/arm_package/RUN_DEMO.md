# Quick Start: HRC Simulation Workcell

## 1. Environment

The project was developed with:

- Ubuntu 22.04
- ROS 2 Humble
- Gazebo Classic
- RViz
- ROS 2 Control
- MoveIt 2

## 2. Build the workspace

```bash
source /opt/ros/humble/setup.bash

cd /path/to/arm_ws

colcon build --symlink-install

source install/setup.sh
```

Replace `/path/to/arm_ws` with the actual workspace location.

## 3. Configure YOLO weights

This step is required only when running YOLO-based perception.

```bash
export YOLO_MODEL_PATH="/absolute/path/to/yolo11n-seg.pt"
```

Use the actual location of your downloaded model weights.
Set the variable in every terminal that launches a YOLO node.

## 4. Start the Gazebo workcell

```bash
source /opt/ros/humble/setup.bash

cd /path/to/arm_ws

source install/setup.sh

ros2 launch arm_package gazebo_workcell.launch.py
```

The workcell launch starts:

- Gazebo Classic and the HRC simulation world
- The 6-DOF robot
- Robot State Publisher
- Robot spawning
- Joint State Broadcaster
- Arm trajectory controller

The launch file configures `GAZEBO_MODEL_PATH` automatically.

## 5. Start perception and safety monitoring

The perception, multi-view fusion, and Stage 5 safety-monitoring
nodes are launched separately.

Refer to the main README, Sections 8.3 and 8.4, and the
corresponding experiment records for node configurations.

Launching the Gazebo workcell alone does not start the
complete Stage 1-5 perception pipeline.

There is currently no unified Stage 1-5 launch command.
