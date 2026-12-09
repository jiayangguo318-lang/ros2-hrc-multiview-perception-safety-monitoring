# ROS2-Based 6-DOF Robotic Arm Simulation with MoveIt2 Pick-and-Place Task

**Author:** Jiayang Guo  
**Project Type:** Independent Robotics Simulation Project  
**Technical Stack:** SolidWorks | ROS2 Humble | Gazebo | RViz | ros2_control | MoveIt2 | Python  

---

## Project Overview

This project presents a ROS2 and MoveIt2-based robotic arm simulation system. A simplified 6-DOF robotic arm inspired by the UR5 structure was modeled in SolidWorks and integrated into ROS2 Humble using STL and URDF files.

The project demonstrates a complete simulation pipeline including robot model visualization, Gazebo integration, ros2_control configuration, MoveIt2 motion planning, joint trajectory execution, simulated pick-and-place task execution, and basic collision-aware motion planning.

The main task demo shows a simulated pick-and-place sequence using predefined joint-space waypoints. Object grasping and placement are represented through attachment and detachment in the MoveIt2 planning scene.

A separate collision-aware planning demo is also included, where obstacle objects are added to the MoveIt2 planning scene and MoveIt2 generates a planned trajectory under collision constraints.

---

## Demo Video
[Project Demo Video](https://youtu.be/eA_hCuFtNek?is=lyI7wkdxxXGco8AI)

---

## Key Features

- Modeled a simplified UR5-inspired 6-DOF robotic arm in SolidWorks.
- Integrated STL and URDF robot models into ROS2 Humble.
- Visualized the robotic arm in RViz and Gazebo.
- Configured `ros2_control`, `joint_state_broadcaster`, and a joint trajectory controller.
- Generated and configured a MoveIt2 package using MoveIt Setup Assistant.
- Implemented predefined joint-space waypoint-based motion sequences in Python.
- Developed a simulated pick-and-place task using MoveIt2 trajectory execution.
- Implemented object attachment and detachment through the MoveIt2 planning scene.
- Added collision objects to the MoveIt2 planning scene.
- Demonstrated basic collision-aware motion planning with MoveIt2.

---

## System Environment

- Ubuntu 22.04
- ROS2 Humble
- MoveIt2
- Gazebo
- RViz
- Python 3
- SolidWorks for robot modeling

---

## Project Structure

```text
arm_ws/
├── src/
│   ├── arm_package/
│   │   ├── meshes/
│   │   │   └── simple_gripper_tool.stl
│   │   ├── urdf/
│   │   │   ├── 6dof_general_arm_moveit.urdf
│   │   │   └── 6dof_general_arm_control.urdf
│   │   └── scripts/
│   │       ├── pick_sequence_with_object_final_v1.py
│   │       ├── pick_sequence_manual_final_v1.py
│   │       └── add_obstacle_scene_final_v1.py
│   │
│   └── arm_moveit_config/
│       ├── config/
│       │   └── moveit_controllers.yaml
│       └── launch/
│           └── demo.launch.py
```
---

## How to Run

### 1. Source the workspace

```bash
cd ~/Desktop/arm_ws
source /opt/ros/humble/setup.bash
source install/setup.sh
```

### 2. Launch MoveIt2 and RViz

```bash
ros2 launch arm_moveit_config demo.launch.py
```

### 3. Run the simulated pick-and-place demo

Open another terminal:

```bash
cd ~/Desktop/arm_ws
source /opt/ros/humble/setup.bash
source install/setup.sh
python3 src/arm_package/scripts/pick_sequence_with_object_final_v1.py
```

### 4. Run the collision-aware planning demo

First launch MoveIt2 and RViz:

```bash
cd ~/Desktop/arm_ws
source /opt/ros/humble/setup.bash
source install/setup.sh
ros2 launch arm_moveit_config demo.launch.py
```

Then open another terminal and add obstacles to the planning scene:

```bash
cd ~/Desktop/arm_ws
source /opt/ros/humble/setup.bash
source install/setup.sh
python3 src/arm_package/scripts/add_obstacle_scene_final_v1.py
```

After the obstacles appear in RViz, use the MoveIt2 MotionPlanning panel to set a target pose and execute collision-aware planning.

---

## Demo 1: Simulated Pick-and-Place

The pick-and-place demo is implemented using predefined joint-space waypoints. The robot follows a scripted sequence:

```text
home
→ pick_high
→ pick_low
→ attach object
→ lift_after_pick
→ transfer
→ place
→ detach object
→ retreat
→ return home
```

The cube is represented as a collision object in the MoveIt2 planning scene. During the simulated grasping process, the cube is removed from the world and attached to the gripper tool. During placement, it is detached and added back to the world.

This is a simulated task demonstration rather than a real physical grasping process.

---

## Demo 2: Collision-Aware Motion Planning

A separate obstacle planning demo is implemented by adding two box-shaped collision objects to the MoveIt2 planning scene.

MoveIt2 then plans a trajectory under collision constraints. The purpose of this demo is to show basic use of MoveIt2 planning scene objects and collision-aware trajectory planning.

This demo should be interpreted as basic collision-aware planning, not dynamic obstacle avoidance or perception-based autonomous avoidance.

---

## Important Notes and Limitations

- The robotic arm is a simplified UR5-inspired model, not an official UR5 model.
- The gripper is fixed and does not include actuated finger control.
- The pick-and-place task is simulated using planning scene object attachment and detachment.
- The project does not implement real physical grasping, force control, or contact-rich manipulation.
- The collision-aware planning demo uses manually added planning scene obstacles.
- The project does not implement vision-based, dynamic, or real-time obstacle avoidance.
- The current demos are intended for simulation, system integration, and motion planning demonstration.

---

## Future Work

Potential future improvements include:

- Adding an actuated gripper with independent gripper control.
- Improving end-effector grasp pose generation.
- Integrating perception-based object detection.
- Implementing Cartesian path planning for smoother task-space motion.
- Extending the simulation to Gazebo-based contact interaction.
- Testing the pipeline on a real robotic arm platform.

---

## Author

**Jiayang Guo**  

B.Eng. in Agricultural Mechanization and Automation, Jiangsu University  

Research interests: robotic mechanism design, robot modeling and control, robot prototyping, system integration, and intelligent manipulation.pulation.
