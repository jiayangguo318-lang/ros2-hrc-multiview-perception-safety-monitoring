cmake_minimum_required(VERSION 3.8)
project(arm_package)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(urdf REQUIRED)
find_package(xacro REQUIRED)
find_package(robot_state_publisher REQUIRED)
find_package(rviz2 REQUIRED)

# Install canonical robot and simulation resources.
install(
  DIRECTORY meshes urdf launch config worlds textures
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
  PATTERN "*.bak*" EXCLUDE
  PATTERN "*backup*" EXCLUDE
  PATTERN "*before*" EXCLUDE
  PATTERN "*checkpoint*" EXCLUDE
  PATTERN "*restore_backup*" EXCLUDE
  PATTERN "*success*" EXCLUDE
  PATTERN "*SUCCESS*" EXCLUDE
  PATTERN "*.csv" EXCLUDE
  PATTERN "*.log" EXCLUDE
  PATTERN "*.SLDASM.*" EXCLUDE
  PATTERN "*_old.*" EXCLUDE
)

# Install the core Stage 1-5 ROS 2 Python nodes.
install(
  PROGRAMS
    scripts/yolo_person_seg_node.py
    scripts/yolo_wrist_person_seg_node.py
    scripts/yolo_dual_camera_seg_node.py
    scripts/rgbd_human_3d_node.py
    scripts/rgbd_human_3d_wrist_node.py
    scripts/rgbd_human_3d_stage4_fixed.py
    scripts/rgbd_human_3d_stage4_wrist.py
    scripts/stage4_abc_fusion.py
    scripts/stage5_cloud_selector.py
    scripts/stage5_robot_self_filter.py
    scripts/stage5_safety_supervisor.py
    scripts/worktable_marker_publisher.py
    scripts/fixed_camera_marker_publisher.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
