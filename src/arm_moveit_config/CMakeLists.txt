cmake_minimum_required(VERSION 3.22)
project(arm_moveit_config)

find_package(ament_cmake REQUIRED)



# Install canonical MoveIt launch files only.
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/launch")
  install(
    DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}
    PATTERN "setup_assistant.launch.py" EXCLUDE
    PATTERN "__pycache__" EXCLUDE
    PATTERN "*.pyc" EXCLUDE
    PATTERN "*.bak*" EXCLUDE
    PATTERN "*.backup*" EXCLUDE
    PATTERN "*backup*" EXCLUDE
    PATTERN "*before*" EXCLUDE
    PATTERN "*.log" EXCLUDE
  )
endif()

# Install canonical MoveIt configuration files only.
install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
  PATTERN "*.pyc" EXCLUDE
  PATTERN "*.bak*" EXCLUDE
  PATTERN "*.backup*" EXCLUDE
  PATTERN "*backup*" EXCLUDE
  PATTERN "*before*" EXCLUDE
  PATTERN "*success*" EXCLUDE
  PATTERN "*SUCCESS*" EXCLUDE
  PATTERN "*.csv" EXCLUDE
  PATTERN "*.log" EXCLUDE
  PATTERN "*.SLDASM.*" EXCLUDE
)
install(FILES .setup_assistant DESTINATION share/${PROJECT_NAME})

ament_package()
