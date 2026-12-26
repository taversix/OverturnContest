cmake_minimum_required(VERSION 3.8)
project(gazebo_pkg)

# C++ build dependencies
find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  tav_lib
)

catkin_package()

# Scheduler
add_executable(scheduler
  src/scheduler.cpp
)

target_compile_features(scheduler PRIVATE cxx_std_17)

set_target_properties(scheduler PROPERTIES
  CXX_EXTENSIONS OFF
)

target_include_directories(scheduler PRIVATE
  ${catkin_INCLUDE_DIRS}
)

add_dependencies(scheduler
  ${catkin_EXPORTED_TARGETS}
)

target_link_libraries(scheduler
  ${catkin_LIBRARIES}
)

# Python scripts
catkin_install_python(PROGRAMS
  scripts/random_model_for_room.py
  scripts/navigator.py
  scripts/broadcaster.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# Recognizer: preserve the env shebang for the active virtualenv
install(PROGRAMS
  scripts/recognizer.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# Scheduler
install(TARGETS scheduler
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# YOLO model
install(FILES
  train_outputs/best.pt
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/train_outputs
)

# Launch files
install(DIRECTORY launch/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/launch
)
