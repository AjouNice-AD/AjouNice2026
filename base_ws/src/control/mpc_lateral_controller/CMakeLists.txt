cmake_minimum_required(VERSION 3.5)
project(mpc_lateral_controller)

find_package(catkin REQUIRED COMPONENTS
  autoware_planning_msgs geometry_msgs morai_msgs nav_msgs roscpp std_msgs)
find_package(Eigen3 REQUIRED)
find_package(osqp REQUIRED CONFIG)

catkin_package(CATKIN_DEPENDS
  autoware_planning_msgs geometry_msgs morai_msgs nav_msgs roscpp std_msgs)

add_library(mpc_lateral_core STATIC src/core.cpp)
target_compile_features(mpc_lateral_core PUBLIC cxx_std_17)
target_compile_options(mpc_lateral_core PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(mpc_lateral_core PUBLIC include)
# Bind the controller to the provider selected at build time, even when another
# workspace has different ROS environment hooks.
target_link_libraries(mpc_lateral_core PUBLIC Eigen3::Eigen osqp::osqpstatic ${CMAKE_DL_LIBS})

add_executable(mpc_lateral_node src/mpc_lateral_node.cpp)
target_compile_options(mpc_lateral_node PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(mpc_lateral_node PRIVATE ${catkin_INCLUDE_DIRS})
target_link_libraries(mpc_lateral_node PRIVATE mpc_lateral_core ${catkin_LIBRARIES})
add_dependencies(mpc_lateral_node ${catkin_EXPORTED_TARGETS})
set_target_properties(mpc_lateral_node PROPERTIES INSTALL_RPATH_USE_LINK_PATH TRUE)

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_mpc_core test/test_mpc_core.cpp)
  if(TARGET test_mpc_core)
    target_link_libraries(test_mpc_core mpc_lateral_core)
  endif()
endif()

install(TARGETS mpc_lateral_node RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY config launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
catkin_install_python(PROGRAMS scripts/replay_benchmark.py scripts/morai_validation_odometry.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
