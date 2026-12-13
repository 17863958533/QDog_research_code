cmake_minimum_required(VERSION 3.10)
project(geonav3d_planner)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  geometry_msgs
  nav_msgs
  std_msgs
  std_srvs
  geonav3d_msgs
  octomap_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  visualization_msgs
)

find_package(octomap REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)

catkin_package(
  CATKIN_DEPENDS
    roscpp sensor_msgs geometry_msgs nav_msgs std_msgs std_srvs
    geonav3d_msgs octomap_msgs tf2 tf2_ros tf2_geometry_msgs
    visualization_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${OCTOMAP_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

add_executable(geonav3d_path_node src/geonav3d_path_node.cpp)
target_link_libraries(geonav3d_path_node ${catkin_LIBRARIES} ${OCTOMAP_LIBRARIES})
add_dependencies(geonav3d_path_node ${catkin_EXPORTED_TARGETS} ${${PROJECT_NAME}_EXPORTED_TARGETS})

add_executable(geonav3d_controller src/geonav3d_controller.cpp)
target_link_libraries(geonav3d_controller ${catkin_LIBRARIES} ${OpenCV_LIBS})
add_dependencies(geonav3d_controller ${catkin_EXPORTED_TARGETS} ${${PROJECT_NAME}_EXPORTED_TARGETS})

add_executable(geonav3d_local_planner src/geonav3d_local_planner.cpp)
target_link_libraries(geonav3d_local_planner ${catkin_LIBRARIES})
add_dependencies(geonav3d_local_planner ${catkin_EXPORTED_TARGETS} ${${PROJECT_NAME}_EXPORTED_TARGETS})

install(TARGETS geonav3d_path_node geonav3d_controller geonav3d_local_planner
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  add_executable(global_map_fixture test/global_map_fixture.cpp)
  target_link_libraries(global_map_fixture ${catkin_LIBRARIES} ${OCTOMAP_LIBRARIES})
  catkin_add_gtest(navigation_safety_test test/navigation_safety_test.cpp)
  if(TARGET navigation_safety_test)
    target_link_libraries(navigation_safety_test ${catkin_LIBRARIES})
  endif()
endif()
