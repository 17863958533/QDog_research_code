cmake_minimum_required(VERSION 3.10)
project(fast3d_planner)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  geometry_msgs
  nav_msgs
  std_msgs
  std_srvs
  fast3d_msgs
  octomap_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  visualization_msgs
)

find_package(octomap REQUIRED)
find_package(Boost REQUIRED)

catkin_package(
  CATKIN_DEPENDS
    roscpp sensor_msgs geometry_msgs nav_msgs std_msgs std_srvs
    fast3d_msgs octomap_msgs tf2 tf2_ros tf2_geometry_msgs
    visualization_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${OCTOMAP_INCLUDE_DIRS}
  ${Boost_INCLUDE_DIRS}
)

add_executable(fast3d_path_node src/fast3d_path_node.cpp)
target_compile_options(fast3d_path_node PRIVATE -O2)
target_link_libraries(fast3d_path_node ${catkin_LIBRARIES} ${OCTOMAP_LIBRARIES})
add_dependencies(fast3d_path_node ${catkin_EXPORTED_TARGETS})

add_executable(fast3d_cloud_to_octomap src/fast3d_cloud_to_octomap.cpp)
target_compile_options(fast3d_cloud_to_octomap PRIVATE -O2)
target_link_libraries(fast3d_cloud_to_octomap ${catkin_LIBRARIES} ${OCTOMAP_LIBRARIES})
add_dependencies(fast3d_cloud_to_octomap ${catkin_EXPORTED_TARGETS})

install(TARGETS fast3d_path_node fast3d_cloud_to_octomap
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_connected_endpoint tests/test_connected_endpoint.cpp)
  if(TARGET test_connected_endpoint)
    target_include_directories(test_connected_endpoint PRIVATE include)
  endif()
  catkin_add_gtest(test_terrain_clearance tests/test_terrain_clearance.cpp)
  if(TARGET test_terrain_clearance)
    target_include_directories(test_terrain_clearance PRIVATE include)
  endif()
  catkin_add_gtest(test_route_height tests/test_route_height.cpp)
  if(TARGET test_route_height)
    target_include_directories(test_route_height PRIVATE include)
  endif()
  catkin_add_gtest(test_patrol_progress tests/test_patrol_progress.cpp)
  if(TARGET test_patrol_progress)
    target_include_directories(test_patrol_progress PRIVATE include)
  endif()
endif()
