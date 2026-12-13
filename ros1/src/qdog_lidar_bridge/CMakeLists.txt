cmake_minimum_required(VERSION 3.10)
project(qdog_lidar_bridge)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
option(QDOG_WITH_LIVOX "Build dual-LiDAR and bag replay nodes with Livox CustomMsg" OFF)
set(QDOG_SCQN_DIR "" CACHE PATH "Source directory containing nano_gicp and quatro")

set(components roscpp geometry_msgs sensor_msgs std_msgs std_srvs tf2_ros
    nav_msgs pcl_conversions)
if(QDOG_WITH_LIVOX)
  list(APPEND components rosbag livox_ros_driver2)
endif()
find_package(catkin REQUIRED COMPONENTS ${components})
find_package(PCL REQUIRED COMPONENTS common filters io kdtree registration
             sample_consensus search segmentation)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED)
catkin_package()
include_directories(include ${catkin_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS}
                    ${EIGEN3_INCLUDE_DIRS} ${Boost_INCLUDE_DIRS})

add_executable(bounded_relocalize src/bounded_relocalize.cpp)
target_link_libraries(bounded_relocalize ${PCL_LIBRARIES})
set(nodes register_saved_map relocalization_collector fastlio_odom)
if(QDOG_WITH_LIVOX)
  list(APPEND nodes bag_replay static_dual_lidar)
endif()
foreach(node IN LISTS nodes)
  add_executable(${node} src/${node}.cpp)
  target_link_libraries(${node} ${catkin_LIBRARIES} ${PCL_LIBRARIES})
  add_dependencies(${node} ${catkin_EXPORTED_TARGETS})
endforeach()

if(QDOG_SCQN_DIR)
  find_package(OpenMP REQUIRED)
  find_package(teaserpp REQUIRED)
  find_package(yaml-cpp REQUIRED)
  add_library(qdog_nano_gicp STATIC
    ${QDOG_SCQN_DIR}/nano_gicp/src/nano_gicp.cc
    ${QDOG_SCQN_DIR}/nano_gicp/src/nanoflann.cc)
  target_include_directories(qdog_nano_gicp PUBLIC ${QDOG_SCQN_DIR}/nano_gicp/include)
  target_link_libraries(qdog_nano_gicp ${PCL_LIBRARIES} OpenMP::OpenMP_CXX)
  add_library(qdog_quatro STATIC
    ${QDOG_SCQN_DIR}/quatro/src/fpfh.cc
    ${QDOG_SCQN_DIR}/quatro/src/matcher.cc
    ${QDOG_SCQN_DIR}/quatro/src/quatro_module.cc)
  target_include_directories(qdog_quatro PUBLIC ${QDOG_SCQN_DIR}/quatro/include)
  target_link_libraries(qdog_quatro ${PCL_LIBRARIES} OpenMP::OpenMP_CXX
                        teaserpp::teaser_registration teaserpp::teaser_io)
  add_executable(scqn_relocalize src/scqn_relocalize.cpp)
  target_link_libraries(scqn_relocalize qdog_quatro qdog_nano_gicp yaml-cpp)
  install(TARGETS scqn_relocalize RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
endif()

if(CATKIN_ENABLE_TESTING)
  foreach(check dual_lidar_sync fixed_self_filter saved_map_registration)
    add_executable(${check}_test tests/${check}_test.cpp)
    target_compile_options(${check}_test PRIVATE -UNDEBUG)
    add_test(NAME ${check} COMMAND $<TARGET_FILE:${check}_test>)
  endforeach()
  target_link_libraries(saved_map_registration_test ${PCL_LIBRARIES})
endif()

install(TARGETS ${nodes} bounded_relocalize RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(FILES scripts/map_store.py scripts/saved_map_manager.py DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
