cmake_minimum_required(VERSION 3.12)
project(qdog_native_checks LANGUAGES CXX)

get_filename_component(ROS_SRC "${CMAKE_CURRENT_SOURCE_DIR}/../../ros1/src" ABSOLUTE)
set(CORE "${ROS_SRC}/qdog_controller/src")

add_executable(qdog_smoke
    smoke.cpp
    "${CORE}/qdog_controller_core.cpp"
    "${CORE}/velocity_shaper.cpp"
    "${CORE}/sim_adapter_core.cpp")
target_compile_features(qdog_smoke PRIVATE cxx_std_17)
target_include_directories(qdog_smoke PRIVATE
    "${ROS_SRC}/fast3d_planner/include"
    "${ROS_SRC}/qdog_lidar_bridge/include"
    "${CORE}")
if(MSVC)
  target_compile_options(qdog_smoke PRIVATE /utf-8)
endif()

enable_testing()
add_test(NAME native_checks COMMAND qdog_smoke)

add_executable(check_graph check_graph.cpp)
target_compile_features(check_graph PRIVATE cxx_std_17)
target_include_directories(check_graph PRIVATE "${ROS_SRC}/fast3d_planner/include")
add_test(NAME endpoint_distance COMMAND check_graph)

add_executable(lidar_pair "${ROS_SRC}/qdog_lidar_bridge/tests/dual_lidar_sync_test.cpp")
target_include_directories(lidar_pair PRIVATE "${ROS_SRC}/qdog_lidar_bridge/include")
target_compile_features(lidar_pair PRIVATE cxx_std_17)
add_test(NAME lidar_pairing COMMAND lidar_pair)

find_package(Python3 COMPONENTS Interpreter)
if(Python3_Interpreter_FOUND)
  add_test(NAME multilevel_graph
    COMMAND "${Python3_EXECUTABLE}" -B "${CMAKE_CURRENT_SOURCE_DIR}/compare.py" "$<TARGET_FILE:check_graph>")
endif()
