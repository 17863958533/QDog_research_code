cmake_minimum_required(VERSION 3.10)
project(qdog_controller)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
option(QDOG_WITH_EGO "Build the EGO PositionCommand tracking node" OFF)
set(components roscpp geometry_msgs nav_msgs sensor_msgs std_msgs
    tf2_ros tf2_sensor_msgs tf2_geometry_msgs)
if(QDOG_WITH_EGO)
  list(APPEND components quadrotor_msgs traj_utils)
endif()
find_package(catkin REQUIRED COMPONENTS ${components})
catkin_package()

add_library(qdog_controller_core
  src/qdog_controller_core.cpp
  src/velocity_shaper.cpp
  src/sim_adapter_core.cpp
)
target_include_directories(qdog_controller_core PUBLIC src)

set(nodes sim_adapter)
if(QDOG_WITH_EGO)
  list(APPEND nodes qdog_controller)
endif()
foreach(node IN LISTS nodes)
  add_executable(${node} src/${node}_node.cpp)
  target_include_directories(${node} PRIVATE ${catkin_INCLUDE_DIRS})
  target_link_libraries(${node} qdog_controller_core ${catkin_LIBRARIES})
  add_dependencies(${node} ${catkin_EXPORTED_TARGETS})
endforeach()

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(qdog_controller_tests
    test/test_controller.cpp
    test/test_velocity_shaper.cpp
    test/test_sim_adapter.cpp
  )
  if(TARGET qdog_controller_tests)
    target_link_libraries(qdog_controller_tests qdog_controller_core)
  endif()
endif()

install(TARGETS ${nodes} qdog_controller_core
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
)
install(DIRECTORY config DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
