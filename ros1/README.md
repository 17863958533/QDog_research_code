# ROS 1 packages

The two planner families use different service types. The QDog planner uses
`fast3d_msgs`. The earlier `geonav3d_*` packages share `geonav3d_msgs` and
supply the ICP, edit history, map packaging, local refinement and tracking
implementations. Launch one family at a time on an isolated ROS master.
The [offline benchmarks](../evaluation/benchmark/) do not use ROS.

## Build

Target environment: Ubuntu 20.04, ROS 1 Noetic, Python 3, GCC 9 or later
and CMake 3.16 or later. From this directory, with rosdep initialized:

```bash
source /opt/ros/noetic/setup.bash
rosdep install --from-paths src --ignore-src -r -y
catkin_make -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=ON
source devel/setup.bash
catkin_make run_tests
catkin_test_results build/test_results
(cd build && ctest -R '^(dual_lidar_sync|fixed_self_filter|saved_map_registration)$' --output-on-failure)
```

The build uses OctoMap, Eigen, OpenCV, Boost and PCL. The legacy
[localization node](src/geonav3d_localization/scripts/global_localization.py)
also imports Open3D (0.16 or later) and `ros_numpy` in the Python
environment used by ROS.

## Request one path

[research.launch](src/fast3d_planner/launch/research.launch) starts the global
planner alone. It loads [research.yaml](src/fast3d_planner/config/research.yaml)
as private parameters. The incoming OctoMap supplies the voxel size. The
benchmark uses 0.20 m. For a small service check, use the included
[flat map](src/geonav3d_planner/test/global_map_fixture.cpp) with 0.10 m voxels.

Run the following commands in separate sourced terminals. Wait for the
fixture to publish its map before calling the service.

```bash
roslaunch fast3d_planner research.launch octomap:=/validation/octomap
```

```bash
rosrun geonav3d_planner global_map_fixture
```

```bash
rosservice call /fast3d_path_node/plan_segment 0.05 0.05 0.15 3.05 0.05 0.15
```

[PlanSegment](src/fast3d_msgs/srv/PlanSegment.srv) takes the start and goal
in map coordinates (metres) and returns `success`, `reason` and three arrays
of path coordinates. This request keeps the path in the service response.
For topic-based replay, use `/octomap`, then publish `geometry_msgs/PointStamped`
on `/start_point` and `/goal_point` in the map frame. The output is
`/geonav3d/research_path` (`nav_msgs/Path`). The launch file starts no
sensor drivers, command publishers or motor interfaces.

## Optional integrations

The default build includes the controller core, frame adapter, dual-LiDAR
synchronization tests, odometry bridge and bounded registration. Source the
external dependencies first, then pass the required option to `catkin_make`.

| Option | Additional targets | Prerequisites |
| --- | --- | --- |
| `-DQDOG_WITH_LIVOX=ON` | `static_dual_lidar`, `bag_replay` | ROS 1 `livox_ros_driver2` with `CustomMsg`, and `rosbag` |
| `-DQDOG_WITH_EGO=ON` | `qdog_controller` | `quadrotor_msgs/PositionCommand`, `traj_utils/TrackingLimit` and `traj_utils/TrajectoryProgress` from the matching EGO workspace |
| `-DQDOG_SCQN_DIR=/absolute/path/to/third_party` | `scqn_relocalize` | The QDog bridge's external `nano_gicp/` and `quatro/` source trees, OpenMP, yaml-cpp and TEASER++ |

The FAST-LIO estimator runs separately. The saved-map Python modules are
components of the original mission manager. Its subprocess calls assume
the original deployment tree and a running collector. For a self-contained
check of the recorded transform, see [registration](../evaluation/registration/).
