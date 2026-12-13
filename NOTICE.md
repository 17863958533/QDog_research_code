# Source and data notes

## Software

- **QDog** — [source tree](https://gitee.com/xiaobai0818/Qdog/tree/537a11f45fd49a997c13890a1a8091dfcca72270), revision `537a11f45fd49a997c13890a1a8091dfcca72270`. The selected code comes from the global navigation stack, controller, dual-LiDAR bridge, mission interface and Qdog-App.
- **GeoNav3D** — `GeoNav3D-master` source snapshot, packages under `catkin_ws/src`. The snapshot has no Git history. Its README credits TJLYY for further development and acknowledges zhangwanjie. The map package manager records its origin in the ROS 2 `jie_octomap` project.
- **Experiment archive** — `v3_planner.py` and `v6_geometry.py` are the archived sources used by the six-terrain benchmark. The version numbers are the archive names. [Checksums](evaluation/benchmark/checksums.sha256) identify their original bytes. The shared controller calculation comes from the corresponding [trial loop](evaluation/tracker/README.md).

[Source inventory](docs/source-files.tsv) maps each file taken from the two project trees to its original relative path. The SHA-256 columns compare contents after normalizing CRLF to LF. Newly written adapters, experiment exports, documentation and tests are outside that inventory.

## Integration changes

The research package adds a selectable multilevel branch to the QDog planner, including diagonal checks, support-boundary costs, hard exclusion handling and Euclidean endpoint selection. The ROS launch profile, offline checks, route example and route-suffix utility were prepared for this distribution. The historical experiment is evaluated separately with its archived graph code and logs.

Build files target the included packages. The optional LiDAR nodes use `/livox/lidar_upper`, `/livox/lidar_lower` and the corresponding `/livox/imu_*` names. Map these to the source topics for local replay. Device addresses, account settings, system startup scripts, the embedded gateway and third-party source trees are excluded.

## Data and figures

The project’s manuscript and supplementary figures are reproduced in [docs/figures](docs/figures/). The [input manifest](docs/inputs.sha256) covers those images and the included measurement files. Individual evaluation directories describe the columns and transformations retained from each archive. Figures 14–16 and S23–S24 document the physical platforms. The six-terrain comparisons use archived simulation traces. See the [benchmark notes](evaluation/benchmark/README.md) for the acquisition environment and replay procedure.

## Rights

The ROS package manifests retain their upstream BSD designations. Neither project snapshot includes a top-level license specifying redistribution terms for the entire collection. No additional blanket license is granted here. Third-party packages, the manuscript figures and the experimental data remain subject to their respective owners’ terms.
