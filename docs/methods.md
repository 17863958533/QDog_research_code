# From the paper to the implementation

The six-terrain experiment starts from a known graph. The ROS planner starts from an OctoMap. This distinction matters when a missing return can remove a support cell, or when a footprint test removes a narrow passage that exists in the ideal geometry.

## Localization and map maintenance

| Paper | Code | Quantity |
| --- | --- | --- |
| III-A, (1)–(2) | [Route example](../tools/plan.py) | Mean 3D distance between corresponding searched and published vertices |
| III-B, (3)–(4) | [Registration](../ros1/src/geonav3d_localization/scripts/global_localization.py), [transform fusion](../ros1/src/geonav3d_localization/scripts/transform_fusion.py) | Low-rate map correction and high-rate odometry |
| III-C, (5)–(7) | [Path node](../ros1/src/fast3d_planner/src/fast3d_path_node.cpp), [clearance](../ros1/src/fast3d_planner/include/fast3d_planner/terrain_clearance.hpp) | Footprint support, body clearance, hard mask and 3D distance to masked centers |
| III-C, (8)–(9) | [Edit history](../ros1/src/geonav3d_mapping/scripts/map_edit_manager.py), [snapshot manager](../ros1/src/geonav3d_mapping/scripts/map_package_manager.py), [callback test](../tests/test_edits.py) | Undo, redo and the fraction of voxels whose labels changed |

![Registration and scan-to-map residuals](figures/registration.png)

*Fig. 2. Registration and live-to-map nearest-neighbor distances. The [point-level check](../evaluation/registration/README.md) uses all 3,009 live points. The structural RMS in the registrar status uses a smaller set.*

The pose of the body in the map frame is the last accepted map-from-odometry transform multiplied by the current odometry-from-body pose. [Saved-map storage](../ros1/src/qdog_lidar_bridge/scripts/map_store.py) maintains versioned maps and descriptors. [Relocalization](../ros1/src/qdog_lidar_bridge/src/bounded_relocalize.cpp) and the [mission manager](../ros1/src/qdog_lidar_bridge/scripts/saved_map_manager.py) handle the prior-map branch. A transform can pass registration before prior insertion succeeds. The recorded Fig. 2 run stopped at that second step.

![Raw voxels, support, exclusion cells and soft boundary scores](figures/layers.png)

*Fig. 3. A support cell can carry a cost without becoming impassable. Occupied and excluded cells are excluded from the search.*

![Ordered map edits and snapshot flow](figures/overlays.png)

*Fig. S1. Undo removes the last operation from the active log and replays the rest over the original map. The edit test counts a voxel once even if both its occupancy and preblocked label change.*

## Search and publication

The [frozen planner](../evaluation/benchmark/v3_planner.py) uses integer voxel indices. [Terrain definitions](../evaluation/benchmark/v6_geometry.py) supply support cells, hard exclusions and endpoints. One voxel is 0.20 m.

1. **Build the graph.** `build` subtracts the hard mask from the supported cells. A move must advance in the horizontal plane and change height by at most one voxel. A diagonal also needs both flanking columns to be legal at one of its two endpoint elevations.
2. **Measure the two costs.** Exclusion cost uses 3D distance to the nearest excluded **center** within four voxels. The support margin uses the horizontal distance to the nearest incompatible cell **boundary**, capped at 1.60 m. At horizontal offset `(i, j)` the compatible height band is `1 + floor(0.32 × hypot(i, j))` voxels. This test reads the support set before logical exclusion.
3. **Search.** Equations (10)–(11) use Euclidean step cost and heuristic. In metric units, a successor adds its step length and `0.20 × (1.5 × exclusion + 6 × edge)` metres, with `edge = max(0, 1 − margin / 0.56)²`. The start incurs no penalty. The comparison includes distance A* and the widest–shortest bottleneck objective. [PCT](../evaluation/benchmark/data/pct_paths.csv) contributes archived vertices.
4. **Snap and publish.** [Multilevel grid operations](../ros1/src/fast3d_planner/include/fast3d_planner/multilevel.hpp) implement nearest Euclidean snapping inside the Chebyshev cube of (12). The archived endpoints already lie on the graph. In (13), replacing each selected height with its column minimum can disconnect a route. The full method preserves the selected height. Run `python tools/plan.py Stacked H01` to compare the two rules in Fig. 4(b)–(c) at the same vertices.

### ROS integration

[research.yaml](../ros1/src/fast3d_planner/config/research.yaml) selects the new branch of the QDog path node. It disables lowest-only filtering, projection of the path and marker, and endpoint substitution based on connectivity. The node computes costs in voxel units. Multiplying by the map resolution gives the metric cost above at 0.20 m. Incoming resolution also determines the metric reach of the four-cell exclusion radius.

The OctoMap implementation indexes the free standing cell above a support voxel. [Route height conversion](../ros1/src/fast3d_planner/include/fast3d_planner/route_height.hpp) subtracts one resolution unit when publishing a support center. This conversion preserves layer identity. Benchmark vertices already denote support heights.

The [C++ comparison](../tests/native/compare.py) tests neighbor masks and support costs on the same input sets as the Python planner. It does not test the upstream conversion from raw returns to those sets. For a ROS build and isolated path request, see [ROS 1](../ros1/README.md).

![Support margin and waypoint height in the ablation](figures/ablation.png)

*Fig. 11. The left column measures the body center’s margin to the surveyed support boundary. The right column compares the requested and tracked heights on overlapping decks.*

## Tracking, sensing and mission records

- **III-D, (14)–(15).** The [geometric tracker](../ros1/src/geonav3d_planner/src/geonav3d_controller.cpp) uses lookahead errors and command limits. The [local planner](../ros1/src/geonav3d_planner/src/geonav3d_local_planner.cpp) and [velocity shaper](../ros1/src/qdog_controller/src/velocity_shaper.cpp) contain the refinement and command conditioning shown in Fig. S2. The weighted tracking diagnostic in (15) is separate from the reported goal-hold counts.
- **III-E.** The [dual-LiDAR bridge](../ros1/src/qdog_lidar_bridge/src/static_dual_lidar.cpp) pairs scan starts within 10 ms and applies fixed sensor transforms. The [platform code](../platform/README.md) covers route persistence, command selection and interlocks.
- **IV-A–C, (16)–(17).** The [benchmark](../evaluation/benchmark/README.md) computes the goal-hold and execution rates and near-zone distances. Both rate denominators equal 12 for each main planner. The contact count has a denominator of ten because the restricted floor has no physical obstacle. The [common velocity law](../evaluation/tracker/README.md) replays the speed and yaw-rate calculation at each logged reference. Its limits are 0.30 m/s and 0.80 rad/s.
- **IV-D, (18)–(19).** The [three profiles](../evaluation/benchmark/data/deployment.csv) contain reuse counts and deployment time estimates. Pooling gives 42 of 54 entries and 8.5 of 38.3 hours. The wheeled/differential profile covers two of the four chassis types.

![Optical axes and housing positions in the body frame](figures/mount.png)

*Fig. S26. The lower optical center lies 57.7 mm ahead of and 99.5 mm below the upper center.*

![Nominal vertical fields and centerline footprints](figures/coverage.png)

*Fig. S27. At a base height of 0.60 m the ideal centerline overlap is 45.8 mm. The [calculation](../evaluation/sensors/coverage.py) uses the [calibrated extrinsics](../ros1/src/qdog_lidar_bridge/config/static_dual_lidar.yaml), a level floor and a vertical field from −7° to +52°. It ignores occlusion and sampling density.*

![Three-story building, console traces and waypoint elevations](figures/building.png)

*Fig. 12. The [mapping pass and console recordings](../evaluation/building/README.md) have separate coordinate frames. Pixel traces cannot be converted into metric trajectories without additional calibration. Fig. 13 instead uses [logged world poses](../evaluation/workshop/README.md).*

The six-terrain benchmark and the building and workshop missions use simulation records. Figures 14–15 and S23–S24 document physical QDog operation. Figure 16 shows four platforms. Figure S25 describes their shared configuration interface.
