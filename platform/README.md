# QDog interfaces

![Sensor, compute, control and operator links](../docs/figures/network.png)

*Fig. S3. The sensor and navigation processes run on the onboard computer. A separate controller accepts motion requests. The handheld terminal displays status and sends tasks.*

| Component | Responsibility |
| --- | --- |
| [Map catalog](console/server/map_catalog.py) and [preview](console/server/route_preview.py) | Read a saved map and display route coordinates in the selected map frame |
| [Patrol](mission/scripts/patrol.py) and [route store](mission/scripts/route_store.py) | Keep waypoint order, dwell settings, terminal stops and map revision binding |
| [Route suffix](mission/scripts/route_suffix.py) | Apply the inverse map-from-odometry transform to pending XYZ vertices |
| [Arbitration](mission/scripts/control_core.py) and [ROS wrapper](mission/scripts/qdog_cmd_mux.py) | Select fresh commands and handle hold requests |
| [Interlocks](interlock/src/qdog_c1_interface/) | Check publisher ownership, stale input, scan state and hold latching |

A saved route stays in its own map frame. At a localization update, pass the index of the first pending vertex to `remaining_route`. It transforms a copy of the remaining vertices into odometry coordinates, retaining their relative elevations. This standalone function implements the frame convention in III-E. The unit test includes two points with the same horizontal coordinates on different floors.

Run `python -B tools/verify.py` from the repository root. The tests exercise map and route persistence, command arbitration, the frame transform and interlocks. The ROS command multiplexer is not launched. This directory omits the field network configuration, WebUI shell, transport gateway and motor firmware.
