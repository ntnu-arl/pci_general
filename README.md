# PCI General for Gazebo Harmonic

## Ground vehicles

Build the matching GBPlanner3 checkpoint using its `ci/ground/README.md` guide. Run `ros2 launch pci_general ground_harmonic.launch.py platform:=smb rviz:=true`. Choose `scout_mini` or `b2` for the other platforms. This adapter sends paths to the simulator's own trackers. It checks terrain and lidar freshness, path and stop subscriptions, odometry, and the B2 walking state when applicable. Wait for the vehicle to settle after each Initialization move. Check the elevation grid under the footprint before pressing Start Planner.

## Owl

On `ros2/main` this package implements the aerial path adapter for the simulator pinned by [GBPlanner3 docker/main](https://github.com/ntnu-arl/gbplanner3/tree/5785d3709bcb725e843d80c6cebfe95e8f2a282a). It links the native `planner_control_interface`. The matching GBPlanner3 checkout contains `HARMONIC.md`, `ci/harmonic.repos`, `ci/harmonic.sh` and the mission recorder.

## Run in simulation

Build the native control stack and the separate Owl overlay as described in the GBPlanner3 guide. Source both installations in an isolated ROS domain and Gazebo partition. Then run

```bash
ros2 launch pci_general owl_harmonic.launch.py
```

This starts the hotel world, Owl, its original path controller, the ROS–Gazebo bridges, GBPlanner3 and PCI. Use `gui:=true` or `rviz:=true` for optional displays. Use `start_sim:=false` only to attach to a separately started copy of this same simulator in the same isolated domain. The launch sends no takeoff request. Initialization must be requested explicitly once the simulator publishes clock, valid world-frame odometry and the autonomous controller's ready signal.

The adapter requires ROS simulation time. It consumes `/rmf_owl/controller/ready` with reliable transient-local QoS. It requires one readiness publisher, a recent positive heartbeat and path and stop subscribers. It sends stamped world-frame `nav_msgs/msg/Path` on `/gbplanner_path`. Every waypoint uses the same frame and timestamp. The controller handles velocity, yaw, limits and hover. The native adapter never publishes velocity commands or the enable signal.

The launch reads the original initialization offsets (rise 1.7 m, drop 0.2 m, move 0.5 m along world x) from the Owl PCI YAML. It uses the controller's 0.3 m endpoint and 0.35 rad heading tolerances for completion. The legacy PCI lead time and 2.4 m early handoff threshold are not used. Odometry must advance after dispatch. Endpoint convergence is inferred from odometry because the upstream controller does not publish a per-path result.

## Forest Trail

Use the Forest Trail preset from the same sourced simulation shell.

```bash
ros2 launch pci_general owl_harmonic.launch.py scene:=forest_trail rviz:=true
```

Add `gui:=true` for the Gazebo window. In RViz, press **Initialization** once, wait for a steady hover and integrated lidar, then press **Start Planner**. The preset leaves takeoff under operator control. It centers the RViz view on the forest and uses the eight-control Owl panel from the staged Harmonic overlay.

The preset selects `forest_trail.sdf` and its matching Gazebo clock and sensor namespace. The Owl spawns at (2, 26, 1.5) m with zero yaw. The physical terrain spans ±32 m in x and ±36 m in y. The global planning box retains a 3 m inset, with x in [−29, 29] m and y in [−33, 33] m. The original altitude range of [−0.5, 2] m is in world coordinates. Terrain height varies. The planning box limits search and does not provide an independent flight geofence. The distant wooded hills are visual scenery. Check actual odometry and the navigation result before treating a finished tree as arrival.

## Manual controls

The matching PCI library exposes the 19 original Owl application service names. **Run Global** and **Plan to Waypoint** request one route from the planner. PCI also supports set-home aliases, interactive search, semantic points, direct setpoints, absolute yaw, gate and inspection requests. See the matching GBPlanner3 `planner_control_interface/README.md` for the individual request and response rules. An acknowledged request can still yield no route. The Owl profile has no rectangle geofence backend. Never assume a rectangle was applied when that service returns false.

Direct waypoints and absolute yaw publish a two-pose path without asking the planner for a collision check. The in-process tests exercise this distinction, marker feedback and menu selection, gate retry, inspection forwarding, geofence availability and manual cancellation. The simulation launch still requires a mapped, initialized Owl for execution.

## Blocked homing

The native PCI retries empty nonterminal replies at bounds 0, 1 and 2. A third refusal issues Stop and leaves PCI idle until a new request. Empty terminal replies must also report the active bound. The [mock tracker tests](test/test_control.cpp) cover two blocked returns, a fresh single request after the stops, and a mismatched terminal reply. The companion GBPlanner3 checkout contains the recorded map and RViz test procedures in `HARMONIC.md` and `ci/comparison/README.md`.

## Scope

This branch currently supports simulation paths only. The old ROS 1 launch files and hardware settings are retained as reference and excluded from the Jazzy installation. Hardware-specific MAV trajectories, Matrice battery conversion, camera commands, external path following and UGV behavior need separate ports. The [integration tests](test/test_control.cpp) use in-process ROS services with a controlled clock and a mock path subscriber. They do not start Gazebo.

## Owl input checks

Both Harmonic scene presets set `goal_speed_tolerance` to 0.10 m/s and `tilt_limit_rad` to 30° in radians. PCI waits for slow motion inside the usual position and yaw tolerances before advancing. If the Owl tilts past the limit during motion or planning, PCI reports `tilt_limit`, sends Stop and requires a new command after the Owl is upright. Verify the simulation is safe to continue. Use the matching `planner_control_interface` and `uav_simulator` builds. On excessive tilt the simulated Owl controller independently cancels its position hold and commands zero velocity. Controller gains are unchanged.

The Harmonic launch requires the matching Voxblox server and PCI library. It checks the original header on `/integrated_cloud` against the Owl laser frame and a 1.5 s timeout. Loss of mapped lidar, odometry or controller readiness blocks new commands. An active mission stops and stays idle after input returns. The launch arguments `lidar_topic`, `odometry_topic` and `readiness_topic` allow isolated tests to interrupt the native inputs. They leave Gazebo and the simulated controller on their own topics. See GBPlanner3's `HARMONIC.md` for the four fault scenarios.

The optional `planner_service` launch argument defaults to `/gbplanner_ros`. The isolated return tests remap only PCI to a relay which forwards genuine requests to the native planner and can delay delivery of the unchanged reply. See `ci/hotel/INTERRUPTIONS.md` in the matching GBPlanner3 checkout. The simulated controller handles a normal Stop by holding position. When this launch spawns the Owl, it requires the matching `guarded.sdf`. Its Gazebo plugin sets zero velocity after 250 ms of simulation time without a command. This separate brake latches until the simulation is restarted. Expect motion while braking. With `start_sim:=false`, the external simulator determines whether this protection is present.

In Forest Trail, the planner subscription retains only the latest pending point cloud to keep old scans from queuing during planning. Under load this can skip scans. The integrated lidar timeout remains 1.5 s.

## Cargo and BWT inspection

Use the matching GBPlanner3 `ci/inspection/prepare.py` and installed `manhole_detector` for the BWT profile. From a sourced simulation workspace, run one profile at a time.

```bash
ros2 launch pci_general inspection_harmonic.launch.py profile:=cargo assets:="$assets" rviz:=true
ros2 launch pci_general inspection_harmonic.launch.py profile:=bwt assets:="$assets" rviz:=true
```

Both start idle. Press **Initialization**, wait for **ready** with mapped lidar, then press **Start Planner**. Stop the simulation before switching profiles. The simulated controller retains the odometry, integrated lidar and tilt checks. The inspection launch allows 360 wall seconds per route because a single inspection can contain over 100 poses. The parameter is `tracking_timeout`. Owl exploration keeps its previous timeout.

Cargo enables `camera_pitch_control`. PCI checks for a single publisher and a fresh, finite position for `camera_joint_pitch`. The simulator interprets the pitch of each waypoint as the camera target. Both use the original profile's `path_progression_pitch_thr`. BWT uses the guarded velocity interface with the Obelix namespace and no pitch feedback requirement. This integration is for simulation only.
