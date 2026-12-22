# amr_ws — ROS 2 Humble workspace for the SLAM AMR

Plans (historical): `manuals/obsolete/slam-generalized-plan/amr_implementation_spec.md` and
`manuals/obsolete/slam-generalized-plan/unified_amr_service_plan.md`. The unified stack
boots hardware and web in IDLE, then changes mapping/navigation layers under one
supervisor. Software integration through commissioning parity is implemented;
the compact vehicle acceptance and witnessed service cutover remain. Operator
and rollback procedure: [RUNBOOK.md](RUNBOOK.md).

## Build, test, run

```bash
cd ~/agv_can/amr_ws
colcon build --symlink-install
source install/setup.bash        # re-source after any build that ADDS a package
python3 -m pytest -q <affected tests>                 # normal edit: focused fast tests
AMR_SIM_TESTS=1 python3 -m pytest -q src/amr_bringup/test/test_unified_sim.py
                                                     # one milestone workflow, sequential
ruff check src/                  # ruff.toml here; spec §0.2
```

The verification policy is Pareto-based: use focused unit/contract tests for an
ordinary edit and the single unified simulation workflow once per integration
milestone. Older component launch suites remain opt-in for a failure in their
component; do not run all of them by default. Full-stack tests must be
sequential on the N97. Their pinned `ROS_DOMAIN_ID`s keep them isolated.

`~/.bashrc` sources `/opt/ros/humble` and this overlay, with
`RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`. A shell started before a package was
added does not see it: `PackageNotFoundError` means re-source, not a bug.
Anything long-lived (systemd units, a viewer such as `rviz2`) must be started
from the same overlay, or custom `amr_interfaces` messages will not decode.

| Launch | What |
|---|---|
| `python3 -m amr_bringup.supervisor_node --ros-args -p real:=true` | **production topology behind `amr.service`**: persistent base/web, IDLE at boot, at most one replaceable mapping/navigation layer, generation leases and bounded process-group cleanup |
| `amr_bringup base.launch.py real:=true\|false [...]` | **the persistent base layer** (unified plan U1): one URDF publisher, mux, EKF; `real:=true` adds drive_node (can0, which also publishes `/odom_raw` and the bias-corrected `/imu/data` since 2026-11-16), panel_node (DIO) the nanoScan3 (`scanner.launch.py`) and, with `rear.source` set, the rear one (`rear_scanner.launch.py`); `real:=false` adds fake base/IMU/panel, diff_drive_odom and imu_bias, and optional `scan_synth:=true`. No web, no SLAM/AMCL. Required nodes end the launch when they exit |
| `amr_bringup mapping_layer.launch.py [maps_dir] [generation:=N] [internal:=true]` | **mode layer**: slam_toolbox + mapping_session only. One survey = one fresh instance |
| `amr_bringup navigation_layer.launch.py map_id:=… revision:=N [generation:=N] [autostart:=false]` | **mode layer**: verified bundle → map_server, AMCL, localization_monitor, controller, behaviors, lifecycle managers, route_executor. One map = one instance |
| `amr_bringup drivers.launch.py [lidar] [pc_loss_ms] [feedback_hz] [gyro_sign] [panel:=real\|fake]` | bench wrapper = `base real:=true`. stop `amr.service` first; drive_node/panel_node refuse otherwise (owner lock) |
| `amr_bringup sim.launch.py [slip_noise_std] [scan_synth]` | wrapper = `base real:=false`; touches no hardware |
| `amr_bringup mapping.launch.py [sim:=true] [maps_dir] [clutter_count]` | **diagnostics / sim tests only**: base + web + mapping_layer without the supervisor. The web pages need the supervisor's lease and mode (jog, survey start, initial pose and mission controls are refused here); drive with the ROS services and teleop shown below |
| `amr_bringup nav.launch.py [sim:=true] [map_id] [revision] [maps_dir] [clutter_count] [web]` | **diagnostics / sim tests only**: base + web + navigation_layer without the supervisor, same limits. Mutually exclusive with mapping. Interactive operation is `amr.service` (the supervisor) only |
| `amr_bringup lidar.launch.py` | scanner commissioning: `scanner.launch.py` + URDF |
| `amr_description description.launch.py [laser_x:=…]` | robot_state_publisher only |

Survey in sim (spec §6.1), from three terminals:
```bash
ros2 launch amr_bringup mapping.launch.py
ros2 service call /amr/survey/start amr_interfaces/srv/StartSurvey "{map_id: line_section, description: 'floor mark A'}"
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_teleop   # drive a loop, come back
ros2 service call /amr/survey/returned std_srvs/srv/Trigger      # closure evidence in the reply and /amr/mapping_state
ros2 service call /amr/survey/save amr_interfaces/srv/SaveMap "{note: 'seams ok'}"
```
To watch: `rviz2`, fixed frame `map`, show `/map`, `/scan`, `/odometry/filtered`. The saved
bundle lands in `<maps_dir>/<map_id>/rev<N>/` (`map.pgm`, `map.yaml`, `posegraph.*`,
`manifest.yaml`). A failed save leaves `.draft-*`, never a `rev*`.

Localise on a saved map (spec §4.2, §4.3):
```bash
ros2 run amr_mission world_bundle ~/amr_maps            # once: the sim world as sim_factory/rev1 (surfaces only)
ros2 launch amr_bringup nav.launch.py clutter_count:=12
# rviz2, fixed frame map; "2D Pose Estimate" on /initialpose at the start mark, then drive a little:
ros2 topic echo /amr/localization_state                   # CHECKING -> can_confirm once converged + settled + scan consistent
ros2 service call /amr/localization/confirm std_srvs/srv/Trigger   # operator: scans align -> READY
ros2 service call /sim/set_pose amr_interfaces/srv/SetPose2D "{x_m: 2.0, y_m: 0.0, yaw_rad: 3.14}"  # kidnap test
```

Web app on **http://<robot>:5001** (2026-10-28: routes, trackless missions and NAVIGATION are
no longer on the web; the route executor and `amr_navigation` stay in the stack):
1. `/mapping` → **Survey**: start, drive, **Returned to start**, **Save map revision**; or continue a
   saved revision from a dragged pose.
2. `/mapping` → **Position**: set the initial pose on the AMCL map, drive a little, **Confirm** when
   the scan aligns → READY.
3. The offline preview of every page, no ROS: `python3 amr_ws/src/amr_web/tools/demo_server.py`.

Teleop into the sim: `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/cmd_vel_teleop`
(only under panel MANUAL: the mux takes authority from the panel, never from the command stream).

## Reference

**TF tree.** `map → odom → base_footprint → base_link → {laser_frame, imu_frame,
wheel_left, wheel_right}`. The URDF fixes `base_footprint → base_link`, so the
*moving* transform is `odom → base_footprint` (diff_drive_odom now, the EKF from
T3 with `base_link_frame: base_footprint`). Spec §2.3 says "EKF publishes
odom→base_link" and "base_footprint is the parent of base_link" — both cannot
hold, a frame has one parent. `amr_bringup/test/test_sim_tf.py` launches the
composed sim and fails if any frame ever has two.

**Geometry.** Measured 2026-09-15: track 0.487 m (also in `profiles/agv-01.json`),
wheel radius 0.09 m, nanoScan3 0.964 m ahead of the axle with the scan plane
0.110 m above the floor, MLS IMU 0.092 m ahead of the axle. Laser yaw and
lateral offset verified 2026-09-16 (decision log, "Lidar commissioning"). Still `MEASURE`:
chassis box. Still `VERIFY`: IMU lateral/vertical position inside the MLS.

**ROS domain / DDS scope (2026-09-16).** Vehicle = `ROS_DOMAIN_ID=10`,
simulation = `20`, launch tests pin 61–67 (`amr_bringup/domains.py`). The shell on
the vehicle sources `env/vehicle.sh` from `~/.bashrc`; for sim work in a shell,
`source ~/agv_can/amr_ws/env/sim.sh`. This is enforced, not advisory:
`drivers.launch.py` (and `mapping`/`nav` with `sim:=false`) refuse any domain but
10; `sim.launch.py` (and `mapping`/`nav` with `sim:=true`) refuse 10 and refuse an
*unset* domain, because default 0 is what every unconfigured ROS host on the LAN
uses. DDS is loopback-only (`config/cyclonedds-local.xml`, `CYCLONEDDS_URI`):
nothing off this host can join either graph, nothing is bound on the Wi-Fi
address, and a sim on this host cannot leak either. `lo` has no multicast, so discovery is
unicast over `MaxAutoParticipantIndex` = 120 slots; raise it if a launch ever has
more participants. To let a laptop join deliberately: copy the XML, bind `wlp1s0`,
point `CYCLONEDDS_URI` at the copy for that session only.

Also sourced by anything long-lived: `deploy/amr-supervisor.sh` is the unified
systemd entry point.

How the stack behaves (survey, readiness, execution, permission, panel): README.md
"How it works" and [RUNBOOK.md](RUNBOOK.md) sections 2 and 4. The decisions as they were
made, T1-T12 and U9: `manuals/obsolete/amr_ws-decision-log.md` (historical).

## amr_station (station calling)

`station_bridge_node` speaks MQTT to the station PC (`manuals/station-call-plan.md`). Launched in base only with
`station.enabled`. It holds no lease and no command topic; it calls `/amr/line/order` and nothing else.
`trolley_node` (amr_base) reads the rear lidar, launched with `rear.source: "monitor"` or `"scanner"`. It also evaluates the
rear fields (`amr_base.rear_fields`, `/amr/rear/field`), and `cmd_mux` stops AUTO on them (`gating.RearStop`): RUNBOOK,
"Rear lidar".
In the simulator `AMR_SIM_REAR=1` adds the rear lidar and its stop, `AMR_SIM_REAR=A` (a type of `profiles/rear`) also tows a
trolley; `amr_sim/test/test_rear_stop_sim.py` drives it. The tests pin agv-01's profile, which has no rear lidar on this
branch, so here: `AMR_SIM_TESTS=1 AGV_PROFILE=agv-02 python3 -m pytest --noconftest src/amr_sim/test/test_rear_stop_sim.py`.

```bash
python3 -m pytest -q src/amr_station/test                 # offline, on a fake client
AMR_MQTT_TESTS=1 python3 -m pytest -q src/amr_station/test/test_mosquitto_loop.py   # a real broker: mosquitto on the path
VDA5050_SCHEMAS=~/VDA5050/json_schemas python3 -m pytest -q src/amr_station/test/test_vda_schema.py
AMR_SIM_TESTS=1 AMR_MQTT_TESTS=1 python3 -m pytest -q src/amr_bringup/test/test_station_call_sim.py   # ~2 min
```
