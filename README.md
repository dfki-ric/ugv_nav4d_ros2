# ugv_nav4d_ROS2 Wrapper

This repository provides a ROS2 wrapper for the [ugv_nav4d](https://github.com/dfki-ric/ugv_nav4d) library, which is a path planning library designed for autonomous vehicle navigation. The `ugv_nav4d_ros2` package enables easy integration of ugv_nav4d into ROS2 environments and provides visualizations for **MLS** (Multilayered Surface Maps) and **TravMap3D** (Traversability Map 3D).

## Features

- ROS2 integration of the ugv_nav4d library.
- Visualization tools for MLS and TravMap3D in RViz.
- Field-operator mission panel with preview/execute gating, pause, resume,
  abort, replan-from-current-pose, native out-of-obstacle recovery, return
  planning, and mission persistence. Recovery waits for confirmed controller
  cancellation, invokes `ugv_nav4d::Planner::findTrajectoryOutOfObstacle()`,
  and never auto-executes the rescue preview.
- Structured planner/execution status, route-risk summaries, and aggregated
  localization/map/controller/battery/communications health.
- True-3D goals and waypoints, click-to-explain traversability inspection, and
  operational zones (keep-out, caution, speed, preferred, direction, notes).
- Multi-storey speed zones use traversability-surface connectivity within the
  polygon, so overlapping floors are independent without a fixed Z tolerance.
  Invalid or ambiguous surface matches fall back to the lowest overlapping XY
  limit, and a short release delay prevents localization chatter at zone edges.
- Route revalidation when maps or operational zones change. Invalidated routes
  pause instead of continuing on stale planning data.

## Installation

### Dependencies

1. **ROS2**: Ensure you have `ROS2 Humble` installed on your system.
2. **ugv_nav4d**: You will need the original `ugv_nav4d` library. Install it using the instructions [here](https://github.com/dfki-ric/ugv_nav4d.git). Source the `env.sh` after installation to make ugv_nav4d library visible for ROS2. See details in documentation of ugv_nav4d.
3. **Build**: Build the ROS2 workspace
   ```
   colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
   ```
4. **Launch**: 
   ```
   ros2 launch ugv_nav4d_ros2 ugv_nav4d.launch.py
   ```
   Hint: Adjust the arguments pointcloud_topic and goal_topic. The pointcloud_topic expects a pointcloud map generated and corrected based on a SLAM algorithm. Alternatively, one could also use a PLY file to generate a MLS. See example files [here](https://zenodo.org/records/13771864). Most of the parameters in the [params.yaml](config/params.yaml) are explained in the original documentation of ugv_nav4d. 

### Services / Actions

Services:

Field execution controls:
```
ros2 service call /ugv_nav4d_ros2/pause_execution std_srvs/srv/Trigger
ros2 service call /ugv_nav4d_ros2/resume_execution std_srvs/srv/Trigger
ros2 service call /ugv_nav4d_ros2/stop_execution std_srvs/srv/Trigger
ros2 service call /ugv_nav4d_ros2/replan_current_mission std_srvs/srv/Trigger
```

Mission persistence uses the `mission_file` parameter:
```
ros2 service call /ugv_nav4d_ros2/save_mission std_srvs/srv/Trigger
ros2 service call /ugv_nav4d_ros2/load_mission std_srvs/srv/Trigger
```

Operator-facing topics:

- `/ugv_nav4d_ros2/planner_status` and `/ugv_nav4d_ros2/execution_status`
- `/ugv_nav4d_ros2/route_risk`
- `/ugv_nav4d_ros2/system_health`
- `/ugv_nav4d_ros2/operational_zones`
- `/ugv_nav4d_ros2/route_valid`

The RViz **Inspect Traversability** tool reports cell classification, slope,
direction, cost, and allowed heading bands. The operational-zone tool exposes
zone type and associated values in its RViz property panel.

Safety policies are conservative by default (`warn`). Set
`low_battery_policy` or `lost_communications_policy` to `pause` or `return` as
required. `return` only prepares a return preview; execution still requires
operator approval. A communications watchdog is activated only when
`heartbeat_required` is true and expects `std_msgs/msg/Empty` on
`/operator_heartbeat`.

`monitor_map_freshness` defaults to `false`, so a pre-generated or slowly
updated MLS remains healthy after its first publication. Enable it only when a
deployment requires periodic traversability-map updates; `map_timeout` then
defines the maximum permitted interval.

Publish the MLS Map
```
ros2 service call /ugv_nav4d_ros2/map_publish std_srvs/srv/Trigger
```

Actions:

Save MLS Map as a file
```
ros2 action send_goal /ugv_nav4d_ros2/save_mls_map ugv_nav4d_ros2/action/SaveMLSMap filename:\ \'\'\
```

## Robot-specific configuration

No robot names are hard-coded; frames and topics are parameters with generic
defaults. `config/params.yaml` carries the ARTER values, the Artemis 2 values
live in `artemis2_launch/config/ugv_nav4d_artemis2_sim.yaml`.

| Where | Parameter | Default | Artemis 2 |
|---|---|---|---|
| planner | `robot_frame` | `robot` | `artemis2/base_link` |
| planner | `footprint_wheel_frames` | `[wheel_fl_link, wheel_fr_link, wheel_rl_link, wheel_rr_link]` | `[artemis2/FL_Wheel, artemis2/FR_Wheel, artemis2/RL_Wheel, artemis2/RR_Wheel]` |
| planner | `footprint_extra_frames` | `[]` | `[artemis2/base_link]` |
| planner | `operator_panel.controller_manager` | `/controller_manager` | `/artemis2/controller_manager` |
| planner | `operator_panel.navigation_controllers` | `[]` (no switch) | `[artemis_multi_axles_steering_controller]` |
| planner | `operator_panel.cmd_vel_topic` | `/cmd_vel` | `/artemis2/cmd_vel` |
| follower | `robot_frame` | `base_link` | `artemis2/base_link` |
| follower | `waypoint_photo_topic` | `/camera/image_raw/compressed` | robot camera topic |
| bag recorder (`nav_bag_recorder`) | `extra_topics` | `[/cmd_vel, /odom]` | `[/artemis2/cmd_vel, /artemis2/odometry, /artemis2/rko_lio/odom]` |

The `operator_panel.*` parameters are only *read* by the RViz operator panel
(from the `/ugv_nav4d_ros2` node, retried until the planner answers), so they
can be kept in the robot's planner config. The panel's controller group lists
and switches the controllers of `<controller_manager>/list_controllers` and
`<controller_manager>/switch_controller`; an empty `controller_manager`
disables it, an empty `navigation_controllers` list disables the
"Enable navigation set" button and the automatic activation on Execute/Resume.
Keys of the same name in the panel's section of the `.rviz` file override the
planner parameters (`navigation_controllers` is a comma-separated string there):

```yaml
- Class: ugv_nav4d_ros2::ugv_nav4d_ros2_operator_panel::OperatorPanel
  Name: UGV Nav4D
  controller_manager: /artemis2/controller_manager
  navigation_controllers: artemis_multi_axles_steering_controller
  cmd_vel_topic: /artemis2/cmd_vel
```

Optional panel section (RViz config keys only; all off by default, so a
config without them shows the panel unchanged):

| Key | Default | Effect |
|---|---|---|
| `readiness_topic` | empty (hidden) | std_msgs/String JSON `{"ready", "level", "problems", "statuses"}` (transient local): large READY / NOT READY banner pinned at the top with the problem list (all statuses in the tooltip); NOT READY when no update for 5 s |
| `escalation_topic` | empty (hidden) | std_msgs/String JSON `{"problem", "details", "tried", "robot_pose", "hint"?, "stamp", ...}` (transient local): red box with problem, details, what was tried, position and a hint (the message's `hint`, else a built-in text per problem code); "Acknowledge" hides it until the next one |
| `enable_bt_mission` | `false` | "Start mission (BT)": sends the waypoint queue (`/ugv_nav4d_ros2/waypoint_poses`, the last waypoint is the goal) as one `nav2_msgs/NavigateThroughPoses` goal, enabled with a non-empty queue and (if `readiness_topic` is set) READY; "Abort mission (BT)": cancels all goals of that action; feedback / result in the line below |
| `bt_mission_action` | `/navigate_through_poses` | action name for the two buttons |

```yaml
  readiness_topic: /artemis2/readiness
  escalation_topic: /artemis2/mission/escalation
  enable_bt_mission: true
```

`ugv_nav4d.launch.py` passes `main_param_file` to the bag recorder, so its
`extra_topics` go into a `nav_bag_recorder:` section of the same file. The
Jump-To-Robot tool's frame defaults to `base_link` (tool property). The bench
scripts `posture_publisher.py` (parameters `base_frame`, `wheel_frames`,
`tool_frame`) and `test_footprint_adaptation.py` (reads `robot_frame` and the
`footprint_*_frames` from the planner) follow the same rule.

## Goal snapping

Goals (`/ugv_nav4d_ros2/goal_pose`) and added waypoints
(`/ugv_nav4d_ros2/add_waypoint`) are always moved in z onto the drivable patch
of their grid cell. With `goal_snap_radius` > 0 a pose whose cell has no
TRAVERSABLE / PARTIALLY_TRAVERSABLE patch (or is not mapped) is also moved in
XY to the nearest drivable cell within that radius, if

- its ground lies within `goal_snap_z_tolerance` (default 1.0 m) of the
  requested ground height (same level; no jumping onto a bridge or floor
  above), and
- its allowed orientations (footprint/slope checked by the traversability
  generator) contain the requested heading.

The move is logged and appended to the planner status, e.g.
`Planning... (Goal moved 1.20 m from (x, y) to the nearest drivable cell (x', y'))`
and `3 waypoint(s) queued (Waypoint moved ...)`. Default 0.0 = off (previous
behaviour); recommended for Artemis 2: `goal_snap_radius: 2.0`.

## Partner / mission goal import

`mission_goal_import.py` brings goals from another frame (a mission or
partner map frame) into the planner:

```
# server: PoseArray topic + file service, results on a latched topic
ros2 run ugv_nav4d_ros2 mission_goal_import.py --ros-args -p source_frame:=partner_map
ros2 topic pub --once /mission_goal_import/goals geometry_msgs/msg/PoseArray "{header: {frame_id: partner_map}, poses: [...]}"
ros2 service call /mission_goal_import/import_file ugv_nav4d_ros2/srv/MissionFile "{filename: /path/goals.csv}"
ros2 topic echo /mission_goal_import/results   # JSON: accepted / rejected (+ reasons) / warnings

# one shot (exit code 0 = all accepted, 1 = some rejected/push failed, 2 = none accepted)
ros2 run ugv_nav4d_ros2 mission_goal_import.py --file goals.yaml --frame partner_map --clear
ros2 run ugv_nav4d_ros2 mission_goal_import.py --file goals.csv --dry-run
ros2 run ugv_nav4d_ros2 mission_goal_import.py --file goals.csv --no-push --mission-out /opt/workspace/missions/partner.txt
```

Goal files: CSV `x, y[, z][, yaw][, label]` per line (or a header row naming
`x,y,z,yaw,yaw_deg,label`), or YAML (a list of `{x, y, z?, yaw?, yaw_deg?,
label?}` / `[x, y, z?, yaw?, label?]`, optionally wrapped as
`{frame_id: F, goals: [...]}`). `z` is the ground height in the source frame;
without it the height comes from the traversability map. Goals without a yaw
face the next goal (`default_yaw_mode: next`) or 0 (`zero`). PoseArray z is
ignored unless `pose_array_use_z` is true; an all-zero quaternion means "no
yaw".

Each goal is transformed into the planner frame (`target_frame`, default the
planner's `world_frame`) via TF, or with `transform_mode: static` /
`tf_then_static` by `p = R(static_yaw) * p_src + static_offset`. It is then
validated: finite numbers; inside the trav map (`/ugv_nav4d_ros2/trav_map`, a
mapped cell within `map_tolerance`; a given z must match a surface within
`level_tolerance`); not in an active KEEP_OUT zone of
`/ugv_nav4d_ros2/operational_zones` (same level band as the planner). Goals
off drivable ground are accepted with a warning (the planner's
`goal_snap_radius` moves them) unless `require_drivable` is true. Accepted
goals are pushed one at a time to `/ugv_nav4d_ros2/add_waypoint` (confirmed
via `/ugv_nav4d_ros2/waypoint_poses`; `clear_queue_first` calls
`clear_waypoints` first; `push_to_queue: false` disables) at ground z +
`distToGround`, and/or written to `mission_file_out` in the
`UGV_NAV4D_MISSION_V2` format including the planner's current zones
(`mission_include_zones`), loadable with `/ugv_nav4d_ros2/load_mission`.

Partner frame with a datum (e.g. UTM): the planner frame is the partner frame
minus a datum `[x, y, z, yaw]` (origin and heading of the planner frame in the
partner frame, `p = Rz(-yaw) * (p_partner - (x, y, z))`). With the static TF
partner frame -> map published (the AMADEE launch does), the default
`transform_mode: tf` handles it; without TF use the `datum` parameter or
`--datum=x,y,z,yaw` (implies `transform_mode: static`; write it with `=` when
the first value is negative). A PLY map in the partner frame is loaded with
`mls_file_offset_x/y/z = -datum` and `mls_file_offset_yaw = -yaw`
(world = `Rz(mls_file_offset_yaw) * (p_file + mls_file_offset)`, computed in
double precision before the points become float; the yaw is .ply only).

## Live obstacle updates on a file-loaded map

With `load_mls_from_file: true` the a-priori map (e.g. a partner's survey PLY)
never changes, so obstacles that differ from reality (walls reaching further
into a corridor, new objects) are planned through again and again. With
`live_map_updates: true` the planner additionally consumes live scans from
`live_map_topics` (PointCloud2, any frame; transformed via TF at the scan
stamp), only points within `live_map_radius` of the robot and outside its own
footprint (+ `live_map_robot_margin`), processed at `live_map_rate` Hz and
skipped while planning/rebuilding.

`live_map_mode: overlay` (default, recommended) classifies each point against
the existing trav map: its ground is the highest trav node at or below it;
points between `live_map_obstacle_height` (<= 0: `maxStepHeight`) and
`robotHeight` above that ground are obstacle evidence, points within
`live_map_ground_tolerance` of it are free-ground evidence. A cell with at
least `live_map_min_points` obstacle points in `live_map_confirm_count`
consecutive updates becomes OBSTACLE, and the drivable nodes around it get
their headings re-checked against the robot footprint
(`robotSizeX/Y`, `footprintOffsetX`, `numYawSamples`) -> PARTIALLY_TRAVERSABLE
or INFLATED_OBSTACLE, like the generator's own obstacle rim. There is no
re-expansion, so the cost does not depend on the map size. Behaviour:

- Moving people/vehicles do not accumulate (consecutive confirmation); the
  local costmap handles dynamic obstacles.
- A confirmed cell seen as free ground (no obstacle points) in
  `live_map_clear_count` consecutive updates is cleared again. Cells not seen
  keep their state.
- Only cells that are drivable in the a-priori trav map are changed; a-priori
  obstacles are never cleared and unmapped cells are not added (use a
  TRAVERSABLE zone / regenerate for those).
- The overlay keeps the original node state, survives trav map rebuilds (zones,
  footprint updates, regenerate) and is removed with
  `ros2 service call /ugv_nav4d_ros2/clear_live_obstacles std_srvs/srv/Trigger`.
- Every change re-validates the pending/executing route: a route that now
  crosses an obstacle sets `/ugv_nav4d_ros2/route_valid` false and the mission
  status to PAUSED "Remaining route is no longer traversable; replan required".
- `/ugv_nav4d_ros2/live_map_status` (String) reports every update.

`live_map_mode: merge` merges points of voxels seen in `live_map_confirm_count`
consecutive updates into the MLS (adds evidence only, never removes a-priori
patches) and refreshes the trav map by a FULL expansion at most every
`live_map_merge_period` s. The planner is blocked during that expansion, so
it is only usable on small maps.

Measured on Langenaltheim (833 x 617 cells, 100k trav patches, Artemis 2
config, sim running on the same machine): full trav expansion 20-50 s (the
reason the overlay exists); overlay update with a 6k-point scan: classify ~1 ms,
overlay apply < 1 ms (12 cells / 80 nodes), planner map update 0.2-0.4 s,
trav map publish 0.1-0.2 s; merge mode: MLS merge 1 ms + full expansion 46-53 s.

Recommended for Artemis 2 (sim): `live_map_updates: true`,
`live_map_topics: ["/ground_segmentation/obstacle_points", "/ground_segmentation/ground_points"]`
(GSeg3D, frame `artemis2/base_link`; ground points provide the clearing
evidence) or `["/artemis2/velodyne/points"]` (frame `artemis2/velodyne`),
`live_map_radius: 15.0`, `live_map_rate: 1.0`, `live_map_confirm_count: 2`,
`live_map_clear_count: 3`.

## Bug Reports

To search for bugs or report them, please use GitHubs [Issue-Tracker](https://github.com/dfki-ric/ugv_nav4d_ros2/issues
