# VASCO Navigation Runtime Measurements

This report records one runtime observation of the VASCO simulation pipeline on the
hardware listed below. It is a snapshot of this setup, not a benchmark guarantee or
a claim that the navigation stack has no timing problems.

## Test setup

- ROS 2 Humble; `ROS_DOMAIN_ID=6`; Cyclone DDS (`rmw_cyclonedds_cpp`)
- Linux x86_64, kernel `6.8.0-149-generic`
- CPU: Intel Core i9-13900K, 32 online logical CPUs
- GPU: NVIDIA GeForce RTX 4090, 24 GB VRAM, driver `580.178.04`
- System memory: 62 GiB
- Gazebo world: Baylands
- The seven processes below were started with the existing workspace configuration.
  No controller, costmap, planner, TF, or perception parameters were changed for
  this measurement.

## Pipeline commands

Run each command in its own sourced ROS 2 environment/terminal as appropriate:

1. `ros2 launch osm_bringup bringup.launch.py`
2. `ros2 launch map_bringup map.bringup.launch.py`
3. `ros2 launch diff_bot diff_bot_gazebo.launch.py`
4. `ros2 launch vasco vasco_navigation.launch.py use_sim_time:=True 2>&1 | tee nav.log`
5. `ros2 run osm_planner planner --ros-args --params-file /root/refactor_vasco/osm_ws/src/osm_graph/config/osm.yaml`
6. `ros2 launch lidar_terrain_segmentation lidar_terrain_segmentation_husky.launch.py`
7. `ros2 launch yolo_pipeline_launcher pipeline.launch.py`

The ROS graph was checked before startup and no stack nodes were running. During
Gazebo startup, the spawn child logged that `_robot` already existed and exited;
the world robot and its sensor plugins nevertheless produced data, so the
navigation observation proceeded. This startup condition should be resolved or
explained before treating future runs as directly comparable.

## Goal and observed outcome

- Published a `map`-frame goal at `(x=3.0 m, y=3.0 m)` with quaternion
  `(z=0.5843, w=0.8115)`.
- The OSM planner projected the requested point to approximately `(2.76 m, 3.23 m)`.
- A `/navigate_to_pose` action was observed executing after the goal publication.
  The exact mechanism connecting the `/goal_pose` publication to the action was
  not traced in this measurement.
- The route planner reported replanning after the matched pose was off-route and
  later reported a combined route length of about `94.6 m`. Thus, this was not a
  short physical route despite the nearby-looking goal coordinates.
- The action was still executing at the end of observation; the goal was canceled
  for safe shutdown (action status `5`, canceled). Goal success was **not**
  observed. The last route-status message still showed `active: true` and
  `consumed: false`.

## Topic rates

Rates below are approximate ranges observed while navigation was active. They
were sampled under simulation load and should not be interpreted as guaranteed
steady-state rates.

| Topic | Observed rate | Notes |
|---|---:|---|
| `/cmd_vel` | `19.955–20.008 Hz` | Inter-message intervals about `47–53 ms` |
| `/local_plan` | `19.99–20.00 Hz` | Intervals about `47–52 ms` |
| `/depth_camera/image_raw` | `20.5–22.8 Hz` | Variable intervals, about `19–83 ms` |
| `/road_mask/occupancy_grid` | `21–22.8 Hz` | Incoming segmentation output |
| `/road_mask/costmap` | About `21 Hz` | Costmap-side output |
| `/velodyne_points` | `7.04–7.13 Hz` | Intervals about `110–147 ms` |
| `/terrain/non_ground_points` | `6.98–7.07 Hz` | Intervals about `108–165 ms` |
| `/matched_pose` | `7.04–7.09 Hz` | Below the configured 10 Hz publish rate in this run |
| `/lidar_costmap_inflated` | About `7.1 Hz` | LiDAR-derived costmap output |
| `/yolo_costmap` | About `3.51 Hz` | YOLO costmap output |
| `/route_segments` | Event-driven | No continuous-rate value was obtained |

## OSM planner accuracy and route-generation performance

The requested map goal was `(3.0, 3.0) m`; the planner projected it to about
`(2.76, 3.23) m`. The planar snap distance is:

`sqrt((3.00 - 2.76)^2 + (3.00 - 3.23)^2) ~= 0.33 m`

This is the distance from the requested goal point to the planner's projected
point, **not** a measurement of OSM map accuracy or localization accuracy. No
surveyed reference point was available for an absolute accuracy comparison.

Observed route-generation events:

- The planner first reported a `34.90 m` path across 2 segments.
- After the matched pose was reported off-route, it replanned an `83.78 m` path
  across 5 segments.
- A later Nav2 planner diagnostic reported a combined route length of about
  `94.6 m` to the goal.
- At the end of the captured Nav2 log, there were `300` “Passing new path to
  controller” messages. An earlier count during observation recorded about `200`
  VASCO global-planner path-generation messages; the log counts were taken at
  different points and are not directly interchangeable.

This demonstrates that route replacement occurred repeatedly, but route-planning
execution latency, per-request CPU time, and a stable route-generation rate were
not instrumented. The path lengths also changed as the matched pose and route
changed, so these values should not be read as a planner benchmark or as evidence
that any particular replan was incorrect.

## Localization accuracy and sensor-fusion performance

No ground-truth robot pose or surveyed trajectory was recorded. Absolute position
error, orientation error, drift, and localization RMSE therefore cannot be
calculated from this run.

Available localization and input/output observations:

| Measurement | Observation | Interpretation |
|---|---:|---|
| `/matched_pose` rate | `7.04–7.09 Hz` | Below the configured 10 Hz publish rate in this run |
| `/velodyne_points` rate | `7.04–7.13 Hz` | LiDAR input rate observed during sampling |
| `/terrain/non_ground_points` rate | `6.98–7.07 Hz` | Segmentation output approximately followed LiDAR rate |
| `/depth_camera/image_raw` rate | `20.5–22.8 Hz` | Camera input rate observed during sampling |
| `/road_mask/occupancy_grid` rate | `21–22.8 Hz` | Road-mask output rate |
| `/lidar_costmap_inflated` rate | About `7.1 Hz` | LiDAR-derived costmap output |
| `/yolo_costmap` rate | About `3.51 Hz` | YOLO-derived costmap output |

During the run, matched-pose samples changed from an initial observation near
`(-1.29, -1.12) m` to around `(-46, -49) m`, then later moved toward
`(-15, -16) m`; the initial global odometry observation was around
`(-52, -53) m`. These are observations from different times, not simultaneous
pose pairs or a validated error calculation. The trajectory change and the
unexpectedly long route merit a repeatable, ground-truth-backed localization test.

Sixteen LiDAR-layer TF extrapolation-into-the-future warnings were recorded.
The YOLO costmap layer's measured TF lookup times were short (local maximum
`0.0387 ms`; global maximum `0.0232 ms`), but those timings do not measure sensor
message age, end-to-end fusion latency, synchronization skew, or the LiDAR
layer's failed TF lookups. Consequently, this run characterizes topic throughput
and selected callback timings, not sensor-fusion accuracy or end-to-end latency.

## Navigation success and path-following performance

This was one unfinished navigation trial, not a completed success/failure trial:
the action was executing when observation ended and was canceled for safe
shutdown. The last feedback reported approximately `5.18 m` remaining, while
route status still showed `active: true` and `consumed: false`. Goal success was
not observed; time-to-goal and a navigation success rate are therefore not
available.

Path-following and controller-adjacent observations during the run:

- `/cmd_vel` ran at approximately `19.955–20.008 Hz`; `/local_plan` ran at
  approximately `19.99–20.00 Hz`.
- The Nav2 log contained `300` path handoffs to the controller and `136`
  FollowPath action-handle abort warnings. This is roughly 0.45 abort log entries
  per path-handoff log entry, but it is only a ratio of log counts—not a
  per-path failure probability or a causal relationship.
- The controller did not log a “Control loop missed its desired rate” warning
  during this capture. Full controller-cycle and path-tracking error distributions
  were not recorded.

No ground-truth trajectory was available to calculate cross-track error,
along-track error, heading error, overshoot, or path completion percentage. The
goal was canceled, and the reported route changed during the trial, so these
measurements do not establish successful or accurate path following.

## Controller and costmap observations

The controller is configured for a nominal 20 Hz loop, or a 50 ms cycle budget.
`/cmd_vel` was published near that rate. There were **zero**
`Control loop missed its desired rate` warnings in the captured Nav2 log.
However, the complete controller-loop duration was not independently measured in
this run, so the topic rate and absence of warnings do not prove that every
controller cycle met its deadline.

YOLO-layer timing summaries are summarized here as ranges across the periodic
log batches. The `n` sample counts are the totals represented by those batches;
the p95 ranges are ranges of each batch's p95, not a recomputed pooled p95.

| Costmap | Timing field | Samples / batches | Batch median range | Batch p95 range | Maximum observed |
|---|---|---:|---:|---:|---:|
| Local | Mutex hold | 3,872 / 77 | `0.238–0.475 ms` | `0.262–0.662 ms` | `0.724 ms` |
| Local | Mutex wait | 3,872 / 77 | `0.000278–0.000383 ms` | `0.000424–0.000685 ms` | `0.00302 ms` |
| Local | TF lookup | 3,872 / 77 | `0.00421–0.00932 ms` | `0.00542–0.01085 ms` | `0.0387 ms` |
| Global | Mutex hold | 1,164 / 75 | `1.474–3.304 ms` | `1.885–4.268 ms` | `4.268 ms` |
| Global | Mutex wait | 1,164 / 75 | `0.000180–0.000405 ms` | `0.000363–0.005223 ms` | `0.005223 ms` |
| Global | TF lookup | 1,165 / 75 | `0.00366–0.01014 ms` | `0.00744–0.02317 ms` | `0.02317 ms` |

These are YOLO-layer instrumentation measurements, not measurements of all
acquisitions of the DWB master costmap mutex. They show that the instrumented
YOLO-layer waits and holds were small in this run; they do not identify every
possible lock holder or explain the previously reported long DWB waits.

Additional Nav2 log counts for this run:

- `300` messages passing a new path to the controller
- `136` FollowPath action-handle abort warnings
- `16` LiDAR-layer TF extrapolation-into-the-future warnings

These counts indicate path/controller churn and TF timestamp warnings during the
observation, but do not by themselves establish the cause of either behavior or
their effect on controller timing.

## Resource snapshot

These are point-in-time observations during the run, **not** averages:

- `gzserver`: approximately `85%` CPU and `4.16 GiB` resident memory
- YOLO node: approximately `23%` CPU and `1.95 GiB` resident memory
- GPU utilization: approximately `16–20%`; GPU memory approximately `3.1 GiB`
- Root filesystem was approximately `96%` used, with roughly `76 GiB` available

Resource values vary with simulator state and host activity. The CPU percentages
are process snapshots, not normalized system-wide utilization measurements.

## Interpretation and limitations

- This run did not reproduce the controller missed-rate warning, so it cannot
  support a root-cause claim for the warnings reported in other runs.
- The controller-loop and `computeVelocityCommands()` durations were not captured
  as complete per-cycle distributions here. Neither were all acquisitions of the
  exact DWB master-costmap mutex or the identity of its lock holder.
- The YOLO-layer timing values cover only the instrumented layer code. They should
  not be generalized to all costmap plugins or Nav2 code paths.
- Topic-rate and resource values are approximate measurements taken under one
  loaded simulation run; there was no controlled before/after comparison.
- The goal was canceled before reaching a terminal result, and the reported route
  length was unexpectedly long. Navigation success and route correctness were not
  validated.
- The run was active for roughly 6 minutes 49 seconds at shutdown based on the
  launcher process-age snapshot. The topic-rate sampling windows were shorter and
  are represented only by the approximate ranges above.

## Reproduction notes

1. Use the same workspace revisions, ROS 2 distribution, middleware, map/world,
   parameter files, and hardware conditions.
2. Confirm that no previous simulation or navigation nodes are running.
3. Start the seven commands above and wait for all nodes to become active.
4. Publish the same map-frame goal and record topic rates over a stated window.
5. Capture the Nav2 log, including controller warnings, path handoffs, TF warnings,
   and YOLO-layer timing summaries. Record CPU/GPU/memory samples with their
   timestamps rather than treating point snapshots as averages.
6. Record the action result and route status. Cancel an unfinished goal before
   shutting down the launch processes.
7. Compare runs only when their goal, route, simulation load, and measurement
   windows are comparable.
