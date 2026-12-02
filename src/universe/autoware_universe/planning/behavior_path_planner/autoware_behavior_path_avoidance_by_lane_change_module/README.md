# Avoidance by lane change design

This is a sub-module to avoid obstacles by lane change maneuver.

## Purpose / Role

This module is designed as one of the obstacle avoidance features and generates a lane change path if the following conditions are satisfied.

- Exist lane changeable lanelet.
- Exist avoidance target objects on ego driving lane.

![avoidance_by_lane_change](./images/avoidance_by_lane_change.svg)

## Inner-workings / Algorithms

Basically, this module is implemented by reusing the avoidance target filtering logic of the existing [Static Object Avoidance Module](../autoware_behavior_path_static_obstacle_avoidance_module/README.md) and the path generation logic of the [Normal Lane Change Module](../autoware_behavior_path_lane_change_module/README.md). On the other hand, the conditions under which the module is activated differ from those of a normal avoidance module.

Check that the following conditions are satisfied after the filtering process for the avoidance target.

### Number of the avoidance target objects

This module is launched when the number of avoidance target objects on **EGO DRIVING LANE** is greater than `execute_object_num`. If there are no avoidance targets in the ego driving lane or their number is less than the parameter, the obstacle is avoided by normal avoidance behavior (if the normal avoidance module is registered).

![trigger_1](./images/avoidance_by_lc_trigger_1.svg)

### Lane change end point condition

Unlike the normal avoidance module, which specifies the shift line end point, this module does not specify its end point when generating a lane change path. On the other hand, setting `execute_only_when_lane_change_finish_before_object` to `true` will activate this module only if the lane change can be completed before the avoidance target object.

Although setting the parameter to `false` would increase the scene of avoidance by lane change, it is assumed that sufficient lateral margin may not be ensured in some cases because the vehicle passes by the side of obstacles during the lane change.

![trigger_2](./images/avoidance_by_lc_trigger_2.svg)

## Parameters

| Name                                               | Unit | Type   | Description                                                                                                                              | Default value |
| :------------------------------------------------- | ---- | ------ | ---------------------------------------------------------------------------------------------------------------------------------------- | ------------- |
| execute_object_num                                 | [-]  | int    | Number of avoidance target objects on ego driving lane is greater than this value, this module will be launched.                         | 1             |
| execute_object_longitudinal_margin                 | [m]  | double | [maybe unused] Only when distance between the ego and avoidance target object is longer than this value, this module will be launched.   | 0.0           |
| execute_only_when_lane_change_finish_before_object | [-]  | bool   | If this flag set `true`, this module will be launched only when the lane change end point is **NOT** behind the avoidance target object. | true          |

## Closed-site opposite-lane borrowing / 封闭园区对向借道

`avoidance_by_lane_change.enable_opposite_lane_borrowing` defaults to `false`.
When enabled, a safe same-direction lane change still has priority. If no safe
same-direction candidate exists, an independent planner can borrow an immediately
adjacent opposite-direction **road** lane and return to the original route lane.
It does not depend on the Simple LC module and does not change NormalLaneChange's
oncoming-object filtering or routing behavior.

### Execution contract

- Only shared painted/virtual boundaries (`line_thin`, `line_thick`, `virtual`)
  are accepted. Physical separators and unknown boundary encodings are rejected.
  Closed-site operation may cross painted solid lines; this is not a public-road
  traffic-rule implementation. Road shoulders are not candidates.
- Inverted lane geometry is used for planning; raw map direction and lane IDs
  remain available for object association. Inverted lane sections must connect;
  the complete tractor/trailer swept footprint must fit inside the lane union.
  Missing opposite sections, crosswalks and intersections reject the maneuver.
- RTC approves the outgoing and returning maneuver together. Target, route,
  trailer configuration or branch changes invalidate pending approval. Force
  activation cannot bypass the planner's safety gate. After commitment, safety
  return and braking do not require another approval.
- The outgoing path, reference lane and avoidance target are retained during
  execution. Target disappearance does not discard the maneuver. A recovery
  return is accepted only if it joins the measured offset and heading and
  passes the path geometry and motion checks.
  Otherwise, braking preserves the committed geometry.
- Return candidates check measured object outlines, strict endpoint clearance and
  downstream stop feasibility; see the return-clearance section below. Prediction-horizon
  checks remain disabled. Stops and slow motion are not replaced with an artificial minimum speed.
- New upstream speed limits are respected while retaining committed geometry.
  Stale perception/odometry, invalid configuration, geometry failure or exhausted
  planning budget blocks departure or triggers braking while committed.

### Parameters and trailer state

Both package and launch parameter files contain the same new configuration.
Edit the **launch-loaded** `avoidance_by_lane_change/avoidance_by_lane_change.param.yaml`
when using `autoware_launch`, and rebuild/install the launch package as required
by the workspace's install layout. New parameters are startup parameters.

The `opposite_lane` defaults are: maximum speed **2 m/s**, prediction horizon
**30 s**, temporal resolution **0.5 s**, time gap **3 s**, longitudinal/lateral
object margins **2/0.5 m**, clearance hold **1 s**, return buffer **5 m**, data
age limit **0.5 s**, planning budget **50 ms**, preparation **3 m**, minimum
shift length **5 m**, and road-boundary margin **0.1 m**. Shift geometry also
uses the existing lane-change lateral jerk and acceleration limits. The return
buffer starts after the estimated rear of the complete train clears the object.
Longer/slower maneuvers can be rejected by the 30-second horizon; such a rejection
is not permission to shorten the prediction or increase planning speed.

The `trailer.count` parameter defaults to `0` (unhitched tractor). For attached
trailers, set `trailer.count` and list their types from front to rear in
`trailer.ordered_types`; each type must have geometry under `trailer.types`.
A latched `/vehicle/status/trailer_configuration` message overrides the static
configuration when received. Unknown types in either source block borrowing.
Type geometry and hitch conventions match the common articulated-vehicle utility
and the Simple LC configuration (`default`, `wide`, `articulation`).

The configuration message contains trailer types, not measured hitch angles.
Trailer poses are therefore **kinematic estimates from measured tractor history**.
With trailers attached, the planner requires at least twice the estimated train
length of observed forward motion before departure. Ground-truth trailer pose
or articulation validation still requires a simulator/vehicle measurement source;
the footprint estimates do not establish physical trailer-ground-truth accuracy.

### Simulation and acceptance

Isolate the avoidance module in the planning simulator using:

```text
launch_avoidance_by_lane_change_module:=true
launch_static_obstacle_avoidance:=false
launch_simple_avoidance:=false
launch_simple_lc_avoidance:=false
```

Enable borrowing in the loaded YAML, use a map with shared-boundary opposite
road lanes, and approve the RTC request using the deployment's existing RTC
controls. The test driver publishes trailer configuration but does not bypass RTC.
Run from the workspace root, after launching the simulator:

```bash
python3 src/byd/obstacle_avoidance_limit_test/scripts/simple_avoidance_distance_test.py \
  --mode avoidance_by_lane_change --case-name opposite_left \
  --lock-mode steady_speed_lock --speed 2.0 --distance 25.0 \
  --intrusion 0.5 --shoulder right \
  --sample-sec 60 --record-bag --output-dir /tmp/opposite_left
```

Map-specific ego/goal coordinates may be passed with the existing driver options.
Use `--shoulder left` for the mirrored case, `--scenario adjacent_lane_occupied`
for a blocked corridor, target-loss scenarios for continuity, and
`--trailer-types default` (or multiple comma-separated types) for articulated
vehicles. Trailer scenarios need a forward-motion warmup before inserting the
obstacle. Use a fresh simulator for each acceptance case.

The driver adds `borrowing_*` CSV fields for minimum estimated body clearance,
estimated actual footprint violations, all-body return, COMPLETE event and maximum
planning time. Live `/rosout` is required; missing diagnostics are not treated as
successful evidence. `actual_*` in planner diagnostics means measured tractor
odometry with predicted trailer poses, not independently measured trailer poses.

ROS regression commands:

```bash
colcon build --packages-up-to autoware_behavior_path_avoidance_by_lane_change_module \
  --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON
colcon test --packages-select \
  autoware_behavior_path_avoidance_by_lane_change_module \
  autoware_behavior_path_lane_change_module \
  autoware_behavior_path_simple_lane_change_avoidance_module
colcon test-result --verbose
```

Build the other two packages with `BUILD_TESTING=ON` first if they are not already
built. ROS tests cover both borrowing sides, corridor gaps, prohibited crossing,
return-clearance and obstacle-stop feasibility checks, return-point extension, trailer envelopes/articulation,
same-direction priority, opt-in behavior and geometry-preserving braking.

Host-only checks (no ROS required):

```bash
g++ -std=c++17 -Wall -Wextra -Werror -pedantic \
  -Isrc/universe/autoware_universe/planning/behavior_path_planner/autoware_behavior_path_avoidance_by_lane_change_module/src \
  src/universe/autoware_universe/planning/behavior_path_planner/autoware_behavior_path_avoidance_by_lane_change_module/test/test_borrowing_math.cpp \
  -o /tmp/test_borrowing_math
/tmp/test_borrowing_math
python3 -m unittest discover -s src/byd/obstacle_avoidance_limit_test/test \
  -p test_opposite_borrowing_metrics.py -v
```

Before vehicle rollout, run the ROS suite, collision/return scenarios with oncoming
traffic introduced before and after departure, route/trailer changes during a
maneuver, and map-boundary/clearance validation against simulator ground truth.
The host-only checks do not substitute for ROS compilation or simulation.

## Closed-campus AGV profile

Select `avoidance_by_lane_change_profile:=campus_agv` explicitly in
`planning_simulator.launch.xml`, `logging_simulator.launch.xml`, or `autoware.launch.xml`.
The default profile remains available. The campus profile supports unhitched vehicles only;
borrowing candidates are rejected when attached trailers are reported. Acceptance uses an explicit
empty trailer configuration.

The profile searches 2.0, 1.5, 1.0 and 0.5 m/s candidates within the external velocity limit.
Each candidate includes its braking approach and recalculates shift geometry and kinematic
limits at the selected speed. A 50 m current-path corridor selector can request borrowing
without waiting for the static-avoidance module's `avoid_required` flag. Borrowing side and
approval identity are associated spatially across short tracker ID changes.

Return-point extension requires confirmed stationary objects, excluding pedestrians, bicycles
and motorcycles. Campus history uses `static_speed_threshold` (0.4 m/s by default) and the existing
`static_observation_time` (0.5 s in the campus launch profile). The current translation plus
rotation motion bound must also satisfy that speed cap. Sustained position changes restart
confirmation. Static confirmation additionally requires anchor-to-current displacement within
the speed cap over the observation interval, so a zero reported twist alone is insufficient.
The existing association/reset tolerance is unchanged; unconfirmed or moving blockers retain the committed geometry with braking until
a safe candidate becomes available. Initial borrowing target selection is unchanged. Path validation still rejects
unreachable upstream stops and invalid path geometry.

Campus settings use 1.0 m longitudinal margin, 0.3 m lateral margin, 0.1 m road-boundary
margin, 1.0 s temporal gap and 0.3 s clearance hold. Lane marking, intersection and crosswalk
semantics do not prohibit borrowing in this profile. Physical separators, connected road
geometry, full body sweep, steering and lateral jerk limits remain checked.

Delayed returns remain bounded by `max_return_extension_distance` from the first accepted endpoint
(20 m by default, 100 m in the current campus launch profile). Returning-stage
candidates use measured position/heading and committed local curvature, and search a longer
return, a lateral hold, or restoration toward the borrowed lane. Candidate commits are atomic;
failures retain the committed path with braking. The continuous-return search cursor survives
planning-budget exhaustion, so later candidates are reachable over successive cycles.

Run acceptance with ROS and this workspace sourced:

```bash
python3 src/byd/obstacle_avoidance_limit_test/scripts/run_campus_agv_acceptance.py --repeat 3
python3 src/byd/obstacle_avoidance_limit_test/scripts/run_campus_agv_replay.py \
  --bag /home/nvidia/autoware/log/20261105/161119_bag \
  --output-dir /home/nvidia/autoware/log/20261105/campus_agv/replay
```

The suite includes `moving_then_static`: a 0.3 m/s secondary obstacle keeps moving until
the ego has waited stationary for two seconds, then stops. Acceptance requires no extension
before static confirmation, followed by an actual endpoint extension and route arrival.
Passing and returning cases also check the first extension timestamp against the observation
interval. Missing measured clearance samples fail the new scenario.

Campus setup checks actual service response status and retries route setup up to five times
when the route is not yet SET, following the existing lane-admission harness. It never resets
the vehicle pose after route hand-off. The existing 150 s startup budget is also used to wait for the actual SET state, behavior
path and trajectory before preflight. Sampling and preflight timeouts and all acceptance
checks are unchanged; an unready setup still fails without publishing obstacles.

The dummy perception publisher keeps one in-flight object sample when its timestamped TF
lookup times out, retrying the same timestamp on the next timer cycle instead of chasing
`now` indefinitely. Object poses, TF and output headers use that retained sample; frames older
than one second are discarded. The 0.5 s TF lookup timeout and planner freshness checks remain
unchanged. `tf_retry-test` covers 0.65 s delayed TF recovery, moving-object timestamp consistency
and rejection of expired samples.

Each simulator case starts a fresh instance and keeps obstacle_stop and the planning
validator enabled. Results include commands, effective inputs, bag, measured trajectory
plot and `verdict.json`; any failed criterion stops the sequence. A/B edge-gap 5 m tests
safe passage; separate passing/returning cases require an actual downstream endpoint shift.
The blocked case requires no arrival and a stationary, collision-free vehicle. Simulation
success is required before vehicle rollout; a safe candidate during bag replay is not a
closed-loop vehicle validation.

The campus acceptance policy checks safe avoidance and route arrival. Recorded latency
violations are retained in `recorded_validation.invalid_fields` for diagnosis and do not fail
acceptance; other trajectory validity failures remain gating. Validator settings are unchanged.

The campus launch profile keeps the combined map bounds and disables the generic
curvature-based dynamic drivable-area expansion. The borrowing planner already validates
the full body sweep inside those bounds; expanding them again adds no borrowing space and
can block the planning chain. The default profile keeps its original expansion settings.

Campus candidate outputs include the existing lane-change finish buffer after the return
endpoint. This prevents downstream path-end stopping from stopping the vehicle just before
the completion gate. Real upstream stop constraints remain active; endpoint clearance and the
configured extension limit are checked as described below.

Unhitched campus history sampling uses odometry timestamps and the configured speed cap
to distinguish reachable progress from a pose jump. Current-pose/path continuity and freshness
checks remain active. Trailer sampling retains its dense-history requirement.

## Opposite-lane borrowing: return clearance

The borrowing planner checks a candidate before committing it and on every execution update.
It projects the complete perceived obstacle polygon onto the reference path; world x is only
used in diagnostics. Bounding boxes, cylinders and arbitrary footprint polygons use the same
shape conversion as `obstacle_stop`.

A return candidate must satisfy both conditions:

- The return endpoint is strictly more than `return_end_clearance` (at least 10 m) from each
  relevant obstacle outline. When an obstacle requires extending the maneuver, the new endpoint
  must be beyond its far contour in the direction of travel.
- No measured obstacle causes a predicted stop before the return endpoint plus
  `return_completion_buffer`. The query includes the portion after the output path endpoint
  needed to detect an early stop, using the downstream trajectory extrapolation utility.

The check reuses `autoware_motion_velocity_planner_common` trajectory polygons and collision
points, including the vehicle's bumper offset and off-tracking. It conservatively uses the
largest configured static stop and class lateral margins. The standard behavior-planning launch
loads the **same** `obstacle_stop` and motion-velocity configuration files into the behavior path
planner. These settings are loaded at initialization; restart planning after changing them.
This is a conservative candidate feasibility check, not a replacement for downstream filtering,
stop-point hysteresis, moving-object prediction or velocity smoothing.

For an extension, the return start moves beyond the far outline with room for the vehicle/train
tail and longitudinal margin. The end moves beyond the contour clearance and feasible return
length. A candidate encountering another blocking object advances both requirements before
searching again. UUIDs are diagnostic identifiers, not a reason to skip an already handled object.
Already committed geometry is replaced only after all candidate checks succeed. If no candidate
fits the corridor, kinematics, planning budget or extension limit, braking retains the committed
path and reports the rejection reason.

Parameters under `avoidance_by_lane_change.opposite_lane`:

| Parameter | Default | Meaning |
|---|---:|---|
| `borrow_completion_margin` | 5.0 m | Campus AGV: minimum reference-path distance from the vehicle front at completed outbound shift to the nearest point of the target outline; combined with `longitudinal_margin` using the larger value |
| `return_end_clearance` | 10.0 m | Strict point-to-outline clearance; values below 10 are rejected |
| `return_clearance_buffer` | 0.2 m | Extra clearance when seeding a new endpoint |
| `return_completion_buffer` | 1.0 m | Travel allowance for settling and completion confirmation |

For `campus_agv`, the outbound shift ends no later than the obstacle outline's near arc
minus the configured vehicle front offset and effective completion margin. Its start is
placed a full speed-dependent shift distance earlier. Both endpoints round toward earlier
reference-path samples. `prepare_distance` is the minimum approach before the shift begins;
if it cannot be met, planning tries the next lower candidate speed and then waits/stops if
none fits. Other profiles retain the existing start at ego arc plus `prepare_distance`.

`max_return_extension_distance` remains measured from the original endpoint, including repeated
extensions. Unrelated roadside objects outside the relevant lane/trajectory do not trigger an
extension. Trailer footprints are additionally checked for collisions before completion.

### Validation

Run the package build and the functional tests:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
colcon build --packages-select autoware_behavior_path_avoidance_by_lane_change_module \
  --symlink-install --cmake-args -DBUILD_TESTING=ON
ctest --test-dir build/autoware_behavior_path_avoidance_by_lane_change_module \
  -R '^(test_lane_intrusion|test_opposite_lane|test_borrowing_math|test_autoware_behavior_path_avoidance_by_lane_change_module)$' \
  --output-on-failure
```

The regression suite includes the November 18 recorded long-obstacle shape and orientation on a
negative-x road fixture, a centre beyond the original return endpoint, exact 10 m clearance,
larger downstream stop margins, updated outlines with the same UUID, consecutive obstacles,
rotated roads/footprints, trailer collisions and rejection without modifying committed geometry.
A fixture based on a recorded shape is not a full rosbag replay or on-vehicle acceptance test.

### Fallback when borrowing is unavailable

Before commitment, missing or ambiguous opposite-road topology releases the borrowing request.
An existing uncommitted candidate retires through the normal module-success transition,
clearing its RTC state and returning the upstream path without adding a borrowing stop.
This lets lower-priority static avoidance run under the unchanged slot policy. Temporary
safety failures still wait and brake; committed maneuvers retain ownership.

### Forward route lane admission

Before either target-selection branch requests a lane change, the perceived object's unexpanded
2D polygon must overlap a current route lane by more than `1e-6 m²`. The overlap must project
ahead of the ego and within the reference path and `attention_distance`. A boundary touch alone
does not qualify. Invalid object or lane geometry rejects a new request; the existing downstream
collision stop remains active. Rejections include a throttled object UUID and reason in the
planner log. Targets that have already committed to a borrow keep the existing safety and
completion lifecycle.

Run the closed-loop admission acceptance on `hy_1031` with a fresh simulator and ROS domain for
each iteration:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 src/byd/obstacle_avoidance_limit_test/scripts/run_lane_admission_acceptance.py \
  --repeat 3 --domain-base 180 --output-root artifacts/lane_admission_acceptance
```

The runner stops on the first failure. Each case saves launch and test logs, input settings,
map and module hashes, a rosbag, state timeline, actual trajectory plot and `verdict.json`.
The top-level `summary.json` lists every completed iteration. The existing campus scenarios
remain available through `run_campus_agv_acceptance.py --repeat 3`.
