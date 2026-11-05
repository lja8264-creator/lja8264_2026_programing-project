# Rolling navigation

Stage 2 now enables `lattice_inspector.rolling_planner_enabled` in
`src/morai_bringup/config/lattice_follow.yaml`. Stage 1 remains advisory.
The ROS-free coordinator is `morai_navigation/rolling_route_core.py`.
Existing sensor calibration, topics and the single path tracker are retained.

## Speed-dependent candidate length

Candidate length starts at 28 m and grows by four seconds of measured-speed
travel, up to 100 m. The measured-speed braking distance, configured reaction
time, front extent and endpoint reserve provide an additional lower bound.
With the driving configuration's 1 m/s² planning deceleration, representative
steady lengths are 28 m at rest, about 39 m at 10 km/h, 61 m at 30 km/h, and
100 m at 50 km/h. Acceleration lengthens the window immediately; deceleration
shortens it at no more than 3 m/s. The destination still caps actual length.

Advisory candidates use the same policy as executable selection. Observation
lookahead remains 100 m (bounded by the remaining route), independently of
candidate length. When every corridor is blocked, long curves compare the
usable distances, but the selected execution geometry is cropped and checked
again for the current speed window. A distant red advisory tail cannot veto
a fully validated near global window. The `rolling_planner` diagnostic exposes
`candidate_horizon_m`, `observation_horizon_m` and `comparison_forward_m`.

## Selection and execution

- GLOBAL follows the original route. APPROACH follows its checked portion
  toward a distant obstacle and starts avoidance before reaching it.
- AVOID selects a connected, pose/yaw-anchored lateral curve. Thirteen lateral
  positions include the gaps between the original seven slots. A 0.75 m
  collision margin reserves lateral tracking error on avoidance/return curves;
  map/body/entry/curvature checks still apply.
- PROGRESS compares usable **forward route distance** when complete passes
  are blocked, then uses side continuity to break ties. It executes a checked
  finite prefix and searches again as observations change. An occupied tail
  is never published as executable geometry.
- RETURN joins the original lane after passing the current encounter and
  validating the complete join. Valid world curves are retained during a pass
  instead of reshaping the steering reference every cycle.

There is no synchronous corner optimization in this selection flow. Existing
turn fitting runs in its geometry worker. The independent executor checks the
latest observations at a configured 50 ms period and accepts candidates on
receipt. Search failure or bounded calculation delay retains the previous
curve only while current validation succeeds. Manual stops and actual invalid
inputs are not converted into permission to move.

RViz's blue `Validated execution path` now comes from `/planning/local_path`,
after executor acceptance. Planner proposals remain yellow. The planner's
decision JSON includes `rolling_planner` phase, usable distance, selected
offset and processing time; selection diagnostics retain their timing fields.

## Verification

`pytest -q`: 1927 passed, 58 skipped. Regression cases cover global following,
early approach, all-blocked longest corridor, gaps against an actual MGeo lane
boundary, tracking margin, world-curve retention, return, executor fallback,
speed-dependent length, gradual shrink, braking coverage and advisory agreement.

Private-domain ROS/UDP vehicle checks passed with a requested maximum of
50 km/h (actual corner speed is profiled):

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
/usr/bin/python3 tools/verify_lattice_follow.py --speed-kmh 50 --require-continuous
/usr/bin/python3 tools/verify_lattice_follow.py --speed-kmh 50 --require-continuous --progressive-wall
```

The first passed an obstacle, returned to the route and reached 75 m without
an intermediate controller stop or collision. The second progressed from a
fully blocked initial scene and continued when the wall disappeared at 10 m.
Both retained motion through a deliberate 0.65 s planner pause. The fixture
holds acceleration between UDP packets to model acceleration-mode commands.

Before the speed-dependent window change, selection-only replay on three recorded scenes took 207–252 ms versus
546–746 ms for the prior selector in the same run. This excludes classification,
ROS transport and controller preview; it is not a full pipeline latency claim.
Synthetic results do not establish actual MORAI obstacle avoidance performance.

Launch the built code with `./run_lattice_follow.sh` or `./run_all.sh`.
An already running Python node needs a restart to load the new coordinator.
Legacy selector comparisons can set `rolling_planner_enabled: false` in the
Stage 2 YAML, then rebuild/restart. Do not start concurrent navigation sessions.

## Adjacent lane entry update (2026-11-05)

Earlier avoidance, bounded low-speed short entries, checked finite shape prefixes and committed-path retention are documented in [ROLLING_ADJACENT_LANE_ENTRY.md](ROLLING_ADJACENT_LANE_ENTRY.md). Verification distinguishes closed-loop replay from live MORAI input readiness.
