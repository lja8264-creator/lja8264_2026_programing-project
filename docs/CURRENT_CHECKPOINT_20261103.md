# Current code checkpoint — 2026-11-03

The recent finite-window stitching and small map-boundary re-entry experiments were withdrawn. The committed planner retains the earlier executable-path flow with Pure Pursuit/PID, the requested 2 m obstacle-gap policy, dynamic-obstacle prefix validation, bounded noncontact stop recovery and control-input queue/detector timing improvements. No experimental re-entry road exception is active.

After rollback, live MORAI feedback reported ACTIVE tracking with measured speed about 31.8 km/h on the then-current route. This is a departure/tracking observation, not verification of the original stopped corner, all obstacles or an entire stop-free route. Entry mismatch, steering feasibility and corner speed holds still require route-specific validation.

The current simulator session uses `./run_lattice_follow.sh emergency_braking_enabled:=false` at the user's request. This is a per-run choice; the committed launch default remains true. The switch disables the independent braking supervisor, including its speed ceiling and latch; it does not bypass route, road, collision, freshness or traffic-light checks. See [switch details](SIM_EMERGENCY_BRAKING_SWITCH.md).

Code/configuration, tests, tools and documentation are stored. Model weights, datasets, simulator assets, runtime observations and training outputs are excluded. Earlier dated validation notes describe their own historical versions and are not current complete-route success claims.

Before upload, the sourced ROS workspace full suite passed: 1,824 tests. The rollback-focused checks passed 117 tests. Build and private traffic stop/resume integration had also passed. No vehicle commands were sent by these regression tests.
