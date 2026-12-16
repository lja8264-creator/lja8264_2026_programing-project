# Withdrawn: finite-window continuation experiment

Rolled back at the user’s request. Validation after rollback: 1,824 tests passed; navigation build and private-domain traffic stop/resume integration passed. The original run_lattice_follow.sh stack is running with drive_enabled=true and auto_start=true. At the final check, MORAI had restarted and live vehicle/lidar input was unavailable, so actual departure could not be verified. The implementation and its replay tool are not active. Existing Pure Pursuit/PID and 2 m obstacle-gap changes remain. Historical observations follow.

# Road-boundary finite-window continuation

The recorded stop at ego (45.906, 1840.822), heading 0.873 rad, was `FINITE_PATH_BRAKING_LIMIT`. There was no active emergency latch or traffic stop. Inspection revealed that the raw global reference was **not** executable: full-body road validation returned `OUTSIDE_MAPPED_ROAD`. Its first invalid future body sample was about 8.25 m ahead, with further invalid samples through about 21.5 m. Yellow candidate colors denote occupancy only.

The asynchronous turn worker was requested for steering-limit failures but not this road-boundary failure. With no cached complete connector, the selector repeatedly held an exhausted finite remainder and did not request a replacement. The worker trigger now includes OUTSIDE_MAPPED_ROAD.

A single long solve could also spend the full 2 s budget without a feasible result. Road entry repair now tries local windows of 12, 16, 20 and 8 m with at most 0.6 s each, inside the original total solve budget. Preview extension is restricted to 0.25 m for these attempts. Successful geometry remains a proposal: current entry, physical curvature, road and moving/static occupancy validation still authorize it. A failed extension may retain only its complete revalidated stored prefix, with the original finite-end braking reserve. Subsequent finite connectors trigger further repair attempts. There is no road widening, collision exception, endpoint teleport or braking-limit removal.

Normal steering-limit fitting retains its previous longer horizon. This change targets the active asynchronous follow profile.

`tools/verify_finite_window_repair.py` replays the frozen recorded scene without ROS nodes, sockets or vehicle commands. It advances sampled poses through validated geometry; this is not a dynamic vehicle or fresh sensor replay. On the captured scene it generated eight positive-speed segments and regained a valid full 35 m global window after approximately 24 m. A 12 m local optimum failure was handled by the 16 m alternative. Live tracking still requires verification.

Validation completed: 53 focused turn/cache tests and the complete 1,826-test suite passed; private red/green control integration passed. The installed active stack was restarted at the recorded stop, and the existing destination was requested through the normal planner. Actual MORAI observation recorded 28.14 m of travel with entry repair seen in planner diagnostics, final measured speed 2.76 m/s and ACTIVE tracking. Curve speed reductions remained; this is passage of the affected segment, not a claim of a fully verified mission.

## Moving-entry handover refinement

Review of the first actual 28.14 m trace found a brief FINITE_PATH_BRAKING_LIMIT stop after about 11.73 m, followed by recovery. The segment passed, but this was not a stop-free result. Solver output could arrive after a moving vehicle had passed the source entry, and the 1 s retry delay consumed more of the finite prefix.

Moving repairs now preserve the already committed world-curve head and fit from a future anchor on that head, at least the configured solve-time travel plus 1 m when remaining geometry permits (minimum desired head 3 m). The head XY/yaw are copied into the worker and retained exactly. The returned combined curve still undergoes current entry, body, curvature, road and occupancy validation. Finite repairs retry after 0.1 s rather than 1 s; normal fitting retains its existing retry policy. No source timestamp, path end or safety permission is extended.

The recorded-scene moving-join check advances 6 m at 3 m/s during a synthetic 2 s solver delay and confirms that the stitched curve remains enterable with a positive finite-prefix speed cap. This is geometry replay, not a measured vehicle-dynamics result. `verify_finite_window_repair.py --check-moving-join` reproduces the check. Same-corner actual validation of this handover refinement is still pending.

## Manual arrival and entry repair

A manual arrival 6.3 m before the original stop exposed `ENTRY_MISMATCH` (0.76 m reference offset) in addition to the original boundary issue. The asynchronous repair trigger now includes entry mismatch when no avoidance pass is active. This only schedules a proposal; it does not relax entry tolerances or authorize an unchecked path. A controlled-worker regression covers scheduling and validation.

The parked body also extended about 0.12 m beyond the mapped boundary. No successful operator positioning record was produced. Live status subsequently became STALE and lidar reception timed out, so further actual motion and same-corner validation were not performed. The running stack remains preview-only (`drive_enabled=false`, `auto_start=false`).

Latest validation: 1,829 tests passed, navigation build passed, and frozen/moving-entry geometry replay passed. Live input resumed and an authorized automatic departure was attempted from (48.132, 1844.538), yaw 65.33 degrees. The attempt remained blocked with OUTSIDE_MAPPED_ROAD/STEERING_LIMIT and did not establish a successful drive. The front-left body sample lies approximately 0.064 m outside the mapped road. Entry repair returned no proposal there; static geometry checks found a feasible repair 2 m behind the current pose. No reverse maneuver was commanded. The automatic stack was stopped and restarted in preview mode. Same-corner stop-free validation remains incomplete.
