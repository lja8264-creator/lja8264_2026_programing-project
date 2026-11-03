# Pure Pursuit / PID control (2026-11-02)

`./run_lattice_follow.sh` loads `src/morai_bringup/config/lattice_follow.yaml`.
No additional command publisher is needed: `path_tracker` owns lateral Pure Pursuit and the speed target; `vehicle_command_bridge` owns longitudinal PID and MORAI UDP output. Preview-only launch defaults remain unchanged.

## Interfaces and units

- `/vehicle/state` (`CmdAndPoseVel`): fresh measured longitudinal speed in m/s; PID elapsed time uses its source `header.stamp`, not repeated bridge timer calls.
- `/vehicle/control_cmd` (`VehicleControl`): target speed m/s and steering angle rad, in the existing map/frame contract.
- Bridge acceleration mode: MORAI type 3 signed acceleration m/s². Stop and guardian retain type 1 brake priority.
- `/safety/status`: `speed_pid` contains P/I/D, acceleration, measured/target speed and source elapsed time when PID is enabled.

## Lateral configuration

`Ld = min(12, 2 + 0.55 * abs(speed_mps))` metres. On a curve, the existing curvature window limits Ld to `0.35 / abs(curvature)` with a 1.5 m floor. At 50 km/h, straight-path Ld is 9.64 m; at 20 km/h it is 5.06 m before the curvature limit. Wheelbase, steering sign, physical limits and normalized steering rate 2/s are retained.

The same settings reach global, avoidance and return followers and the guardian's controller rollout. The previous time coefficient was 0.8 s and curve preview angle 0.5 rad. A shorter preview improves tight-curve tracking in the offline comparison; it still requires actual MORAI route validation for vehicle lag and localization error.

Speed targets remain 50 km/h on clear straights with existing curvature/obstacle/traffic constraints. Steering angle alone does not introduce a new speed reduction. Existing corner preview anticipates braking on road curvature.

## Longitudinal configuration

Enabled in the follow profile: Kp=1.2, Ki=0.25, Kd=0.08. Integral contribution limited to ±0.35 m/s², measured-speed derivative low-pass time constant 0.15 s. Normal acceleration range -2 to +1 m/s².

Derivative is on measurement to avoid target-step derivative kick. Conditional integration prevents saturation windup; overspeed cannot produce positive acceleration. Significant target reductions clear integral memory. Stops, map changes, invalid observations, timestamp reversal or gaps over 0.3 s reset PID memory. Duplicate timestamps do not accumulate integral or derivative. UDP send failure also clears memory. Red lights, stale inputs and independent collision braking keep priority over PID.

Reference design: [ROS control PID](https://control.ros.org/master/doc/api/classcontrol__toolbox_1_1Pid.html), [Nav2 Pure Pursuit configuration](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/controller_plugins/configuring_regulated_pp/).

## Validation

`tools/verify_pp_corner_model.py` is an offline bicycle model only (no ROS or sockets). It compares 20 km/h 90-degree bends of radius 10/15/25 m and a 50 km/h, 35 m long, 3.5 m lateral lane transition. It includes normalized steering slew but no measured MORAI steering lag. Output: `verification/pp_corner_model_20261102.json`; selected profile is `short`.

Maximum center-path error before → selected: 0.244→0.121 m (R10), 0.310→0.190 m (R15), 0.183→0.120 m (R25), 0.338→0.228 m (lane transition). These are model results, not actual MORAI driving measurements.

`tests/test_speed_pid.py` checks saturation, duplicate source timestamps, resets, derivative kick and a lag/constant-drag plant. `tests/test_acceleration_bridge.py` captures encoded packets to verify PID and stop priority without sending commands. The existing private-domain stopline integration checks red stop and green departure with the follow profile.

Final verification: 1,751 tests passed (128.39 s), three packages built, and the isolated red/green integration passed with a 0.909 m bumper gap. The first suite run overlapped the switch to symlink installation and two subprocess import checks used the old package path; after re-sourcing the completed installation all tests passed.

The actual navigation stack was restarted and live parameter services confirmed PID enabled and identical tracker/guardian pursuit values (`verification/pp_pid_live_parameters_20261102.json`). Current live state is stationary, waiting for a valid global path; no actual corner driving result is claimed for this tuning. Camera perception was left running.
