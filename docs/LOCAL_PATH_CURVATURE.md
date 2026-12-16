# Local lattice curvature

The lattice-follow profile uses a 13 m quintic lateral transition (previously 16 m). Candidates reach the same lateral offsets over a shorter distance, increasing curvature in the lane-change portion. Horizon and candidate spacing are unchanged. The global map reference is unchanged.

The setting is `lattice_inspector.ros__parameters.transition` in `src/morai_bringup/config/lattice_follow.yaml`. It applies when the lattice-follow profile is loaded at node startup. Existing speed-dependent transition sizing can choose a longer executable maneuver; physical steering, road, collision and tracking checks still validate each proposal. This configuration change does not restart an active mission.

Straight-reference comparison (same 35 m horizon and 1.3 m spacing): peak curvature at lateral offsets 1.3/2.6/3.9 m changes from 0.02901/0.05699/0.08317 to 0.04376/0.08513/0.12305 1/m. All seven candidates pass the existing geometric gate. A 12 m transition was rejected for this profile because the outer candidates exceeded the existing 0.13 1/m nominal limit. These are generated-geometry results, not actual vehicle tracking verification.

The avoidance trigger floor is explicitly 19.5 m, preserving the former 16 m transition plus 3.5 m front envelope. Speed-dependent braking can still require a larger trigger distance.

Validation on 2026-11-08: 35 focused lattice/transition checks and all 2,212 sourced-workspace tests passed. Bringup build passed and the installed profile contains transition=13.0, trigger floor=19.5. No actual vehicle drive or running-session restart was performed for this change.
