# Collision-prefix approach gap

The follow profile sets `obstacle_follow_gap_m: 2.0` on both `lattice_inspector` and `local_path_executor`. Default 0 preserves the original policy for other launches.

Distance is ego front bumper to the obstructing object's occupied rear boundary. A collision-truncated endpoint already includes ego front extent and the collision margin. Previously, finite-prefix braking reserved another full front extent (3.5 m). Enabled policy instead reserves `max(0, target_gap - collision_margin)` at that already collision-checked endpoint. Path sampling can add up to a sample of spacing. This is a nominal near-stop gap, not a promise of a 2 m gap at all speeds.

A committed local path with an occupied future tail may retain its fully revalidated collision-free prefix inside the ordinary lane-change trigger range when the new gap policy is enabled. The finite-prefix speed must still accommodate measured speed; the complete road, body and moving-object trajectory checks still apply. Ordinary finite windows, turn/return search endpoints and actual destinations retain their original respective braking rules. No object or unsafe path tail is ignored.

Reaction reserve (0.85 s in the active profile), nominal braking, moving-object prediction, independent emergency supervision and traffic-light constraints remain authoritative. This is not a relative-speed ACC controller and does not guarantee 2 m tracking behind a moving lead car; a higher-speed or uncertain lead requires more space. This change does not disable avoidance when an executable alternate is needed.

Verification includes low-speed occupied local-tail retention, unsafe closing/current-body rejection, unchanged unknown-window reserve, and an offline collision-prefix plus actual SpeedPID approach. The latter stops at about 2.26 m bumper gap without intermediate zero-speed demands using a point-mass longitudinal plant; no real MORAI validation is implied.

Validation: full suite 1,754 passed (135.60 s), plus all 9 local-blocker tests including the subsequently added PID approach regression passed. Navigation/bringup built successfully; isolated red/green integration passed. The actual stack was restarted and both live parameter services confirmed 2.0 m. It is waiting for a new valid global path; actual obstacle approach has not yet been measured.
