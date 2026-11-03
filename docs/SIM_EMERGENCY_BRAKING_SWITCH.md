# MORAI independent braking switch

`./run_lattice_follow.sh emergency_braking_enabled:=false` disables the independent measured-motion braking supervisor and its speed ceiling/latch in both the command bridge and tracker for this run. Default is true. The switch does not disable planner obstacle/road/curvature validation, fresh-state checks, route requirements, traffic lights, or planned speed reductions. It does not guarantee motion when a path is invalid.

Re-enable with `./run_lattice_follow.sh emergency_braking_enabled:=true` after stopping the current session.
