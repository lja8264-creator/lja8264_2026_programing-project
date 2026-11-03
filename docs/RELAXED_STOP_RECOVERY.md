# Bounded stop recovery profile

The follow profile now permits three independently approved automatic recoveries per route (previously one), after 0.6 seconds of continuously safe fresh observations (previously 1.0 s). At least three distinct scans, a fully stopped vehicle, newer observations than the original incident, fresh executable local geometry, source-time/map validation and independent bridge approval remain mandatory. Recovery starts at at most the existing 1 m/s probe ceiling. Actual current-body contact, invalid evidence and manual stops retain their restrictions. Noncontact proximity incidents may now enter bounded recovery only with the opt-in policy and fresh 2 m body clearance; see DYNAMIC_OBSTACLE_APPROACH.md.

Only `path_tracker.safety_recovery_max_per_route` and `safety_recovery_clear_s` in `lattice_follow.yaml` changed. No braking distance, deceleration, body envelope, stale-input tolerance or obstacle collision checks were weakened. Repeated emergency stops remain bounded; this profile does not mask an underlying late slowdown or obstacle association problem.

Application preserves the original latch evidence across navigation restart using `safety_latch_restore_path`, then requests the previously selected destination through the normal planner. A cleared latch must therefore come from current independent recovery approval rather than process restart alone.

Verified: 37 focused recovery tests and all 1,756 tests passed; private acceleration-mode recovery integration passed. Live parameter services confirmed 3 recoveries / 0.6 s. Original incident evidence was restored, independently approved, and the existing goal resumed with measured forward motion (0.055 m/s on first observation). This confirms departure, not completion of the route.
