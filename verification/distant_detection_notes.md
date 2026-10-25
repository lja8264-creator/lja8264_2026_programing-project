# Distant detection update

Current active front ROI 50m, rear 35m, lateral +/-20m. Adaptive clustering only beyond 20m; radius 0.6->0.95m and vertical gap 0.8->1.4m over 20..40m. Sparse 4/5-point far clusters need maximum above-ground height >=0.6m and vertical spread >=0.25m. Near 6-point threshold and two-frame tracker confirmation retained. Raw input points, ground filters and map display remain separate.

134 regression tests passed. Actual installed-node synthetic integration in domain105 detected a four-point 45m target and preserved stale/TF behavior. Same raw mounted cloud (not deskewed offline) produced 3->5 candidates at 20..35m, unchanged 11 nearer candidates; this is not semantic ground truth or a detection-rate benchmark. Sensor visibility/point density and false positives still need scene-specific validation. No vehicle commands sent.
