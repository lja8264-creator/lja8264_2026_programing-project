# Candidate red display

RViz candidate lines are red only when a polyline segment touches or crosses the present detected object polygon (or measured oriented box when no polygon exists). Segment intersections are continuous between samples. Display classification adds no ego width, front overhang, safety margin, uncertainty expansion or motion prediction to the observed outline. Touching a boundary counts as contact.

This conversion takes place only when publishing markers and their report. It copies each candidate and preserves the planner result. Full-body collision and braking checks, candidate selection, actual executable path validation and current-area warnings retain their existing policies. A yellow line therefore describes no observed line/outline contact; it is not an execution permission. Selected executable paths retain blue when the line is clear.

Reports expose `candidate_display_basis=POLYLINE_OBSERVED_OUTLINE_CONTACT`. Each displayed candidate retains `classification_state`, `full_body_obstacle_blocked`, `full_body_blocking_obstacle_ids` and `execution_reasons`; displayed `state`, `blocking_obstacle_ids` and `first_collision_distance_m` describe actual line contact. Stage2 selection trace advisory counts retain their original planning-classification meaning.

Validation on 2026-11-08: 50 focused candidate/adapter checks and all 2,225 sourced-workspace tests passed. Cases include 1 mm separation, inclusive edge contact, thin/rotated polygons, inter-sample intersections, uncertainty padding, unmodified selection data and actual RViz marker/report output. Navigation build passed. An active mission was not restarted; running nodes load this display policy on their next restart.
