# Stop/start global obstacle disappearance

Active workspace: /home/a/morai_ws. No vehicle control commands sent.

Changes: ground prior calibrated to measured base_link road height (-0.5 m); exact vectorized quaternion interpolation; latest-only detector worker separate from single-thread ROS ingress; independent map input callback groups; unknown/static tracks no longer use verified-moving ghost expiry; preserve valid pose history across isolated gaps while rejecting interpolation inside gaps.

Checks: 113 unit/regression tests passed; actual detector synthetic integration passed; independent producer stop/creep/restart with 350 ms scene work passed with stable ID and no global deletion.

First 25-second live worker capture: raw 8.56 Hz, detections 7.68 Hz, no DELETEALL messages after startup, all received detection outputs valid. One short stale coasting status occurred. Single-marker deletions remain; zero global deletions does not establish zero per-object flicker, nor prove all future driving conditions. See stop_start_worker_live.json.

Second 25-second live capture included ego driving and stopping: raw 8.8 Hz, detections 7.16 Hz, no DELETEALL messages, 9 short stale-coasting statuses. Nine valid raw results contained zero objects, so global explicit-clear issue improved but complete detection continuity is NOT established. See stop_start_worker_moving_live.json.
