# morai_merge

Map/perception merge decisions, quintic connectors and a single-writer candidate mux.
The existing controller and braking settings remain unchanged.

`./run_lattice_follow.sh` starts the connected merge pipeline by default.
`merge_enabled:=false` restores the original lattice candidate wiring.
`./run_merge_advisor.sh` runs the independent observer only.

See [the connection, visibility and topic contract](../../docs/MERGE_ADVISOR.md).

Connected policy: no extra acceleration-distance or confirmation-time hold.
The first fresh scan that passes lane-zone, observed gap, speed match and
trajectory validation can commit. Lidar visibility uses `morai_rays`, complete MORAI 75-packet frames and the
sensor mount TF; the follow launcher also enables simulator enumeration below.

The follow launcher now enables simulator-only Object Info supplementation
(`merge_simulator_objects:=true`, UDP 7505 from 7605). Lidar occupancy stays
required. The input source is explicit; saturated 20-object snapshots, stale
streams and unverified motion cannot authorize a gap. Set the flag to false
for the lidar-only mode. Generic launch defaults keep supplementation off.

While awaiting a gap, the coordinator keeps the validated ramp route and uses
an 8-second advisory gap forecast to keep speed or yield gently. Waiting does
not inherit a stopped adjacent lead vehicle's zero speed. Fresh gap checks,
trajectory validation, lane-end stopping and post-departure revocation remain.
