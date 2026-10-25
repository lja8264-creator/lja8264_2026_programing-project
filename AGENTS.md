# Project instructions

- Target Ubuntu 24.04, ROS 2 Jazzy, Python 3.12 and MORAI SIM.
- `src/` is the active workspace; `legacy/` is historical and excluded from colcon/pytest discovery.
- Keep pure geometry/planning/tracking algorithms free of ROS imports; keep ROS conversions in node adapters.
- Use SI units and state frame, timestamp basis and topic explicitly.
- Preserve preview-by-default behavior. Do not send vehicle commands during tests.
- Explain observed detection, tracking display and actual control separately. Lattice avoidance and independent braking supervision are experimental; do not claim actual MORAI collision avoidance from synthetic tests alone.
- Run `pytest -q` in the sourced ROS workspace and appropriate isolated integration checks for behavior changes.
- Document current interfaces/settings in `docs/`; do not append obsolete instructions to current package READMEs.
- Respect third-party map/software licensing and keep credentials/build/runtime artifacts out of Git.
