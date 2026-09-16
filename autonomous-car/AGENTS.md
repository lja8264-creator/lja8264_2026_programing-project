# Project instructions

- This is a Python-only autonomous-driving project targeting Ubuntu 24.04, ROS 2 Jazzy, and MORAI SIM.
- Keep perception, planning, control, and simulator interfaces loosely coupled.
- Core algorithms must not import ROS; ROS message conversion belongs in `interfaces/`.
- Add or update tests for every behavior change.
- State coordinate frame, angle unit, velocity unit, and topic name explicitly.
- Use SI units internally: metres, seconds, radians, and metres per second.
- Never send a non-zero vehicle command during tests.
- Run `pytest -q` before considering a change complete.
- Document interface or configuration changes in `README.md`.
