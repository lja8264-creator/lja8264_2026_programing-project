# Autonomous Car (Python)

Python-only autonomous-driving workspace for MORAI SIM and ROS 2 Jazzy.

## 센서 코드와 데이터

[센서 폴더 안내](docs/sensors.md)를 참고하세요. 센서 수신 코드는
`src/autonomous_car/interfaces/sensors/`, 인지는 `perception/`, 위치 추정은
`planning/localization/`에 둡니다. 현재 센서 폴더는 구현을 위한 구조이며 수신 기능은 미구현입니다.
`configs/sensors/example.toml`은 아직 실행 코드에 연결되지 않은 작성 양식입니다.
원본 센서 데이터는 `data/`에 보관하며 Git 업로드에서 제외합니다.

## 단계별 시작 (한국어)

[Phase 1: Python 전용 환경 점검](docs/phase-01.md)부터 진행합니다.
기본 셸의 Conda Python 대신 프로젝트의 Python 3.12를 사용합니다.
VS Code 인터프리터 및 pytest 설정은 `.vscode/settings.json`에 있습니다.

```bash
cd ~/autonomous-car
.venv/bin/python scripts/check_environment.py
.venv/bin/python -m pytest -q
```

환경 점검은 MORAI에 접속하거나 차량 제어 명령을 전송하지 않습니다.

## Architecture

```text
MORAI SIM <--UDP--> morai_udp_bridge <--ROS 2--> interfaces
                                                    |
                     perception -> planning -> control
```

The algorithm modules contain normal Python and can be unit-tested without MORAI or ROS.
Only `interfaces/` imports ROS packages.

## First run

```bash
cd ~/autonomous-car
source ~/morai_ros2_ws/setup.bash
source .venv/bin/activate
python -m autonomous_car.interfaces.morai_status_node
```

Expected output contains position, planar speed, heading, and steering at 2 Hz while MORAI
continues publishing `/Ego_topic` at approximately 50 Hz.

## Safe low-speed control

With MORAI open and simulation playback enabled, run:

```bash
cd ~/autonomous-car
source ~/morai_ros2_ws/setup.bash
source .venv/bin/activate
python -m autonomous_car.interfaces.morai_low_speed_node
```

The node waits for fresh `/Ego_topic` data, drives straight at 1.0 m/s for 5 seconds,
then publishes full braking for 2 seconds and exits. Loss of vehicle status immediately
causes a full-brake command. The target is restricted to at most 2.0 m/s and can be changed
with the ROS parameter `target_speed_mps`.

## Tests

```bash
cd ~/autonomous-car
source .venv/bin/activate
pytest -q
```

## ROS topics

| Direction | Topic | Type |
|---|---|---|
| MORAI to Python | `/Ego_topic` | `morai_ros2_msgs/msg/EgoVehicleStatus` |
| MORAI to Python | `/Object_topic` | `morai_ros2_msgs/msg/ObjectStatusList` |
| Python to MORAI | `/ctrl_cmd` | `morai_ros2_msgs/msg/CtrlCmd` |

The current bridge is located at `~/morai_ros2_ws/src/morai_udp_bridge`.
