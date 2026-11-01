# MORAI vehicle state interface

MORAI Ego Vehicle Status UDP를 받아 ROS 2 위치·방향·속도와 통신 상태를 게시합니다.
차량 제어 패킷을 송신하지 않습니다. 이 PC에서 사용하던 181/245바이트 상태 패킷
형식을 지원합니다. 다른 MORAI 패킷 레이아웃은 검증 후 파서를 추가해야 합니다.

## 빌드 및 실행

```bash
cd ~/morai_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select morai_vehicle_interface
source install/setup.bash
export ROS_DOMAIN_ID=13
ros2 run morai_vehicle_interface vehicle_state_node
```

MORAI Ego Vehicle Status의 UDP Destination IP를 `127.0.0.1`, 포트를 `9094`로 설정합니다.
다른 PC에서 보내면 Destination IP는 이 수신 PC의 IP입니다. 같은 포트의 기존
status_bridge/vehicle 프로그램은 먼저 종료하세요.

다른 터미널에서 같은 ROS 환경과 도메인을 설정하고 확인합니다.

```bash
source /opt/ros/jazzy/setup.bash
source ~/morai_ws/install/setup.bash
export ROS_DOMAIN_ID=13
ros2 topic echo /localization/kinematic_state
# 다른 터미널: ros2 topic echo /vehicle/status
```

`ros2 topic echo`는 구독자입니다. 경로 계획/제어 노드도 `Odometry` 구독자를 만들어
같은 방식으로 상태를 받으면 됩니다. 새 터미널마다 도메인 ID를 맞추세요.

## 출력

- `/localization/kinematic_state`: `nav_msgs/msg/Odometry`
  - position: 시뮬레이터 로컬 XYZ(m)에 설정한 회전·오프셋 적용
  - orientation: 시뮬레이터 roll/pitch/yaw(도)를 쿼터니언으로 변환
  - twist.linear.x: 기존 패킷의 속도(km/h)를 m/s로 변환한 전진 속도 값
  - stamp: ROS 수신 처리 시각(시뮬레이터 시각과 동기화된 측정 시각이 아님)
  - 다른 twist 성분과 covariance는 기본값이며 측정하지 않은 값입니다.
    covariance=0을 측정 오차 0으로 해석하면 안 됩니다.
- `/vehicle/status`: `diagnostic_msgs/msg/DiagnosticArray`, 10Hz
  - `WAITING_FOR_UDP`, `RECEIVING`, `STALE`, 맵 변경 오류
  - 맵 ID, 수신/잘못된 패킷 수, 마지막 정상 샘플 경과 시간

신규 유효 샘플이 있을 때만 odometry를 게시합니다(처리 주기 20ms, 최대 약 50Hz).
중복 타임스탬프는 최신 상태로 인정하지 않습니다. 0.3초 이상 새 샘플이 없으면
STALE을 게시하며 가짜 위치/속도를 생성하지 않습니다. 맵 ID 변경 시 위치 게시를
중지합니다. 좌표 정합을 확인한 뒤 노드를 재시작하세요.

## 좌표계·파라미터

기본 frame은 `morai_local`이며 지도 좌표계로 정합됐다고 가정하지 않습니다.
계획/지도 노드와 연결하려면 같은 원점·축 방향·단위를 확인한 후 파라미터를 지정하세요.
위치 변환은 `p_out = Rz(yaw_offset_deg) * p_sim + offset`입니다.
KATRI 지도처럼 원점과 축이 같다고 확인된 경우에는 frame 이름만 map으로 설정할 수 있습니다.

```bash
ros2 run morai_vehicle_interface vehicle_state_node --ros-args \
  -p frame_id:=map \
  -p offset_x:=0.0 -p offset_y:=0.0 -p offset_z:=0.0 \
  -p yaw_offset_deg:=0.0
```

기타 시작 파라미터: `bind_ip`(0.0.0.0), `status_port`(9094),
`child_frame_id`(base_link), `stale_timeout`(0.3), `publish_tf`(false).
파라미터는 실행 중 변경할 수 없습니다. TF가 필요하면 `-p publish_tf:=true`를
추가하되 같은 프레임 변환을 이미 게시하는 다른 노드와 중복 실행하지 마세요.

## 검증

```bash
cd ~/morai_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ROS_DOMAIN_ID=89 python3 -m pytest src/morai_vehicle_interface/test/test_vehicle_state.py -q
```

테스트는 비어 있는 로컬 UDP 포트와 격리된 도메인으로 합성 패킷을 보내며,
실제 MORAI나 제어 포트 9093에 명령을 보내지 않습니다.

## 차량 상태 subscriber

`vehicle_state_subscriber`는 위치·방향·속도를 구독해 기본 1초 간격으로 출력합니다.
쿼터니언을 yaw(도)로 변환하며 속도는 m/s와 km/h를 함께 표시합니다.
WAITING(미수신), INVALID(잘못된 값), STALE(수신/타임스탬프가 0.3초 이상 오래됨)을
구분합니다. 오류 전환은 한 번 경고하고, 정상으로 복귀하면 상태 출력을 재개합니다.
오류 상태에서는 과거 위치를 현재 정상 상태처럼 출력하지 않습니다.

차량 상태 수신 노드를 켠 후 다른 터미널에서:

```bash
source /opt/ros/jazzy/setup.bash
source ~/morai_ws/install/setup.bash
export ROS_DOMAIN_ID=13
ros2 run morai_vehicle_interface vehicle_state_subscriber
```

출력 예시(실제 차량 측정값이 아닌 형식 예시):

```text
OK | frame=morai_local | X=10.00m Y=20.00m Z=0.00m | yaw=90.00deg | speed=3.00m/s (10.80km/h) | age=0.01s
```

출력 간격은 `--ros-args -p print_interval:=0.5`, 최신성 제한은
`-p stale_timeout:=0.3`으로 조절합니다. 상태 확인은 출력 타이머 주기로 수행합니다.
시뮬레이션 시계를 사용하면 publisher/subscriber 양쪽에서 같은 시계를 사용해야 합니다.
노드는 제어 명령을 보내거나 경로를 계산하지 않습니다.

## vehicle_state_publisher 실행

실제 UDP 수신·Odometry 게시 구현은 패키지 내부
`morai_vehicle_interface/vehicle_state_publisher.py`에 있습니다.

```bash
source /opt/ros/jazzy/setup.bash
source ~/morai_ws/install/setup.bash
export ROS_DOMAIN_ID=13
ros2 run morai_vehicle_interface vehicle_state_publisher
```

다른 터미널에서 같은 도메인으로 `vehicle_state_subscriber`를 실행합니다.
기존 `vehicle_state_node`는 동일 publisher를 실행하는 호환 명령입니다.
두 명령을 동시에 실행하면 UDP 9094가 충돌하므로 하나만 실행하세요.


## Lattice 자동 주행의 선택적 비상정지 복구

2026-11-01 코너 정지 입력을 재생하면 실제 측정 곡률에서 제동 여유 부족이
재현됩니다. 정지 후 직진 기준 CLEAR라는 사실은 당시 정지가 잘못됐다는
증거가 아닙니다. 기존 충돌 검사·제동 기준·수동 `/safety/reset`은 유지합니다.

노드와 기본 미리보기 launch의 `auto_safety_recovery`는 `false`입니다.
명시적 자동 주행 명령인 `run_lattice_follow.sh`는 이 옵션을 켭니다.
tracker가 자동 주행 임무의 복구 의도를 만들고, bridge의
`/safety/recover`가 독립 검사합니다. 활성 제어 대신 `active=false`,
`stop=true`인 예상 속도·조향 명령을 검사에 사용합니다.

- 충분한 제동 거리 부족으로 생긴 최초 사건만 대상입니다. 접촉 근접,
  증거 누락, 수동 정지, 지도 변경 및 모션 오류는 자동 해제 대상이 아닙니다.
- 정지 상태, 동일 지도·좌표계, 최신 차량·장애물·유효 LocalPlan과
  최초 사건보다 새로운 관측이 필요합니다. 1초 이상 연속 확인하고 서로
  다른 스캔 3개 이상을 받습니다. 0.3초 넘는 실행 공백은 확인 시간을 초기화합니다.
- 실제 유지 조향, 예상 조향, 최초 측정 곡률과 그 중간값에서 재출발 목표
  속도로 제동 검사를 다시 합니다. 정지 속도 0으로 검사하지 않습니다.
- 검사받은 속도로 재개하고, 최소 확인 시간·실제 전진·재개 이후의 최신
  안전 피드백 전에는 새 계획이 요구하는 순항 속도로 올리지 않습니다.
- 수동 정지·새 경로는 대기 중 요청을 취소합니다. RPC/재개 확인 시간
  초과 시 임무를 해제하며 늦은 성공 응답으로 재출발하지 않습니다.
- 기본 복구 횟수는 경로당 1회입니다. 반복 비상정지는 사람이 조사해야 합니다.

자동 복구가 연결된 주행 실행 명령(기존 실행과 동시에 실행하지 않음):

```bash
cd ~/morai_ws
./run_lattice_follow.sh
```

수동 복구를 유지하려면 `./run_lattice_follow.sh auto_safety_recovery:=false`로
실행합니다. 새 목적지 또는 명시적 `/mgeo/start` 요청은 이미 잠긴 상태에서도
안전한 정지·유효 경로를 확인하여 복구를 대기할 수 있습니다. 대기 중에는
제어기를 활성화하지 않습니다. 배포 시 `safety_latch_restore_path`로 원본 정지
JSON을 넘기면 bridge 재시작 후에도 잠금을 유지한 채 같은 검사를 수행합니다.

`src/morai_bringup/config/lattice_follow.yaml`의 `safety_recovery_clear_s`,
`safety_recovery_max_per_route`, `safety_recovery_rpc_timeout_s`로 확인 시간·횟수·
응답 제한을 설정합니다. launch는 tracker와 bridge에 같은 활성화 값을 전달하며,
실제 자동 Lattice 시뮬레이션 모드 외의 활성화 요청을 거부합니다.
`/navigation/controller_status`의 `safety_recovery_state`,
`restart_speed_ceiling_kmh`와 `/safety/status`의 `last_recovery`에서 확인합니다.

회귀 검증:

```bash
source /opt/ros/jazzy/setup.bash
source ~/morai_ws/install/setup.bash
cd ~/morai_ws
ROS_DOMAIN_ID=188 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST pytest -q \
  tests/test_latch_corner_restart_contract.py \
  tests/test_bridge_safety_recovery.py tests/test_tracker_safety_recovery.py
python3 tools/verify_conditional_recovery.py
```

마지막 명령은 격리된 ROS 도메인과 임시 UDP 수신기로만 검증합니다.
실제 MORAI의 타이어 응답·차량 운동이나 전체 경로 완주는 검증하지 않습니다.
이산 조향 가설은 가능한 모든 연속 조향 궤적을 보장하지 않습니다.
이 기능은 선택적 임무 복구 정책이며, 최초 비상정지의 재발 예방을
입증한 수정으로 해석하면 안 됩니다. 1단계 후보 생성·색상·충돌 코드는
이번 변경 대상이 아닙니다.


## 코너 정지와 재출발 속도 응답

`lattice_follow.yaml`의 bridge 설정은 `longitudinal_control_mode: acceleration`을
사용합니다. 기본 노드와 다른 실행은 기존 `velocity` 모드를 유지합니다.
MORAI UDP type 3의 Acceleration 필드에 실제 속도 오차로 계산한 SI 가속도를
보냅니다. type 2의 속도 필드나 페달 필드에 가속도를 넣지 않습니다.
공식 필드 정의: https://help-morai-sim.scrollhelp.site/ko/morai-sim-drive/24.R2/udp-1

- `longitudinal_speed_gain: 3.0` (1/s): 목표 속도와 실제 속도의 차이에 대한 P 이득.
- `longitudinal_max_accel_mps2: 1.0`, `longitudinal_max_decel_mps2: 2.0`:
  정상 제어의 가속·감속 상한. 작은 속도 오차에는 상한보다 작은 값이 나옵니다.
- 적분 상태가 없어 정지 전 속도 오차를 재출발에 누적하지 않습니다.
- 명령은 기존 guardian의 최종 속도 제한을 적용한 후 계산합니다.
- 수동 정지, 입력 이상, 긴급 제동은 기존 type 1 / brake=1을 우선합니다.
- `/safety/status`의 `longitudinal_mode`, `sent_acceleration_mps2`와
  `sent_target_speed_mps`를 함께 확인합니다. 목표 속도와 실제 전달한 가속도는
  서로 다른 물리량입니다.

실행 노드는 초기 입력 시각 초과가 발생했을 때 이미 큐에 도착한 더 최신
유효 입력이 있으면 전체 경로 검사를 한 번 재시도합니다. 기존 종료 시점
재검사와 합쳐 최대 2회입니다. 시각을 새로 찍거나 입력 제한을 늘리지 않으며,
실제 수신 중단·좌표계 오류·충돌·지도 이탈은 여전히 정지합니다.

전용 ROS 연동 검증(실제 MORAI 동역학 검증과 별도):

```bash
python3 tools/verify_conditional_recovery.py --longitudinal-mode acceleration \
  --output verification/corner_acceleration_recovery_integration_20261101.json
```

이 검증은 도메인 193과 전용 로컬 UDP 포트만 사용합니다. 제어 모델은
이상적인 속도 응답이나 일정 감속을 보장하지 않으므로, 실제 시뮬레이터
시험 결과는 `verification/corner_acceleration_response2_20261101_result.json` 등
개별 기록의 `finished`, 정지 사유, 실제 속도와 최종 위치로 판단해야 합니다.
