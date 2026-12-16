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
