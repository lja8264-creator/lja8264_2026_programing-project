# morai_tools → morai_ws 이전

기존 원본은 수정·삭제하지 않았습니다. `/home/a/morai_ws/MIGRATION_SOURCES.json`에
원본 경로·SHA256·이전 대상과 변경 전 src 백업 경로를 기록했습니다.
이전된 실행 코드는 morai_tools를 import하거나 그 폴더의 실행 파일을 호출하지 않습니다.
MORAI 시뮬레이터와 기존 Runtime Manager의 외부 설치 환경은 옮기지 않았습니다.

## 패키지와 실제 구현 파일

| 패키지 | 파일 | 역할 |
|---|---|---|
| morai_vehicle_interface | vehicle_state_publisher.py | 기존 노드 확장: UDP9094 → Odometry + 사용자 정의 차량 상태 |
| morai_vehicle_interface | vehicle_state_subscriber.py | 기존 노드 유지: 위치·방향·속도·수신 끊김 출력 |
| morai_vehicle_interface | vehicle_command_bridge.py | opt-in 제어 토픽 → MORAI UDP9093 |
| vehicle_state_interface_msgs | CmdAndPoseVel.msg | 시각·좌표·속도·맵ID·유효성·상태 패킷 길이 |
| vehicle_state_interface_msgs | RoutePlan.msg | 지도ID와 경로점을 함께 전달해 다른 맵 경로 사용 방지 |
| vehicle_state_interface_msgs | VehicleControl.msg | SI 단위 목표 속도·조향각, stop·active |
| morai_camera | camera_receiver.py | MORAI 카메라 UDP9092 → sensor_msgs/Image |
| morai_camera | lane_detector.py, lane_core.py | linedetect_opencv의 필터·BEV·슬라이딩 윈도우를 ROS로 연결 |
| morai_navigation | map_publisher.py | MGeo 경계·도로 노드 표시 |
| morai_navigation | global_planner.py, planner_core.py | 현재 차량 위치와 RViz 목적지 → Dijkstra 최단거리 경로 |
| morai_navigation | path_tracker.py, follower_core.py, speed_profile.py | Pure Pursuit·진행도·곡선/종점 속도 계획 |
| morai_navigation | route_rviz.py | route_rviz의 차량·시작·종점·목표점 표시를 독립 subscriber로 이전 |
| morai_bringup | launch/navigation.launch.py | 위 노드를 한 번에 실행 |

런타임 구현은 각 패키지의 동일 이름 Python 폴더 안에 있습니다. tests/tools는 검증용이며
실행 노드 구현 위치가 아닙니다.

## 최초 빌드

```bash
cd ~/morai_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to morai_bringup
source install/setup.bash
```

`moraiws` alias는 작업 환경을 불러오는 용도입니다. 환경 설정만으로 노드가 실행되지는 않습니다.
모든 터미널에서 `export ROS_DOMAIN_ID=13`을 맞추세요.

## 통합 미리보기

기존에 개별 실행한 vehicle_state_publisher/vehicle_state_node는 먼저 종료합니다.
통합 launch가 기존 publisher와 subscriber도 실행하므로 중복으로 실행할 필요가 없습니다.

```bash
cd ~/morai_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=13
ros2 launch morai_bringup navigation.launch.py
```

- 기본 drive_enabled=false: simulator 제어 UDP 패킷을 보내지 않습니다.
- RViz: 흰색/노란색=MGeo, 초록=새로 계획한 경로, 청록=차량, 빨강=상태 끊김.
- RViz 상단 `2D Goal Pose`: 도로 위 목적지를 클릭한 채 진행 방향으로 드래그합니다.
- 차량 상태가 최신이고, 시작/목적지가 도로에서 3m 이내·방향차 60도 이내여야 합니다.
- 시작은 현재 차량 위치입니다. 새 목적지를 지정하면 현재 위치에서 그 목적지까지 다시 계산합니다.
  경유지를 순서대로 추가하려면 `append_goals:=true`로 실행하세요.
- 계획은 MGeo의 유향 링크 길이를 비용으로 쓰는 Dijkstra입니다. 차선 변경용 lazy 링크의 두 끝점을 직선으로 잇는 방식은 사용하지 않습니다.
  대신 MGeo의 `can_move_left_lane/right_lane` 및 인접 차로 ID가 허용하는 곳에만
  약 20m 길이의 완만한 차선 변경 곡선을 생성해 최단경로 탐색에 포함합니다.
  이를 끄려면 `allow_lane_changes:=false`로 실행하세요.
- 경로 변경이 필요하면 주행 정지 후 `/mgeo/clear_route`를 호출하세요.
- lane 검출은 시각화/인지용이며, 지도 경로 추종의 입력으로 사용하지 않습니다.
- RViz의 `Lane detection overlay`, `Bird Eye View`를 체크해 영상 토픽을 볼 수 있습니다.
- 원래 OpenCV 창도 보려면 `lane_window:=true`를 추가하세요.
- 영상 없이 지도만 쓰려면 `camera:=false`, 창 없이 쓰려면 `rviz:=false`를 추가합니다.
- launch를 종료하면 함께 실행한 노드도 종료됩니다. Ctrl+C는 한 번 누르고 종료를 기다리세요.

MORAI 상태 Destination=수신PC:9094, RGB 카메라 Destination=수신PC:9092.
같은 컴퓨터면 수신 PC IP는 127.0.0.1입니다. 카메라 패킷은 기존 코드가 지원하는
MOR+timestamp 형식입니다. 다른 패킷 레이아웃은 검증 후 추가해야 합니다.

## 경로·지도 보존

- `src/morai_navigation/maps/katri`: 선택돼 있던 R_KR_PG_KATRI MGeo 전체 사본.
- `src/morai_navigation/routes/recorded_route.csv`: 원래 route.csv 사본.
- `src/morai_navigation/routes/previous_plan.json`: 이전에 저장한 MGeo 계획 사본.
- 새 계획은 `~/.ros/morai_navigation/last_plan.json`에 저장합니다. 원본 계획을 덮어쓰지 않습니다.
- 이전 CSV를 표시하려면 launch에 `recorded_route:=/절대경로/route.csv`를 지정하고
  RViz에서 `Recorded CSV (display only)`를 켜세요. 이 표시는 차량 제어에 사용되지 않습니다.
- 이전 route_rviz는 첫 점을 화면 원점으로 옮겼지만, 새 지도 통합에서는 원본 좌표를
  그대로 사용합니다. 지도·차량·경로 모두 mgeo_local 좌표계를 사용해야 합니다.

기본 KATRI 원점과 이전에 제공된 MORAI 원점은 (302459.942, 4122635.537, 28.991)로
같아 vehicle.yaml의 오프셋을 0으로 설정했습니다. 다른 맵이나 다른 원점으로 바꾸면
반드시 `src/morai_bringup/config/vehicle.yaml`의 회전/오프셋을 조정하고 재빌드하세요.
지도 전체 버전 일치는 별도 확인이 필요합니다. mgeo_local이라는 이름만 붙이는 것은
좌표 변환이 아닙니다.

## 주요 토픽

| 토픽 | 형식 |
|---|---|
| /localization/kinematic_state | nav_msgs/msg/Odometry (기존 subscriber 유지용) |
| /vehicle/state | vehicle_state_interface_msgs/msg/CmdAndPoseVel |
| /vehicle/status | diagnostic_msgs/msg/DiagnosticArray |
| /camera/image_raw, /camera/lane_overlay, /camera/lane_bev | sensor_msgs/msg/Image |
| /camera/status | std_msgs/msg/String (JSON) |
| /perception/lane_detection | std_msgs/msg/String (JSON, BEV 픽셀 단위) |
| /mgeo/lane_boundaries, /mgeo/road_nodes | visualization_msgs/msg/MarkerArray |
| /goal_pose | geometry_msgs/msg/PoseStamped |
| /planning/route | vehicle_state_interface_msgs/msg/RoutePlan |
| /mgeo/planned_path | nav_msgs/msg/Path (표시용) |
| /mgeo/waypoints | geometry_msgs/msg/PoseArray |
| /vehicle/control_cmd | vehicle_state_interface_msgs/msg/VehicleControl |
| /planning/lookahead | geometry_msgs/msg/PoseStamped |
| /morai_demo/markers | visualization_msgs/msg/MarkerArray |
| /morai_demo/route | nav_msgs/msg/Path (기록 CSV 표시용) |
| /navigation/planner_status, /navigation/controller_status | std_msgs/msg/String (JSON) |

영상 토픽은 SensorData QoS(Best Effort), 지도/경로는 Transient Local입니다.
차량 상태는 ROS 수신 처리 시각을 씁니다. 0.3초 이상 오래된 상태는 사용하지 않습니다.
카메라 결과의 곡선은 x=a*t^2+b*t+c, t=y/(height-1)인 BEV 픽셀 좌표입니다.
미터 좌표나 차량 제어 경로로 해석하면 안 됩니다.

## 선택적 주행

실제 MORAI 차량 추종은 별도 검증 단계입니다. 장애물·신호등 판단은 포함하지 않습니다.
미리보기로 지도·차량 좌표와 경로를 확인한 뒤 종료하고 제어 허용 모드로 재실행합니다.
이 플래그만으로 출발하지 않습니다.

```bash
ros2 launch morai_bringup navigation.launch.py drive_enabled:=true
# RViz에서 경로 생성 후 다른 터미널(동일한 domain 13)
ros2 service call /mgeo/start std_srvs/srv/Trigger '{}'
# 정지
ros2 service call /mgeo/stop std_srvs/srv/Trigger '{}'
# 경로 해제 (추종도 중지)
ros2 service call /mgeo/clear_route std_srvs/srv/Trigger '{}'
# 상태 조회
ros2 service call /mgeo/status std_srvs/srv/Trigger '{}'
```

기본 속도 상한 3km/h, 축거2.7m, 최대조향각36.25도, MORAI 조향부호-1은 기존 설정을
계승했습니다. 실제 차량 모델과 일치하는지 확인해야 합니다. 출발은 경로 2m 이내·방향차
45도 이내여야 합니다. 상태/명령 끊김·맵 변경·경로 이탈·위치 점프·종점에서 추종을 중단하며
상태가 복구돼도 수동 재시작이 필요합니다. UDP 제동은 통신 단절/강제 종료 시 전달을
보장하지 않습니다.

## 검증

```bash
cd ~/morai_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ROS_DOMAIN_ID=89 python3 -m pytest tests src/morai_vehicle_interface/test/test_vehicle_state.py -q
python3 tools/verify_migration.py
```

통합 검증은 domain91과 별도 UDP 포트만 사용합니다. 합성 차량 상태·분할 JPEG를 넣고,
새로 설치된 실제 노드들을 launch하여 지도/경로/영상/명령 연결을 확인합니다.
제어 허용 검증도 실제 MORAI 대신 별도 UDP 수신기에만 명령을 보내며, 일반 실행은
여전히 preview가 기본입니다. 결과: verification/migration_report.json,
verification/preview.log, verification/drive_sink.log.

Runtime Manager의 기존 항목은 기존 morai_tools 구성을 가리킵니다. 이번 이전 구성을
사용하려면 위 새 launch 명령을 실행하세요. 이전 항목과 동시에 실행하면 UDP 포트가
충돌합니다. Runtime Manager 설치 자체를 src에 복사하지 않았습니다.

## 간편 실행·종료

```bash
cd ~/morai_ws
./run_navigation.sh lane_window:=true
# 다른 터미널에서 위 스크립트로 켠 세션 종료
./stop_navigation.sh
```

간편 실행은 중복 실행을 방지하고 기본 도메인 13을 사용합니다. 이미 명시적으로
설정한 ROS_DOMAIN_ID가 있으면 그 값을 유지합니다. 종료 스크립트는 기록된 PID가
이 launch인지 확인한 뒤 종료 신호를 보내며 소스·지도는 삭제하지 않습니다.
직접 ros2 launch로 실행한 세션은 그 터미널에서 Ctrl+C로 종료하세요.

## 직진 우회 회귀 수정

기존 노드 단위 그래프는 인접 차로 연결을 모두 제외해서 직진 후 도착 차로로
옮길 수 있는 경우에도 먼 교차로로 돌아갔습니다. 현재 그래프는 실제 링크의
중심선 정점, 도로 노드 연결, 명시적으로 허용된 인접 차로 전환을 함께 탐색합니다.
비용은 각 중심선/생성 곡선의 실제 XY 길이입니다. 서로 다른 도로를 가깝다는
이유만으로 연결하거나, 역방향 연결·금지된 차선 변경을 추가하지 않습니다.
차선 변경은 진행 방향과 좌우 방향, 차로 간 거리 1.5~6m, 구간 길이, 교차로
끝 여유를 검사하고 quintic smoothstep으로 양쪽 중심선의 접선을 잇습니다.
기본 연결 후보 간격은 약 5m이며 약 20m의 전환 공간이 필요합니다.
따라서 이 구현은 생성한 유향 그래프 안의 최단거리이며, 모든 연속적인 차선
변경 위치나 모든 교통규칙을 포함한 완전한 주행 계획을 의미하지 않습니다.
선택된 차선 변경 쌍은 /navigation/planner_status와 저장 JSON의 lane_changes에
기록됩니다. 실제 차량 추종 검증은 별도로 필요하며 기본 실행은 미리보기입니다. 

## LiDAR 장애물 후보 검출 추가

`morai_lidar_perception` 패키지의 `lidar_obstacle_detector.py`에서 PointCloud2를
구독해 지면·차체·잡음을 제거하고 기하학적 장애물 후보를 묶습니다.
기존 메시지 패키지에 LidarObstacle/LidarObstacles를 추가했습니다.
기존 차량 상태·최단경로·추종 노드의 동작은 바꾸지 않았습니다.

```bash
cd ~/morai_ws
./run_lidar.sh
# 종료: ./stop_lidar.sh
```

출력은 `/perception/lidar_obstacles`, RViz 박스는 `/lidar/obstacle_markers`입니다.
이 단계에서는 장애물 표시만 하며 경로 충돌 판단·자동 감속·정지는 아직 연결하지 않았습니다.
사용법/임계값/좌표계는 src/morai_lidar_perception/README.md에 정리했습니다.

## 3D 지도 + 장애물 전용 화면

`./run_map_obstacles.sh`로 3차원 MGeo 벡터 지도에 LiDAR 장애물 상자만 겹쳐 보는
화면을 실행할 수 있습니다. 기존 개별 navigation/lidar 세션은 먼저 종료하세요.
`./stop_map_obstacles.sh`로 종료합니다. 상세 좌표 변환과 제한 사항은
3D_MAP_OBSTACLES.md에 정리했습니다. 차량 제어는 비활성입니다.
ㅌ` 