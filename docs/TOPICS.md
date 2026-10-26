# 토픽·메시지·서비스

현재 1단계에서 `/planning/lattice_candidates`는 **노랑: 현재 점유 비충돌, 빨강: 검출 장애물 충돌, 파랑: 선택한 회피 후보 하나**를 표시합니다. `/planning/lattice_reference`와 `/planning/lattice_selected`는 `nav_msgs/msg/Path`, `/planning/decision_status`는 개수·검출 ID·선택 이유·입력 나이 JSON입니다. 차량 제어·글로벌 계획 서비스는 현재 검사 실행에 없습니다. 아래 전체 인터페이스 표에는 과거 별도 실험용 인터페이스도 포함되어 있습니다.

아래는 코드에 정의된 인터페이스입니다. 노드를 실행하지 않은 상태에서는 `ros2 topic list`에 모두 보이지 않을 수 있습니다.

| 토픽 | ROS 2 타입 | 내용/단위 |
|---|---|---|
| /localization/kinematic_state | nav_msgs/msg/Odometry | 위치 m, quaternion, 전방 속도 m/s |
| /vehicle/state | vehicle_state_interface_msgs/msg/CmdAndPoseVel | 차량 위치·자세·속도·맵ID·유효성 |
| /vehicle/status | diagnostic_msgs/msg/DiagnosticArray | 차량 수신 상태 |
| /vehicle/control_cmd | vehicle_state_interface_msgs/msg/VehicleControl | 목표 속도 m/s, 조향 rad, stop/active |
| /camera/image_raw | sensor_msgs/msg/Image | 카메라 영상 |
| /camera/lane_overlay, /camera/lane_bev | sensor_msgs/msg/Image | 차선 표시 영상·BEV |
| /perception/lane_detection | std_msgs/msg/String | JSON, BEV 픽셀 좌표·곡선 |
| /camera/status | std_msgs/msg/String | 카메라 상태 JSON |
| /mgeo/lane_boundaries, /mgeo/road_nodes | visualization_msgs/msg/MarkerArray | 지도 경계·노드 |
| /mgeo/road_surface, /mgeo/road_centerlines | visualization_msgs/msg/MarkerArray | 3D 도로면·중심선 |
| /goal_pose | geometry_msgs/msg/PoseStamped | RViz 목적지 |
| /planning/route | vehicle_state_interface_msgs/msg/RoutePlan | 제어용 경로·지도ID·link ID |
| /mgeo/planned_path | nav_msgs/msg/Path | 경로 표시용 |
| /mgeo/waypoints | geometry_msgs/msg/PoseArray | 목표점 표시 |
| /planning/lookahead | geometry_msgs/msg/PoseStamped | 추종 목표점 |
| /navigation/planner_status, /navigation/controller_status | std_msgs/msg/String | 상태 JSON |
| /velodyne_points | sensor_msgs/msg/PointCloud2 | 드라이버 원본 점군, x/y/z/intensity/ring/time |
| /perception/planning_obstacles | vehicle_state_interface_msgs/msg/TrackedObstacles | mgeo_local 기준 추적 ID·관측 점·점유 다각형·검증된 속도·불확실성 |
| /planning/local_plan | vehicle_state_interface_msgs/msg/LocalPlan | 실행 지역 경로·속도 m/s·임무/장애물 시각·유효성·막힘 |
| /planning/local_path, /planning/behavior_reference | nav_msgs/msg/Path | 회피 실행 경로 / 선택 차로의 목적지 연결 기준 |
| /planning/lattice_candidates | visualization_msgs/msg/MarkerArray | 현재 검출 기준 노랑·빨강·선택 하나 파랑 후보 |
| /planning/decision_status, /planning/behavior_status | std_msgs/msg/String | 정지 이유·장면·차로별 비용과 간격 |
| /safety/status | std_msgs/msg/String | 제동 거리·환경 속도 상한·입력 유효성·비상 잠금 |
| /safety/safe_control_cmd | vehicle_state_interface_msgs/msg/VehicleControl | 최종 유효성·속도 제한을 반영한 명령 |
| /perception/lidar_obstacles | vehicle_state_interface_msgs/msg/LidarObstacles | base_link 기준 기하학적 원시 후보 |
| /lidar/obstacle_markers | visualization_msgs/msg/MarkerArray | 원시 스캔별 박스 |
| /lidar/filtered_points, /lidar/ground_points, /lidar/obstacle_points | sensor_msgs/msg/PointCloud2 | 필터·지면·후보 디버그 점군, 구독자가 있을 때 생성 |
| /lidar/status | diagnostic_msgs/msg/DiagnosticArray | 입력 나이·처리시간·이동 보정 |
| /map_scene/obstacles, /map_scene/vehicle | visualization_msgs/msg/MarkerArray | 지도 기준 추적 표시·자차 |
| /map_scene/status | diagnostic_msgs/msg/DiagnosticArray | 추적·삭제·coasting·처리 횟수 |
| /tf, /tf_static | tf2_msgs/msg/TFMessage | 동적/정적 좌표 변환 |

## 메시지

- `CmdAndPoseVel`: header, child_frame_id, Pose, Twist, map_id, 상태 enum, 상태 설명, 수신 패킷 길이. 전방 선속도만 측정하므로 다른 성분의 0을 측정값으로 해석하지 않습니다.
- `VehicleControl`: header, map_id, target_speed_mps, steering_tire_angle, stop, active.
- `RoutePlan`: header, map_id, poses[], link_ids[].
- `LidarObstacle`: 스캔 내 id, center, size, orientation, 실제 support_points, distance_m, point_count, low_surface_candidate.
- `LocalPlan`: 경로 세대 header, 지도 ID, 장애물 원본 시각, poses, 목표 속도 m/s, valid/blocked/terminal/status.
- `TrackedObstacle`: 지속 ID, 원시 스캔 ID, 지도 pose/size, 검증된 velocity m/s, observed_points, occupied_footprint, 마지막 관측 시각, 위치·속도·회전 불확실성 및 부분/구조물/표면/coasting 상태.
- `TrackedObstacles`: 원본 스캔 header, 지도 ID, valid/status, objects.
- `LidarObstacles`: 원본 스캔 header, valid, status, 점 수, objects[]. `valid=false`의 빈 목록은 도로가 비었다는 뜻이 아닙니다.

정의 파일은 `src/vehicle_state_interface_msgs/msg/`에 있습니다.

```bash
ros2 interface show vehicle_state_interface_msgs/msg/CmdAndPoseVel
ros2 interface show vehicle_state_interface_msgs/msg/LidarObstacles
ros2 topic echo /perception/lidar_obstacles
```

## 서비스

모두 `std_srvs/srv/Trigger`입니다.

- `/mgeo/start`: 명시적 추종 시작, drive-enabled 구성·경로·차량 상태 검사를 통과해야 함
- `/mgeo/stop`: 추종 정지
- `/mgeo/status`: 추종 상태
- `/mgeo/clear_route`: 경로 제거와 추종 정지
- `/safety/reset`: 정지·비활성·유효 입력·제동 공간을 확인한 뒤 비상 잠금 해제. 출발은 별도 명령.

## 좌표·시각·QoS

`base_link`: X 전방, Y 왼쪽, Z 위쪽. `velodyne`: LiDAR 센서. `mgeo_local`: MGeo 로컬 지도. `base_link → velodyne`는 장착 TF이며, 지도 화면은 Odometry를 이용해 `mgeo_local → base_link`를 게시합니다.

차량 상태 timestamp는 현재 ROS 수신 처리 시각입니다. LiDAR time은 cloud header 기준 초 단위 상대 시각입니다. PC 수신 시각 기준 보정이지 시뮬레이터 내부 시계 동기화를 보장하지 않습니다.

영상·점군은 SensorData/Best Effort 계열, 지도·경로 표시는 Transient Local을 사용합니다. 도메인 ID와 QoS가 다르면 토픽 이름이 보여도 데이터가 연결되지 않을 수 있습니다. 실제 필드와 QoS는 `ros2 topic info -v`로 확인합니다.

## LiDAR 표시 구분

`/map_scene/obstacles`는 MarkerArray입니다. `tracked_obstacles`는 관측 수직 두께가
있는 장애물 박스/기둥, `structure_outlines`는 벽 윤곽, `low_surface_returns`는
낮거나 얇은 표면의 실제 지지점, `obstacle_predictions`는 확인된 이동 후보의
보라색 예측선입니다. `occupied_footprint`는 계획과 제동이 공유하는 점유 영역 윤곽입니다. 예측선과 표시 표면 필터는 원본 검출 토픽의 유효성이나
차량 제어를 대체하지 않습니다.

최신 건물 표시는 지도 좌표의 관측 벽면(`structure_outlines`)을 안정화하고,
근거 부족 시 실제 점(`structure_observations`)으로 남깁니다. 파란 정육면체
대체 표시는 제거했습니다. 경로 기준 숨김은 기본 해제입니다.
높은 위치의 얇은 물체는 `tracked_obstacles` 박스와 `track_ids`의 partial
라벨로 표시하며, 낮은 표면 후보와 구분합니다. 표시 최소 높이는 원본 측정값이 아닙니다.
