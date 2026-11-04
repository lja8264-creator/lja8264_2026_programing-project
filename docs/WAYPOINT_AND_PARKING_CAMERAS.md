# 경유점 경로 및 주차 카메라 연결

## 경유점 경로

`./run_lattice_follow.sh` 실행 후 RViz의 **2D Goal Pose**로 경유점을 순서대로
클릭·드래그하여 진행 방향을 지정합니다. 기본값은 경유점 누적 및 수동 출발입니다.
`/mgeo/start` (`std_srvs/srv/Trigger`)로 출발하고 `/mgeo/stop`으로 정지합니다.
정지 후 `/mgeo/clear_route`를 호출하면 경유점을 지울 수 있습니다.

경유점 모드는 도로 통과 지점을 의미합니다. 기본 5m 이내의 같은 방향,
허용된 인접 차선과 교차로 경계의 연결 링크를 비교합니다. 각 후보의 경로는
기존 방향성 그래프와 차선 변경 비용을 따르는 Dijkstra로 계산합니다.
후보 선택 비용은 그래프 비용 + 클릭 위치와의 거리(m)의 10배입니다.
반대 방향 차선, 미등록 지름길, 주차장 내부 자유 공간 경로는 생성하지 않습니다.
실제 선택한 경유점은 `/mgeo/waypoints`의 주황색 화살표로 표시합니다.
차선 고정을 원하면 global_planner의 `waypoint_lane_tolerance_m`을 0으로 설정합니다.
기존 단일 목적지 교체 모드는 `append_goals:=false`입니다.

좌표계는 `mgeo_local`, 거리는 m, yaw는 rad입니다. `/goal_pose`는 PoseStamped,
`/mgeo/planned_path`는 nav_msgs/Path입니다. 출발 전 경로가 표시되어도
실제 차량 제어가 활성화된 것은 아닙니다.

## 카메라

MORAI에서 `config/parking_sensor.json`을 불러온 뒤 다음을 별도 터미널에서 실행합니다.

```bash
./run_parking_camera.sh
./run_traffic_camera.sh
```

두 명령은 각각 계속 실행되므로 별도 터미널이 필요합니다.
카메라 1은 UDP 9092, 5/6/7/8은 각각 UDP 9202/9204/9206/9208을 사용합니다.
뷰어는 `/parking/camera/{front_original,front,right,left,rear_mount}/image_raw`를
sensor_msgs/Image, bgr8로 게시합니다. 카메라 1은 기존 신호등 인식과 호환되도록
`/camera/image_raw`에도 게시하고 `camera_link` frame을 사용합니다.
나머지는 `parking_camera_<id>` frame입니다. timestamp는 수신 시 ROS 시각이며
시뮬레이터 촬영 시각으로 동기화한 값은 아닙니다. TF나 CameraInfo는 게시하지 않습니다.
각 카메라의 외부 파라미터는 설정에 보존되어 있지만 주차 인식용 보정은 별도입니다.
카메라 8은 장착 위치에 따른 이름이며 후방 시야를 검증한 표시는 아닙니다.

별도 카메라 수신기를 같은 UDP 포트에 중복 실행하지 마세요.
신호등 인식기의 입력은 `image_topic:=...` launch 인자로 변경할 수 있습니다.

## 검증 범위

KATRI 교차로의 차선 내부 및 링크 경계 클릭 위치 회귀 테스트를 포함합니다.
실제 ROS 경로 발행에서 가까운 좌회전 연결 선택을 확인했습니다.
실차 주차나 MORAI 전 구간 자동 주행 성공을 의미하지 않습니다.
