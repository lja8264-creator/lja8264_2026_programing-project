# 3D 벡터 지도 + LiDAR 장애물 전용 화면

## 실행

기존 개별 실행과 UDP 포트가 겹치므로 먼저 종료합니다.

```bash
cd ~/morai_ws
./stop_navigation.sh
./stop_lidar.sh
./run_map_obstacles.sh
```

이 화면은 차량 상태 수신·지도·플래너·추종 미리보기·LiDAR·좌표 변환·RViz를 함께
실행합니다. 차량 제어는 항상 비활성으로 시작합니다. 카메라 창은 실행하지 않습니다.
원본 LiDAR 점군과 지면 점군은 이 RViz 구성에 포함하지 않습니다.

종료:

```bash
~/morai_ws/stop_map_obstacles.sh
```

같은 컴퓨터의 MORAI 상태 Destination=127.0.0.1:9094, LiDAR Destination=127.0.0.1:2368.
기본 domain13이며 run_map_obstacles.sh는 명시적으로 설정한 ROS_DOMAIN_ID를 유지합니다.
드라이버가 따로 실행 중이면 `start_driver:=false`를 사용할 수 있지만, 차량 상태
publisher와 LiDAR detector를 중복 실행하면 안 됩니다.

## 3D 지도 표현

- 원본 MGeo의 XYZ 차선 경계: `/mgeo/lane_boundaries`.
- 원본 XYZ 도로 중심선: `/mgeo/road_centerlines` (기본 숨김).
- 도로 중심선과 저장된 width_start/end를 이용한 표시용 면: `/mgeo/road_surface`.
- 노면 표시는 높이를 유지하고 Z-fighting 방지용으로 4cm 아래에 표시합니다.
- 도로 폭은 원본에 저장된 설정값이며 실측 경계나 완성된 도로 polygon이 아닙니다.
  원본 road_polygon_set.json은 비어 있어 도로 면은 표시용으로 생성했습니다.
- 이것은 MGeo 벡터 데이터의 3차원 시각화입니다. LiDAR SLAM 지도 생성, 건물/지형
  복원, AISAN/OpenPlanner 형식 변환을 새로 수행한 것이 아닙니다.
- RViz Orbit 시점으로 차량 주변을 따라가며 기울여 봅니다. 휠로 확대/축소하고
  Views의 Distance로 범위를 바꿀 수 있습니다. 전체 지도를 고정해 보려면
  Views → Target Frame을 base_link에서 mgeo_local로 바꾸세요.

## 장애물 좌표 변환

새 노드: morai_lidar_perception/map_obstacle_view.py.
기존 vehicle_state_publisher의 Odometry와 CmdAndPoseVel을 그대로 사용합니다.

```text
mgeo_local → base_link → velodyne
   차량 자세 TF          센서 장착 정적 TF
```

- LiDAR detector는 base_link에서 장애물 상자를 생성합니다.
- map_obstacle_view는 차량 상태가 정상일 때만 map→base_link TF를 생성합니다.
- 스캔 timestamp에 해당하는 차량 자세를 tf2로 보간해 장애물 중심과 상자의 방향을
  map 좌표로 옮깁니다. 최신 차량 위치를 과거 스캔에 무조건 적용하지 않습니다.
- 실제 관측 지지점을 지도 좌표로 옮긴 뒤 최소 면적 OBB를 다시 계산합니다.
  차량 축에 고정한 박스를 그대로 회전하지 않습니다. 긴 건물/벽은 구간별로 나눕니다.
- 처리 결과 MarkerArray는 `/map_scene/obstacles`에 게시합니다.
- `/map_scene/vehicle`은 실제 차량 위치·방향을 화살표로 표시합니다.
- `/map_scene/status`는 차량 상태/TF/시간 정합/맵 변경 오류를 알려줍니다.
- 차량 상태 또는 LiDAR가 오래됐거나 지면 추정이 불확실하면 기존 상자를 지웁니다.
  차량이 움직였다고 장애물을 검출 없이 새 위치로 계속 따라 옮기지 않습니다.
- 맵 ID 변경은 오류로 유지하며 지도 정합 확인 후 노드를 재시작해야 합니다.

현재 차량 상태와 LiDAR는 호스트 수신 시각을 사용하므로 이 시각 기준의 근사 정합입니다.
센서 장착 자세·지도 원점·좌표축을 실제 MORAI 설정과 맞춰야 합니다. 스캔 내부 운동
왜곡 보정이나 센서/차량 하드웨어 시계 동기화는 아직 포함하지 않습니다.
다른 노드가 이미 map→base_link TF를 게시하면 map_obstacle_view의
publish_vehicle_tf=false를 설정해 중복 TF 게시를 피하세요.

## 표시되는 객체

주황 상자는 지면을 제외하고 기하학적으로 묶인 LiDAR 장애물 후보입니다.
차량/보행자/벽/가드레일의 의미 분류나 움직이는 객체만의 추출은 아직 하지 않습니다.
주변에 후보가 없으면 지도와 차량만 보입니다. 이것이 경로 안전 판정은 아닙니다.
자동 감속/정지 연결은 이 작업에 포함하지 않았습니다.
Planned route (optional)은 기본 숨김이며 필요할 때만 체크합니다.

## 검증

```bash
moraiws
ROS_DOMAIN_ID=93 python3 -m pytest ~/morai_ws/tests/test_3d_map_scene.py -q
python3 ~/morai_ws/tools/verify_map_scene.py
```

합성 차량 이동·90도 회전·과거 스캔 시각을 사용해 실제 설치된 노드의 지도 좌표,
회전된 상자, LiDAR 오류/차량 끊김/맵 변경 시 상자 제거를 검증했습니다.
이 검증은 domain93만 사용하고 차량 제어를 보내지 않습니다.


## 안정화된 표시

작은 장애물 후보는 주황 추적 박스로, 큰/긴 구조물 후보는 청록색 벽면 윤곽으로
표시합니다. 같은 물체로 연결된 관측은 표시 ID와 박스 위치·각도를 평활화합니다.
원본 프레임별 후보 ID를 그대로 시간 평균하지 않습니다.
MGeo 도로 영역 밖의 낮고 평평한 면 후보는 지도 화면에서만 숨깁니다.
도로와 겹치는 낮은 장애물 및 원본 검출 목록은 남겨 둡니다.
이는 의미적 인도/차량/건물 분류가 아니며 아직 제어기와 연결하지 않았습니다.
