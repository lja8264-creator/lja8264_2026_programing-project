# MGeo 차선 경계 RViz 표시

```bash
cd /home/a/morai_tools
bash mgeo_lanes/start.sh
```

MGeo의 lane_boundary_set.json만 읽어 흰색/노란색 LINE_STRIP으로 표시합니다.
현재 1245개 경계, 22102개 정점을 발행하며 ROS 구독 수신을 확인했습니다.
전체 지도가 보이도록 초기 시점을 지정했습니다. 마우스 휠로 확대하세요.
Ctrl+C로 종료합니다. MORAI나 LiDAR를 켤 필요가 없고 차량 제어는 하지 않습니다.

- 입력: maps/kcity_mgeo
- 출력: mgeo_lanes/lanes.json (재실행 시 재생성)
- 토픽: /mgeo/lane_boundaries (MarkerArray, Transient Local)
- RViz Fixed Frame: mgeo_local

원본 MGeo의 XYZ를 그대로 사용합니다. MORAI 현재 차량 좌표와의 정합은 미검증입니다.
차선 경계 데이터에 포함된 정지선/도로 경계 등도 표시될 수 있습니다.
원본 points를 직선으로 연결하며 poly3 곡선 재샘플링, 점선/겹선 모양 재현은 하지 않습니다.
따라서 시각화용 벡터 선 지도이며 렌더링이 원본 MGeo와 완전히 같지는 않습니다.
lanes.json은 자체 내보내기 형식입니다. OpenPlanner용 경로 연결 데이터나 Lanelet2가
아니므로 자율주행 플래너 입력으로 바로 사용할 수 없습니다.
원본 MGeo 파일은 수정하지 않습니다.

## 현재 차량 표시 (사용자가 제공한 MORAI UTM 원점 적용)

지도 창과 별도 터미널에서 실행:
```bash
bash mgeo_lanes/vehicle_kcity.sh
```
Ego Vehicle Status UDP Destination은 127.0.0.1:9094입니다. 기존 경로 녹화/추종과
동시에 실행하면 9094 포트가 충돌하므로 둘 중 하나만 실행하세요.
청록색 화살표는 위치/방향, 빨간색은 0.5초 이상 상태 수신 끊김입니다.
차량 제어는 송신하지 않습니다.

제공된 시뮬레이터 UTM52 WGS84 원점: (302459.942,4122635.537,28.991).
MGeo 원점: (302595,4124145,0).
차량 XYZ에 (-135.058,-1509.463,28.991)을 더합니다. 축 방향은 동일하다고
가정하며 실제 도로 위 표시를 확인해야 합니다. 다른 맵으로 변경하면 원점을 다시 확인하세요.
차량 모델을 위한 3D 형상이 아니라 방향 화살표입니다.
전체 지도에서 작게 보이면 차량 주변을 확대하세요.

## RViz 목적지 경로 계획 및 선택적 추종

지도 표시와 별도 터미널에서 `bash mgeo_lanes/navigate.sh` 실행합니다.
기존 vehicle_kcity.sh는 먼저 Ctrl+C로 종료해야 합니다(9094 중복 금지).
RViz를 재실행하면 상단 `2D Goal Pose` 도구가 생깁니다. 도로 중앙에서 누른 채
도착할 진행 방향으로 드래그합니다. 초록색 경로가 계산되면 last_plan.json에도 저장합니다.
목적지/현재 위치는 방향 차이 60도 이내인 3m 이내 차로에 대응시킵니다.
기하학적으로 가까운 다른 차로가 선택될 수 있으므로 경로를 반드시 확인하세요.
차선 변경용 lazy links는 제외합니다. 분기 연결은 MGeo 노드 ID 기준의 Dijkstra입니다.
신호등/장애물/교통규칙 판단, 동적 재탐색은 구현하지 않았습니다. OpenPlanner가 아닙니다.

시뮬레이터 차량 제어를 허용하려면 미리보기 프로그램을 Ctrl+C로 종료한 뒤:
```bash
bash mgeo_lanes/navigate.sh --drive-enabled
```
다시 목적지를 지정하고 경로 확인 후 별도 터미널에서:
```bash
source /opt/ros/jazzy/setup.bash
ros2 service call /mgeo/start std_srvs/srv/Trigger '{}'
# 정지
ros2 service call /mgeo/stop std_srvs/srv/Trigger '{}'
```
--drive-enabled만으로는 출발하지 않습니다. MORAI MoraiCmdController Host는
127.0.0.1:9093, 상태 Destination은127.0.0.1:9094, 차량은 외부 제어 모드가 필요합니다.
3km/h 이하 Pure Pursuit이며 기존 축거2.7m/최대조향36.25도/부호-1 설정을 사용합니다.
상태 끊김/이탈/종점에서 정지하고 재시작은 수동 명령이 필요합니다.
새 목적지를 지정하면 기존 주행을 정지하고 재계획합니다.
코드 종료는 제동을 요청하지만 통신 단절/프로세스 강제 종료에서는 보장되지 않습니다.
실제 MORAI 차량 추종 주행은 아직 미검증입니다. 시험 시 수동 전환을 준비하세요.
PCD/차선 표시는 원본 좌표, 경로의 표시 Z는 보기용 30m입니다. 제어는 XY만 사용합니다.

## 노드 표시

원본 node_set.json(도로 노드 258개), lane_node_set.json(경계 노드634개)의
좌표·ID·속성을 lanes_nodes.json에 저장하고 RViz 토픽으로 발행합니다.
Road nodes (cyan)는 기본 켜짐, Boundary nodes (magenta)는 필요할 때 체크합니다.
Road node IDs / Boundary node IDs를 체크하면 ID 글자가 표시됩니다.
XYZ 좌표 등 전체 원본 값은 lanes_nodes.json에서 ID로 검색할 수 있습니다.
화면 표시의 점은 겹침 방지를 위해 Z에0.1m를 더하며 내보낸 좌표는 원본 그대로입니다.
노드를 추가했다고 주차구획이나 누락된 도로가 새로 생성되지는 않습니다.
