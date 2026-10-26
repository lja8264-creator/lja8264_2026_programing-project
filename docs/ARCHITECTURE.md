# 패키지·노드 구조

현재 저장 기준은 **Lattice 1단계 수동 검사 모드**입니다. `run_lattice_stage1.sh` 또는 기본 `run_map_obstacles.sh`로 실행하면 후보 표시만 하며 글로벌 계획기와 차량 제어 노드는 실행하지 않습니다. 현재 기능은 [1단계 안내](LATTICE_STAGE1.md)를 기준으로 합니다. 아래 지도 경로·제어 인터페이스는 과거 별도 실험용이며 현재 1단계에 연결되지 않습니다.

패키지는 코드·설정·메시지를 묶는 배포 단위이며 한 패키지에 여러 노드를 둘 수 있습니다. 메시지 패키지는 생성 과정이 달라 `ament_cmake`, Python 노드 패키지는 `ament_python`을 사용합니다.

| 패키지 | 주요 파일/노드 | 역할 |
|---|---|---|
| morai_vehicle_interface | vehicle_state_publisher.py | MORAI 상태 UDP → Odometry·사용자 상태·진단 |
| 동일 | vehicle_state_subscriber.py | 기존 상태 구독 노드, 시각·좌표·속도 출력 |
| 동일 | vehicle_command_bridge.py | opt-in 제어 명령 → MORAI UDP |
| vehicle_state_interface_msgs | msg/*.msg | 차량 상태·제어·경로·LiDAR 메시지 정의 |
| morai_camera | camera_receiver.py | 카메라 JPEG 패킷 조립·영상 게시 |
| 동일 | lane_detector.py / lane_core.py | 영상 → 차선 마스크·BEV·곡선·진단 |
| morai_navigation | map_publisher.py / road_geometry.py | MGeo 도로·경계·3D 도로면 |
| 동일 | global_planner.py / planner_core.py | 목적지와 차량 상태 → 유향 그래프 경로 |
| 동일 | path_tracker.py / follower_core.py / speed_profile.py | Pure Pursuit·진행도·목표 속도 |
| 동일 | route_rviz.py | 차량·목표·기록 경로 표시 |
| morai_lidar_perception | lidar_obstacle_detector.py / detection_core.py | 점군 필터·지면·군집·원시 후보 |
| 동일 | motion_compensation.py | 점별 시각의 차량 자세 보간·자차 이동 보정 |
| 동일 | map_obstacle_view.py | 지도 좌표 변환·관측 박스·RViz 표시 |
| 동일 | obstacle_tracking.py | 칼만 위치/속도·객체 연결·크기 추정 |
| 동일 | heading_confidence.py | 정지/출발·방향 근거·정지 중 교정 |
| 동일 | box_fitting.py / structure_outline.py / road_mask.py | 관측 표면 박스·벽 윤곽·낮은 도로 밖 후보 표시 제외 |
| morai_common | collision.py / occupancy.py / safety.py | ROS 없는 공통 점유 변환·시각별 충돌·제동 거리 |
| morai_navigation | lattice_planner.py / lattice_core.py / lane_behavior.py | 목적지 연결 차로 선택·회피·글로벌 복귀 |
| morai_bringup | launch/*.launch.py | 구성 통합·공유 차체/조향 파라미터·RViz |

## 실행과 데이터의 구분

1. 센서 노드가 관측을 게시합니다.
2. 지도 계획 노드가 현재 위치와 목적지로 정적 도로 경로를 만듭니다.
3. 장애물 노드는 스캔 시각 자세로 추적하고 관측 점·추정 박스·불확실성 점유 영역을 게시합니다.
4. lattice는 같은 점유 영역으로 후보를 검사하고, 행동 결정이 고른 차로의 지역 경로를 추종기에 전달합니다.
5. 브리지는 현재 차량 운동과 동일 점유 영역으로 제동 거리를 별도 검사합니다. 상세 기준은 [LATTICE_PLANNING.md](LATTICE_PLANNING.md)에 있습니다.

`/perception/lidar_obstacles.id`는 스캔 내 번호입니다. `/perception/planning_obstacles`는 지도 좌표의 지속 추적 ID와 점유 다각형을 제공합니다. 계획·제동은 이 메시지를 사용하며, RViz marker는 표시용입니다. 첫 관측도 제어용 점유에 포함하고 표시 확정 대기로 삭제하지 않습니다.

## 콜백과 지연

LiDAR 입력 수신 콜백과 계산 콜백 그룹을 분리하고 2-thread executor를 사용합니다. 자세 이력은 lock으로 보호한 스냅샷으로 보간합니다. 지도 표시 노드는 동일 스캔을 재처리하지 않고 관측 박스·벽 선분을 캐시하며, 입력 큐는 최신 데이터 위주로 유지합니다. 처리 중 새 점군이 와도 결과는 원래 처리한 점군 시각을 유지합니다.
