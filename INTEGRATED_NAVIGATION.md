# 벡터맵·라이다·목적지 경로 추종 통합

현재 `run_map_obstacles.sh`는 차량 상태, 3D MGeo 벡터맵, LiDAR 검출·추적,
Dijkstra 경로 계획, Pure Pursuit 추종, MORAI UDP 제어 연결과 RViz를 함께 실행합니다.
RViz의 녹색 경로 표시는 기본으로 켜져 있습니다. ROS 2 Jazzy 기준입니다.

## 경로 미리보기 (기본)

```bash
cd ~/morai_ws
./run_map_obstacles.sh
```

MORAI에서 기존 KATRI 맵·차량과 상태 UDP 9094, LiDAR UDP 2368을 사용합니다.
RViz 상단 `2D Goal Pose`로 도로 위 목적지를 누르고 진행 방향으로 드래그합니다.
현재 위치에서 목적지까지 Dijkstra 경로가 `/planning/route`와
`/mgeo/planned_path`에 게시되고 녹색으로 표시됩니다. 기본 모드는 MORAI로
주행 제어 패킷을 보내지 않습니다. 목적지 화살표는 도착 차로의 진행 방향에 맞춥니다.

## 목적지 지정 후 자동 출발 모드

기존 세션을 종료하고, 다음과 같이 명시적으로 활성화합니다.

```bash
cd ~/morai_ws
./stop_map_obstacles.sh
./run_map_obstacles.sh drive_enabled:=true auto_start:=true max_speed_kmh:=30.0 fixed_speed:=true
```

MORAI 제어 입력은 기존 UDP 포트 9093을 사용합니다. 유효한 차량 상태와
같은 맵의 새 경로가 있을 때 목적지 선택 후 경로 추종이 시작됩니다.
차량이 경로에서 2m 이내이고 진행 방향이 경로와 45도 이내여야 합니다.
오래된 경로(1초 초과) 수신만으로 자동 출발하지 않습니다. 상태·지도·경로
검사가 실패하면 출발하지 않으며 `/navigation/controller_status`에 이유를 냅니다.
통합 실행의 주행 프로필은 30km/h 고정 목표입니다. preview 기본값은 유지되므로 drive_enabled를 켜기 전에는 제어 패킷을 보내지 않습니다.

`drive_enabled:=true auto_start:=false`이면 목적지를 찍어도 대기하고,
다른 터미널에서 아래 서비스를 호출해야 출발합니다.

```bash
source /opt/ros/jazzy/setup.bash
source ~/morai_ws/install/setup.bash
export ROS_DOMAIN_ID=13
ros2 service call /mgeo/start std_srvs/srv/Trigger '{}'
```

## 정지·목적지 변경

```bash
ros2 service call /mgeo/stop std_srvs/srv/Trigger '{}'
ros2 service call /mgeo/clear_route std_srvs/srv/Trigger '{}'
```

정지 후 경로를 지우고 새 목적지를 선택합니다. `auto_start:=true`에서는
새 목적지가 새 출발 요청이 됩니다. 차량 상태 누락·지도 변경·경로 이탈은
추종 중지 조건이며, 상태가 복구됐다고 자동 재출발하지 않습니다.
전체 종료는 `./stop_map_obstacles.sh`입니다.

## lattice 지역 계획 적용

현재 통합 화면은 `lattice_enabled=true`가 기본입니다. 전역 Dijkstra 경로와
원본 LiDAR 장애물로 회피 후보를 만들고 선택한 지역 경로를 추종합니다.
모든 후보가 막히거나 인지/지역 계획이 오래되면 정지 명령을 냅니다.
처음 적용한 정적 장애물·저속 MORAI용 구현이며, 신호등 판단·움직이는 차량의
미래 경로 기반 회피·고속도로 안전성은 구현/검증한 것이 아닙니다.
상세 설정·토픽·검증·제약은 [LATTICE_PLANNING.md](LATTICE_PLANNING.md)를 참고합니다.

기존 경로 추종 단독 검증은 domain107의 합성 상태·점군과 별도 UDP sink로 수행합니다.
`tools/verify_integrated_navigation.py`는 lattice를 명시적으로 끈 미리보기에서 송신이 없는지,
명시적 주행 옵션에서 목적지→경로→자동 활성화→제어 패킷이 이어지는지,
상태 누락 시 제동/재출발 방지와 맵 변경 시 경로 제거를 검사합니다.
실제 MORAI 제어 포트로 테스트 명령을 보내지 않습니다.

설정 변경 후 빌드:

```bash
cd ~/morai_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-select vehicle_state_interface_msgs morai_navigation morai_bringup
```

RViz 통합 창 설정은 내부 navigation/lidar include와 scoped GroupAction으로
분리합니다. 내부 rviz=false가 외부 통합 창의 rviz=true를 덮어쓰지 않습니다.
