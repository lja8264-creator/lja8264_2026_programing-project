# MORAI 자율주행 시스템의 동작 원리

ROS 2 노드들이 센서 관측과 주행 경로를 교환하고, 차량 명령 브리지가 MORAI에 최종 명령을 보낸다. 일반도로에서는 지도 그래프 탐색과 경로 추종을 사용한다. 후면주차의 마지막 기동에서는 SAC 정책이 현재 자세를 보고 속도와 조향을 선택한다.

## 1. 한 장으로 보는 일반도로 주행

```mermaid
flowchart LR
    M[MGeo 지도와 경유지] --> G[전역 경로 탐색]
    L[LiDAR 점군] --> O[지면 분리와 장애물 점유]
    G --> P[지역 경로 후보 검사]
    O --> P
    P --> T[Pure Pursuit 조향과 목표 속도]
    S[교차로 신호와 도로 모드] --> T
    T --> B[속도 PID와 최종 제동 판정]
    O --> B
    V[차량 자세와 실측 속도] --> T
    V --> B
    B --> U[MORAI UDP 차량 명령]
```

전역 경로는 목적지까지 갈 도로를 정한다. 지역 경로는 지금 차체가 통과할 수 있는 곡선을 정한다. 예를 들어 길이 목적지까지 연결돼 있어도, 현재 속도로 전방 장애물 앞에 설 수 있는 거리가 부족하면 브리지가 제동할 수 있다.

## 2. 인지 · 라이다 점군에서 장애물까지

1. **움직이는 차량에서 받은 점의 위치를 보정한다.** 한 번의 스캔에도 점마다 측정 시각이 다르다. `PoseHistory.interpolate()`는 해당 시각의 차량 자세를 구하고 `deskew()`는 각 점을 공통 기준으로 옮긴다. [자세 이력과 스캔 보정](../src/morai_lidar_perception/morai_lidar_perception/motion_compensation.py)
2. **지면과 차체를 제거한다.** `detect()`가 유효한 3차원 점을 고르고 차량 자체와 관심 영역 밖의 점을 제거한다. `voxelize()`로 처리할 점 수를 줄이고 `fit_ground()`와 `local_ground_mask()`로 지면을 추정한다. 높이 범위에 남은 점을 `clusters()`로 묶는다. 지면 추정 실패와 입력 과부하는 별도 상태로 반환한다. [점군 검출 코드](../src/morai_lidar_perception/morai_lidar_perception/detection_core.py)
3. **연속 관측에서 객체의 움직임을 추정한다.** `ObstacleTracker.update()`가 현재 검출과 기존 추적 상태를 갱신한다. RViz용 `preview()`는 표시 시점의 모습을 예측할 수 있다. 제동 분석에는 제어용 장애물과 그 측정 시각을 사용한다. [객체 추적](../src/morai_lidar_perception/morai_lidar_perception/obstacle_tracking.py) · [제어용 입력의 지연 측정](INPUT_LATENCY_VALIDATION.md)

## 3. 판단 · 목적지와 경유지에서 회피 경로까지

| 단계 | 사용하는 함수 | 판단 근거와 결과 |
|---|---|---|
| 도로 연결 | `Planner.match()`, `Planner.route()` | 차량 위치·방향을 지도 링크와 대응시킨다. 우선순위 큐에서 누적 비용이 가장 작은 정점을 꺼내 도로 연결을 탐색하는 다익스트라 방식을 쓴다. 차선 변경 비용과 허용 조건을 반영해 연결 순서를 복원한다. |
| 경유지 지정 | `Planner.route_waypoint()` | 지정점 부근에서 연결 가능한 후보를 평가한다. 경로 거리와 지정점에서 떨어진 거리가 후보 선택에 영향을 준다. |
| 지역 후보 검사 | `LocalRouteSelector.validate()` | 현재 자세에서 후보에 진입할 수 있는지, 곡률·도로 범위·장애물 조건을 만족하는지 검사한다. |
| 장애물 통과 후 복귀 | `swept_rejoin()`, `confirm_return()` | 현재 옆 위치에서 전역 경로에 이어지는 곡선을 검사한다. 복귀 가능 판정의 지속 여부도 확인해 순간적인 변화로 경로가 흔들리는 일을 줄인다. |

실제 저장 장면에서 차는 중심선 옆 3.81m에 있었다. 중심선 앞이 막혀 있어도 현재 위치에서 출발한 16m와 20m 대각선 복귀 후보는 검사를 통과했다. 차가 **실제로 지나갈 곡선 전체**를 확인하도록 설계한 이유다. [전역 탐색](../src/morai_navigation/morai_navigation/planner_core.py) · [지역 후보 선택](../src/morai_navigation/morai_navigation/local_route_core.py) · [복귀 재생 기록](FINAL_OBSTACLE_REJOIN.md)

## 4. 제어 · 선택한 경로를 조향과 가감속으로 변환

**횡방향**은 `pursuit_geometry()`가 담당한다. 경로상 현재 진행 위치에서 속도와 곡률에 맞는 전방 주시 거리를 정하고 목표점을 차량 좌표로 변환한다. Pure Pursuit의 기본 관계는 목표점의 옆 방향 거리 y와 목표점 거리 L을 이용한 곡률 2y/L²이다. 구현은 고속 조건에서 기준 경로 곡률과 횡·방향 오차 보정을 반영하고 조향 명령 범위를 제한한다. [조향 계산](../src/morai_navigation/morai_navigation/pursuit_geometry.py)

**종방향**은 `SpeedPID.update(target, actual, stamp)`가 목표 속도와 실측 속도의 오차로 가속도를 구한다. 실측 상태의 시각을 사용해 같은 패킷을 반복 처리할 때 적분이 과하게 누적되는 일을 막는다. `braking_envelope()`는 속도, 입력 나이, 반응 시간, 감속 능력과 예상 이동 공간으로 제동 여유를 검사한다. 최근 일반도로 최초 제동 5건 중 한 건은 가용 거리 5.70m, 요구 거리 9.58m였다. [PID](../src/morai_vehicle_interface/morai_vehicle_interface/longitudinal_control.py) · [제동 판정](../src/morai_common/morai_common/safety.py) · [차량 명령 브리지](../src/morai_vehicle_interface/morai_vehicle_interface/vehicle_command_bridge.py)

## 5. 합류 · 뒤차와 우리 차가 같은 공간을 쓰는가

1. 지도에서 두 차로가 만나는 지점을 찾고 전역 경로의 접근 방향과 합류 후 진행 방향을 비교한다. 우리 경로가 옆 본선으로 이동해야 할 때 합류 동작을 준비한다. [합류 구간 판단](MERGE_ADVISOR.md)
2. `motion_corridors()`가 객체와 추적 정보에서 예측 이동 영역을 만든다. 뒤차가 일정 시간 동안 진행할 차로 방향으로 폭을 유지해 투영한다. 길이가 길어질수록 폭까지 벌어지는 도형은 옆 차로 점유를 과대평가할 수 있다. [이동 영역 생성](../src/morai_merge/morai_merge/motion_corridors.py)
3. `RearCorridorYield.update()`와 `check_lane()`가 뒤차의 이동 영역, 감지 범위와 우리 진입 경로를 검사한다. 공간이 겹치면 양보하고, 출발 직전에도 조건을 확인한다. 뒤차와의 현재 거리만 같아도 진행 방향과 속도에 따라 결과가 달라진다. [뒤차 양보 판단](../src/morai_merge/morai_merge/rear_yield.py)
4. `MergeCoordinator.update_committed_reference()`가 실행 측과 기준 경로를 맞춘다. 합류 완료 뒤에는 본선 주행으로 넘긴다. 합류 뒤 재계획에서 중간 경유지를 보존하는지는 추가 검증 항목이다. [합류 실행 조정](../src/morai_merge/morai_merge/coordinator.py)

## 6. 교차로 · 내 경로의 정지선과 신호를 연결

`TrafficStopMap.route_targets()`가 전역 경로에 연결된 정지선 후보를 찾고 `route_progress()`로 차의 진행 위치를 계산한다. 카메라 모드에서는 `YoloTrafficModel.infer()`가 영상에서 신호를 검출한다. 시뮬레이터용 lattice-follow 실행 스크립트는 기본으로 MORAI UDP 신호를 선택한다. 발표 시 사용한 입력원은 실행 설정으로 확인할 수 있다. [정지선 매칭](../src/morai_navigation/morai_navigation/traffic_stop_map.py) · [영상 추론](../src/morai_traffic_light/morai_traffic_light/model.py) · [입력원 설정](SIMULATOR_SIGNAL_SOURCE.md)

`TrafficLightFSM.observe()`는 관측 색상과 시각을 받고 `update()`는 정지선까지 거리와 속도로 접근·정차·통과 상태를 결정한다. 카메라 모드에서는 서로 다른 영상으로 허용 신호를 확인한다. 신호가 불명확하면 정지할 수 있는 속도로 접근하고, 허가를 받아 앞범퍼가 선을 지난 뒤에는 영상이 잠깐 사라져도 교차로 안에서 다시 멈추지 않도록 통과 상태를 유지한다. [상태 전이 코드](../src/morai_navigation/morai_navigation/traffic_light_fsm.py) · [교차로 동작 명세](TRAFFIC_LIGHT_FSM.md)

## 7. 터널 · 차량 좌표계에서 차선 중심을 추종하는 시험

차선 처리 코드의 `LaneDetector.color_masks()`는 영상에서 차선 색 후보를 추출하고 `search()`, `fit_curve()`, `validate_fits()`가 차선 후보를 찾고 곡선의 타당성을 검사한다. `update_center()`는 검출 경계로부터 중심을 갱신한다. [차선 검출](../src/morai_camera/morai_camera/lane_core.py)

터널 시험의 `evaluate()`는 글로벌 위치나 방위를 읽지 않고 차선 기하, 차량 속도, 라이다를 사용한다. `lane_geometry()`에서 얻은 조향으로 곡률 κ를 구하고 목표 속도를 설정 상한과 √(1.5/|κ|) 중 낮은 값으로 제한한다. 직진 자세와 예상 조향 자세 각각에 대해 제동 여유를 검사한다. 필수 입력이 누락되거나 오래되면 준비 실패 사유와 정지 목표를 반환한다. [터널 판단 함수](../src/morai_camera/morai_camera/tunnel_core.py)

**시연 범위** · 기존 터널 실행 스크립트는 카메라 1번 시험 종료 안내를 출력하고 종료한다. 현재 안내되는 카메라 5번 차선 중심 시험은 별도 진입점을 사용한다. 터널 알고리즘 구현과 통합 자동주행 완주 실적은 구분해 발표하는 편이 정확하다. [기존 진입점](../run_tunnel_test.sh) · [카메라 5번 시험](../run_camera5_center_test.sh)

## 8. 고속도로 · 표지판으로 주행 모드를 변경

`HighwaySignConfirmation.observe()`가 110 표지판 관측을 누적한다. 설계 설정은 신뢰도 0.5 이상, 서로 다른 최신 영상 3개 이상, 최소 확인 시간 0.2초다. 확인 결과는 `/behavior/road_speed_mode`로 전달한다. `road_speed_limit()`는 모드 메시지의 유효성과 차량 상태를 확인해 속도 목표 선택에 반영한다. 표지판을 한 프레임 놓쳐도 모드를 유지하고, 지도 변경이나 차량 재배치 시 초기화한다. [도로 모드 코드](../src/morai_common/morai_common/road_speed.py) · [표지판과 ROS 2 연결](HIGHWAY_SIGN_MODE.md)

고속도로 설정의 기본 목표 110km/h, 합류 후 목표 간격 23m는 **명령 설정값**이다. 실제 속도는 선택 경로와 브리지 설정에 따라 달라진다. 시뮬레이터 전용 속도 하한과 제동 예외도 있어 주행 결과를 설명할 때는 사용한 설정을 함께 제시한다. [최종 명령 처리](../src/morai_vehicle_interface/morai_vehicle_interface/vehicle_command_bridge.py)

## 9. 후면주차 · 통로 접근과 SAC 정책 실행

| 순서 | 함수 | 차량에서 일어나는 일 |
|---|---|---|
| ① 좌표 변환 | `world_to_lot()`, `lot_to_world()` | 지도상의 위치·방향을 주차장 원점과 회전에 맞춘다. 같은 칸을 기준으로 정책 상태와 RViz 표시를 대응시킨다. |
| ② 통로 접근 | `plan_aisle_approach_if_needed()`, `execute_aisle_approach()` | 출발 위치에 따라 목표 칸으로 접근할 통로 경로를 구하고 실행한다. |
| ③ 정책 판단 | `build_observation()`, `step_policy_10hz()` | 추정 차량 상태, 체결 기어와 주변 환경으로 관측을 만든다. SAC의 결정적 추론 출력을 두 개의 −1~1 값으로 제한한다. 첫 값은 부호 있는 속도 요청, 둘째는 조향 요청이다. |
| ④ 차량 제어 | `step_control_100hz()`, `shift_morai_gear_stopped()` | 정책 요청을 더 빠른 제어 주기에서 처리하고 정지·변속 절차와 감시 결과를 반영해 MORAI 명령을 만든다. 정책의 후진 요청과 실제 후진 기어 체결은 시각이 다를 수 있다. |
| ⑤ 기동 종료 | `execute_pure_sac_parking()` | 추정 상태와 장애물을 갱신하며 정책과 제어를 반복하고 완료 상태와 오차를 기록한다. |

**사용 모델** · 앞선 PPO 실험 이후 v18 실행기는 SAC Model C의 300만 스텝 체크포인트(seed 105)를 기본으로 읽는다. SAC는 학습 중 행동의 가치와 탐색을 함께 고려하는 연속 제어 알고리즘이다. MORAI 실행에서는 저장된 정책의 `predict(..., deterministic=True)`에 해당하는 경로를 사용한다. [MORAI 실행 코드](../rear_parking/tools/run_morai_v18_sac.py) · [관측과 주기별 제어](../rear_parking/src/parking_v18/morai/operational_adapter.py) · [행동 해석과 변속](../rear_parking/src/parking_v18/controllers/gear_fsm.py) · [모델·설정·평가 결과](../rear_parking/saved_releases/v18_pure_sac_net512_3000k_20261215/)

**시연 결과** · MORAI의 angled_03 한 회에서 70.014초에 정차 완료가 기록됐다. 최종 위치 오차는 7.91cm, 방향 오차는 0.15°였다. 같은 주행의 43~62초에는 변속이 9회 있었다. 발표에서는 단일 주행의 정확도와 변속 품질을 함께 보여줄 수 있다. 전체 칸 성공률을 계산하려면 같은 조건으로 평가한 전체 시도 수가 필요하다. [개발 과정과 실험 기록](MORAI_DEVELOPMENT_HISTORY_KO.html)
