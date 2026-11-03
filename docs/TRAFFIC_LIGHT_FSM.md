# 신호등 / 정지선 FSM (2026-11-02)

## 동작

주행 경로의 제어 링크와 연결된 MGeo 차량 신호등을 찾아 `from_node_idx`의 `on_stop_line=true` 노드를 정지선 기준으로 사용한다. KATRI의 제어 링크 68개 모두 해당 연결을 갖는 것을 확인했다. 단순히 화면의 빨간 상자 하나가 있다는 이유로 다른 차로·교차로의 신호를 채택하지 않는다.

- CRUISE: 경로에 다음 제어 정지선이 없거나 아직 멀다.
- APPROACH_RED: 해당 경로 신호가 적색/적황/황색이면 정지선까지의 거리로 속도 상한을 낮춘다.
- APPROACH_UNKNOWN: 지도상 신호 제어 정지선인데 신호를 아직 확인하지 못했거나 놓치면 정지 가능한 속도로 접근한다. 카메라에서 신호가 안 보인다는 이유로 통과 허가를 만들지 않는다.
- STOPPED_RED / STOPPED_UNKNOWN: 앞 범퍼가 정지선보다 약 1 m 앞에 있도록 정지한다. 미션은 유지하지만 제동을 계속한다.
- PROCEED: 경로 진행 방향에 허용되는 신호가 서로 다른 영상 2개 이상, 0.15 s 이상 확인되면 출발한다. 중복 영상은 확인 횟수에 넣지 않는다.
- CROSSING: 신호 허가를 받아 앞 범퍼가 선을 통과한 뒤에는 단순 영상 소실로 교차로 안에서 다시 정지하지 않는다. 뒤 범퍼가 통과하면 다음 정지선으로 넘어간다.

정지선에 너무 늦게 적색이 들어오면 late_braking을 표시하고 제동한다. 이미 물리적인 정지거리가 부족한 경우 정지선 준수를 보장하지 않는다. 노드를 주행 중 새로 시작할 때 이미 차량 전체가 지난 정지선은 건너뛰며, 작동 중 허가 없이 지나친 선을 단순히 과거로 취급해 해제하지 않는다.

## 카메라 / 지도 연결

사용자가 저장한 traffic_fsm_camera.json을 확인했다. 실제 UDP 9092 스트림은 카메라 1이며 xyz=(3.589, 0.006, 0.444)m, rpy=(0,0,0)deg, 640×480, 수평 FOV=90deg다. 처음 알려준 xyz 약 (1.78,-0.03,1.09)는 다른 카메라 5(UDP 9090)였다. src/morai_bringup/config/traffic_fsm.yaml은 실제 스트림 기준이다.

영상 원본 시각의 Odometry를 TF 버퍼에서 보간해 지도 신호를 투영한다. 외삽 및 큰 자세 공백은 허용하지 않는다. 다른 차로 신호·버스·보행 신호도 매칭 경쟁 대상에 포함하고, 그중 주행 링크를 제어하는 차량 신호만 사용한다. 모호하면 UNKNOWN이며 초록 허가를 내지 않는다.

실제 렌더링된 등화와 MGeo 점의 높이 차이가 남아 있어 높이 방향으로만 최대 ±1.5 m 범위를 사용한다. 가로 매칭과 복수 신호 모호성 검사는 유지한다. 이 범위를 넘으면 무시하며 제한 없이 픽셀 오차를 늘리지 않는다. 실제 투영 중심 오차와 범위 내 오차를 association에 함께 기록한다. 다른 맵·센서에서는 다시 검증해야 한다.

## 제어 연결

traffic_light_fsm 노드는 /vehicle/state, /localization/kinematic_state, /planning/route, /camera/traffic_detections를 읽고 /behavior/traffic_light_constraint (String JSON)를 발행한다. 차량 명령은 직접 발행하지 않는다.

제약에는 원본 경로 stamp·map_id·frame_id·차량 관측 시각을 포함한다. PathTracker가 고정 직진 속도와 다른 속도 정책을 적용한 뒤 최종 상한으로 적용한다. 따라서 fixed_speed=true도 적색 정지를 덮어쓰지 않는다. 수동 정지·충돌 안전 감시는 그대로 우선한다.

VehicleCommandBridge도 현재 경로의 적색 대기를 확인해 정상적인 armed hold로 유지한다. 빨간불/초록불 제약과 제어 패킷의 도착 순서가 달라도 정지를 명령 실패로 잠그지 않는다. 기존 충돌 래치나 입력 안전 블록을 해제하지 않는다. 수동 비활성화·새 경로·안전 개입은 대기 문맥을 무효화한다.

내부 단위는 m, s, rad, m/s, 지도 프레임은 mgeo_local이다. 감속 계획은 1 m/s²와 응답 여유 0.5 s, 앞 길이 3.5 m, 정지 여유 1 m다. 속도 상한은 v×response + v²/(2a) ≤ 정지 가능 거리로 계산한다.

## 실행

```bash
cd /home/a/morai_ws
# 터미널 1: 영상 수신 + 학습 신호등 검출
./run_traffic_camera.sh
# 터미널 2: 기존 주행 종료 후 FSM 포함하여 재시작
./stop_map_obstacles.sh
./run_lattice_follow.sh
```

MORAI에서 Ego와 지도가 준비된 상태로 RViz 목적지를 지정한다. 재시작 전의 기존 PathTracker에는 새 FSM 제약이 적용되지 않는다. 기본 1단계 미리보기와 일반 navigation.launch는 변경하지 않았고, 명시적 follow 스크립트가 traffic_light_fsm:=true를 선택한다. 비교 시험에서 끄려면 `./run_lattice_follow.sh traffic_light_fsm:=false`를 사용한다.

## 검증과 현재 범위

- 전체 회귀 1740개 통과 및 추가 매칭·브리지 경계 11개 통과.
- 순수 모의 모델에서 초기 50 km/h 접근 후 적색 정지·대기·초록 해제를 검사했다.
- 격리 ROS 도메인 192와 private UDP로 전체 계획·FSM·추종·브리지를 연결했다. 빨간불에 앞 범퍼가 선 1.08 m 전에 멈추고 대기한 뒤 초록불에서 다시 출발했다. 이는 실제 MORAI 주행 결과가 아니다.
- 실제 MORAI 카메라에서는 현재 경로 신호(C119BS010028/29)를 매칭하고 초록/노랑에 따른 PROCEED/APPROACH_RED 전환을 관측했다. 실제 차량 정지선 제동 시험은 아직 하지 않았다.
- 초기 격리 시험에는 가속도 명령을 속도 증분으로 잘못 처리한 fixture 문제가 있어 수정했다. 실제 장치 출력과 같은 지속 가속도 모델로 재검사했다. 신호 변경 시 브리지 패킷 순서에 의한 재출발 잠김도 별도 회귀 검사로 다뤘다.
- 6종 모델의 희소 좌회전·결합 신호 성능은 별도 독립 검증이 부족하다.

주요 코드: traffic_light_fsm.py, traffic_stop_map.py, traffic_signal_projection.py, traffic_light_fsm_node.py. 근거는 verification/traffic_fsm_*_20261102.log 및 traffic_fsm_private_result_20261102.json이다.

새 구성으로 실제 주행 스택을 재시작했고 PathTracker의 실행 중 파라미터와 VehicleCommandBridge 프로세스의 실제 launch 파라미터 파일에서 traffic_light_fsm_enabled=true를 확인했다. 주행 시작은 RViz에서 새 목적지를 지정해야 한다. 정지선 제동의 실제 MORAI 비교 시험은 아직 미완료다.

## 초록불 출발 조향 대기 수정

실제 로그에서 FSM은 PROCEED였지만 제어기는 ALIGN_STEERING에 고정돼 있었다. 신호 상한이 양수인데도 조향 준비용 0 속도를 신호 정지로 취급해 stop=true로 바꾸고, 그 결과 조향각까지 이전 값으로 고정하는 순환이었다.

PathTracker는 이제 최종 요청 속도가 아니라 신호 제약 자체가 0인 경우에만 신호 정지를 설정한다. 초록불에서 기존 ALIGN_STEERING의 정차 조향을 허용하고 조향이 맞으면 기존 속도 정책으로 출발한다. 빨간불과 수동·안전 정지의 제동 권한은 유지한다. 관련 제어기·브리지 회귀 24개와 정지/재출발 격리 통합 검사를 통과했다.

수정 후 전체 회귀 1743개 통과. 같은 목적지를 복원한 실제 MORAI에서 FSM PROCEED와 ACTIVE: TRACK을 확인했고, 0 m/s에서 0.41 m/s 이상으로 출발한 것을 관측했다. 이후 주행 로그에서도 이동이 지속됐다. 근거는 verification/green_alignment_fixed_live_result_20261102.json이다. 이 확인은 초록불 출발에 대한 것으로 전체 경로의 모든 정지 문제가 해결됐다는 뜻은 아니다.
