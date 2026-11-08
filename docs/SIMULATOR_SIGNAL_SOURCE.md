# MORAI 실제 신호 상태와 카메라 영상 불일치

2026-11-04 KATRI C119BS010073에서 Get TrafficLight Status UDP 패킷은
light_type=0, status=16(초록)을 보고했지만 Camera-1 영상과 모델은 red였습니다.
이 상태에서 카메라 판정만으로는 출발이 차단됩니다. 카메라 색 인식이
수정되었다는 의미로 취급하지 않습니다.

`run_lattice_follow.sh`는 시뮬레이터 주행용으로 `traffic_signal_source:=simulator_udp`와
`simulator_three_lamp_left_on_green:=true`를 명시합니다. 일반 launch 및 노드 기본은
camera이며, `traffic_signal_source:=camera`로 기존 방식으로 실행할 수 있습니다.
3구 신호 초록에서 좌회전을 허용하는 옵션은 이 MORAI 테스트 설정에만 적용합니다.
4구 신호의 좌회전에는 여전히 좌회전 화살표 비트가 필요합니다.

FSM은 127.0.0.1 UDP 7502를 수신하며 헤더, 길이, 데이터 크기, ID, 신호 타입,
상태 비트와 꼬리를 검사합니다. 해당 시점의 경로 정지선 신호 ID가 일치하고
수신 후 0.5초 이내인 상태만 사용합니다. 초록은 기존 2프레임·0.15초 확인 후
진행합니다. 잘못된 ID나 오래된 상태는 진행 허가를 주지 않습니다.
신호 소스가 달라도 최신 위치, 경로 검증, 장애물 제동, 출발 명령은 그대로 필요합니다.

UDP 패킷에는 원본 timestamp가 없어 로컬 수신 ROS 시각을 사용합니다.
신호등을 강제로 초록으로 바꾸거나 카메라 검출 결과를 위조하지 않습니다.
`/behavior/traffic_light_constraint`의 signal_source와 association.simulator_status에서
실제 사용한 소스·ID·타입·상태를 확인할 수 있습니다.

공식 프로토콜: https://help-morai-sim-en.scrollhelp.site/morai-sim-standard-en/udp-network-settings


## 짧은 장애물 접근 경로의 전달 계약

`LocalPlan.status`의 `:BRAKING_PREFIX` 접미사는 플래너가 차체 전체와 현재
장애물을 검사하고 잘라낸 비종단 경로임을 보존합니다. 실행기는 이 표시를
복원한 후에도 최신 입력·차체 충돌·도로·조향 검사를 다시 수행합니다.
이 경로의 끝에는 이미 전방 차체 공간이 반영돼 있으므로 설정된 범퍼 간격만
추가 예약합니다. 일반적인 유한 경로는 기존 전방 길이 예약을 유지합니다.
접미사는 목적지 도착이나 미검증 경로 연장 권한을 주지 않습니다.
