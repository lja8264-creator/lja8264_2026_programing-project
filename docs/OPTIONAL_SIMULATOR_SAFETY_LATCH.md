# MORAI 수동 해제 잠금 선택 설정

safety_latch_enabled 파라미터를 bridge 및 launch에 추가했습니다. 일반 노드/launch
기본값은 true이며, run_lattice_follow.sh의 MORAI 실행 기본값은 false입니다.
사용자의 잠금 제거 요청에 따라 이 시뮬레이터 실행에서만 수동 /safety/reset 요구를
제거합니다. 현재 긴급제동·센서/상태 watchdog·독립 속도 제한은 그대로입니다.

false일 때도 위험 조건이 유지되면 모든 tick에서 브레이크를 보냅니다. 기존 active
명령만 계속 보내는 것으로는 bridge의 재출발 차단을 해제하지 않습니다. tracker의
정지/시작 및 기존 장애물 대기 재개 정책은 변경하지 않습니다. 별도 자동 재출발
기능을 추가하지 않습니다. 새로운 시작 의도로 경로·현재 안전 검사를 통과하면
/safety/reset 없이 재출발할 수 있습니다.

기존 latch 복원 파일과 false 설정을 함께 사용하면 시작 시 거부합니다. 해제하지
않고 유지해야 할 실행에서는 safety_latch_enabled:=true로 기존 동작을 사용합니다.

tests/test_optional_safety_latch.py는 실제 UDP 전송 없이 긴급제동 지속, stale
센서 정지, 이전 active 명령의 자동 재출발 차단 및 새 시작 의도를 검증합니다.
