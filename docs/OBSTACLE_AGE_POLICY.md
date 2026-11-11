# MORAI lattice 장애물 정보 만료 정지 해제

`./run_lattice_follow.sh`는 `obstacle_age_stop_enabled:=false`로 실행한다.
장애물 정보의 원본 시각이나 수신 후 경과 시간이 0.5초를 넘었다는 이유만으로
플래너·실행기·제어기가 정지하지 않는다. 검증된 경로는 현재 차량 위치와
마지막 정상 객체 관측을 사용해 계속 검사한다.

- 객체 정보와 그 관측 시각을 그대로 유지한다. 현재 시각으로 바꾸거나 빈 객체
  목록을 새 관측으로 만드는 처리는 없다. 새 정상 관측은 즉시 이전 관측을 대체한다.
- `LIDAR STALE`, `STALE_LIDAR`, `STALE_AFTER_PROCESSING` 및 이를 감싼
  만료 전용 오류만 마지막 정상 관측으로 처리한다. 최초 정상 관측이 전혀 없으면
  주행 경로를 허가하지 않는다.
- 실제 차체·예측 경로 충돌, 도로 경계, 경로 진입·조향 한계, 잘못된 객체 형상,
  프레임·맵 불일치, 차량 상태·제어 경로 만료, 신호와 목적지 정지는 유지한다.
- 재출발 대기 중에는 서로 다른 유효 경로 결과를 확인한다. 같은 장애물 관측을
  사용했다는 이유만으로 다음 스캔을 무한히 기다리지 않는다.
- 합류용 MORAI 원본 객체 패킷의 이력·경로 연결·후방 관측 조건은 별개로 유지한다.
  이 설정은 그 조건이나 기존 비상제동 OFF·PID·Pure Pursuit 설정을 바꾸지 않는다.

오래된 관측으로는 그 뒤 새로 나타난 객체를 알 수 없다. 이 설정은 사용자가
요청한 MORAI 시뮬레이터 주행 프로필에만 기본 적용하며, 다른 실행기의 기본값은
기존 만료 검사 ON이다. 기존 조건으로 실행하려면 다음 명령을 사용한다.

```bash
./run_lattice_follow.sh obstacle_age_stop_enabled:=true
```

`/planning/execution_status`의 `obstacle_age_stop_enabled`와
`checked_sensor_age_s`에서 정책과 실제 관측 나이를 함께 확인할 수 있다.
관련 검사는 `tests/test_obstacle_age_stop_off.py`와
`src/morai_merge/test/test_merge_obstacle_age_stop_off.py`에 있다.
