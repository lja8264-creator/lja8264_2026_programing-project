# PPO 가상 차량과 MORAI 조향 기준 연결

사용자가 현재 차량의 앞바퀴 최대각을 **45도**로 확인했다. 이후 모델·시범 데이터 이전과 학습 실행 상태는 [45도 적응 기록](PPO_STEERING_45_ADAPTATION_20261117.md)을 따른다. 아래 36.25도 수치는 이전 측정 기록의 기준이며 현재 설정을 뜻하지 않는다.

## 적용 범위

가상 차량, 관측 정규화, PPO 조향 행동은 기존 `vehicle.max_steer`(라디안)를 사용한다. MORAI PPO 주차 실행기의 UDP sender에도 같은 값을 명시적으로 전달하도록 연결했다. 정상 명령, 기존 제동 상태 명령, 기존 부모 측 fallback 패킷에 모두 동일한 조향 분모를 사용한다. 제동 조건, 속도 제한, heartbeat 및 기어 처리 동작은 변경하지 않았다. 다른 일반 주행/lattice 실행기도 변경하지 않았다.

예를 들어 검증된 실제 최대각이 60도인 설정이라면 45도 앞바퀴 명령은 UDP 크기 0.75로 전송돼야 한다. 예전 기본 분모 36.25도를 계속 쓰면 45도를 거부하거나 동일한 물리 각도를 표현하지 못한다. 이번 변경은 sender가 임의의 별도 기본값 대신 frozen policy의 차량 모델 최대각을 전달받도록 한 것이다. 기존 36.25도 모델의 전송 바이트는 같다.

## 실제 근거와 미확인 사항

이번 작업 시작 시 학습 환경 최대각은 36.25도였고, 이후 사용자가 현재 MORAI 설정의 앞바퀴 최대각을 45도로 확인했다. Simulator가 종료돼 있어 실제 응답을 새로 측정하지는 못했다. MORAI 전체 차량에 60도라는 공통 상한이 있다고 가정하지 않는다. 핸들 최대각인 `MaxSWA`와 앞바퀴 최대각인 `Max Steer Angle`도 구분한다.

기존 2026-11-08 MORAI 측정 원본을 읽기 전용으로 재분석했다. 정지 상태에서 명령이 안정된 양방향 조향 구간의 UDP 정규화 명령과 실제 앞바퀴 피드백을 대조했다.

| 기록 | 안정 구간 표본 | 추정된 정규화 명령의 최대각 기준 | 실제 각도 RMSE |
| --- | ---: | ---: | ---: |
| active_002 | 65 | 36.25000058° | 0.000000138° |
| validation_002 | 79 | 36.24999951° | 0.000000093° |

이는 당시 기록에서 36.25도 기준의 명령 변환이 맞았다는 근거다. 실제 최대 잠금각까지 회전시킨 시험이나 현재 차량이 같다는 확인은 아니다. 60도로 값을 가정하지 않고 사용자 확인값 45도를 적용한다. 원본과 해시는 `rear_parking/reports/steering_contract_20261117/{identification,validation,status}.json`에 기록한다.

## 확인 도구

`parking_rl.steering_contract`는 저장한 원본만 읽으며 차량 명령을 보내지 않는다.

```bash
PYTHONPATH=rear_parking/src .venv-parking/bin/python -m parking_rl.steering_contract \
  rear_parking/reports/morai_calibration_v1/validation_002/events.jsonl \
  --max-steer-deg 36.25 --output /tmp/steering_mapping_audit.json
```

양방향 정지 상태의 안정 표본이 부족하거나 측정 부호/범위가 다르면 거부한다. 결과는 `full_lock_measured: false`, `current_vehicle_verified: false`로 구분해 표시한다. 재현용 파일을 덮어쓰지 않는다.

## 검증과 후속 적용 조건

합성 36.25°/45°/60° 최대각에서 가상 actuator·bicycle 회전과 UDP 정규화의 일치, 정상/기존 제동 패킷의 동일 조향 기준, 잘못된 최대각 거부, 원본 기록과 현재 차량 확인의 구분을 검사한다. 이 합성 검사를 실제 MORAI 60도 응답 확인으로 해석하지 않는다. 모든 테스트는 MORAI 목적지로 명령을 보내지 않는다.

조향·UDP speed contract·MORAI 주차 실행·direct controller·calibration 관련 검사 86개가 통과했다. 검사 시 `PYTHONPATH`에 `rear_parking/src`, `src/morai_camera`, `src/morai_common`을 포함했다. workspace 전체 `pytest -q`는 기존 `tests/test_distance_steering_recovery.py`의 `body_checked_local` import 수집 오류로 중단된다. 이번 조향 변경과 무관한 해당 원본은 수정하지 않았다.

45도 적응 분기에서 `vehicle.max_steer`, 관측/행동 스케일, 명령 변환 및 시범 데이터를 함께 맞춘다. 기존 모델의 fingerprint 검사를 우회하거나 과거 시범을 새 물리 모델에서 검증한 것처럼 표시하지 않는다. 8개 환경·1,496개 시작 상태·사선/평행 복습과 나머지 설정은 유지한다.
