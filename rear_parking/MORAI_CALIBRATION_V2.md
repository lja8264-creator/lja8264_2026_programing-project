# 저장한 MORAI 기록을 이용한 반응 모델 개선

2026-11-08. 새 속도 모델과 위치/방향 기준점 진단 코드를 추가했다.
**새 모델은 검증용 후보이며 현재 학습과 ROS TF에는 적용하지 않았다.** 이번 작업은
저장된 실제 기록으로 실행했고 MORAI에 추가 주행 명령을 보내지 않았다.

## 속도 모델

`longitudinal.py`의 `SecondOrderLongitudinal`은 목표 속도에 대한 지연과2차 반응을
표현한다. 실제 속도를 목표 값으로 덮어쓰지 않는다. 가감속/최대속도를 제한하고,
정지는 지연된 추진 명령을 취소한다. 기어는 기존과 같이 정지·대기 후 바꾼다.
강한 응답 파라미터에서도 적분이 불안정해지지 않도록 내부 시간 간격을 제한한다.
`model.py`는 `vehicle.longitudinal_model: second_order_v1`일 때만 이를 사용한다.
설정이 없거나 first_order이면 기존 코드 경로를 사용한다.

식별용 `active_002`만으로 파라미터를 적합하고 지연0~0.5초 후보를 비교했다.
`validation_002`는 적합/지연 선택에 사용하지 않았다. 다만 이미 분석에 여러 번 쓴
개발 검증 기록이며 최종 미사용 시험 세트는 아니다.

|연속 재생 속도 RMSE|식별 기록|별도 검증 기록|
|---|---:|---:|
|기존2D|0.07531m/s|0.08993m/s|
|이전1차 보정 후보|0.04983m/s|0.06388m/s|
|새2차 후보|0.03970m/s|0.06251m/s|

위 연속 재생은 각 주행 구간마다 초기화하지 않고 속도 반응 상태를 계속 이어갔다.
위치·방향 주차 성공 평가가 아닌 속도 채널 검증이다. 원본2D 대비 검증 오차는
약30.5% 감소했지만 **이전 후보 대비 추가 감소는 약2.1%**다. 큰 시작/기어 전환
순간의 속도 초과는 여전히 충분히 재현하지 못한다. 최적화 경계에 걸린 파라미터는 없다.

선택 후보: 자연주파수5.40/s,감쇠0.615,명령 지연0.2초,정지 이득10.80/s,
가속 한계4.98·감속 한계2.55m/s². 이것은 응답 근사모델의 적합 값이며 MORAI의
물리 제원으로 확정한 값이 아니다. 조향은 이전 검증 후보를 사용했다.
새 숨은 가속도/지연 상태가 생기므로 실제 정책 학습에는 관측 가능한 속도 변화나
제어 이력의 활용도 추가 검토해야 한다. 기존 모델과 같다는 뜻이 아니다.

실행 결과: `reports/morai_calibration_v2/second_order_002/report.json`.
설정: 같은 폴더 `candidate_NOT_ADOPTED.yaml`.

![연속 검증 기록과 예측](reports/morai_calibration_v2/continuous_validation.png)

## 위치 기준점 진단

이전에는 보고된 방향각과 실제 이동 방향이 같다고 가정해서,좌/우 회전의 뒤 차축
오프셋 추정이−0.3/+0.3m로 달랐다. `morai_pose_audit.py`는 이 두 원인을 분리한다.
속도가 안정된 구간을 고르고 서로 겹치지 않는1초 회전 창으로 방향 차이와 위치
오프셋을 함께 추정한다. 직진도 별도로 확인한다.

|추정 항목|식별 기록|별도 검증 기록|
|---|---:|---:|
|보고 방향각−이동 방향의 후보 차이|1.408°|1.379°|
|위 가정에서의 뒤 차축 대비 위치 오프셋|0.0149m|0.0160m|
|사용한 독립 회전 창|6개|4개|

검증의 직진에서도 약1.35° 차이가 관측됐다. 식별 기록에서 구한 후보를 검증 기록에
그대로 사용했을 때 위치 적분 RMSE는0.0361→0.0034m였다. **매 프레임 실측 속도와
실측 방향각을 공급한 운동 일관성 검사**이므로,독립적인 차량 모델의 위치 예측
성공이나 실제 주차 성능으로 해석하면 안 된다.

이 결과는 운동방향의 미끄러짐/차체 정렬 차이로도 나타날 수 있다. 따라서1.4°를
센서 오차라고 확정하거나 ROS yaw에서 바로 빼지 않는다. 1.5cm 역시 물리적 뒤 차축
중심을 직접 측정한 값이 아니다. `pose_reference_confirmed:false`를 유지한다.
공식 통신 문서와 설치된 센서 설정에서도 물리적 차축 원점을 확정할 근거는 찾지 못했다.

차체·바퀴 위치의 독립 기준(시뮬레이터 차량 원점 정의 또는 실제 모델의 차축/원점
표시)이 확인되면 그 기준으로 위 후보를 대조해야 한다. 확정 전에는 충돌 외곽이나
카메라 TF를 이 수치로 이동시키지 않는다. 결과는 `pose_audit.json`에 있다.

## 실행 명령

`/home/a/morai_ws`에서 기존 venv 사용. 설치는
`.venv-parking/bin/pip install -e './rear_parking[calibration,maneuver]'`.

```bash
# 원본 데이터는 보존하므로 새 출력 폴더 사용
.venv-parking/bin/python -m parking_rl.morai_second_order_fit \
  --config rear_parking/configs/hierarchy_v1/config.yaml \
  --train rear_parking/reports/morai_calibration_v1/active_002/events.jsonl \
  --validation rear_parking/reports/morai_calibration_v1/validation_002/events.jsonl \
  --first-candidate rear_parking/reports/morai_calibration_v1/component_fit_002/report.json \
  --output rear_parking/reports/second_order_NEW
.venv-parking/bin/python -m parking_rl.morai_pose_audit \
  --train rear_parking/reports/morai_calibration_v1/active_002/events.jsonl \
  --validation rear_parking/reports/morai_calibration_v1/validation_002/events.jsonl \
  --output rear_parking/reports/pose_audit_NEW.json
# 후보 환경 인터페이스 검사. 차량 명령을 보내지 않는다.
.venv-parking/bin/parking-rl --config rear_parking/reports/morai_calibration_v2/second_order_002/candidate_NOT_ADOPTED.yaml check
.venv-parking/bin/python -m pytest rear_parking/tests/test_longitudinal.py rear_parking/tests/test_pose_audit.py -q
```

같은 동결 후면 정책의 원래 물리/후보 물리 평가를
`reports/morai_calibration_v2/rear_policy_dynamics/`에 따로 기록했다. 기존 단순 후면
주차 고정 검증12개를 사용한2D 비교이며 전면 접근·카메라·MORAI 평가는 아니다.
후보 환경에서 기존 정책이 잘 작동한다는 가정으로 현재 학습을 바꾸지 않는다.

## 구현과 검증 범위

추가: `longitudinal.py`, `morai_second_order_fit.py`, `morai_second_order_plot.py`,
`morai_pose_audit.py`, `test_longitudinal.py`, `test_pose_audit.py`.
변경: `model.py`의 선택적 속도 응답 분기. 기존 차체·관측·보상 설정은 보존했다.

초과 반응/정착,지연,정지 후 오래된 명령 취소,정지 후 기어 전환,적분 안정성,
방향 차이와 차축 오프셋의 분리 및 회전 근거 부족 거부를 검사했다.
후보 Gymnasium check_env도 통과했다. 전체 회귀 결과는 같은 reports 폴더의
`release_tests.xml`과 `runtime_audit.json`에 정리한다.

현재 후보는 제한된 저속 기록에 대한 근사다. 기어 전환 직후의 큰 속도 초과,
독립 물리 기준점,새 조건/속도 기록과 주차 성공 평가가 남아 있다.

## 실제 정책 전이·회귀 검사 결과

같은 동결 후면주차 정책의 기존 검증12개를 원래 물리와 후보 물리에서 평가했다.
원래 물리에서는 성공12/12·선 침범 없는 성공12/12였지만,후보 물리에서는
성공8/12·선 침범 없는 성공6/12,시간 초과4/12였다. 가중치/정규화 통계는 갱신하지
않았다. **반응 모델을 바꾸면 정책 성능이 그대로 유지되지 않는다.** 이 결과는2D에서의
비교이며 MORAI 성공률이 아니다. 후보 채택 전 별도 정책 적응 학습과 검증이 필요하다.

전체 회귀 테스트192개가100.61초에 통과했다(외부 패키지 경고2개).
후보 Gymnasium 검사도 통과했다. 기존 학습 설정과 후면 모델 SHA256을 확인했고,
현재 두 학습 프로세스는 유지했다. 이번 반복에서는 실제 차량 명령을 보내지 않았다.
