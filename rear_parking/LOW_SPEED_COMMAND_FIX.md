# 작은 PPO 속도가 정지로 잘리는 현상 — 2026-11-10

현재 기본 실행은 `deployments/morai_ppo_v9_creep_20261110`이다. v8의 모델 선택과
원본 PPO 가중치/정규화는 그대로 복사했다. 원본 모델의 학습 deadband는0.05m/s이며,
별도로 기록되는 실행 deadband만0.01m/s로 설정했다. 학습 때와 같은 동역학이라고 주장하지 않는다.

이전 기록의 정책 출력 `[1.0, -0.028259836]`은 실제 단위로 약−0.03956m/s였다.
기존 제어기는 이를0으로 만들었다. 새 실행 설정은 이 값을 키우거나 방향을 강제하지 않고
그대로 전달한다. 명시적인0 출력과0.01m/s 미만의 작은 명령은 계속 정지 처리한다.
훈련용 `ParkingEnv`·원본 vehicle 설정·보상·하이퍼파라미터는 바꾸지 않았다.
실행용 `LiveParkingEnv`에서만 액추에이터 복사본에 별도 deadband를 적용한다.
원본/실행 deadband 및 실제 PPO/송신 명령은 report·events.jsonl에 구분하여 기록한다.

## 실제 수행한 검사

- 0 명령 유지, 원래 작은 부호/크기 유지, 잘못된 설정 거부,
  훈련 액추에이터 미변경, 기존 제어/환경 회귀 테스트를 수행했다.
- `reports/creep_stall_replay_v2/comparison.json`: 실제 정체 위치의2D 예측20초.
  0.05 설정에서 이동은 사실상0m,0.01 설정에서 약0.154m였다.
  새 설정에서도 예측 마지막 속도는0이었고 주차 성공은 아니었다.
  이 결과는 제어 필터 문제와 정책 자체의 정체를 구분해야 함을 보여준다.
- `reports/creep_live_shadow`: 실제 입력에서−0.03858m/s를 정지로 잘라내지 않는 것 확인.
  차량 명령은 전송하지 않았다.
- `reports/creep_morai_response_01`:8초 구동 제한을 둔 실제 PPO 시험.
  실제 위치 변화 약0.104m, 종료 직전 목표속도−0.02219m/s,
  측정속도−0.02571m/s였다. fault=null, 정규화 통계 변화 없음.
  계획된 time_limit 종료 후 제동·P 피드백을 확인했다. 주차 성공 시험이 아니다.

가중치를 다시 학습시킨 것이 아니다. 이 수정은 원래 출력이 전달되지 않던 제어 문제를
해결하며, PPO가0에 가까운 출력을 선택하는 정책 자체의 문제까지 해결하지는 않는다.
전체 주차 성능은 새 실행 설정으로 다시 평가해야 한다. v8의 평가 수치를 v9 성능으로 재사용하지 않는다.

## 실행과 되돌리기

기존 명령을 그대로 사용한다. 새 RViz는 v9를 기본값으로 사용한다.

```bash
cd /home/a/morai_ws
ROS_DOMAIN_ID=13 ./rear_parking/scripts/start_morai_parking_rviz.sh --active
```

변경 파일: `direct_live.py`의 명시적 실행 deadband,
`env.py`의 이동 구간 지도 검사 분리(기본 훈련 동작 동일),
`learning.py`/`direct_ppo.py`의 실행 환경을 명시한 오프라인 평가,
`morai_rviz.py`/`run_morai_ppo.sh`의 기본 릴리즈 경로.

```bash
# 원래 deadband를 쓰는 v8 비교 실행
./rear_parking/scripts/run_morai_parking.sh --active --target bay_17 \
  --config rear_parking/deployments/morai_ppo_v8_20261110/catalog.yaml \
  --bundle rear_parking/deployments/morai_ppo_v8_20261110
# 원본 가중치를 보존한 별도 저속 설정 생성: 새 폴더 필요
.venv-parking/bin/python rear_parking/tools/build_creep_release.py \
  --output rear_parking/deployments/creep_NEXT --deadband 0.01
```
