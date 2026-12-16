# MORAI 정체 재현 및 PPO 추가 학습

현재 정체는 주차 완료가 아니다. `bay_17`의 실제 기록에서 PPO가 거의 최대
조향과 매우 작은 속도를 출력했다. 0.05m/s 정지 기준을 0.01m/s로 낮춘 제한
시험에서는 약 10cm 이동했으나, 이후 PPO 출력이 0.01m/s 미만으로 줄어 다시
멈췄다. 작은 명령 전달 수정만으로 주차 완료 문제를 해결했다고 볼 수 없다.

## 확인한 결과

- 동일한 실제 정체 상태에서 기존 PPO 체크포인트 6개를 180초씩 2D 재검사:
  모두 시간 초과. 차량 제어 전송 없음.
  `reports/stalled_model_comparison/comparison.json`에 개별 결과를 보존했다.
- 원본 61입력 PPO의 해당 관측에서 Gaussian 평균은 약 `[1.203, -0.0069]`,
  표준편차는 약 `[0.040, 0.020]`이었다. 조향 출력 제한으로 첫 값은 1이 된다.
  조향 포화와 작은 속도 탐험 범위를 확인했다. 이것만이 모든 실패의 원인이라는
  뜻은 아니다.
- 추가 학습 전 별도 주변 위치 8개 기준 성능: 성공 1/8, 충돌 0/8.
  이는 해당 칸 주변의 소규모 2D 기준값이다. MORAI 성공률이 아니다.

## 변경

`src/parking_rl/stall_recovery.py`는 원본을 보존하는 별도 PPO 실험이다.

- 실제 정체 위치와 주변 128개 위치로 학습, 별도 8개 검증·16개 최종 평가
  위치 생성. 이미 성공한 시작 자세는 제외하고 물리 충돌/영역 검사를 수행한다.
- 이전 모델의 평균 정책·정규화 통계에서 시작한다. 독립 Gaussian 탐험 대신
  PPO의 gSDE를 사용해 8개 결정(4초)마다 탐험 잡음을 다시 뽑는다. 학습 시작
  상태들의 평균 RMS 표준편차를 조향 0.6·속도 0.15(정규화 단위)로 설정하고
  optimizer 모멘트를 초기화한다. 이후 PPO가 갱신한다. 초기 결정적 정책 출력이
  기존 모델과 같은지 수치 검사한다. 실행 중 임의 잡음은 추가하지 않는다.
- 원래 보상, 차량 형상, 성공 판정, 학습률·rollout/batch/epoch 설정 유지.
- 실행에서 사용하는 `LiveParkingEnv`의 저속 0.01m/s 프로필을 학습과 평가에
  동일하게 사용한다. 지도 영역 제동 해제는 현재 실행 설정과 동일하다.
  실제 장애물 충돌 판정은 유지한다.
- 실제 정체 원본 상태는 학습에 사용하므로, 그 상태의 재검사는 독립 평가에
  포함하지 않는다. 주변 분포 역시 범용 주차 능력을 검증하지 않는다.
- 실차/시뮬레이터 명령 전송, 경로계획 교사, 강제 최저 속도, 자동 배포 없음.
- `learning.py`의 평가 callback에 학습 환경 factory를 전달하도록 수정했다.
  별도 실행 프로필을 학습하면서 평가만 기본 물리 환경으로 되돌리는 오류를
  방지한다. 기본 환경을 사용하는 기존 학습 동작은 유지한다.

현재 실험 디렉터리:
`runs/morai_stall_recovery_20261110_03`.
초기 `_01`은 YAML 직렬화 오류로 학습 전 중단됐고 보존했다. 해당 오류는 수정했다.
`_02`의 독립 잡음 탐험은 4,096스텝 후 검증 1/8로 개선이 없었다. 기어 전환 반복이
관측돼 이 분기의 학습 종료 파일을 설정하고 gSDE 분기 `_03`을 만들었다.
기존 일반 주차 학습은 종료하지 않았다.

추가 검사 결과: `_03`의 16,384스텝 시험은 검증 최고 2/8이었으나, 그 모델의
독립 평가 성공은 3/16으로 기존 평균 정책의 4/16보다 낮았다. 실제 정체 상태도
시간 초과였다. 따라서 배포하지 않았다. 이 수치는 범용 주차 성공률이 아니다.

## 오프라인 시범과 상태 이력 입력

`reports/stall_physical_feasibility/result.json`에서는 오프라인 계획을 실제 Gym
액추에이터로 재생해 원래 정체 위치에서 성공(약 28.74초)했다. 이것은 **PPO
성공이 아니다.** 지도 영역 veto 해제는 현재 실행 설정과 같고 물리 장애물 검사,
주차선 감점, 전체 차체 포함·정지·방향 성공 기준은 유지했다.

`src/parking_rl/stall_demonstrations.py`로 주변 24개 위치의 성공 시범을 수집했다.
성공하지 않은 재생은 학습 자료에 채택하지 않는다. 완료 상태와 실제 관측·행동·
보상을 저장한다. 20개는 학습, 4개는 행동 오차 검증용이고, 앞서 만든 주차
성공률 검증/최종 평가 위치와 겹치지 않는다. 61입력 신경망에 이 시범을 반영한
첫 시험도 주차 성공률 검증 0/8로 실패해 적용하지 않았다.

다음 실험은 기존 68입력 구조의 목표 좌표계 특징·이전 명령·정지 시간을
사용한다. `tools/reencode_stall_history.py`는 동일한 시범을 새 관측 규약으로
물리 재생한다. 기존 정규화 행동값을 그대로 복사하지 않고 SI 조향·속도 목표를
통해 변환한다. 61→68을 0으로 패딩하지 않으며, 궤적 차이가 1e-5m/rad를
넘거나 주차 성공 판정이 달라지면 중단한다. 모델과 정규화도 해당 68입력
원본을 사용한다. 61입력 모델과 서로 바꿔 쓸 수 없다.

시범 학습은 PyTorch를 통한 정책 초기 보정이며 PPO 환경 스텝으로 세지 않는다.
이후 PPO 추가 학습은 별도 환경 상호작용 수로 기록한다. 추론에 경로계획,
시범 조회 또는 강제 전후진 명령을 넣지 않는다. 현재 새 후보들의 MORAI 주차
완료는 미검증이며 자동 배포하지 않는다.

## 실제 MORAI에서 확인한 제어 오류 수정

`reports/stall_candidate_morai_active_01/summary.json`의 종료 이유는
`GEAR_ACK_LOST`였다. 관측이 끊겼을 때 제동 코드가 마지막으로 **관측한** 기어를
재전송해, 이미 보낸 새 기어 요청을 되돌릴 수 있었다.

- `morai_live.brake_preserving_requested_gear()`는 마지막으로 송신한 기어를
  유지하면서 속도 0·제동을 전송한다. 관측 복구 시 실제 기어 ACK와 정차를
  확인하고 `GearGuard.resume_after_observation_stop()`로 재개한다.
- 실제 ACK 불일치·미응답·이동 중 전환·이미 발생한 fault는 해제하지 않는다.
- 구동 확인용 8초 예산은 PPO 직접 실행에서 실제 이동 명령 시간으로 계산한다.
  조향 준비·기어 대기·센서 재관측 시간 때문에 구동 시험이 조기 실패하지 않게
  했다. 전체 trial wall-time 제한은 유지한다.
- `direct_live.direct_snapshot_start()`는 실제 D/R과 앞바퀴 각도·속도를 보존한다.
  기존 경로계획용 초기화 함수가 가정하던 `조향 0, D`를 직접 PPO의 검증 초기
  상태로 잘못 쓰지 않는다. P의 오프라인 D 대용은 명시적으로 남기고, 실제
  주행 관측의 P는 계속 0으로 처리한다.

다음 실제 시험 `_02`에서는 전진·후진이 관측됐고, 센서 재관측 8회 뒤에도
기어 오류는 재발하지 않았다. 그러나 `LAUNCH_STEERING_NOT_SETTLED`로 종료했다.
조향 정렬에 성공해 실제 저속 명령을 내보낸 뒤에도 이전 대기 타이머가 남아,
다음 PPO 목표 조향 변경에 누적 타임아웃을 적용하던 오류였다.

- `LaunchGuard.apply()`에서 정렬 확인 후 대기 타이머를 초기화한다.
- 조향 정렬 검사·실제 조향 추종 검사·연속 미응답 타임아웃은 유지한다.
- 관련 회귀 테스트 결과는 `reports/stall_gear_recovery_final_tests.xml`(66개),
  `reports/stall_launch_timer_tests.xml`(17개)에 보존했다. 두 실행에는 중복 테스트가
  있으므로 개수를 더하지 않는다.

실험 후보는 `deployments/morai_stall_candidate_20261110_01`이다. 기본 배포로
올리지 않았다. `.05m/s` 실행 기준에서는 기록된 한 시작 상태의 2D PPO가
약 101초에 주차를 끝냈지만, 별도 주변 위치는 1/8 성공이었다. 따라서 범용
주차 모델이나 성공 보장으로 해석하면 안 된다.

해당 후보의 `stopped_initialization`은 명시적인 실험용 시작 조건이다. 제동·
속도 0 상태에서 기어와 앞바퀴 각도를 맞추고 실제 ACK·각도를 1초 확인한다.
차량을 옮기는 경로계획이나 PPO 주행 동작으로 기록하지 않는다. 설정이 없는
기존 기본 실행에는 이 초기화를 추가하지 않았다.

현재 위치에서의 후속 시험 `_03`은 `continuation_runtime.yaml`을 사용한다.
실행 정지 기준은 `.025m/s`, 초기 앞바퀴 각도는 해당 시점의 실제 측정값을
유지하고 R만 정차 초기화한다. 그 위치의 2D 재검사는 약 109초에 성공했다.
이 역시 학습에 사용한 구간의 진단이며 독립 성공률 검증이 아니다.

최신 실제 시험 결과:

```bash
cat rear_parking/reports/stall_candidate_morai_active_03/summary.json
```

결과 파일의 `result=success`일 때만 실제 주차 완료다. `stopped_fault`,
`time_limit`, 최종 P단은 완료를 뜻하지 않는다. 모델 일반화와 MORAI 성공은
각각 결과 파일의 실제 데이터로 판단해야 한다.

실제 후속 시험 `_03`은 `result=time_limit`, `fault=null`로 끝났다. 센서
재관측 28회를 복구했고 기어 ACK/조향 대기 타이머 오류는 재발하지 않았다.
PPO 추론 338회, 측정 위치로 계산한 이동 궤적 길이는 약 4.79m였다.
**주차는 완료하지 못했다.** 180초 제어 시험 후 측정 정차·P ACK를 확인했으며,
이번 P 전환은 시간 제한 종료 처리다. 정규화 통계는 갱신되지 않았다.
`reports/stall_fix_outcome.json`에 실제 결과와 남은 작업을 저장했다.

따라서 제어의 잘못된 정지 판정 수정과 PPO 주차 성능 개선을 구분한다.
기본 모델을 이번 후보로 교체하지 않았다. 현재 상태에서는 실제 기어 전환·
조향 준비·센서 정지/복구가 포함된 실행 동역학으로 정책을 추가 학습하고,
고정된 독립 시작 위치에서 성능을 다시 확인하는 작업이 남아 있다.

실시간 확인:

```bash
cd /home/a/morai_ws
tail -f rear_parking/reports/stall_recovery_20261110_03.log
cat rear_parking/runs/morai_stall_recovery_20261110_03/status.json
```

`status.json`은 첫 학습 라운드와 검증이 끝난 뒤 생성된다. 그 전에는
`baseline_validation.json`, `round_000/reward_terms.csv`,
`round_000/progress.csv`에서 진행을 확인한다. `*.progress.json`은 병렬 평가의
완료 건수를 기록한다. 평가 동안 가중치·정규화 통계는 갱신하지 않는다.
`state=complete`는 설정된 실험
종료이며 주차를 완전히 학습했다는 뜻이 아니다. 최종 결과는
`held_out_result.json`, `recorded_stall_result.json`에 기록된다.

새 실험 실행(이미 실행 중인 명령을 중복 실행하지 말 것):

```bash
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv-parking/bin/python -m parking_rl.stall_recovery \
  --source rear_parking/deployments/morai_ppo_v9_creep_20261110/policies/previous_61/policy \
  --runtime rear_parking/deployments/morai_ppo_v9_creep_20261110/policies/previous_61/runtime.yaml \
  --recorded rear_parking/reports/stalled_model_comparison/near_v5.json \
  --output rear_parking/runs/morai_stall_recovery_NEW \
  --workers 4 --rounds 4 --steps 4096
```

검증 명령:

```bash
.venv-parking/bin/python -m pytest -q \
  rear_parking/tests/test_stall_recovery.py \
  rear_parking/tests/test_live_creep.py \
  rear_parking/tests/test_learning_runtime.py \
  rear_parking/tests/test_parallel_learning.py \
  rear_parking/tests/test_direct_ppo.py \
  rear_parking/tests/test_physics_env.py
```

원본 모델·기존 일반 주차 학습은 보존한다. 새 모델은 주변 독립 평가,
기존 상황 성능 유지 검사, 제한된 MORAI 시험을 통과하기 전 기본값으로 바꾸지
않는다. 주차 성공률이 개선되지 않으면 스텝 수만 늘리지 않고 탐험·기어 전환·
보상 항목·실행 반응 차이를 분석해야 한다.

최종 코드 검증 기록은 `reports/stall_fix_audit.json`에 모았다. 관련 XML의
중복을 제외한 테스트 124개가 통과했고 원본 정책 파일 해시는 유지됐다.
실제 입력 끊김·기어·조향 타이머 회귀 검사는 다음 명령으로 다시 실행한다.

```bash
.venv-parking/bin/python -m pytest -q \
  rear_parking/tests/test_gear_observation_recovery.py \
  rear_parking/tests/test_launch_guard.py \
  rear_parking/tests/test_morai_live.py \
  rear_parking/tests/test_direct_measured_start.py
```

68입력 후보의 전체 학습·평가 결과는
`runs/morai_stall_history_fit_20261110_01/result.json` 및 `_02/result.json`에
있다. 각각 새 PPO 상호작용 8,192스텝을 수행했다. 시범 학습 epoch를 PPO
스텝에 합산하지 않았다. `.01m/s` 실행 프로필에서 두 후보의 주차 검증 성공은
모두 0/8이었고, 새 최종 평가 위치에서는 각각 2/24·3/24였다. 이 실패 결과도
보존했다. 학습률·정규화 변경 자체를 성공 증거로 제시하지 않는다.

정규화 재보정 후보는 **학습 시범만**으로 RMS를 다시 계산한 뒤 고정했다.
첫 신경망 층도 좌표 변환에 맞춰 변환하고, clipping이 없는 구간에서 초기
정책·가치 출력 보존을 테스트했다(`test_stall_norm.py`). 원본 정규화 파일과
새 후보 통계를 바꿔 끼우면 안 된다.
