# MORAI 반응 후보에 대한 후면주차 추가 학습

현재 실행: `runs/parking_dynamics_adaptation_ongoing`.
설정: `configs/dynamics_adaptation_v2/config.yaml`.
기존 모델 `runs/parking_far_curriculum_ongoing/round_003/final`에서 SB3 PPO를 이어서
학습한다. 새로운 보정 후보의 **2D 속도/조향 반응에 대한 적응 실험**이며 MORAI
실주행으로 승인을 받거나 배포한 모델이 아니다. 기존 원본·평행주차·전면 접근 학습은 보존한다.

## 바꾼 것과 유지한 것

반응 모델은 `morai_calibration_v2/second_order_002/report.json`의 후보를 사용한다.
관측45개,행동의 조향/목표 속도 의미,차체 제원,주차칸,보상,PPO 기본 설정은 원본과
같다. 원본 정규화 통계를 고정해 입력 변환도 유지한다. 실제 가중치와 PPO 옵티마이저를
이어받고 누적 step573014부터 새 상호작용 수를 더한다.

이번 단계는 **후면주차 정책만** 적응한다. 기존 전면 접근 정책이나 계층 전환 모델을
자동으로 교체하지 않는다. 새 후면 정책이 검증되면 그 반응 모델에서 전환 지점을
다시 검증해야 한다. 물리 차축 기준점은 미확정이며 ROS TF를 바꾸지 않았다.
새 반응에는 숨은 가속도/지연 상태가 있어 학습이 정체되면 관측 가능한 속도 변화나
제어 이력 확장도 별도 실험해야 한다.

학습 출발은 angled_06~11의6개 칸,목표까지9.5~11.5m의 칸 밖 통로,방향±5°,
정지·D/R기어다. 전면 출발을 이 분기에서 학습하는 것은 아니다. 제한80초와 기존
전체 차체 포함·정지·기어·선 침범 보상 조건을 유지한다.

## 데이터와 모델 선택

고정 개발 평가24개(6칸×2기어×2출발)를 만들었다. 매4096step마다 같은 사례로
평가하고 선 침범 없는 성공을 우선해 모델을 선택한다. 기존 가까운 출발의 성능을
함께 검사하고 기존12개 원거리 사례도 비교 기록한다.

모델 선택용 기준은 개발24개 모두 성공·선 침범0을3회 연속 충족하고 가까운 출발
유지 평가75% 이상이다. 통과해도 보편적 성공이나 MORAI 성공은 아니다.
현재 설정은 통과/정체 후에도 계속 학습하며 최고 모델을 보존한다. 개선이 없는
회차의 모델은 다음 학습 시작점으로 채택하지 않고,정체 진단을 기록한다.
`best_by_profile.json`의 최고 모델이 원본을 가리키면 아직 추가 학습 개선 모델을
찾지 못한 것이다. 보상 증가만으로 성공률 개선을 주장하지 않는다.

별도24개는 난수와 출발 조건을 다르게 하고 방향±7.5°로 만든 **새 에피소드**다.
`held_out.json`은 학습 업데이트/체크포인트 선택에 쓰지 않는다. 같은6개 칸이므로
새로운 주차장이나 학습하지 않은 칸의 일반화 시험으로 주장하지 않는다.
초기 생성 시 angled_01~05의9.5m 이상 출발은 지도 유효 조건을 만족하지 못해
채택하지 않았다. 실패 폴더 `configs/dynamics_adaptation_v1`도 보존한다.

## 실행 명령

`/home/a/morai_ws`에서 실행한다.

```bash
# 상태와 화면(보기는 학습을 갱신하지 않음)
.venv-parking/bin/parking-rl auto-status --output rear_parking/runs/parking_dynamics_adaptation_ongoing
.venv-parking/bin/python -m parking_rl.live_view --run rear_parking/runs/parking_dynamics_adaptation_ongoing
# 환경/테스트
.venv-parking/bin/parking-rl --config rear_parking/configs/dynamics_adaptation_v2/config.yaml check
.venv-parking/bin/python -m pytest rear_parking/tests/test_adapt_dynamics.py rear_parking/tests/test_longitudinal.py -q
```

학습 재개는 중단된 경우에만 실행한다. 현재 실행과 중복 시작하지 않는다.
`--resume`은 원본 또는 원하는 회차의 `final` 폴더다. 출력/대시보드는 새 경로를 쓴다.

```bash
.venv-parking/bin/parking-rl --config rear_parking/configs/dynamics_adaptation_v2/config.yaml \
  auto-train --resume rear_parking/runs/parking_far_curriculum_ongoing/round_003/final \
  --output rear_parking/runs/dynamics_adaptation_NEW
.venv-parking/bin/python -m parking_rl.dashboard --source rear_parking/runs/dynamics_adaptation_NEW \
  --logdir logs/parking_dashboard/dynamics_adaptation_NEW
# 현재 writer를 건드리지 않는 검증
.venv-parking/bin/python -m parking_rl.dashboard --source rear_parking/runs/parking_dynamics_adaptation_ongoing \
  --logdir logs/parking_dashboard/dynamics_adaptation --verify
```

TensorBoard6007에서 `dynamics_adaptation`의 train/eval만 선택한다. train은 실제
완료 에피소드의 최근50평균을 매번 기록하고 eval은 실제 평가 묶음마다 한 점이다.
알고리즘 지표는 회차 폴더에 남긴다. 그래프를 보기 쉽게 Smoothing0.6을 사용할 수 있다.

선정한 MODEL을 개발 평가할 때:

```bash
.venv-parking/bin/parking-rl --config rear_parking/configs/dynamics_adaptation_v2/config.yaml \
  evaluate --model MODEL --cases rear_parking/configs/dynamics_adaptation_v2/validation.json \
  --source truth --output rear_parking/reports/dynamics_eval_NEW.json
```

마지막으로 모델 선택을 끝낸 뒤 별도 출발24개에서 검증할 때만 cases를
`configs/dynamics_adaptation_v2/held_out.json`으로 바꾼다. 결과를 다시 학습 선택에
쓰면 최종 미사용 시험이라고 부르면 안 된다. 재생 기록은 evaluate의
`--record rear_parking/reports/dynamics_replay_NEW`로 저장하고 `parking-rl replay`로 본다.

## 구현과 현재 한계

`adapt_dynamics.py`는 원본 제원/입력/행동/보상 호환을 확인하고 실험 설정과 독립
에피소드 목록을 만든다. 차체/입력 스케일을 바꾼 후보는 거부한다. 설정 생성 시
원본 모델/후보 파일의 SHA256과 유지한 항목을 provenance에 남긴다.
설정/분리/유효 시작/제원 변경 거부와2차 속도 모델 테스트6개가 통과했다.
Gymnasium check_env도 통과했다. 실제 학습 시간·메모리·평가는 회차 benchmark와
평가 JSON,이번 실행 확인은 `reports/dynamics_adaptation_v1/runtime_audit.json`에 있다.

초기 후보 모델은 실제 큰 속도 초과 반응을 완전히 표현하지 못한다. 추가 학습이
좋아져도 그것만으로 MORAI 주행이나 카메라 기반 주차 성공을 의미하지 않는다.

## 이번 실제 실행 결과

첫4096스텝은74.15초(55.24step/s),PPO 업데이트 합계0.214초,
측정 최고 RSS445.69MiB(CPU,기존 두 학습도 병행)였다.

|평가|추가 학습 전|첫4096스텝 후|
|---|---:|---:|
|개발24개 주차 성공|15/24|24/24|
|개발24개 선 침범 없는 성공|11/24|19/24|
|기존 비교12개 주차 성공|8/12|12/12|
|기존 비교12개 선 침범 없는 성공|6/12|10/12|
|가까운 출발 유지8개 성공|6/8|7/8|

후보 동역학에서의2D 평가다. 선 침범이 남아 개발 기준을 통과하지 않았고 다음
회차를 계속 학습한다. 별도24개의 최종 검증은 아직 수행하지 않았다.
원본 모델 SHA256과 정규화 mean/variance/count가 유지됐음을 확인했고,
실제 reward_avg와 누적 step을 검증했다. 입력/제원/시나리오 분리와 속도 모델
관련6개 테스트,후보 환경 check_env가 통과했다. 화면은 실제 학습 명령 로그이며
명령 재생 최대 상태 오차0도 확인했다.
