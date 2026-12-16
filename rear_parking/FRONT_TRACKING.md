# 전면 출발 → 방향 전환 → 기존 후면주차

2026-11-08 현재 실행은 `runs/parking_front_tracking_fixed_ongoing`이다.
이전 직접 접근 정책 `parking_hierarchy_approach_v2_ongoing`은 round_092까지
저장하고 종료했다. 반복 평가에서 전환 성공이 없었던 모델을 계속 이어가는
방식 대신, 실제 검증한 접근 경로와 제한된 학습 보정을 사용한다.
평행주차와 차량 반응 적응 학습은 별도로 유지한다.

## 제어 구조와 범위

`front_tracking.py`의 `FrontTrackingEnv`는 접근 경로의 처음 세 구간을 실행하고,
실제 자세·속도·조향·관측 유효성과 연속 정지를 `HandoffGate`로 확인한 뒤
기존 후면주차 신경망에 넘긴다. 전환 중 reset이나 순간이동은 없다.
후면 모델은 `runs/parking_far_curriculum_ongoing/round_003/final`이며 가중치와
정규화 통계를 갱신하지 않는다. 마지막 입차는 경로가 대신 수행하지 않는다.
인증 조건과 기존 후면 모델의 유한 격자 검사는 [HIERARCHY.md](HIERARCHY.md)에 있다.

새 접근 입력은 기본61개 + 경로 정보15개 + 후면 제어 활성 여부1개로77개다.
정책 행동은 경로 기준 조향의 ±0.003rad, 목표 속도의 ±0.02m/s 보정이다.
기어 방향과 정지·조향·진행 단계는 명시적 경로 제어기가 관리한다.
경로/모델/인증 정보와 입력·행동 계약을 체크포인트에 저장하고 불일치를 거부한다.
이전 직접 접근65입력 모델을 새77입력 모델로 취급하지 않는다.

현재 `angled_10` 한 칸, 목표와 거의 반대 방향인 전면 출발만 검증했다.
출발 거리는 약9.8~10.7m이며 기준점에서 종방향0~0.8m, 횡방향±5mm,
방향±0.001rad 범위다. 범위 밖의 시작을 넣으면 재계획·검증이 필요하다고 거부한다.
임의 통로 위치, 다른 칸, 큰 방향 변화에 일반화했다고 주장하지 않는다.
현재1차 응답2D 모델과 정답 관측을 사용하며 실제 카메라·MORAI 적용은 미검증이다.

## 실패 원인과 수정 검증

v2 경로 기준 제어기(보정0)는 고정 평가8/8회 성공했다. 첫4096step 학습은
134.11초, 업데이트0.479초, 표본 최대 RSS450.28MiB였다. 그러나 학습 후
결정적 평가는7/8회로 낮아져 최고 모델로 채택되지 않았다.

실패 사례 `front_setup_6`에서는 기준 속도0.05001m/s를 작은 음수 보정이
0.04979245m/s로 낮췄다. 차량 제어기의 정지 문턱0.05m/s보다 작아 출발하지
못했다. 실제 명령 증거는 `reports/front_tracking_v2/creep_regression.json`이다.

v3의 `min_creep_guard`는 진행 단계에서 기준이 이동을 요구할 때만 이러한
정체를 방지한다. 정지 명령은0을 유지한다. 기존 계약을 바꾸지 않기 위해
별도 설정과 체크포인트로 버전 관리했다. v2 첫 학습 모델의 가중치와 관측
정규화를 그대로 복사하고 일치 검증한 기록은
`runs/front_tracking_creep_fixed_initial_v1/migration.json`이다.

수정 후 같은 가중치로8/8회 성공, 충돌0·시간 초과0·선 침범0,
평균54.71초, 위치 오차0.02956m, 방향 오차0.00815rad, 기어 전환3회였다.
`reports/front_tracking_v3/fixed_weights_evaluation.json`이 실제 평가 결과다.
실패했던6번 사례의108개 실제 명령을 기본 환경으로 재생했을 때 상태 오차0으로
성공했다. 결과는 **경로 제어기와 동결 후면 정책을 포함한 결합 시스템**의 성능이며,
새 신경망이 전 과정을 혼자 학습했거나 기준 제어기를 개선했다는 증거는 아니다.

학습은 수정된 모델에서 이어간다. 매4096step 후 같은 고정 개발 평가를 실행하고,
깨끗한 성공률·선 접촉 시간·소요 시간 순으로 최고 후보를 선택한다.
다음 회차는 최고 후보에서 시작하며 누적 학습 step은 되돌리지 않는다.
고정 평가는 모델 선택에 사용하므로 최종 독립 시험 세트가 아니다.
회차 제한 없이 계속 실행하지만 완벽한 성공을 보장하지 않는다.

수정 후 첫 추가4096step(누적4096→8192)은91.46초, PPO 업데이트0.337초,
표본 최대 RSS451.92MiB였다. 화면은 실제 명령 로그를 재구성해 오차0을 확인했고,
시작 파일 생성 전 화면이 먼저 뜰 때의 대기 처리도 수정했다.
그 학습 후 결정적 평가도8/8회 선 침범 없이 성공했다(`round_001/auto_validation.json`).
성공률·접촉 시간·소요 시간이 기준과 같아 최고 모델은 기존 수정 후보를 유지했고,
2회차가 해당 후보에서 누적 step을 이어 학습 중임을 확인했다.
전체 테스트203개가103.97초에 통과했다(의존 라이브러리 폐기 예정 경고2개).
마지막 화면 시작 대기 수정과 새 회귀 검사는 별도로 관련18개가4.12초에 통과했다.
원본 후면 모델·정규화 SHA256이 그대로임을 확인한 실행 감사는
`reports/front_tracking_v3/runtime_audit.json`에 저장했다.

## 실행 명령

아래 명령의 기준 경로는 `/home/a/morai_ws`다. 현재 실행과 중복 학습을 시작하지 않는다.

```bash
# 현재 상태와 실제 학습 화면
cat rear_parking/runs/parking_front_tracking_fixed_ongoing/auto_status.json
.venv-parking/bin/python -m parking_rl.live_view \
  --run rear_parking/runs/parking_front_tracking_fixed_ongoing --wait-seconds 1800

# 검증된 수정 모델 평가 / 실제 명령 재생
.venv-parking/bin/python -m parking_rl.front_tracking evaluate \
  --config rear_parking/configs/front_tracking_v3/config.yaml \
  --cases rear_parking/configs/front_tracking_v3/validation.json \
  --model rear_parking/runs/front_tracking_creep_fixed_initial_v1 \
  --output rear_parking/reports/front_eval_NEW.json --record rear_parking/reports/front_replay_NEW
.venv-parking/bin/parking-rl replay \
  rear_parking/reports/front_tracking_v3/replays/front_setup_6.json --headless
.venv-parking/bin/python -m pytest rear_parking/tests/test_front_tracking.py -q

# 중단 후 별도 새 폴더로 재개: --resume에는 best.json의 model 경로 사용
.venv-parking/bin/python -m parking_rl.front_tracking train \
  --config rear_parking/configs/front_tracking_v3/config.yaml \
  --cases rear_parking/configs/front_tracking_v3/validation.json \
  --resume rear_parking/runs/front_tracking_creep_fixed_initial_v1 \
  --output rear_parking/runs/front_tracking_NEW --steps 4096

# 별도 시각화 서버가 필요할 때만 실행; 기존6007 서버가 있으면 그대로 접속
.venv-parking/bin/tensorboard --logdir logs/parking_dashboard --port 6007
.venv-parking/bin/python -m parking_rl.dashboard \
  --source rear_parking/runs/parking_front_tracking_fixed_ongoing \
  --logdir logs/parking_dashboard/front_tracking_fixed --verify
```

TensorBoard `http://localhost:6007`에서 `front_tracking_fixed`의 train/eval run과
`reward_avg`를 선택한다. 기존 `front_tracking`은 수정 전 기록이다.
새 보상에는 경로 진행·단계·보정 크기·최종 연결 성공 항목이 있어 과거 직접 제어
모델의 보상과 척도가 다르다. 성공률·선 침범·시간도 함께 판단한다.
화면은 실제 학습 명령을 재생하고 평가 중에는 VALIDATING으로 표시한다.

원본 모델·로그는 삭제하지 않았다. v2 경로 학습은 STOP으로 모델 저장 후 종료했다.
현재 학습을 저장·정지하려면 실행 폴더에 STOP 파일을 만든다.
다음 작업은 시작 자세별 경로 생성·검증과 범위 확대이며, MORAI 반응 모델에서는
제동 거리와 전환 인증을 다시 검증해야 한다.
