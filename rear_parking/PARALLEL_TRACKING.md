# 단계별 경로 추종과 학습 보정으로 바꾼 평행주차

현재 실행은 `runs/parking_parallel_tracking_ongoing`, 설정은
`configs/parallel_tracking_v1/config.yaml`이다. 정체됐던 기존 평행주차 분기는
`runs/parking_parallel_clean_ongoing/round_544/final`에 저장하고 종료했다.
기존 모델·시범·로그는 보존하고,전면 접근·후면 동역학 적응 학습은 계속 유지한다.

**새 시스템은 경로 계획·단계 제어·학습 보정을 결합한다.** 모든 주차 동작을 신경망
하나가 혼자 발견했다는 의미가 아니다. 처음부터 보정0이면 검증된 경로 제어기가
주행하고 PPO는 그 위에 작은 조향·속도 보정을 학습한다. 제어기 기준 성능과
학습 후 결합 시스템 성능을 구분한다.

## 현재 결과

같은5.5m ×2.2m 칸,차량4.47m ×1.82m,주변 차량·벽·실제 차체 충돌/선 검사,
성공 조건을 유지했다. 차체 전체가 칸 밖에 있고 목표까지9.5~11.5m 떨어진 정지
출발이다. 우측·회전 배치·좌측3개 칸에서 D/R기어와 다른 시작 위치를 검사했다.

|고정 개발12회|주차 성공|선 침범 없는 성공|평균 시간|
|---|---:|---:|---:|
|경로 제어기,학습 보정0|12/12|12/12|161.16초|
|첫4096step 후 결합 시스템|12/12|12/12|161.16초|

따라서 **새 신경망 보정이 기준 제어기보다 좋아졌다는 근거는 아직 없다.** 경로
제어를 넣어 안정적인 출발점을 확보했고 보정 학습이 그 성능을 유지한 결과다.
현재 횡방향 출발 범위는 경로 중심±0.5mm,출발 방향은 통로에 정렬한 좁은 초기
난도다. 전후 위치는 변하지만 넓은 횡방향/방향 변화 또는 새로운 주차장 성공을
의미하지 않는다. 출발을 칸 안으로 옮기거나 칸을 키우지는 않았다.

검증된 성공 경로도 기어를 평균10.5회 바꾼다. 전환 횟수만 크게 감점하는 방식으로
바꾸지 않았다. 기존 정책의 무의미한 반복을 줄이기 위해 **경로 구간이 전후진 방향과
정지 전환을 결정**하고,보정 정책의 작은 속도 부호 흔들림이 기어를 바꾸지 못하게 했다.

기준 기록은 `reports/parallel_tracking_v1/reference_baseline_v2.json`,
새 모델 평가는 각 회차 `auto_validation.json`이다. 실제 기록324개 행동의 재생에서
최대 상태 오차0을 확인했다. 평균 위치 오차 약0.176m는 기존 허용0.25m 안이지만
더 정확한 중앙 주차까지 완료한 것은 아니다.

## 제어와 학습

기존 검증 경로18개 구간과 시작 접근 구간을 사용한다. 각 구간에서 관측된 실제
조향·속도로 `조향 맞추기 → 주행 → 제동`을 전환하고 마지막에 정지한다.
내부 단계는 관측으로 갱신되는 실행 제어기의 상태다. 학습 때만 제공되는 정답 단계
번호를 몰래 입력하지 않는다. 경로는 현재 알려진 지도/목표를 기준으로 명시적으로
제공하며,새 위치에는 경로의 유효성을 먼저 확인해야 한다.

기존48개 입력에 다음 경로점의 상대 위치/방향,남은 거리,횡방향 경로 오차,곡률,
전후진 방향,제어기 단계,기준 명령과 구간 진행 정보15개를 더해 **63입력**이다.
거리12m/횡오차3m,곡률의 실제 한계 등으로 나누고 범위를 제한한다. 같은 인코더와
저장한 VecNormalize 통계를 추론에도 쓴다. 평가에서는 가중치/통계를 갱신하지 않는다.

행동은 기존 차량 명령과 다른 **잔차 행동**이다. 정규화[-1,1]에서 조향 최대±0.005rad,
목표 속도 최대±0.03m/s를 기준 명령에 더한다. 경로 방향을 뒤집을 수 없고,제동·
조향 정지 단계에서는 보정을 적용하지 않는다. 이동 속도 증가는 기준 제어기의
정지 거리 제한을 넘지 못한다. 보정0은 기준 명령과 정확히 같도록 검사했다.

새63입력/잔차 행동 모델은 별도64×64 Tanh MLP의 SB3 PPO다. 초기 결정적 출력은
0,초기 탐험 표준편차는0.2다. 기존48입력 직접 제어 정책을 그대로 로드하지 않는다.
경로/차량/보정 범위/관측 계약이 달라지면 로드를 거부한다. 체크포인트와 정규화
통계를 함께 저장하고 누적 step은 새 모델의0부터 시작한다.

기존 주차 보상은 유지하고,같은 구간 목표에 대한 거리·횡오차·방향 오차의 signed
개선량을 추가한다. 구간이 바뀌는 순간의 목표 변경을 보상으로 계산하지 않는다.
구간 완료 보너스0.5는 구간마다 한 번만 주고 잔차 크기에 작은 비용을 준다.
기존 충돌·시간 제한·선 침범·차체 전체 포함·정지 조건은 그대로 적용한다.

첫4096step은105.90초,업데이트 합계0.544초,측정 최고 RSS445.0MiB였다.
전체 회귀 테스트199개가153.59초에 통과했다(외부 패키지 경고2개).
정규화/체크포인트 호환,잔차0의 동일 명령,전후진 제한,목표 무효 정지,실제 명령
기록의 오차0 재생도 검사했다. 실제 보상/단조 증가 step만 TensorBoard에 기록한다.

## 실행 명령

`/home/a/morai_ws`에서 기존 `.venv-parking`을 사용한다.

```bash
# 실제 학습 상태/화면. ESC는 보기만 닫는다.
.venv-parking/bin/parking-rl auto-status --output rear_parking/runs/parking_parallel_tracking_ongoing
.venv-parking/bin/python -m parking_rl.live_view --run rear_parking/runs/parking_parallel_tracking_ongoing
# R: 최근 완료 주행을 실제 시간으로 재생, V: 최신 로그, P: 보기 일시정지, M: 지도
# 보정0인 기준 제어기 실제 기록 재생
.venv-parking/bin/parking-rl replay rear_parking/reports/parallel_tracking_v1/reference_replays_v2/far_p0_parallel_left_03_g1_r0.json --headless
.venv-parking/bin/python -m pytest rear_parking/tests/test_parallel_tracking.py -q
```

새 모델 평가는 이63입력/잔차 전용 도구를 사용한다. 기본 parking-rl evaluate에
직접 제어 모델처럼 넣지 않는다. 모델/정규화는 함께 복원한다.

```bash
.venv-parking/bin/python -m parking_rl.parallel_tracking evaluate \
  --config rear_parking/configs/parallel_tracking_v1/config.yaml \
  --cases rear_parking/configs/parallel_tracking_v1/validation.json \
  --model rear_parking/runs/parking_parallel_tracking_ongoing/round_001/final \
  --output rear_parking/reports/parallel_tracking_eval_NEW.json \
  --record rear_parking/reports/parallel_tracking_replay_NEW
```

새 실행 또는 중단 후 재개만 다음을 사용한다. 기존 실행과 중복 시작하지 않는다.
재개할 때 `--resume`에 원하는 회차의 final 폴더를 추가한다. 새 폴더를 사용한다.

```bash
.venv-parking/bin/python -m parking_rl.parallel_tracking train \
  --config rear_parking/configs/parallel_tracking_v1/config.yaml \
  --cases rear_parking/configs/parallel_tracking_v1/validation.json \
  --output rear_parking/runs/parallel_tracking_NEW --steps 4096
.venv-parking/bin/python -m parking_rl.dashboard --source rear_parking/runs/parallel_tracking_NEW \
  --logdir logs/parking_dashboard/parallel_tracking_NEW
# 현재 기록의 읽기 전용 검증
.venv-parking/bin/python -m parking_rl.dashboard --source rear_parking/runs/parking_parallel_tracking_ongoing \
  --logdir logs/parking_dashboard/parallel_tracking --verify
```

TensorBoard6007의 `parallel_tracking` train/eval을 선택한다. 보상은 새 경로 보상을
포함하므로 이전 직접 제어 정책의 보상 그래프와 같은 척도로 비교하지 않는다.
성공률·선 침범·시간을 같은 사례에서 비교한다. 화면은 실제 학습 명령을 재생하며
평가 중에는 VALIDATING으로 표시된다. 최신 화면은 빠른 학습의 일부 프레임이다.
PPO 원본 지표는 회차 폴더에 보존한다.

정지하려면 실행 폴더에 STOP 파일을 만든다. 다음 step 검사에서 모델을 저장한다.
제어기 기준/초기 정책도 최고 후보로 보존하며,학습 후 성능이 나빠진 모델을
최고 모델로 바꾸지 않는다. 연속3회 크게 악화되면 최고 체크포인트에서 다시
시작하되 실제 누적 step은 되돌리지 않는다. 최고 모델 경로는 `best.json`이다.

## 변경 파일과 남은 범위

추가 `parallel_tracking.py`, `configs/parallel_tracking_v1/`, `test_parallel_tracking.py`.
`live_view.py`는 요약 열이 없는 실제 명령 로그도 원래 차량 모델로 재생하도록 했고,
`cli.py`는 새 학습 프로세스의 생존을 인식하도록 했다.
`parallel_planner.py`에는 기존 시범용/새 결합 제어용 사용의 차이를 주석으로 명시했다.

현재는 기존1차 응답 모델에서 검증한 경로다. 새 MORAI2차 응답 후보를 그대로
넣으면 정지 거리 가정이 맞지 않으므로 명시적으로 거부한다. 실제 카메라/지각 지도,
동적 장애물,새 배치에서의 경로 생성 및 MORAI 구동은 미검증이다.
다음 확대는 횡방향/방향 출발 범위를 늘리고 시작 자세에 맞는 경로를 생성·검증한
뒤 보정 학습을 비교하는 것이다. 현재 좁은 범위의12/12를 일반화 성공으로 보고하지 않는다.
