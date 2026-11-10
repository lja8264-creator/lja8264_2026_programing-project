# 자세 잡기와 기존 후면주차 연결

**현재 실행은 [FRONT_TRACKING.md](FRONT_TRACKING.md)의 검증 경로 + 학습 보정 분기다.**
아래 직접 접근 학습은 round_092에서 저장·종료했고 기록을 보존했다.

이 문서 작성 당시 실행은 `runs/parking_hierarchy_approach_v2_ongoing`이다. 기존 전체 동작 혼합
학습은 저장·종료하고 모델과 로그를 보존했다. 평행주차 학습은 별도로 유지한다.
새 PPO는 **자세 잡기만** 학습한다. 후면주차 모델은
`runs/parking_far_curriculum_ongoing/round_003/final`을 읽기 전용으로 사용한다.

`src/parking_rl/hierarchy.py`에 다음 기능을 구현했다.

- `FrozenRear`: 기존45입력의 의미·제원·제어 주기를 확인하고 그 입력과 기존
  정규화만 사용한다. 가중치·정규화 통계를 갱신하지 않는다.
- `HandoffGate`: 목표 ID, 관측 유효성/나이/불확실성, 상대 위치·방향,
  실제 속도·조향과 연속 정지를 확인한다. 속도만 순간0이 됐다고 전환하지 않는다.
- `ConnectedController`/`ApproachEnv`: 자세 잡기 → 조건 확인 → 기존 후면 정책.
  전환 중 reset/순간이동은 없으며 같은 차량·제어기·충돌·시간 상태를 이어간다.
  제어권 전환은 한 번만 허용하고, 추론에서 무효 입력이면 정지한다.
- `FrozenApproach`: 별도 저장한 자세 잡기 정규화를 추론에도 적용한다.
- `certify`, `bootstrap`, `train`, `evaluate`, `continuous`: 물리 연결 검증,
  실제 시범 초기화, 접근 전용 SB3 PPO, 동결 평가, 체크포인트 반복 학습.

## 확인한 범위

`reports/hierarchy_v1/certificate_v3/report.json`:
앞부분이 칸을 향한179.897° 출발에서 시범 경로로 자세를 잡고 정지한 뒤 기존
신경망에 제어를 넘겼다. **48.90초, 선 침범0, 위치 오차0.02986m로 성공**했다.
후면 신경망이 마지막 입차를 수행한 결과이며 전 과정을 새 정책이 해결한 결과가 아니다.
실제98개 행동을 다시 재생했을 때 최대 상태 오차0이었다.

전환 중심의 목표 기준 뒤 차축 자세는 `bank.json`에 저장했다. 위치각축±0.04m,
방향±0.75°의 격자와 D/R 기어를 조합한 **54/54개가 선 침범 없이 성공**했다.
전환 조건은 속도0.01m/s 이하, 조향0.03rad 이하, 연속0.5초 정지 확인,
관측 나이0.5초 이하, 위치 불확실성0.1m 이하, 방향 불확실성0.03rad 이하이다.
54개 유한 검사는 연속 영역 전체나 다른 칸의 안전 보장이 아니다. 격자에서는
속도·조향0을 사용했고, 연결 주행은 실제 제동 후 남은 작은 속도·조향으로 확인했다.

현재 전환점은 **angled_10 한 칸만** 검증했다. 자세 잡기 구간에 초기 후진 회전과
일부 진입이 포함된다. 차체 전체가 칸 밖에 있는 상태로 넘기는 연결은 아직 미검증이다.
전환 구역을 단순히 넓히지 않고 성공 영역을 추가 측정해야 한다.

새 접근 정책은 원래61입력에 전환 목표의 차량 기준 x/y(미터/12), 방향 sin/cos를
더한65입력을 쓴다. 목표는 명시한 지도상의 전환 기준이며 보상 정답/시범 단계 번호를
몰래 넣지 않는다. 원래45입력 후면 모델과 새65입력 모델은 별개다.
`history_config.yaml`의68입력 후보도 시험했지만 채택하지 않았다.

원래 주차 환경/보상은 유지했다. 접근 전용 래퍼에서는 전환 목표까지 위치·각도
거리의 signed 개선량(각 가중치1)과, 전환 뒤 기존 모델까지 실제로 깨끗하게 성공했을
때20점을 별도 추가한다. 전환 없이 직접 주차 성공한 경우 성공 보너스를 제거한다.
기존 모델의 입차 중 충돌·영역 이탈·실패는 그대로 접근 정책의 결과에 반영한다.
기존 후면 정책의 주행 보상은 변경하지 않는다. 접근 제한120초, 전체 제한180초다.

한 개의 실제 성공 연결 시범에서 **84개 접근 행동**을 추출해 MLP를 초기화했다.
초기65입력 정책은 평가5회에서 전환0/5·최종 성공0/5다. 이전 제어 이력을 추가한
68입력 후보도0/5였으므로 채택하지 않았다. 시범 MSE가 낮아졌다는 이유로 주행이
좋아졌다고 판단하지 않았다. 이제65입력 정책만 별도 PPO로 개선한다.
평가는 시범 출발1개와 같은 칸의 다른 난수 출발4개이다. 다른 지도/칸 일반화 평가는 아니다.
학습 출발은 모두 칸 밖9.5~11.5m·전면 출발·정지·D기어다.

PPO의 누적 step은 **새 접근 정책의 결정 횟수**이며, 기존 후면 모델의 누적 학습
step과 합치지 않는다. 한 접근 step에서 후면 정책 전체를 실행할 수 있는 terminal
macro transition이다. benchmark에는 접근 결정 수와 후면을 포함한 물리 step 수를
따로 기록한다. 이 매크로 보상은 후면 보상 합계를 쓰며 가변 기간 할인을 따로 구현한
SMDP 알고리즘은 아니다. 큰 학습 전에 이 정의와 보상 크기를 재검토할 수 있다.

## 실행

모든 명령은 `/home/a/morai_ws`에서 실행한다. Python3.12 및 기존 venv를 사용한다.
설치가 필요하면 `.venv-parking/bin/pip install -e './rear_parking[maneuver]'`.

```bash
# 테스트와 실제 연결 기록 재생
.venv-parking/bin/python -m pytest rear_parking/tests/test_hierarchy.py -q
.venv-parking/bin/parking-rl replay rear_parking/reports/hierarchy_v1/certificate_v3/connected_trajectory.json --headless
# 화면으로 보려면 --headless를 뺀다. 이 기록은 학습 화면이 아니다.
cat rear_parking/runs/parking_hierarchy_approach_v2_ongoing/status.json
```

새 모델 평가(모델은 접근 모델 폴더, rear-model은 고정한 기존 후면 모델):

```bash
.venv-parking/bin/python -m parking_rl.hierarchy evaluate \
  --config rear_parking/configs/hierarchy_v1/config.yaml \
  --bank rear_parking/reports/hierarchy_v1/certificate_v3/bank.json \
  --rear-model rear_parking/runs/parking_far_curriculum_ongoing/round_003/final \
  --model rear_parking/runs/hierarchy_approach_initial_v1 \
  --cases rear_parking/configs/hierarchy_v1/evaluation.json \
  --output rear_parking/reports/hierarchy_v1/evaluation_NEW.json
```

중단된 접근 학습 재개는 `--resume`을 해당 회차 폴더로 지정한다. **현재 실행 중이면
다시 시작하지 않는다.** 새 출력·로그 폴더를 사용하고 원본 체크포인트를 남긴다.

```bash
.venv-parking/bin/python -m parking_rl.hierarchy continuous \
  --config rear_parking/configs/hierarchy_v1/config.yaml \
  --bank rear_parking/reports/hierarchy_v1/certificate_v3/bank.json \
  --rear-model rear_parking/runs/parking_far_curriculum_ongoing/round_003/final \
  --resume rear_parking/runs/hierarchy_approach_initial_v1 \
  --cases rear_parking/configs/hierarchy_v1/evaluation.json \
  --steps 4096 --output rear_parking/runs/hierarchy_NEW \
  --logdir logs/parking_dashboard/hierarchy_NEW
# 필요할 때만 안전 저장 후 중지. 다음 step 검사에서 저장한다.
touch rear_parking/runs/parking_hierarchy_approach_v2_ongoing/STOP
```

`train` 하위 명령은 한 번만 학습한다(동일 인수 중 cases/logdir 없이 --steps,
--resume, --output 사용). `bootstrap`은 `--record`, `--epochs`로 새 시범 초기화를
만든다. `certify`는 새 출력에 `--record ...probe_front_v3/trajectory.json --cut 79`를
주어 연결과54개 검사를 다시 실행한다. `--help`로 각 인수를 확인한다.

TensorBoard는 기존6007을 사용한다. 꺼져 있으면 다음을 실행한다.

```bash
.venv-parking/bin/tensorboard --logdir logs/parking_dashboard --port 6007 --reload_interval 2
```

Scalars에서 `hierarchy_approach_v2/train`, `eval`만 선택하고 `reward_avg`를 확장한다.
Smoothing0.6은 표시만 바꾼다. train은 실제 완료 에피소드의 최근50평균을 매번
기록하고 eval은 실제 평가 묶음당 한 점이다. 원본 PPO 지표는 각 round 폴더에 남긴다.
로그가 멈추면 status의 training/validating/failed, controller.log, Monitor 파일의
완료 에피소드 수와 프로세스 생존 여부를 확인한다. 기존 dashboard exporter와
이 새 학습의 직접 writer를 같은 폴더에 동시에 연결하지 않는다.

## 남은 작업

새 접근 정책은 아직 성공 능력이 입증되지 않았다. 시범1개의 긴 궤적을 따라가며
발생하는 오차 누적과 데이터 부족을 추가 점검해야 한다. 실제 성공 접근 시범·실패 후 복구 데이터를
여러 출발에서 추가 수집하고, 새 정책의 전환 성공률을 높인 다음 전환 영역과 목표
칸을 확대해야 한다. 초기 평가가 정체됐다고 학습량만 늘린 것으로 개선을 주장하지 않는다.
카메라·TF·실제 MORAI 차량 응답 및 구동 연결은 미검증이며 이 코드는 차량 명령을 보내지 않는다.

## 이번 실제 실행 측정

전체 기존·회귀 테스트179개가107.01초에 통과했다. 그 후 추가한 체크포인트/추론
검증을 포함한 최신 계층 테스트4개가7.43초에 통과했다. 원래65/새68입력의 잘못된
정규화 로드는 거부하고 후면 가중치·통계 불변, reset 없는 전환, 무효 상태 정지,
종료 후 step 거부를 검사했다. 실제 고정 모델 파일의 SHA256도 변하지 않았다.

첫 PPO 시험은3415개 접근 결정/84.29초였으며 저장 후 물리 step 별도 계측을 추가한
현재 실행으로 이어갔다. 첫 시험 뒤 평가도 전환0/5·주차0/5로 개선 근거가 없다.
원본 결과는 `pilot_evaluation.json`에 보존했다. 이후 계측은 각 회차 benchmark와
평가 JSON에 기록한다. 최신 생존 여부·실제 reward_avg 검증·체크포인트 보호 확인은
`reports/hierarchy_v1/runtime_audit.json`에 있다.

## 최신 학습 모델을 화면으로 보기

```bash
.venv-parking/bin/python -m parking_rl.hierarchy_view --run rear_parking/runs/parking_hierarchy_approach_v2_ongoing
```

별도 읽기 전용 평가 창이다. 실제 학습 에피소드 로그가 아니라 완료된 최신 체크포인트의
결정적 평가 주행이며, 학습은 계속된다. 새 모델은 다음 평가 에피소드부터 반영한다.
화면에 MODEL EVALUATION과 실제 학습 프로세스의 TRAINING/VALIDATING 상태를 따로
표시한다. P는 보기 일시정지, N은 다음 출발, M은 지도, ESC는 창만 닫기다.
