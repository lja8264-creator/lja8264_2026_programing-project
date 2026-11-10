# 경로를 추종하지 않는 다중 칸 PPO 주차

최신 지도 연결: **목표21개(기존11+새10)**,전체 후보/보류 사유 표시. [MAP_CATALOG.md](MAP_CATALOG.md).

현재 Gymnasium 학습은 탐색 후 칸 근처에서 시작하는
[`PARKING_CURRICULUM.md`](PARKING_CURRICULUM.md)의 v6 단계별 학습이다. 아래 입구 출발/속도 상향 실험은
과거 기록으로 보존한다.

## 2026-11-09 속도 상향

속도 상향 실험 설정은 `configs/ppo_forward_entry_v4_speed/config.yaml`,
출력은 `runs/parking_forward_entry_v4_speed`다. v3는 32,768스텝을 완료하고
누적 751,172스텝의 최종 모델을 저장했다. 새 실행은 그 모델에서 이어간다.

- 목표 자세까지 8m 이상 떨어지면 목표 속도 상한 0.5m/s(1.8km/h).
- 6m 이내에서는 목표 속도 상한 0.35m/s(1.26km/h).
- 6~8m 구간은 두 상한 사이를 선형으로 연결한다. 전진과 후진에 같은 상한을 적용한다.
- 거리 계산은 정책과 같은 목표·차량 관측을 사용한다. 제동/가속/지연 동역학은
  유지하므로 실제 측정 속도가 목표 속도와 즉시 같아지는 것은 아니다.
- 이전의 전체 구간 상한은 0.25m/s(0.9km/h)였다. 행동 정규화 1.4m/s와
  전진 진입 조건/영역 이탈 검사/주차 성공 조건은 유지한다.
- `speed_profile.py`가 속도 조건 변경을 명시적으로 기록하고 가중치와 관측 정규화를
  보존한다. 다른 전처리 계약의 모델을 그대로 로드하면 거부한다.
- v3 기록과 독립 검증 시작 상태를 보존했다. 새 속도는 Gymnasium 학습에 적용했고
  MORAI 배포 설정을 변경하지 않았다.

```bash
.venv-parking/bin/python -m parking_rl.live_view --run rear_parking/runs/parking_forward_entry_v4_speed
# 정상 저장 종료: touch rear_parking/configs/ppo_forward_entry_v4_speed/STOP
```

## 2026-11-09 입구 전진 진입 조건 수정

아래 v2는 주차장 입구부터 연결된 학습이 아니었다. 칸 주변 임의 시작 자세와
전진/후진 초기 기어를 섞었으므로 주차장 진입 방향을 학습했다고 볼 수 없다.
해당 실행은 STOP 파일로 정상 저장 종료했고, 모델과 기록을 보존했다.

입구 조건을 수정한 별도 실험은 `configs/ppo_forward_entry_v3/config.yaml`,
`runs/parking_forward_entry_v3`이다. 저장된 RViz 입구
`~/.ros/morai_parking/entrance.json`의 지도 좌표 `(1.599182, 1070.635010)`와
진입 yaw `-0.855105 rad`를 사용한다. 입구 점은 기존 통로 도형 바깥이어서
차체 전체가 유효해지는 첫 위치인 입구 안쪽 2.5m를 검사한 뒤,
2.65m부터 소폭 변형한 자세로 출발한다. 통로/금지 칸 도형을 넓히지 않았다.

- 모든 목표 11칸에 대해 정지·D·입구 안쪽 방향으로 시작한다.
- 입구 방향으로 8m 지점을 전진 통과하기 전 후진 명령은 움직임/기어 변환 전에
  `forward_entry_violation`으로 종료하고 감점한다. 입구 진행 중 반대 방향 회전도 실패다.
- 통과 후 전후진 판단은 PPO가 한다. 전진 구간의 행동을 경로 추종기로 대체하지 않는다.
- 전진 진입 필요 여부, 게이트 잔여 거리, 진입 방향의 sin/cos 4개를 관측에 추가했다.
  61→65 입력 warm start는 이전 actor/critic 가중치·정규화 통계를 보존하고
  추가 연결을 0으로 초기화한다. 초기 행동 일치를 검사했다.
- 초기 위치만 정한 176개 학습 시작과 독립 검증 11개/최종 시험 22개를 사용한다.
  전진 진입 중에는 칸까지 직선거리 보상 대신 입구 방향의 실제 이동량으로 보상한다.
- 0.25m/s 상한과 다른 칸 금지/차체 여유 0.12m를 유지한다. 긴 진입을 포함하도록
  시간 제한은 420초다. learning_rate=1e-4, ent_coef=.005이며 나머지 PPO 설정은 계승했다.
- 이전 실행에서 선택한 체크포인트로 초기화하며 실제 누적 상호작용 시계는 이전
  종료 시점 718404 아래로 되돌리지 않는다. 새 조건의 성공률은 별도로 검증해야 한다.
- 새 정책은 Gymnasium 학습/화면에만 적용했다. MORAI 배포 설정을 변경하지 않았다.

관련 회귀 테스트 47개 통과. `test_forward_entry.py`는 진입 전 후진 거부 시 차체/기어
불변, 실제 전진 게이트 통과 후 후진 허용, 전체 시작 상태 유효성·분할 독립성,
warm start 행동 보존, 실제 학습 로그의 동역학 재현을 검사한다.

```bash
.venv-parking/bin/python -m parking_rl.live_view --run rear_parking/runs/parking_forward_entry_v3
# 정상 저장 종료
# touch rear_parking/configs/ppo_forward_entry_v3/STOP
```

2026-11-09 수정. **PPO가 기준 경로를 따라가는 구조를 사용하지 않는다.**
현재 차량·장애물·주차선·허용 영역 관측으로 매0.5초마다 조향과 부호 있는 목표 속도를
결정한다. 보라색 선은 같은 정책의2D 예상 rollout이며 정책 입력/추종 기준이 아니다.
PPO 직접 controller에는 `path` 필드도 없고,실행 기록의 path_error 값은 null이다.

## 실행 옵션 혼동 수정

기존 `--active`가 알고리즘 자세 잡기+PPO를 실행하는 문제가 있었다. 이제 공개 명령의
일반 `--active`는 **PPO 직접 제어**다. 옵션 없이 RViz를 열면 PPO 예상만 표시한다.
기존 실행 중이던 혼합 제어는 정상 제동 종료했고,별도 정차 확인 후P 응답을 받았다.
이전 모델/로그는 삭제하지 않았다.

```bash
cd /home/a/morai_ws
# 일반 실제 실행: 현재 관측으로 PPO 직접 제어. 성공 보장은 없는 감시된 실험 모드.
./rear_parking/scripts/start_morai_parking_rviz.sh --active
# RViz에서 2D Goal Pose로 칸 선택; --ppo-active도 같은 모드
# 실제 명령 없는 PPO 예상
./rear_parking/scripts/start_morai_parking_rviz.sh
# 칸 번호로 PPO 직접 실행
./rear_parking/scripts/run_morai_parking.sh --active --target angled_06
./rear_parking/scripts/run_morai_parking.sh --list-targets
```

옛 방식은 명시적인 `start_morai_parking_rviz.sh --legacy-active` 또는
`run_morai_parking.sh --legacy ...`로만 남겼다. `run_morai_parking_legacy.sh`에 원본을
보존했다. PPO 직접 명령은 `--target auto`로 기하 경로를 자동 선택하지 않는다.
RViz에서 선택하거나 `--target angled_XX`로 목표를 명시한다.

## 정책 입력과 학습·실행 경계 일치

- 기존45입력 뒤에 **허용 영역 경계까지의16방향 거리/12m**를 붙여61입력으로 확장했다.
  기존 주차선16방향 거리,목표 상대 위치/방향,실제 속도/조향/기어,장애물 거리도 유지한다.
- 허용 영역은 `(통로 ∪ 선택 목표 칸) − 다른10개 칸`이다. 통로 도형이 다른 칸과
  겹쳐도 그 칸을 주행 가능 영역으로 만들지 않는다. 빈 칸 여부와 별개인 사용자 지정 금지 규칙이다.
- 같은 DrivableRegion을 학습·정책 경계 관측·실제 차체 검사·제동 궤적 검사에 사용한다.
  회전된 차체 전체를 검사하며 모델/실행의 기본 차체 여유는 모두0.12m다.
- 학습에서 다른 칸/허용 영역 침범 시 영역 이탈로 종료·감점한다. 기존 선 접촉/진입
  감점과 중앙 정렬 보상은 유지한다. 모든 주차선 접촉을 물리 장애물로 바꾼 것은 아니다.
- 실제 실행은 현재 조향/목표 조향에서의 짧은 제동 구간을 검사해 침범 명령을 거부한다.
  이 검사는 조향·진행 방향을 새로 계획하지 않는다. 위험한 PPO 행동을 그대로 실행하지 않는다.
- 목표 속도 상한0.25m/s를2D 환경과실제 명령에 공통 적용한다. 관측/행동의 기존
  max_speed=1.4m/s 정규화 의미는 보존한다. 실제 속도가 명령 상한과 즉시 같아진다는 뜻은 아니다.
- 실제 기어 응답·조향 안정·저속 출발 확인 및속도 상승 제한은 유지한다. MORAI의
  응답 지연과2D가 완전히 동일하다는 검증은 아니다.

45입력 체크포인트를61입력으로 그대로 로드하면 거부한다. 기존 actor/critic의 첫45개
입력 가중치와 정규화 통계를 복사하고,추가16개 연결의 초기 가중치만0으로 확장했다.
새 채널의 통계는 평균0/분산1,거리는/12m이며 전체 통계를 고정해 학습한다.
기존 모델과 확장 직후 모델의 행동 일치를 실제 추론으로 검사했다. 추가 채널은 초기에는
행동에 영향을 주지 않으므로 반드시 추가 학습이 필요하며,입력만 늘려 성능이 좋아졌다고
주장하지 않는다. optimizer는 새로 초기화하고 PPO 알고리즘/주요 하이퍼파라미터는 유지한다.

## 다중 칸 학습

`configs/ppo_boundary_v2/config.yaml`과 `runs/parking_boundary_ppo_v2`를 사용한다.
원본은 기존 학습 결과 `runs/parking_direct_ppo_v1/final`이며 파일을 보존한다.

- RViz의11개 칸 각각32개,합계352개 유효 시작 상태를 균등하게 학습한다.
- 기존 가까운 후진·정렬된 외부 시작·방향 전환·통로 위치를 섞고 전진/후진 초기 기어를 포함한다.
  새 경로나 시범 행동을 실행/합성하지 않고,reset에서 시작 상태만 선택한다.
- 검증44개와 최종 시험44개는 학습과 다른 전체 에피소드 시작 상태/시드다.
  모든11개 목표의 최종 주차 자세도 새 제한 아래 물리적으로 유효한지 검사했다.
- 검증을 칸별 `targets`로 기록한다. 몇 칸의 평균이 좋아져 다른 칸의 저하를 가리지 않는다.
- 추가32,768스텝의 진단 예산으로 시작했고4,096스텝마다 저장/검증한다.
  작성 완료 시점에는 STOP 파일 요청으로18,414스텝 후 정상 저장 종료됐다.
  이 스텝 수는 학습 완료나 성공 보장이 아니다.
- 새 지도 일반화·카메라 인식 주차·기존 별도 평행주차 모델의 통합을 검증한 것은 아니다.

새 조건의 학습 전 검증은**13/44(29.55%)**였고,추가4,096스텝 뒤에도13/44로 개선이 없었다.
초기 칸별 성공은01~04 각2/4,05는1/4,06은2/4,07~10은0/4,11은2/4였다.
새 조건에서의 작은2D 검증이며 MORAI 성공률이 아니다. 추가16,384스텝 평가는12/44로 낮아졌다. 이후 값은 실제 validation.json에 갱신된다.

기본 실제 실행/미리보기는 무조건 최신 가중치를 고르지 않는다. `selected_policy.json`에서
각 칸의 기존 clean 성공률·충돌률·선 침범률을 유지한 체크포인트만 고르고,그중 전체
clean 성공률/위치 오차가 좋은 모델을 선택한다. 해당 모델의4개 파일 해시도 검사한다.
현재 선택은 checkpoint_704086(추가4,096스텝,13/44)이며,716374(12/44)는 탈락했다.
선택기 역시 실제 검증만 읽으며 새 평가나 보상값을 만들지 않는다. 기본 정책 선택이 바뀌어도
이미 운전 중인 복사·고정 모델은 교체하지 않는다. 이것은 유한 검증 유지 기준이며 성공 인증은 아니다.

```bash
# 원본을 보존하고 별도 실행 시작; 이미 진행 중인 같은 output에 중복 실행하지 않음
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv-parking/bin/python -m parking_rl.direct_ppo train \
  --config rear_parking/configs/ppo_boundary_v2/config.yaml \
  --validation rear_parking/configs/ppo_boundary_v2/validation.json \
  --resume rear_parking/configs/ppo_boundary_v2/warm_start \
  --steps 32768 --output rear_parking/runs/parking_boundary_NEW
# 재개할 때 --resume에 실제 checkpoint_숫자 폴더, --output에는 새 폴더를 지정
# 진행 중인 실행의 정상 저장 종료 요청
# touch rear_parking/configs/ppo_boundary_v2/STOP

# 학습 종료 후 별도 최종 시험. 학습 중 모델 선택용으로 쓰지 않음.
.venv-parking/bin/python -m parking_rl.direct_ppo evaluate \
  --config rear_parking/configs/ppo_boundary_v2/config.yaml \
  --bundle rear_parking/runs/parking_boundary_ppo_v2/final \
  --cases rear_parking/configs/ppo_boundary_v2/held_out.json \
  --output rear_parking/reports/boundary_HELDOUT_NEW

# 현재 실행의 실제 episode reward 평균만 표시
.venv-parking/bin/tensorboard --logdir logs/parking_dashboard/ppo_boundary_v2 --port 6006 --host 127.0.0.1
```

현재 TensorBoard는 http://127.0.0.1:6006 에서 새 실행을 표시한다. exporter는 완료한 실제
에피소드마다 최근50개 평균 reward_avg를 갱신한다. eval은 실제 검증이 완료됐을 때만 기록한다.
기존 그래프와 알고리즘 로그는 보존한다. 원래 환경 성능/시간/메모리는 완료 후 benchmark.json,
실시간 스텝/optimizer 지표는 progress.csv,칸별 결과는 validation.json에서 확인한다.

## 실제 새 모드 확인

`reports/rviz_parking_k7tDJN/selector/click_9619414652616`의04번 칸 시도에서:

- 61입력 정책,알고리즘 자세 잡기0회,PPO57회 판단,약5.31m 측정 이동.
- 기준 경로 없음,path_error 필드 전부null. 매번 측정 상태를 사용했다.
- 06번 칸에 제동 예상 차체가 들어가는 명령을 `PPO_OTHER_BAY_IN_BRAKING_SWEEP:angled_06`으로 차단했다.
- 표본 차체 및 최종 차체와 다른 칸의 교차가없음을 독립 계산했다. P 응답·별도 실제 정차 수신 확인.
- **주차 완료는 아니다.** PPO가 스스로 전후진 회피를 완성했다고 보고하지 않는다.
  계산된 차체/지도 기준이며 엔진 접촉 API나 카메라 인증은 아니다.

원본/독립 계산은 `reports/ppo_boundary_v2_actual_audit.json`에 있다.
부호 오류를 숨기거나 다른 칸을 통과하도록 제한을 완화하지 않았다.

## 파일과 테스트

새 생성기 `boundary_ppo.py`,설정 `configs/ppo_boundary_v2/`,테스트 `test_boundary_ppo.py`를
추가했다. `drivable.py`의 다른 칸 제외,`providers.py`의 기존 경계 ray 기능,
`env.py`의 공통 속도 상한,`learning.py`의 전처리 계약/칸별 통계,
`direct_live.py`·`trial_core.py`·`morai_live.py`의 경로 참조 제거/침범 거부,
RViz와 공개 실행 스크립트의 기본 모드 변경을 적용했다.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
.venv-parking/bin/python -m pytest rear_parking/tests/test_boundary_ppo.py \
  rear_parking/tests/test_morai_rviz.py rear_parking/tests/test_direct_live.py \
  rear_parking/tests/test_morai_live.py rear_parking/tests/test_drivable_observation.py \
  rear_parking/tests/test_full_maneuver.py rear_parking/tests/test_launch_guard.py \
  rear_parking/tests/test_learning_runtime.py -q
```

실행 결과: 관련 회귀69개(43.31초)+최종 계약/목표 유효성3개(5.78초),총74개 통과(추가 선택기2개 포함).
다른 칸이 통로 도형과 겹쳐도 금지되는지,이동 중 침범 전에 종료하는지,목표는 여전히
도달 가능한지,45입력 모델 오접속/속도 상한 불일치를 거부하는지,공개 --active가
PPO로 연결되는지,과거 가중치/통계가 보존됐는지를 검사했다.

선택기 실행 명령: `.venv-parking/bin/python -m parking_rl.boundary_ppo --select-run rear_parking/runs/parking_boundary_ppo_v2 --watch`. 검증 결과가 추가되는 동안 별도 프로세스로 실행할 수 있다.

최종 v2 실행 측정: 18,414스텝/719.83초(약25.58step/s),optimizer 업데이트 합계1.25초,
검증189.72초,표본 최대RSS451.04MiB. 중단 사유는 stop_requested이며 final을 보존했다.
별도 ppo_forward_entry_v3 학습 프로세스도 확인했으며 이 작업에서 수정하거나 중지하지 않았다.
