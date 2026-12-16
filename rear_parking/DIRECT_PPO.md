# 출발부터 PPO가 담당하는 주차

최신 변경: **11개 칸·61입력·다른 칸 진입 금지·실시간 PPO 직접 제어**. 일반 `--active`도 이제 PPO 직접 모드다. [BOUNDARY_PPO.md](BOUNDARY_PPO.md). 아래 기록은 이전 구성의 이력을 포함한다.

2026-11-09 요청에 따라 알고리즘 자세 잡기가 필수인 기존 실행과 분리한 PPO 단독 분기를 만들었다.
**이 분기는 출발·방향 전환·전후진·칸 진입·정차의 모든 행동을 PPO가 직접 출력한다.**
기하 경로,경로 추종기의 행동,중간 전환 목표를 정책 입력이나 행동에 합성하지 않는다.
차량 가감속·조향·기어 전환은 기존 Actuator를 통하며,충돌·차체 포함·주행 영역 검사는 유지한다.

## 현재 상태와 검증 범위

- 기존45입력 후면 PPO의 가중치와 정규화 통계에서 이어 학습한다. 원본 모델은 보존한다.
- 차량 제원·동역학·보상·학습률·n_steps·batch_size·n_epochs 등은 원본과 동일하다.
  지도 장면의 추가 주행 영역 ray를 제거해 원본45입력 의미를 유지하고,실제 영역 이탈 판정은 유지한다.
- `configs/ppo_direct_v1/config.yaml`: 실제 MORAI 위치 주변,정렬된 후진 출발,
  그 사이의 위치/방향 변화를 섞은96개 유효 시작 자세. 각 자세를 reset에서 선택할 뿐,
  샘플 사이를 따라가는 경로는 없다. 실제 보상/행동은 시뮬레이션 step으로만 얻는다.
- 검증12개와 최종 시험12개는 학습과 다른 전체 에피소드 시작 상태와 난수 시드를 사용한다.
  정확한 측정 출발 자세는 검증에만 포함한다. 같은 angled_04 지도에서의 상태 변화이며
  새로운 칸/새 지도 일반화나 카메라 주차를 검증한 것으로 취급하지 않는다.
- 학습 전 검증: **4/12 성공(33.3%)**,현재 측정 출발을 포함한8개 영역 이탈.
  원본은 정렬된 출발에 강하고 통로 시작에 취약하다. 이 수치는2D 평가다.
- 학습은 `runs/parking_direct_ppo_v1`에서 추가32,768스텝의 한 실행을 진행한다.
  4,096스텝마다 체크포인트와 검증을 기록한다. 이 예산은 성공 보장이 아니다.
- 정규화 통계는 고정하며,평가에서 가중치/통계를 갱신하지 않는다.
- MORAI PPO 단독 제어 연결과 실제 시험을 수행했다. **주차 성공은 아니다.**
  최신 고정 체크포인트683606으로 약1.47m 이동 후 경계 제동 감시가 정지시켰다.
  직접 구동·현재 실패 결과와 실행 명령은 [PPO_MORAI_DIRECT.md](PPO_MORAI_DIRECT.md)를 참조한다.

## RViz에서 확인

```bash
cd /home/a/morai_ws
./rear_parking/scripts/start_morai_parking_rviz.sh --ppo-only
```

이 모드는 칸을 클릭하면 현재 차량 자세를 수신하고,학습 실행 폴더에서 저장이 완료된
가장 최신 체크포인트를 골라 PPO 단독2D 예측을 수행한다. 파란 알고리즘 경로는 없으며,
보라색은 실제 PPO rollout이다. `PPO_PREVIEW_FAILED`는 실패 예측이며 차량은 움직이지 않는다.
`--active`와 함께 쓸 수 없다. 현재처럼 단독 정책 평가가 미달인 상태에서의 실제 구동과
미리보기를 혼동하지 않도록 별도 모드로 유지한다. 기존 `--active`는 여전히 이전 혼합 제어다.
이전 혼합 제어가 PPO 단독으로 바뀌었다고 주장하지 않는다.

## 학습·평가·재개 명령

아래 output은 기존 폴더를 덮어쓰지 않는 새 경로여야 한다. 이미 진행 중인 학습을
같은 output으로 중복 실행하지 않는다.

```bash
# 별도 실행 시작 (현재 실행과 별개인 새 출력 폴더)
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv-parking/bin/python -m parking_rl.direct_ppo train \
  --config rear_parking/configs/ppo_direct_v1/config.yaml \
  --validation rear_parking/configs/ppo_direct_v1/validation.json \
  --resume rear_parking/deployments/morai_rear_candidate_v1/policy \
  --steps 32768 --output rear_parking/runs/parking_direct_ppo_NEW

# 완료된 체크포인트에서 재개; CHECKPOINT에 실제 저장된 폴더 지정
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv-parking/bin/python -m parking_rl.direct_ppo train \
  --config rear_parking/configs/ppo_direct_v1/config.yaml \
  --validation rear_parking/configs/ppo_direct_v1/validation.json \
  --resume CHECKPOINT --steps 32768 --output rear_parking/runs/parking_direct_ppo_RESUME_NEW

# 학습 완료 후 별도 held-out 시험; 이 결과를 학습 중 모델 선택에 사용하지 않음
.venv-parking/bin/python -m parking_rl.direct_ppo evaluate \
  --config rear_parking/configs/ppo_direct_v1/config.yaml \
  --bundle rear_parking/runs/parking_direct_ppo_v1/final \
  --cases rear_parking/configs/ppo_direct_v1/held_out.json \
  --output rear_parking/reports/ppo_direct_HELDOUT_NEW

# 현재 실제 위치에서 새 모델의 단독 궤적 미리보기; 차량 명령 없음
.venv-parking/bin/python -m parking_rl.direct_ppo preview \
  --config rear_parking/configs/ppo_direct_v1/config.yaml \
  --bundle rear_parking/runs/parking_direct_ppo_v1 \
  --snapshot rear_parking/reports/ppo_direct_v1_snapshot.json --target angled_04 \
  --output rear_parking/reports/ppo_direct_PREVIEW_NEW

# 기록 재생: 모델 학습 화면이나 실차 구동이 아님
.venv-parking/bin/parking-rl replay rear_parking/reports/ppo_direct_PREVIEW_NEW/rollout/trajectories/measured_start.json
```

## 기록과 테스트

`runs/parking_direct_ppo_v1/progress.csv`, `episodes.csv.monitor.csv`, `reward_terms.csv`,
`start_states.jsonl`, `validation.json`과 체크포인트를 저장한다. 완료 후 `benchmark.json`에
실제 스텝 수·경과 시간·업데이트 비용·메모리를 기록한다.
원본 자동 알고리즘 지표와 별개로 `logs/parking_dashboard/direct_ppo_v1`에는 실제 완료
에피소드의 최근50개 평균 `reward_avg`만 기록한다. eval은 실제 평가가 완료된 뒤에만 생긴다.

```bash
.venv-parking/bin/tensorboard --logdir logs/parking_dashboard/direct_ppo_v1 --port 6006 --host 127.0.0.1
.venv-parking/bin/python -m parking_rl.dashboard --verify --logdir logs/parking_dashboard/direct_ppo_v1
source /opt/ros/jazzy/setup.bash
source install/setup.bash
.venv-parking/bin/python -m pytest rear_parking/tests/test_direct_ppo.py rear_parking/tests/test_morai_rviz.py rear_parking/tests/test_learning_runtime.py -q
```

변경 파일: `direct_ppo.py`(생성/평가/학습/미리보기), `learning.py`(선택적 학습 환경
factory; 기존 기본 동작 동일), `morai_rviz.py`와 실행 스크립트(무구동 PPO 단독 모드),
`configs/ppo_direct_v1/`와 해당 테스트. 시작/행동/보상은 예측 데이터로 위조하지 않는다.

다음 단계는 현재 출발과 기존 후진 출발의 성공률·영역 이탈률을 함께 확인하고,
성공률이 정체하면 탐험 분산·보상·관측 한계를 점검하는 것이다. 큰 방향 전환을
기존 PPO가 이미 배웠다고 가정하지 않는다. 주차 성공을 보장하는 배포는 별도 검증 이후의 작업이다. 현재는 실패할 수 있는 감시된 MORAI 실험 구동을 제공한다.

실제 수행 결과: 단독/미리보기 테스트19개(17.92초),기존 학습/기어 회귀8개(6.89초) 통과.
추가4,096스텝 및8,192스텝 검증도 각각4/12로 개선 없음. 이 결과를 성공이나 학습 완료로 보고하지 않는다.
실제 ROS 수신→PPO 미리보기→`PPO_PREVIEW_FAILED/out_of_bounds` 표출까지 확인했고 차량 명령은 보내지 않았다.
대시보드 검증 시 실제 train665개 에피소드/665점,eval12개 에피소드/1점의 보상·평균·단조 step 일치를 확인했다.
