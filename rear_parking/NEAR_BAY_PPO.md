# 탐색 후 칸 근처에서 시작하는 PPO 주차

현재 기본 실행은 [`PARKING_CURRICULUM.md`](PARKING_CURRICULUM.md)의 v6 단계별 학습이다.
아래는 v5의 칸 근처 시작 상태와 실험 기록이며 그대로 보존한다.

사용 범위는 탐색 차량이 목표 칸 근처 통로에서 정지한 뒤 PPO에 넘겨 주차를
완료하는 구간이다. 주차장 입구부터의 이동은 이 학습에 포함하지 않는다.

설정은 `configs/ppo_near_bay_v5/config.yaml`, 출력은
`runs/parking_near_bay_v5`다. 기존 입구 출발 실험 v4_speed는 정상 저장 종료했다.
기존 주차 정책의 가중치와 정규화 통계로 초기화하며, 학습 시작 분포를 바꾼 실험이다.

- 지도에서 현재 선택 가능한 21개 칸 각각 48개, 총 1,008개 학습 시작 상태.
- 칸에 도달하기 직전/나란한 위치/조금 지난 위치를 각각 16개씩 포함한다.
  기준은 칸 입구에 대한 차량 중심의 통로 진행 방향 위치 -3~-1m/-1~1m/1~3m다.
- 각 칸의 인접 통로 축을 따라 D 기어, 속도 0, 조향 0으로 시작한다.
  차량 방향은 통로 진행 방향에서 ±8°로 변형하고, 목표 자세까지 거리는 3~10m다.
- 모든 칸과 미확정 금지 구역을 제외한 통로 안에 차량 전체가 들어가야 한다.
  직전 2m를 같은 방향으로 전진해 도달할 수 있는 정확한 차체 스윕과 0.12m 여유를
  검사한다. 통로에서 전진으로 도달할 수 없는 자세, 칸 내부 시작, 후진 기어 출발은 제외한다.
  이 접근 스윕은 reset 유효성 검사이며 PPO 입력이나 추종 경로가 아니다.
- 기존 칸의 명시된 통로 방향을 사용한다. 추가 칸은 인접 통로의 긴 축을 찾고
  지도 입구에서 해당 칸 쪽으로 향하는 방향을 선택한다. 지도 도형만으로 일방통행
  규칙을 검증한 것은 아니다.
- 학습과 겹치지 않는 검증 126개, 최종 시험 126개를 따로 만든다.
- 전진 8m 입구 게이트와 입구 전용 관측 4개는 사용하지 않는다. 기존 주차 정책의
  61개 관측으로 조향/전후진을 판단한다. 칸 근처이므로 필요하면 즉시 후진을 선택할 수 있다.
- 이동 목표 속도 상한 0.5m/s, 목표 자세까지 6m 이내 상한 0.35m/s를 유지한다.
  6~8m에서 부드럽게 연결하며 가속/제동/기어 전환 동역학을 그대로 사용한다.
- 성공은 차체 전체가 선택 칸 안에 있고, 위치 오차 0.25m/방향 오차 5° 이내이며
  R 기어·속도 0.05m/s 이하 상태를 0.6초 유지하는 것이다. 제한 시간은 180초다.
- 탐색 시스템은 이 실험의 기본 인계 조건에 맞게 칸 근처에서 감속·정지한 뒤
  넘겨야 한다. 움직이는 상태에서의 인계는 현재 학습 범위에 포함하지 않았다.

시작 자세 그림: `reports/ppo_near_bay_v5_starts.png`.
칸별 위치 범위·통로 방향·시작 개수: `configs/ppo_near_bay_v5/provenance.json`.
새 설정은 Gymnasium 학습에 적용하며 MORAI 배포나 탐색 제어를 변경하지 않는다.

## 시작·재개

```bash
cd /home/a/morai_ws
./rear_parking/scripts/start_parking_training.sh
```

현재 이 명령은 v6 초기화 모델/이전 v6 모델에서 단계별 학습을 시작하고 Gymnasium 창을
연다. 이미 실행 중이면 중복 실행하지 않는다. v5 모델을 계속 재개하는 동작에서
변경됐으므로 현재 단계와 종료 방법은 `PARKING_CURRICULUM.md`를 따른다.

```bash
# 현재 실행 화면 다시 열기
.venv-parking/bin/python -m parking_rl.live_view --run rear_parking/runs/parking_near_bay_training
# 정상 저장 종료. 다음 시작 시 위 실행기가 STOP을 제거한다.
touch rear_parking/configs/ppo_near_bay_v5/STOP
```

현재 실행 정보는 `runs/parking_near_bay_training/learner_job.json`, 실제 저장 경로는
같은 디렉터리의 `latest_run.json`에 있다. 아래 수동 명령을 사용할 때는 `--output`에
매번 비어 있는 새 폴더를 지정하고 STOP 파일이 없는지 확인해야 한다.

```bash
.venv-parking/bin/python -m parking_rl.direct_ppo train \
  --config rear_parking/configs/ppo_near_bay_v5/config.yaml \
  --validation rear_parking/configs/ppo_near_bay_v5/validation.json \
  --resume rear_parking/configs/ppo_near_bay_v5/warm_start \
  --steps 32768 --output rear_parking/runs/parking_near_bay_NEW

.venv-parking/bin/python -m parking_rl.live_view --run rear_parking/runs/parking_near_bay_v5
# 정상 저장 종료: touch rear_parking/configs/ppo_near_bay_v5/STOP
```
