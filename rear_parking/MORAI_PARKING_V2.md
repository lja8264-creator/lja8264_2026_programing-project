# MORAI 주차 연결 검증 v2 — 2026-11-09

이후 여러 칸 지정/자동 선택을 추가했다. 현재 실행 스크립트의 기본값은
`--target auto`이며,`--target angled_01`로 이 문서의 원래 목표를 명시할 수 있다.
현재 사용법과 허용 목록은 [MORAI_MULTIBAY.md](MORAI_MULTIBAY.md)를 참조한다.

기존 고정 후면 PPO 모델을 유지하고, 실제 관측 자세에서 생성한 접근 경로와 연결한다.
접근은 명시적인 경로 제어기이고 후면은 고정 신경망이다. 전체를 신경망이 혼자
학습한 주차라고 표현하지 않는다. 이번 시험 목표는 RViz 지도 `angled_01`이며
카메라 주차칸 검출 입력은 아직 사용하지 않는다.

## 이번 변경

- `response_reference.reference_observation`: 제공된 추정값에서 경로 제어용 위치를
  계산한다. 먼 거리에서 신경망의 ±12m 입력 clipping을 역변환하던 문제를 제거했다.
  고정 신경망 입력 차원·정규화·가중치·학습 보상·PPO 하이퍼파라미터는 유지한다.
- `trial_core`: 교차하는 궤적에서 하나의 동일한 선분에 대해 위치와 방향을 함께
  비교한다. 기존 위치20cm/방향0.16rad 제한은 유지한다. 위치가 가까운 다른 방향의
  전진 경로와 후진 차량을 잘못 비교해 정지하던 문제를 수정했다.
- `morai_connector`: 직선·원호 조합을 수치적으로 연결하고, 전체 차체로 간격2cm
  이하의 정적 경로 검사를 한다. 기하 경로만으로 구동하지 않으며 기존 Gym 동역학
  재생 성공·후면 전환·주차선 침범0을 확인한 결과만 실시간 어댑터가 받는다.
- `morai_current_start`: 저장 경로도 길이에 따라2cm 이하로 다시 검사한다.
- `morai_handoff_region`: 지정 칸 검증을 학습용 출발 위치 샘플링과 분리했다.
- `tools/capture_rviz_parking.py`: 최신 상태 수신에 depth1/best-effort QoS를 쓴다.
- 별도 `candidate_scene.yaml`은 저장된 동일 통로 polygon 전체를 포함하도록 사각형
  좌표 범위만 계산했다. 실제 주행 가능 polygon·주차칸·장애물을 늘리지 않았다.
- 경로 곡률을 명목 조향 한계의85%로 제한해 피드백용 조향 여유를 둔다.
  모든 실제 방향의 동역학을 보정 완료했다는 뜻은 아니다.

## 현재까지 확인한 증거

`reports/morai_commissioning_v2/` 아래에 원본 기록과 실패도 보존했다.

- `current_snapshot_002.json`: 실제 정차 시작 `(12.2330,1064.3948)`,P.
- 지도135개 선분의 기존 설정 일치와 실제 LiDAR/장애물 입력을 확인했다.
- `target_01_grid_003`: 새 목표 칸의 후면 전환 유한 격자54/54 성공,위치4cm/방향2°.
- `target_01_replay_001`: 전체2D 연결88.21초 성공,기어 전환3회,선 침범0.
- `shadow_001`: 실제 입력94tick 점검,패킷0,오류 없음.
- `active_trial_001`: 실제 전진 방향 전환·제동·R 전환 후 교차 경로 감시의 오판으로
  정지했다. P 응답 확인,disabled 도로 bridge만 원상 복귀했다.
- `crossing_guard_replay.json`: 실제 관측2,155개를 수정한 감시기로 재생,
  최대 위치0.07395m/방향0.05980rad,오류0. 명령 송신은 없다.
- `after_trial_001_replay`: 실제 멈춘 자세에서 다시2D 연결57.21초 성공,선 침범0.
- `active_trial_002/summary.json`: 실제 MORAI 성공,후면 신경망 전환true,오류 없음,
  독립 송신기 fallback0,P 응답true. 재출발부터 완료 tick까지62.75초,
  초기 연결·종료 포함67.86초다. 첫 출발부터 중간 정지 없는 전체 연속 성공은
  아직 검증하지 않았고,첫 시도의 정지 뒤 현재 자세에서 재검증하여 완료한 결과다.
- `actual_parking_evaluation.json`: 실제 수신 자세로 별도 계산한 최종 위치 오차
  **0.03692m**,방향 오차**1.1615°**,차체 전체 포함true,차체와 칸 경계의 최소 거리
  0.2554m(요구0.085m),정지 성공 조건 연속0.891초. 실제 tick에서 선 접촉0.
- `parked_snapshot.json`: 완료 후 새 수신252개에서도 같은 위치,P,속도 약
  0.0000007m/s를 확인했다. disabled 도로 bridge는 재개했지만 송신 활성화는 하지 않았다.
- 최종 관련 테스트30개가18.81초에 통과했다(`final_tests.xml`). 이전 실패도 보존했다.

54개 격자는 독립 실제 MORAI 시도54회를 뜻하지 않는다. LiDAR 관측 점유와 지도 기반
차체 포함 판정은 MORAI 엔진 충돌 이벤트의 확인을 대신하지 않는다.

## 재실행

입력 ROS 노드가 실행 중이면 다음 명령으로 전체 순서를 실행한다.
현재 지원 목표는 저장 지도 `angled_01`이다. 이미 목표 칸에 정차해 있으면
차량 명령 없이 종료한다. 매 실행마다 `reports/morai_run_XXXXXX`를 새로 만든다.

```bash
cd /home/a/morai_ws
# 현재 위치 수신·경로 계산·2D 검사·실제 무구동 관찰만
rear_parking/scripts/run_morai_parking.sh
# 위 검사를 통과한 뒤 MORAI 차량을 실제로 움직임
rear_parking/scripts/run_morai_parking.sh --active
```

`Ctrl+C`로 구동 프로그램을 중단하면 기존 종료 처리에서 제동하고,
신선한 정지 피드백이 확인되면 P를 요청한다. 명령 단절은 독립 watchdog도 감시한다.
새 통합 스크립트의 이미 주차된 상태 분기는 저장된 실제 완료 관측으로 무구동 검사했다.
현재 새 관측에서 차량이 `(34.49,1044.26)`로 이동한 상태에서는 지도상 유효한 출발
조건을 만족하지 않아 전체 스크립트가 차량 명령 없이 거부한 것도 확인했다.
통합 스크립트의 이동 분기 전체 재실행은 아직 미검증이며,그 내부 개별 명령은
위 실제 주차 성공 시 실행한 것과 같다.

이미 입력 노드가 실행 중이면 중복 실행하지 않는다. 새로 켤 때:

```bash
cd /home/a/morai_ws
rear_parking/scripts/start_morai_parking_inputs.sh rear_parking/reports/inputs_NEW
```

이 스크립트는 차량 상태·LiDAR·지도·장애물 입력과 **송신 비활성화된** 도로 bridge만
시작한다. 현재 이번 턴에서는 각각의 실제 명령으로 입력 스택을 복구했고,
이 통합 스크립트는 `bash -n` 구문 검사만 수행했다.

Velodyne ROS 패키지가 없는 이번 환경에서는 관리자 권한 없이 다음과 같이 복구했다.
다운로드한 원본 deb와 압축 해제 파일은 `.ros-deps`에 보존했다. 이 스크립트는 그
경로를 환경변수에 추가하며 시스템 설치 ROS 파일을 수정하지 않는다.

```bash
mkdir -p rear_parking/.ros-deps/debs
cd rear_parking/.ros-deps/debs
apt-get download ros-jazzy-velodyne-pointcloud ros-jazzy-velodyne-msgs ros-jazzy-diagnostic-updater
for package in ./*.deb; do dpkg-deb -x "$package" ../root; done
cd /home/a/morai_ws
```

차량을 옮긴 다음은 **새 snapshot → 새 연결 →2D 검증 → 무구동 → 구동** 순서다.
NEW 이름은 실제 새 폴더/파일로 바꾼다. 이전 결과를 덮어쓰면 거부한다.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=13 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
PARKING_SPEC=rear_parking/reports/morai_commissioning_v2/target_01_grid_003/connection_spec.yaml
.venv-parking/bin/python rear_parking/tools/capture_rviz_parking.py \
  --seconds 6 --output rear_parking/reports/snapshot_NEW.json
.venv-parking/bin/python -m parking_rl.morai_connector --spec "$PARKING_SPEC" \
  --snapshot rear_parking/reports/snapshot_NEW.json --output rear_parking/reports/connector_NEW.json
.venv-parking/bin/python -m parking_rl.morai_current_start --spec "$PARKING_SPEC" \
  --snapshot rear_parking/reports/snapshot_NEW.json --plan rear_parking/reports/connector_NEW.json \
  --output rear_parking/reports/replay_NEW --paint-mode penalize
.venv-parking/bin/python -m parking_rl.morai_live \
  --report rear_parking/reports/replay_NEW/report.json \
  --trajectory rear_parking/reports/replay_NEW/trajectory.json \
  --seconds 4 --output rear_parking/reports/shadow_NEW
# 유효한 현재 시작·지도·센서·전용 제어권 검사 후에만 실제 송신
.venv-parking/bin/python -m parking_rl.morai_live --active \
  --report rear_parking/reports/replay_NEW/report.json \
  --trajectory rear_parking/reports/replay_NEW/trajectory.json \
  --seconds 200 --output rear_parking/reports/active_NEW
```

실시간 단계는 해당 `active_NEW/latest.json`,종료 결과는 `summary.json`에 저장된다.
통신·입력 신선도·정지 후 기어 전환·독립 송신기 단절·관측 점유 기반 제동 검사는
[MORAI_LIVE.md](MORAI_LIVE.md)와 같다. 원래 enabled 도로 sender를 임의로 재개하지 않는다.

```bash
.venv-parking/bin/python -m pytest rear_parking/tests/test_morai_live.py \
  rear_parking/tests/test_response_reference.py rear_parking/tests/test_morai_current_start.py \
  rear_parking/tests/test_morai_connector.py -q

# 실제 측정 기록의 별도 지도/차체 평가. ROS나 차량 제어를 사용하지 않는다.
.venv-parking/bin/python -m parking_rl.morai_live_report \
  --trial rear_parking/reports/morai_commissioning_v2/active_trial_002 \
  --trajectory rear_parking/reports/morai_commissioning_v2/after_trial_001_replay/trajectory.json \
  --output rear_parking/reports/actual_evaluation_NEW.json
```
