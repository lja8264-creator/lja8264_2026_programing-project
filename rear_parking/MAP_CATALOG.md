현재 MORAI 모델: [2026-11-10 PPO 실행 갱신](MORAI_POLICY_UPDATE.md)

# 지도에 표시된 다른 주차칸 연결

기존11개만 고를 수 있던 목록을 **21개 목표**로 확장했다. 기존ID/보정 좌표와 원본
체크포인트·로그는 보존한다. PPO의61입력 의미·차량 제원·주요 PPO 하이퍼파라미터는 유지한다.
모든 조향·목표 속도는 기존 Gymnasium/SB3 PPO에서 이어받은 모델이 결정하며,
이 카탈로그는 차량이 따라갈 경로를 생성하지 않는다.

## 38개 지도 레코드와 개별 칸의 차이

원본 `parking_space_set.json`의38개에는 개별 칸뿐 아니라 여러 칸이 합쳐진13개 구역도
들어 있다. 긴 구역을 임의로5m씩 나눠 목표를 만들지 않았다.

현재 지도 선135개에서 원래 선의 지원을 받는 닫힌 사각형36개를 추출하고,
MGeo의 중복되지 않는 개별 폴리곤17개를 함께 등록했다. 원본38개 레코드는
개별 칸/기존 칸의별칭/여러 칸의구역으로 모두 대응시켰다.

- 개별 후보53개: 선택 가능21개,보류32개.
- 기존 목표11개+새 단면 진입6개+새 측면 진입4개를 선택할 수 있다.
- 보류32개는 통로/진입 확인 필요22개,차체와 여유가 들어가지 않는6개,특수 표시4개다.
- 회색 구역13개는 개별 칸으로 클릭할 수 없다. 칸 경계가 없는 부분을 추측하지 않았다.
- 값의 출처는 MGeo/사용자 보정 지도선이며,실제 빈 칸 여부는 UNKNOWN이다.

[지도 비교 그림](reports/ppo_map_catalog_v4/catalog_overview.png)

## 새 목표와 현재 2D 성능

아래 치수는 지도 폴리곤 측정값이다. MORAI에서 새 칸의 주차 성공을 실측한 표가 아니다.
각4회는 작은 개발용 표본이며 임의 출발·새 지도 일반화의 성공률을 뜻하지 않는다.

| 목표ID | 진입 형태 | 지도 길이 × 폭 | 이어받은 모델의 사전2D 평가 |
|---|---|---|---|
| `bay_15` | 단면 진입형 | 5.10 × 2.68m | 3/4 |
| `bay_16` | 단면 진입형 | 4.92 × 2.51m | 3/4 |
| `bay_17` | 단면 진입형 | 4.92 × 2.60m | 2/4 |
| `bay_19` | 단면 진입형 | 5.05 × 2.47m | 3/4 |
| `bay_20` | 단면 진입형 | 5.05 × 2.55m | 3/4 |
| `bay_21` | 단면 진입형 | 5.05 × 2.46m | 4/4 |
| `bay_23` | 측면 진입형 | 5.20 × 2.29m | 0/4 |
| `bay_26` | 측면 진입형 | 6.07 × 2.32m | 0/4 |
| `bay_29` | 측면 진입형 | 6.03 × 2.39m | 0/4 |
| `bay_32` | 측면 진입형 | 5.92 × 2.42m | 0/4 |

새 단면형 합계18/24,측면형0/16이었다. 전체84회는24/84였다.
등록/선택이 가능해진 것과 PPO가 주차를 잘하는 것은 구분한다. 기존 별도 평행주차 모델을
삭제하거나,서로 다른 관측·동역학을 가진 가중치를 임의로 합치지는 않았다.
이번 통합 모델은 실제 사용하던61입력 PPO를 그대로 이어받아 추가 학습한다.

## 실제 적용된 검사

각 새 목표는 실제 선의 네 경계,차량 전체의 목표 포함,기존 통로에서의 출발 차체를
검사했다. 단면 진입은 직선 접근 차체의 전체 swept envelope도 확인했다.
측면 진입은 목표와옆 통로의 유효 출발 자세를 확인했으며,S자/전후진 기동 성공은 별도
학습·평가 대상이다. 방향이 미확인인 먼 칸을 임의로 활성화하지 않는다.

노선/기준 경로를 PPO에 주지 않는다. 통로/선/목표의 현재 상대 관측으로 행동을 다시 낸다.
검사에 사용한 접근 자세는 reset 분포용이며,MORAI의 추종 경로가 아니다.

다른 모든 개별 칸은 진입 금지다. 개별 경계가 없는 MGeo 구역의 남은 부분도
미확인 주차 영역으로 보수적으로 제외했다. 원본 구역과 보정된 선 사이의0.30m 등록
차이는 별도로 기록하며,다른 개별 칸의 침범 금지를 완화하지 않는다.
현재 통로 폴리곤을 근거 없이 넓히지 않았다. 목표 속도 상한0.25m/s,차체 여유0.12m,
실제 제동 영역·장애물·신선도·기어·통신 감시는 기존과 같다.

## RViz와 실행

```bash
cd /home/a/morai_ws
./rear_parking/scripts/start_morai_parking_rviz.sh --active
# 2D Goal Pose로 하늘색 칸 내부 클릭: PPO 직접 제어 실험
# 실제 차량 명령 없는 예상만 표시
./rear_parking/scripts/start_morai_parking_rviz.sh
# 목표 목록 및 보류 사유
./rear_parking/scripts/run_morai_parking.sh --list-targets
./rear_parking/scripts/run_morai_parking.sh --list-all-targets
# 새 칸을 ID로 직접 지정
./rear_parking/scripts/run_morai_parking.sh --active --target bay_15
```

하늘색: 선택 가능(실험),초록: 선택한 목표,주황: 통로 확인 필요,
빨강: 차체 여유 부족,보라 테두리: 특수 표시 제외,회색: 개별 칸이 아닌 구역이다.
보류 칸을 클릭하거나 CLI로 지정하면 이유를 표시하고 차량 명령을 보내지 않는다.
보라색 주행 선은 PPO의 예상 rollout이며,칸의 보라 테두리와 다른 표시다.

## 학습·재개·평가

`configs/ppo_map_catalog_v4`에336개 학습 시작 상태와별도84개 검증/84개 최종 시험을 저장했다.
각 목표당 학습16개,검증4개,최종 시험4개다. 새 칸의 모든 시작 차체는 칸 밖에 있고,
전체 학습 시작은 지도상 목표와같은 연결 영역에 있음을 추가 확인했다.
기존61입력 가중치·정규화 통계의 동일성도 검사했다.

```bash
# 별도 새 실행. 동일 output으로 중복 실행하지 않음.
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv-parking/bin/python -m parking_rl.direct_ppo train \
  --config rear_parking/configs/ppo_map_catalog_v4/config.yaml \
  --validation rear_parking/configs/ppo_map_catalog_v4/validation.json \
  --resume rear_parking/configs/ppo_map_catalog_v4/warm_start \
  --steps 32768 --output rear_parking/runs/parking_map_NEW
# 재개는 --resume에 저장된 checkpoint_숫자 경로, --output은 새 폴더
# 학습 종료 후 최종 시험; 학습 중 모델 선택에 사용하지 않음.
.venv-parking/bin/python -m parking_rl.direct_ppo evaluate \
  --config rear_parking/configs/ppo_map_catalog_v4/config.yaml \
  --bundle rear_parking/runs/parking_map_catalog_v4/final \
  --cases rear_parking/configs/ppo_map_catalog_v4/held_out.json \
  --output rear_parking/reports/map_HELDOUT_NEW
```

현재 실행은 `runs/parking_map_catalog_v4`에 저장하며4,096스텝마다 체크포인트/칸별 검증을
기록한다. 추가32,768스텝 예산은 성공 보장이 아니다. 칸별 기존 성공·충돌·선 침범 기준을
유지한 검증 후보를 `selected_policy.json`으로 선택한다. 운전 중인 모델은 복사·고정한다.
TensorBoard는 http://127.0.0.1:6006 의 새 실행을 사용하며 실제 완료 에피소드의
최근50개 평균 reward_avg만 별도 폴더에 기록한다.

## 통로 미확인 칸을 추가하려면

현재 통로 지도 밖의 칸은 실제 통로 윤곽이 필요하다. 새 JSON에
`frame_id: mgeo_local`, `map_id: 1`, `polygons: 미터 단위 실제 통로 꼭짓점 목록`을
기록한 뒤 생성기에 공급할 수 있다. 임의 예시 좌표를 실제 통로로 등록하지 않는다.

```bash
.venv-parking/bin/python -m parking_rl.map_catalog \
  --source rear_parking/runs/parking_boundary_ppo_v2 \
  --aisles CONFIRMED_AISLES.json --output rear_parking/configs/map_NEXT
```

지도 프레임·폴리곤 유효성·차체 접근·다른 칸 제외를 다시 검사한다. 통로 자료를 추가해도
해당 형태의 정책 성공이 자동으로 증명되는 것은 아니다.

## 파일과 검증

- `src/parking_rl/map_catalog.py`: 전체 지도 대응·중복 정리·완전한 칸 추출·접근 검사·학습 자료 생성.
- `src/parking_rl/drivable.py`: 미확인 구역 나머지의 진입 금지.
- `src/parking_rl/morai_rviz.py`: 전체 후보/구역 표시,색과 보류 사유,새 목표 선택.
- `src/parking_rl/direct_live.py`: CLI와 실행 controller 양쪽에서 보류 목표 차단.
- `scripts/run_morai_ppo.sh`: 새 기본 모델·설정 및 전체 목록 조회.
- `tools/render_map_catalog.py`: 비교 지도 그림 재생성.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
.venv-parking/bin/python -m pytest rear_parking/tests/test_map_catalog.py \
  rear_parking/tests/test_morai_rviz.py rear_parking/tests/test_direct_live.py \
  rear_parking/tests/test_boundary_ppo.py rear_parking/tests/test_morai_live.py \
  rear_parking/tests/test_drivable_observation.py -q
```

관련 회귀64개와추가 통로 입력2개,중복 제외66개가 통과했다.
그룹을 임의 분할하지 않기,원본38개 대응,기존11개 보존,전체 유효 시작/목표,
막힌 칸 클릭·CLI 거부,원본 모델 보존,지도 프레임 오류 거부·재생성을 검사했다.
새 칸에서의 MORAI 주차 성공과최종 held-out 평가는 아직 미검증이다.

## 2026-11-10: 전체 예상 주행 없이 온라인 실행 준비

RViz `--active`와 CLI `--active`는 `direct_live --online`을 사용한다.
체크포인트/정규화 통계를 복사·고정하고 실제 snapshot에서 모델 추론을 검사하되,
출발 전 전체 2D rollout을 기다리지 않는다. 이 검사에는 주행 보상이나 성공값을 생성하지 않는다.
별도 미리보기 모드는 기존 전체 rollout을 유지한다. 온라인 준비에서는 예상 경로를 그리지 않는다.
실제 제어는 기존처럼 0.5초마다 측정 상태로 PPO를 재추론한다.
6초 입력 캡처·4초 shadow 및 실제 실행의 센서/제어권/기어/제동 검사는 유지한다.
따라서 클릭 즉시 출발은 아니며, 0.25m/s 주행 속도 상한과 선택 모델은 변경하지 않는다.
라이선스 오류·제어권 확인 실패는 이 변경으로 해결되거나 우회되지 않는다.

온라인 실행 회귀 수정: `morai_live` 종료 요약은 수행하지 않은 예상 주행의 선 침범 횟수를
`null`로 기록한다. `ros2 run` 대기 실행기는 직접 자식이 정확히 요청한 제어 실행 파일이고
인자도 일치할 때만 제어기 수에서 제외한다. 실제 복수 제어기와 인자 불일치는 계속 차단한다.
`reports/online_ppo_recovery_shadow_01/summary.json`: 실제 입력의 2초 shadow,
38 ticks / PPO 4회 / fault 없음 / 차량 명령 전송 없음. 주차 성공 검증은 아니다.

## 사용자 요청: MORAI 지도 영역 제동 해제

`direct_ppo.live_map_region_veto: false`로 MORAI PPO 직접 실행에서 통로/다른 칸/
미확인 구역 폴리곤에 따른 현재 차체 및 제동 구간의 정지 판정을 해제했다.
지도 자체, 61개 정책 입력의 지도 거리, 학습 환경의 금지 구역·보상은 유지한다.
`LiveParkingEnv`는 측정 상태를 받아들이는 실행 전용 어댑터다. 수치 지도 범위,
실제 LiDAR 장애물, 센서/차량 상태 지연, 제어권, 기어, 조향 반응, 통신 감시는 유지한다.
새 요청의 report.spec 및 실제 실행 summary에 적용 여부가 기록된다. 기존 기록/모델은 보존한다.
다시 켜려면 위 설정을 true로 바꾸고 새 주차 요청을 시작한다.

## 2026-11-10: 클릭 후 준비 대기 단축

PPO active는 `capture --until-ready` → `direct_session --active`로 실행한다.
센서 수집의 6초는 고정 대기 대신 타임아웃으로 사용한다. 지도·정차 상태·조향/기어
텔레메트리·장애물 입력이 실제로 도착하고 신선도/동기화 조건을 만족해야 조기 종료한다.
하나의 프로세스가 원본 체크포인트를 복사·고정하고 모델을 한 번 로딩한 뒤, 같은 actor를
실제 상태 제어에 넘긴다. 별도 4초 shadow 프로세스는 제거했다. active 프로세스 자체의
실시간 preflight, 센서 ROI/신선도, 제어권, 기어 확인은 계속 수행한다.

실측: `reports/fast_prepare_benchmark_01/timing.json`의 차량 명령 없는 1초 시험은
capture 프로세스 2.98초, session 프로세스 12.90초, 합계15.88초였다.
합계에는 Python 시작, 실제 입력 발견, 1초 관찰, 정리 시간이 포함되며 실제 출발 시간은 아니다.
센서 수집 자체는2.09초, 세션 내 모델 준비는4.37초였다. 미리 로딩된 상주 모델 구조가
아니므로 초기 Python/PyTorch 로딩·ROS 발견 지연은 남는다. 실제 출발 대기 개선량은 미검증이다.
소스: `src/parking_rl/direct_session.py`, `tools/capture_rviz_parking.py`.

추가 개선: YAML 설정은 설치된 경우 CSafeLoader/CSafeDumper로 읽고 쓰며, 기존 SafeLoader와
전체 설정 값이 같은지 검사했다. `fast_prepare_benchmark_02`의 구동 없는 실측에서는
수집 프로세스4.05초, session 전체11.64초(1초 관찰·정리 포함), 입력 확인 완료까지13.53초였다.
현재40개 관련 테스트 통과. 실제 출발까지13.53초라는 뜻은 아니며, 제어권/기어 확인은 뒤따른다.
현재 RViz는 기존 시험 종료 후 새 코드로 재시작했다. 상태의 PREPARING은 모델 로딩/입력 검사,
ACTIVE는 실제 입력을 사용한 제어 루프 시작을 의미한다.

준비 통합 후 `COMMAND_OWNERSHIP_LOST` 조기 종료 조사:
실제 비활성 bridge에서 SIGSTOP 직후 상태가 잠깐 running으로 남는 현상을 재현했다.
이제 PID 생성 시각을 확인하며 실제 stopped 응답을 최대1초 기다린 다음 소유권 감시와
독립 송신기를 시작한다. 정지 응답이 없거나 PID가 바뀌면 계속 차단한다.
이후 소유권 상실 시 실제 프로세스 상태와 PID 목록도 기록한다.
`reports/ownership_stop_ack_probe.json`은 차량 명령 없는 실제 정지 확인3회 결과다.

## 차량 상태·조향 입력 동기화 (2026-11-10)

`state_sync.MeasuredStatePairs`는 동일 MORAI 상태 패킷에서 유래한 차량 상태와
조향/기어 텔레메트리를 최대64개 이력에서 짝짓는다. 최신 토픽 값을 무조건 조합하지 않는다.
소스 시각 차이는 부동소수점 반올림용1μs 이내이고, 두 소스와 각 실제 수신 시각 모두 기존
0.3초 신선도 기준을 만족해야 한다. 프레임·맵·차량 제원 검사는 기존대로 유지한다.
수신 순서가 바뀌어도 시각을 고치거나 보간하지 않으며, 과거 관측으로 되돌아가지 않는다.
짝이 없으면 제동·재관측하고,2초 내 복구되지 않으면 종료한다. 기존0.1초 동기화 검사 자체는 유지한다.
각 tick.observed.input_sync와 summary에 실제 쌍의 시각/나이/표본 수를 기록한다.

`reports/state_sync_recorded_replay.json`: 실패 주행의 실제 입력 재생에서1680회 유효 쌍,
5회 짝 대기, 최대 시각 차이0.238μs, 최대 소스 나이0.218초. 단순 최신값 조합은
동일 기록에서0.1초 초과 불일치4회였다. 주행 명령을 보내지 않은 기록 재검사다.
`reports/state_sync_tests.xml`: 관련34개 테스트 통과.

## 일시적 장애물 입력 지연에서 제동·복구

`morai_live.recoverable_observation_error`가 알려진 장애물 입력 지연 오류의 래핑된
문자열도 구분한다. `Tracked obstacle input missing/stale` 등이 canonical 오류에
포함되어 들어오면 즉시 영구 종료하지 않고 기존 제동·재관측 절차로 진입한다.
이 절차는 유효 입력이0.3초 지속되고 실제 속도가0.025m/s 이하일 때만 재개하며,
2초 내 복구되지 않으면 종료한다. 소스 시각·수신 시각의 기존 신선도 기준,
장애물 형상/프레임/맵/제어권 검사는 그대로다. 모르는 오류는 복구 대상으로 추정하지 않는다.

실패 기록 분석: `reports/obstacle_gap_recorded_analysis.json`에서 문제 상태 뒤
23.7ms 후 정상 canonical 입력이 확인됐다. 정책 정지가 아닌 일시적 입력 오류였다.
`reports/obstacle_gap_recovery_tests.xml`: 관련36개 테스트 통과.
실제 센서의 일시 지연 자체가 사라졌다는 뜻은 아니며, 계속 지연되면 제동/종료한다.

중첩된 장애물 지연 오류도 복구: tracker/occupancy bridge가 같은 원인을 여러 번
`Canonical obstacle input invalid:`로 감싸는 경우, 알려진 래퍼만 최대8회 벗기고
원인 문자열을 정확히 비교한다. 형상·프레임 오류나 모르는 오류까지 복구 대상으로
확대하지 않는다. 이 수정 전 angled_06 종료 기록에서는 중첩된 `LIDAR STALE` 오류
6.3ms 뒤 정상 입력이 돌아왔지만, 분류 누락으로 실행이 종료되어 종료 절차가 P를 요청했다.
P는 PPO의 주차 성공 판정이 아니라 실제 정차 확인 후 수행하는 종료 동작이었다.
