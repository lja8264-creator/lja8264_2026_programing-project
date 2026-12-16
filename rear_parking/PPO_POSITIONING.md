# 알고리즘 자세 잡기 → PPO 주차

2026-11-09 기본 실행을 `positioning_then_ppo`로 변경했다. 기존 모델과 이전 성공/
실패 기록은 보존한다. 기존 전면77입력 모델은 경로에 대한 작은 보정 모델이므로,
이를 자유 주차 모델인 것처럼 연결하지 않았다. 이번 변경은 기존45입력 동결 PPO의
실행 범위를 칸 밖6m에서부터 실제 주차 완료까지 넓힌 것이다. 새 학습은 실행하지 않았다.

## 제어 분담

- **알고리즘:** 선택한 주차칸 밖에서 PPO가 처리할 수 있는 출발 자세를 만든다.
  선택 칸 polygon은 이 단계의 진입 금지 구역이다. 차체가 칸 안으로 들어가면 중단한다.
- **전환:** 최종 뒤 차축 정차 자세 기준 전방6m,각 위치축±0.10m,방향±2°의 검사된
  구역에서 실제 속도·조향·연속 정지를 확인한다. 이 위치의 차체 전체는 칸 밖이다.
- **PPO:** 접근·칸 진입·후진/필요한 전진·최종 정차의 조향과 속도를 직접 결정한다.
  경로 추종 제어기의 조향/속도 보정을 합성하지 않는다.
- 처음부터 이 PPO 시작 구역에 정차해 있으면 기하 경로 검색과 자세 잡기 주행을
  생략하고,정지 확인 후 바로 PPO로 전환한다.

PPO 단계에서는 사전2D 예상 궤적과의 거리로 행동을 강제하거나 중단하지 않는다.
차체의 실제 주행 영역,관측 장애물/제동 영역,목표/차량 상태 신선도,기어·속도·조향
응답,통신/송신기 감시는 계속 유지한다. 경계나 장애물 검사를 끈 변경이 아니다.

## 화면과 기록

RViz의 **파란 선은 알고리즘 자세 잡기**, **보라색 선은 PPO의 사전2D 예상 궤적**이다.
보라색 선은 PPO에 입력하지 않으며,실제 정책은 매0.5초마다 새 관측으로 다시 판단한다.
`active/latest.json`의 `phase:ppo_parking`, `handed_off:true`가 실제 전환을 뜻한다.
`active/summary.json`의 `setup_policy_decisions`/`ppo_policy_decisions`로 명령 출처를
분리한다. 중립 정지 판단도 setup 결정 수에 포함되며 주행 거리/시간 비율과는 다르다.
2D 궤적의 매 step에도 `controller:setup|ppo`를 저장한다.

```bash
cd /home/a/morai_ws
# RViz에서 칸을 클릭하면 새 분담으로 검증하고 실제 주차
./rear_parking/scripts/start_morai_parking_rviz.sh --active
# 칸 번호로 지정하거나 자동 선택할 때도 새 카탈로그를 사용
./rear_parking/scripts/run_morai_parking.sh --target angled_04 --active
./rear_parking/scripts/run_morai_parking.sh --target auto --active
```

기존 RViz가 켜져 있다면 창을 닫고 새 실행을 시작한다. 이번 작업에서는 대기 중이던
구형 창을 새 버전으로 갱신하고,사용자가 선택해 둔 `angled_04`를 유지해 시험했다.
허용 목록은 `reports/ppo_setup_v1/catalog/catalog.json`이며 기존 늦은 전환 카탈로그로
자동 되돌아가지 않는다. 자세 잡기 경로를 못 찾으면 실제 구동하지 않는다.

## 실제 수행한 검증

현재 기본 카탈로그는 목표 속도 명령 상한 **0.25m/s**로 재검사한
`angled_01~06,11`의7개 칸이다. 각54개 시작 자세/기어 조합,합계**378/378**가
동결 PPO만으로2D 주차 성공·선 접촉0을 만족했다. `angled_10`은 이 속도에서
±0.10m 검사12/15,±0.04m 검사3/6으로 조기 탈락했다. 각각 실패3개에서 중단한
부분 검사이며54개 완료로 계산하지 않았다. 목표07~09도 허용하지 않는다.
유한 격자 시험은 격자 내부 모든 상태나 실제 MORAI378회 성공을 뜻하지 않는다.

이전0.5m/s 명령 상한의8개 칸432/432 증거는 `catalog/catalog_cap05_archive.json`에
보존했다. `current_setup_selection_v2`와 `ppo_only_entry04`도 해당 이전 상한의
2D 기록이다. 최종 기본 설정과 구분한다.

**실제 MORAI의 새 구성으로 `angled_04` 주차를 완료했다.** 실행 원본은
`reports/rviz_parking_1svfvO/selector/click_5562152053191/`이다.

- 알고리즘 자세 잡기: 실제 이동1.801m,21.95초,선택 칸 진입 없음.
- PPO 직접 제어: 실제 이동5.964m,27.90초. 조향·목표 속도를 매 관측에서 결정했다.
- 전체 실행 경과56.95초. setup39회/PPO55회 판단에는 정지·기어 대기도 포함된다.
- 최종 위치 오차0.05944m,방향 오차2.9338°,차체 전체 포함·정지 유지·P 응답 확인.
- 목표 속도 명령 상한은0.25m/s였지만 실제 측정 최고 속도는0.50657m/s였다.
  차량 응답 때문에 실제 속도가 명령 상한 이하였다고 주장하지 않는다.
- 독립 읽기 전용 평가: `actual_role_audit.json` 및 실행 원본의 `actual_evaluation.json`.
  [실제 제어 분담 궤적](reports/ppo_setup_v1/actual_control_split.png).
- 최종 관련 회귀 테스트: **68개 통과,56.09초**, `final_release_tests.xml`.
  직접 진입 시 경로 제어기 호출 금지,알고리즘 칸 진입 금지,PPO 예상 경로 강제 제거,
  실제 영역 이탈 차단,기어 응답 이후0.5초 제동 유지,검사된 속도 상한 일치 등을 포함한다.

앞선 실제 시도들은 기어 응답 직후 반대 방향 이동과 속도 상한 초과로 중단했다.
기어 확인 뒤 제동 대기를 추가하고 목표 명령 상한을 낮춰 재검사했다. 반대 방향 및
실제 과속 중단 기준은 완화하지 않았다. RMW 입력 이름이 아직 UNKNOWN인 경우는
실제 ROS graph에서 같은 토픽 발행자를 유일하게 확인하며,추측으로 연결하지 않는다.

실제 성공은 한 칸·한 출발 자세의 결과다. 카메라 빈 칸 인식,MORAI 엔진 충돌 이벤트,
임의 위치/큰 방향 오차의 자유 주차는 아직 미검증이다. 큰 방향 전환은 여전히
알고리즘이 담당하며,PPO는 검사된 정렬 구역에서부터 처리한다.

## 재현

```bash
# 고정 PPO만으로 칸 밖 시작부터 주차하는2D 기록 생성
.venv-parking/bin/python -m parking_rl.ppo_setup --record-entry angled_04 \
  --output rear_parking/reports/ppo_entry_NEW
# 기록 화면 재생 (학습 중 화면이 아님)
.venv-parking/bin/parking-rl replay rear_parking/reports/ppo_entry_NEW/trajectory.json
# 같은 정책으로 새 전환 카탈로그 검증; 기존 모델/카탈로그를 덮어쓰지 않음
.venv-parking/bin/python -m parking_rl.ppo_setup --output rear_parking/reports/setup_catalog_NEW
.venv-parking/bin/python -m pytest rear_parking/tests/test_ppo_setup.py \
  rear_parking/tests/test_hierarchy.py rear_parking/tests/test_morai_live.py -q
```

관측45개·정규화·행동 의미·차량 제원·PPO 가중치는 동일하다. 성공 범위를 넘어서는
시작 자세는 이 모델이 해결한다고 가정하지 않으며,측정 평가 후 별도 추가 학습이 필요하다.
