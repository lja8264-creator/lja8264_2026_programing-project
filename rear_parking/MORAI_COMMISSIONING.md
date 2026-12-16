# MORAI 연결 검증: 실제 상태 수신, 차량 명령 전송 전 단계

2026-11-08 실제 ROS_DOMAIN_ID=13의 차량 상태·조향·기어와 RViz 주차선을 읽었다.
**현재 자동주차 제어기는 MORAI에 배포하지 않았다. 이번 연결 도구는 차량 명령을
전송하지 않는다.** 기존 ROS 도로 제어 노드와 다른 학습 프로세스도 변경하지 않았다.

## 고정한 시험 모델

`deployments/morai_rear_candidate_v1/policy/`에 기존 보정 학습 최고 후보인
`runs/parking_dynamics_adaptation_ongoing/round_023/final`을 복사했다.
학습은 원래 폴더에서 계속되고 시험 후보는 고정된다.
`manifest.json`에 원본 경로와 모델·정규화·설정·메타데이터의 SHA256을 저장한다.
무구동 어댑터는 실행 전 네 파일의 해시를 모두 확인한다.

후면주차45입력, 실제 앞바퀴 목표 각도와 부호 있는 목표 속도, CPU 결정적 추론,
기존 입력 정규화를 사용한다. 정규화 통계는 갱신하지 않는다. 제어 의미가 다른
전면77입력 잔차 모델을 이 도구로 읽지 않는다.

고정 후보를 학습·선택에 쓰지 않은 출발24개에서 실제 평가했다.
MORAI 측정 반응의 **2D 근사모델**에서24/24회 주차 성공, 선 침범 없는 성공21/24회,
충돌·시간 초과0, 평균13.48초였다. 이는 MORAI 성공률이나 새로운 지도 일반화가 아니다.
기록: `reports/morai_commissioning_v1/held_out_evaluation.json`.

## 좌표와 지도 확인

학습 좌표는 MORAI의 `mgeo_local` 좌표와 다르다. 설정에 이미 저장한 변환은
원점 `[20.13814099592897, 1053.5410312608826]`, 회전1.5886898073756677rad다.
행 벡터 기준 `local_xy = (world_xy - origin) @ rotation(world_yaw)`,
`local_yaw = wrap(world_heading - world_yaw)`를 적용한다.
ROS TF나 차량 상태 게시자의 원점을 바꾼 것이 아니다.

현재 RViz 주차선·해칭135개와 저장 지도135개의 선분 끝점, 종류, 두께를 비교했다.
좌표 오차0으로 일치했다. 최초 직접 좌표 비교에서 나온 영역 밖 진단은 변환 누락
때문이었으며 `live_shadow_001`을 수정 후 결과로 취급하지 않는다.
정적 지도 일치는 MORAI 장면과의 물리 정합이나 빈 공간을 증명하지 않는다.

기록은 `rviz_snapshot_001.json`, `map_alignment.json`, `readiness_final.json`이다.
`start_alignment.png`에는 수신 차량 자세(빨강), 고정 평가 출발 자세(파랑),
선택한 angled_10 목표(초록)를 표시했다. 그림은 기록 시점의 자세이며 이동 명령이 아니다.

## 실제 연결에서 확인한 차단 조건

마지막 수신 자세는 mgeo_local `(18.5283, 1021.4986)`, 방향2.82346rad,
학습 좌표로 `(-32.0085, 2.18286)`, 방향1.23477rad였다.
P 기어가 실제로 수신됐으므로 D/R 상태를 지어내어 정책에 넣지 않았다.
목표까지 뒤 차축 기준13.12m, 목표와 방향 차108.30°로,
후면 모델의 검증 출발9.5~11.5m·방향±5° 범위에 해당하지 않는다.
이 범위는 에피소드 시작 진단이며 주차 중 도달 가능한 모든 상태의 보증이 아니다.

`morai_shadow.py`는 실제 메시지로 다음을 검사한다.

- 상태와 조향 피드백의 ROS 시각·수신 경과 시간·시각 차, frame·map ID
- 위치·쿼터니언·속도·조향의 유한성, 차량 치수, D/R 기어 확인
- 저장 원점/회전 변환, 지도 영역과 목표 입력 범위, 차체 정적 충돌
- 학습과 동일한45입력 인코딩·정규화·추론 및 별도 RuntimeGuard

현재 상태에서는 P 기어와 출발 방향·거리 조건 때문에 정책 추론 자체를 차단한다.
`live_shadow_final/summary.json`의 실제 추론 횟수는0이다.
유효 D/R 입력에서 학습 인코더와 추론이 일치하는 것은 자동 테스트로 검증했다.
정적 지도 장애물을 실제 센서가 확인한 빈 공간처럼 사용하지 않으며, 유효 입력이어도
구동 허용 대신 `WAIT_SPACE_OBSERVATION`으로 정지 명령 제안만 반환한다.
이 모듈에는 UDP 소켓이나 차량 제어 publisher가 없다.

정책 판단 주기는 학습 설정과 같은0.5초이며 다르면 시작을 거부한다.
향후 구동 드라이버의 신선도 감시·명령 송신 주기는 별도로 더 빠르게 구성해야 한다.
관찰 중 일부 수신 지연도 감지했으므로 이 감시를 생략하지 않는다.

## 기존 전면 접근의 이전 검증

기존 성공 접근의 실제 명령을 MORAI 반응 후보 모델에서 재생했다.
75개 명령,37.06초에 선 침범1회와 영역 이탈로 끝나 후면 전환 인증을 통과하지 못했다.
`approach_transfer_diagnostic.json`, `connection_recheck_failure.json`에 남겼다.
이 시험은 동일 명령의 개방 루프 이전 시험이다. 재학습한 전면 정책의 폐쇄 루프
실패율이나 실제 MORAI 실패율을 측정한 것은 아니다.

반면 기존 전환 중심 주변54개 자세(D/R 포함)는 **고정 보정 후면 모델과 새 반응
모델에서54/54회 선 침범 없이 성공**했다(`candidate_handoff_grid.json`).
앞부분 연결이 실패했으므로 전체 연결 인증의 accepted는 false로 유지했다.
새 후면 모델을 연결하려면 앞부분의 제동·정지 경로를 새 반응에서 재검증해야 한다.

### 접근 제어 후보를 추가 검증한 결과

물리 모델의 파라미터와 신경망을 바꾸지 않고, 관측 상태를 사용하는 경로 추종기의
접근 속도와 정지 거리 근사만 별도 시험했다. 0.4m/s 후보들은 실패했고,
0.15m/s·정지 거리 근사의 gain3.4 후보는 조정용 한 사례에서 연결에 성공했다.
gain3.4는 추종기의 경험적 계산 값이며 차량의 학습된/측정된 speed_gain을 바꾼 값이 아니다.

이를 고정하고 기존 전면 출발 개발 평가8개에서 **8/8회 후면 전환 및 선 침범 없는
주차 성공**, 평균92.75초, 위치 오차0.02226m, 기어 전환3회를 확인했다.
전면 경로 제어기와 고정 보정 후면 신경망의 결합 결과다. 새 전면 신경망의 학습
결과가 아니며, 한 칸·종방향0.8m·횡방향±5mm·방향±0.001rad 출발 범위에 한정된다.
현재 수신된 차량의 옆을 향한 자세를 이 경로에 그대로 넣으면 거부한다.

설정 `configs/morai_connection_v1.yaml`, 구현 `morai_approach_probe.py`, 실제 결과
`approach_candidate_validation.json`과 `approach_candidate_replays/`에 저장했다.
전환 때 차량 상태를 reset하지 않고, 연속 물리 재생의 오차0을 테스트했다.
구동 소켓·ROS 제어 publisher는 이 시험에도 없다. 실제 MORAI 접근 인증과
라이브 장애물 확인, 구동 어댑터는 여전히 남아 있다.

```bash
.venv-parking/bin/python -m parking_rl.morai_approach_probe \
  --spec rear_parking/configs/morai_connection_v1.yaml \
  --output rear_parking/reports/morai_approach_NEW.json \
  --record rear_parking/reports/morai_approach_replays_NEW
.venv-parking/bin/parking-rl replay \
  rear_parking/reports/morai_commissioning_v1/approach_candidate_replays/front_setup_0.json --headless
```

## 재실행 명령

워크스페이스 루트에서 실행한다. 출력 폴더는 항상 새 이름을 사용한다.

```bash
# ROS 상태 읽기와 무구동 정책 연결 점검
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=13
.venv-parking/bin/python -m parking_rl.morai_shadow \
  --bundle rear_parking/deployments/morai_rear_candidate_v1/policy \
  --cases rear_parking/deployments/morai_rear_candidate_v1/validation.json \
  --contract rear_parking/configs/morai_shadow_v1.yaml --target angled_10 \
  --seconds 15 --output rear_parking/reports/morai_shadow_NEW

# 현재 RViz 주차선과 차량 자세 보존
.venv-parking/bin/python rear_parking/tools/capture_rviz_parking.py \
  --seconds 6 --output rear_parking/reports/rviz_commission_NEW.json

# 모델 해시·정적 지도·실제 수신 차단 사유를 합쳐 검토
.venv-parking/bin/python -m parking_rl.morai_commission \
  --deployment rear_parking/deployments/morai_rear_candidate_v1 \
  --paint rear_parking/reports/morai_commissioning_v1/rviz_snapshot_001.json \
  --shadow rear_parking/reports/morai_commissioning_v1/live_shadow_final/summary.json \
  --approach rear_parking/reports/morai_commissioning_v1/approach_candidate_validation.json \
  --output rear_parking/reports/morai_readiness_NEW.json

# 연결 관련 테스트
.venv-parking/bin/python -m pytest \
  rear_parking/tests/test_morai_shadow.py rear_parking/tests/test_morai_commission.py \
  rear_parking/tests/test_morai_capture.py rear_parking/tests/test_morai_status_extension.py -q
```

연결 관련25개 테스트가10.62초에 통과했다. 접근 연결·범위 거부·연속 재생 검사는
추가3개가21.06초에 통과했다. 메시지 지연·누락·잘못된 frame/map,
P 기어·정지 범위 밖 방향·비정상 값·좌표 변환·정규화 교체를 검사했다.
기존 체크포인트와 학습 로그를 삭제하거나 학습 보상을 변경하지 않았다.

다음 구동 단계에는 전면 접근/제동 재검증, 뒤 차축 위치 기준점 확인, 실제 빈 공간과
장애물/충돌 입력 연결, 기어 확인과 통신 감시를 가진 전용 구동 드라이버가 필요하다.
기존 전진 도로주행 bridge를 후진 명령 송신용으로 쓰지 않는다.
위 진단 명령을 실행했다고 MORAI 자동주차를 실행한 것으로 보고하지 않는다.

## 사용자가 유지한 현재 위치에서의 방향 전환 검증

사용자가 기존 출발 자세로 옮기지 않고 현재 위치에서 검증하도록 선택했다.
`current_start_snapshot_001.json`에서 같은 정차 자세를 다시 수신했고,
`morai_current_start.py`로 그 자세에서 angled_10 전환 구역까지 새 경로를 찾았다.
실제 수신 기어는 P로 보존했다. 2D 시험의 초기 D·정지·조향 중앙은 향후 실제
확인된 정지 초기화 이후를 가정한 조건이며 MORAI 기어를 조작한 것이 아니다.

주차선을 완전히 피하는45초 검색은 경로를 찾지 못했다. 주차선을 비용으로 주고
실제 장애물·차체 전체 주행 영역 제한을 유지한 검색은18.09초,7071노드에서
경로를 찾았다. 이 모드는 `ParallelPlanner(..., paint_mode='penalize')`로만
명시적으로 사용하며 기본 hard 모드와 기존 PPO 보상·하이퍼파라미터는 유지한다.
주차선은 원래 환경에서도 접촉 감점을 받으며 이번 최종 주행에서는 접촉0이었다.

처음 물리 재생은 전환 지점에서 옆으로 약11cm 벗어나 시간 초과했다.
허용 오차를12cm로 넓힌54개 검사는29/54회만 선 침범 없이 성공했으므로 채택하지
않았다(`handoff_region_012/`). 원래4cm 허용 오차를 유지했다.

대신 `response_reference.py`에 관측 자세를 사용한 횡방향·방향 보정과
제동 후 연속1초 저속 확인을 추가했다. 속도·실제 조향을 명령으로 덮어쓰지 않으며
시뮬레이터의 숨은 가속도·보상 정답을 입력으로 사용하지 않는다.
설정 `configs/morai_connection_feedback_v1.yaml`의 heading_gain1.2,
cross_track_gain0.3,stop_hold_s1.0은 이2D 제어 후보의 개발 값이다.

새 제어와 고정 후면 정책의 연속 물리 주행에서 **121.69초, 성공, 선 침범0,
기어 전환1회, 최종 위치 오차0.02356m, 방향 오차0.00964rad**를 확인했다.
현재 기록한 한 출발 자세에서 조정하고 검증한 결과다. 새 신경망의 학습 성과나
독립 일반화 시험, 실제 MORAI 주차 성공으로 보고하지 않는다.
실제 차량 상태·제어로 이 경로를 추종하는 구동 어댑터는 아직 미검증이다.

기록: `current_start_feedback_001/report.json`, `trajectory.json`.
그림: `current_start_verified_path.png` (파랑은2D 검증 궤적).
경로를 재사용할 때 초기 자세·물리 파라미터·연속성·정적 충돌·전환 목표를 다시
확인한다. 현재 위치나 지도가 바뀌면 그대로 재사용하지 않는다.

```bash
# 같은 기록 자세와 검증한 새 경로를 재생해 다시 검사
.venv-parking/bin/python -m parking_rl.morai_current_start \
  --spec rear_parking/configs/morai_connection_feedback_v1.yaml \
  --snapshot rear_parking/reports/morai_commissioning_v1/current_start_snapshot_001.json \
  --paint-mode penalize \
  --plan rear_parking/reports/morai_commissioning_v1/current_start_probe_002/plan.json \
  --output rear_parking/reports/current_start_NEW
.venv-parking/bin/parking-rl replay \
  rear_parking/reports/morai_commissioning_v1/current_start_feedback_001/trajectory.json --headless

# 현재 자세에서 새 검색을 할 경우(출력 폴더 분리)
.venv-parking/bin/python -m parking_rl.morai_current_start \
  --spec rear_parking/configs/morai_connection_feedback_v1.yaml \
  --snapshot rear_parking/reports/morai_commissioning_v1/current_start_snapshot_001.json \
  --paint-mode penalize --resolution .15 --yaw-resolution .045 --gear-cost .5 --timeout 55 \
  --output rear_parking/reports/current_search_NEW
```

공유 경로 검색 코드 변경 후 전체232개 테스트가181.79초에 통과했다
(의존 라이브러리 폐기 예정 경고2개). 이후 캐시 경로 재사용과 피드백 제어는
별도 관련 테스트와 실제 궤적 재생으로 검사했다. 실패한 설정과 결과도 보존했다.
