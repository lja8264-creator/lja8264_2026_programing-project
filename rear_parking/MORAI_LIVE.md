# MORAI 실시간 구동 어댑터

2026-11-08 `parking_rl.morai_live`를 구현했다. 기본 실행은 무구동 관찰이며,
`--active`를 명시할 때만 전용 UDP 송신기를 사용한다. 기존2D 모델·학습 보상·PPO
설정·체크포인트는 바꾸지 않는다. 시험은 저장 지도 목표를 사용하며 카메라 주차가 아니다.

## 실제 수행 결과와 현재 차단 사유

실제 `/vehicle/state`, `/vehicle/parking_telemetry`, `/safety/current_obstacles`,
`/perception/lidar_obstacles`, `/parking/paint_map`의 메시지와 코드 구성을 확인했다.
확인 당시 장애물13개의 점유 영역은 검증된 전체 궤적과 겹치지 않았다.
검출기의 실제 서비스에서 ROI x=-35~90m,y=-20~20m,base_link도 확인했다.
이것은 관측한 점유 영역 검사이며 보이지 않는 공간 전체가 비었다는 인증은 아니다.

그 뒤 ROS 실행이 재시작되고 차량이 이전 검증 위치
`mgeo_local (18.52834,1021.49860)`에서 약`(209.88309,1255.70483)`로 바뀌었다.
이전 도로 bridge PID272957도 사라졌다. 초기 검사에서 어댑터가 `BODY_OUTSIDE_DRIVABLE_MAP`으로
실제 입력을 거부했고 그 검사에서는 **MORAI 송신 패킷0개,도로 노드 일시 정지0회**였다.
`reports/morai_active_v1/shadow_release/summary.json`이 실제 결과다.
새 위치를 이전 주차칸에 강제로 대응시키거나,종료된 PID에 제어권을 넘기지 않는다.
실제 MORAI 주차 성공은 아직 미검증이다.

사용자는 이전 주차장으로 다시 옮겨 정차하겠다고 답했다. 복귀 후에도 새 수신 자세와
기존 경로의 시작이 같은지 확인하며,다르면 새 경로를 먼저 물리 검증한다.
관련35개 테스트가25.36초에 통과했고,마지막 독립 송신기 단절/종료/정지 시험을
포함한11개는15.57초에 다시 통과했다. 전체 관측 제어기·기어 응답·속도 제한·중간
정지 후 재출발도2D 통합 검사에 포함했다. 원본 모델/정규화 해시는 유지됐으며
`reports/morai_active_v1/release_manifest.json`에 소스와 증거를 저장했다.

## 제어와 감시

- `trial_core.py`: 검증된 현재 자세용 경로 → 관측 기반 방향/횡방향 보정 → 연속
  정지 조건 → 고정 후면 정책. 지도 원점·회전 변환과 원래 입력 정규화를 사용한다.
  실제 속도·조향·기어는 수신값을 사용하며 명령으로 상태를 덮어쓰지 않는다.
- `morai_live.py`: 실제 ROS 입력 유효성·시각·지도·차체 영역·궤적 이탈·양방향
  LiDAR ROI·정지 거리의 장애물 점유·명령 응답을 감시한다. 정책0.5초,
  입력 감시 약0.04초 주기다. 점 사이의 거리로 이탈을 판단해 드문 기록점 때문에
  정상 궤적을 잘못 차단하지 않는다.
- `GearGuard`: 실제 속도0.025m/s 이하가 연속0.5초 확인된 뒤만 기어를 요청한다.
  P에서 시작할 때도 실제 D 확인 전에는 정책을 실행하지 않는다.
  D/R 응답1.5초 시간 초과는 실패로 고정하고 제동한다.
- `udp_watchdog.py`: 독립 프로세스가 약0.02초마다 MORAI 패킷을 보낸다.
  부모 명령이0.4초 끊기면 제동을 유지하며,송신기 응답/프로세스가 끊기면
  부모도 제동 패킷을 보내고 시험을 종료한다. 부모 파이프 단절도 제동 후 종료한다.
  아직 무장하지 않은 송신기는 패킷을 보내지 않는다.

MORAI 송신은 기존 검증한 `morai_camera.parking_transport.parking_packet`을 재사용한다.
목표 각도는 왼쪽 양수 rad,속도는 부호 있는 m/s이며 UDP는 steering/max의 음수,
km/h 및 실제 R=2,D=4,P=1로 변환한다. 부호·기어 처리를 도로 전진 bridge에 맡기지 않는다.

제어권은 파일 잠금과 현재 실제 PID·생성 시각·명령행으로 확인한다. 기존 bridge가
정확히 하나일 때만 그 프로세스를 SIGSTOP하고,다른 명령 프로세스가 시작되면 중단한다.
이미 enabled였던 도로 bridge는 오래된 명령으로 재출발할 수 있으므로 자동 재개하지
않는다. 실제 시험 후 `bridge_paused`/`bridge_resumed`/`bridge_pid`를 확인하고,
도로 주행은 임무 상태를 확인한 뒤 별도로 재개한다. 다른 학습/ROS 노드는 종료하지 않는다.

처음 약0.4m 또는8초까지 움직인 뒤 제동·추종 오차를 검사하는 짧은 시험 구간이 있다.
측정 이동·정지·추종 조건을 통과한 경우에만 같은 제어 상태로 이어간다.
정상 완료/중단 시 제동하고,신선한 정지 피드백이 있을 때만 P 응답을 확인한다.

## 속도 제한 재검증

차량 정규화 최대 속도1.4m/s는 유지하고 구동 목표만0.5m/s로 제한한다.
접근 기준 속도는0.15m/s다. 실측0.7m/s 초과는 중단한다.
정지 거리 감시는 감속0.5m/s²·지연0.6초+센서 나이의 보수적인 설계 가정을 사용한다.
이는 확인된 MORAI 제원이 아니며 별도 실제 제동 시험으로 검증해야 한다.

속도 제한은 기존 정책 결과를 바꾼다. 실제2D 비교에서0.4m/s 제한은 후면 전환 후
시간 초과했고,0.5m/s 제한은 **123.68초,선 침범0,위치 오차0.03377m로 성공**했다.
0.6m/s 후보도 성공했지만 더 낮은 성공 후보0.5를 선택했다.
실측 반응 자료보다 높은 후진 속도의 정확성이 인증된 것은 아니다.
기록: `reports/morai_active_v1/speed_cap_trials.json`.

## 실행

기본 명령은 최초 검증 경로를 가리킨다. 현재 차량 위치가 그 시작과 다르면 거부된다.
다른 시작 자세에서는 먼저 `morai_current_start`로 새 검색과 물리 검증을 수행하고,
새 `--report`/`--trajectory`를 함께 지정한다. 위치를 바꿔도 같은 경로를 강제로 쓰지 않는다.

```bash
cd /home/a/morai_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=13

# 실제 입력 점검: 차량 명령을 보내지 않음
.venv-parking/bin/python -m parking_rl.morai_live --seconds 5 \
  --output rear_parking/reports/morai_shadow_NEW

# 유효한 시작·지도·장애물·제어권 조건에서만 실행되는 MORAI 구동 시험
.venv-parking/bin/python -m parking_rl.morai_live --active --seconds 200 \
  --output rear_parking/reports/morai_trial_NEW

# 새 시작 자세에 대해 별도 검증한 경로를 사용할 때
.venv-parking/bin/python -m parking_rl.morai_live --active \
  --report rear_parking/reports/NEW_START/report.json \
  --trajectory rear_parking/reports/NEW_START/trajectory.json \
  --output rear_parking/reports/morai_trial_NEW_START

# 테스트는 임의의 로컬 UDP 테스트 포트만 사용하며 MORAI9093으로 보내지 않음
.venv-parking/bin/python -m pytest rear_parking/tests/test_morai_live.py -q
```

출력 `latest.json`은 관측 상태·단계·명령 제안·감시 값을 표시한다.
`events.jsonl`은 실제 입력과 판단,`udp_sender.jsonl`은 실제 전송,`summary.json`은
완료/중단 사유와 전송 수를 저장한다. 정책/정규화는 평가 모드로 고정한다.
위치 기준점과 센서 정합의 잔여 오차,UDP 제동 전달 보장,가려진 장애물과 시뮬레이터
자체 충돌 이벤트 API는 별도 검증 범위다. 현재 감시는 실제 관측 점유와 차량 응답을 쓴다.
카메라 추적 연결이나 범용 주차장 배포로 보고하지 않는다.

## 복귀 후 실제 시험과 실행 주기 보정

사용자가 `(19.08713,1025.74353)`에 복귀해 정차한 뒤 그 자세로 다시 경로를 만들었다.
`returned_start_plan_004/`의 속도0.5m/s 제한2D 검증은115.67초,선 침범0으로
성공했다. 새 시작의 실제 입력/지도/장애물 사전 검사를 통과한 뒤 실제 제어를 시작했다.

`active_trial_001`은 D 응답 확인 후 주행 전에 명령 간격 감시로 제동했다.
`active_trial_002`는 약0.15m/s와 목표 조향 응답을 확인하고 약0.4m 이동한 뒤
같은 감시로 제동했다. 최고 관측 속도는0.17261m/s였다. 주차 성공으로 처리하지 않았다.
두 시도에서 기존 도로 bridge PID283777을 일시 정지했고 자동 재개하지 않았다.

실측 정상 tick 간격의 중앙값0.0428초,95백분위0.0933초였지만 마지막 간격이
0.219초까지 늘어 초기0.2초 기한을 넘었다. 프로세스 전체 상태 검사를 제어 루프
밖의 독립 감시로 옮기고 중복 충돌 계산을 줄였다. 명령 기한은0.4초로 버전 변경했다.
이는 정지 거리 계산의0.6초 반응 여유보다 작고,최고 목표 속도0.5m/s에서 감시
기한 동안의 중심 이동 상한은0.2m다. 단절/송신기 종료 시험을 이 기한으로 다시 수행한다.
차량의 확인된 제원이나 통신 지연 보장 값으로 주장하지 않는다.

실시간 ROS 수신은 별도 executor thread로 분리했다. 일시적인 오래된 관측은 즉시
제동하고,신선한 관측이0.3초 이어지고 정차한 뒤만 재개한다. 2초 안에 회복하지 못하면
중단하며,gear 응답/지도 변경/경로 이탈 같은 실패는 임의로 해제하지 않는다.
무구동 관찰은 보내지 않은 기어 명령의 응답을 기다리지 않는다.

이미 본 도구가 중지한 bridge를 재사용하려면 `--ownership-from`으로 이전 시도의
증거 폴더를 지정한다. 이전 `bridge_paused:true`, `bridge_resumed:false`와 실제
PID·생성 시각·현재 정지 상태를 모두 확인한다. 무관한 중지 프로세스를 가져오지 않는다.
부모 프로그램이 중단돼도 도로 노드를 임의로 다시 활성화하지 않는다.

```bash
# 실제 이동 이후에는 새로운 정차 자세로 경로를 먼저 재검증한다.
# 다음 명령의 NEW_PLAN은 그 새 보고서/궤적 폴더다.
.venv-parking/bin/python -m parking_rl.morai_live --active \
  --report rear_parking/reports/NEW_PLAN/report.json \
  --trajectory rear_parking/reports/NEW_PLAN/trajectory.json \
  --ownership-from rear_parking/reports/morai_active_v1/active_trial_002 \
  --output rear_parking/reports/morai_retry_NEW
```

## 최종 실제 시험 결과

`active_trial_003/summary.json`에서 짧은 이동·제동 검사 통과(`pilot_verified:true`)를
확인했다. 실제 방향 전환을 진행하다 전체 명령 프로세스 검색 감시의 지연으로
`COMMAND_OWNERSHIP_MONITOR_STALE`이 발생해 제동했다. 실제953패킷,26.20초,
후면 정책 전환false,주차 완료false다. 마지막 추종 오차는 약0.055m/0.060rad였다.
**2D 성공을 MORAI 성공으로 보고하지 않는다.**

전체 프로세스 검색은0.5초 주기 별도 thread에서 처리하고 그 검색 작업의 생존
기한을2초로 분리했다. 소유 bridge의 살아 있음·SIGSTOP 상태는 매 제어 tick에서
직접 검사한다. UDP 부모 명령 기한0.4초와 입력 신선도 기준은 유지한다.
이 마지막 감시 변경은 테스트로 확인했으며 실제 주행 재시험은 아직 하지 않았다.

`configs/morai_live_planning_v5.yaml`의 위치 기반 원호 진행률·제동 중 조향 중앙 복귀·
종단 종방향 미세 이동은 명시적인 시험 옵션이다. 기본 학습 환경과 PPO 설정은 유지한다.
새 후면 전환 허용 범위는 위치4cm/방향2°이며 `capped_handoff_yaw2/grid.json`의
54개 유한2D 사례 모두에서0.5m/s 제한 후면 정책 성공을 확인했다. 모든 연속 상태나
실제 MORAI에서의 성공을 인증하지 않는다. `after_pilot_plan_007/`의 전체2D 연결은
116.68초,선 침범0,최종 위치 오차0.03787m였다.

실측 로그의0.6초 구간에서 적분 속도로 계산한 기본 자전거 모델 대비 방향 변화 비율은
두 실제 시도의 중앙값0.907/0.903이었다. 전진·우측 조향 자료뿐이며 서로 겹치는
76/675개 구간은 독립 시험 횟수가 아니다. 각도 단위 오류나 조향 기구 원인을 확정한
결과가 아니며,차량 pose 기준점의 영향도 남아 있다. 좌측/후진과 유효 곡률을 추가
측정하기 전에 이 값을 전체 차량 모델에 일괄 적용하지 않았다.

```bash
# 실제 기록 재분석만 수행; 차량 제어 없음
.venv-parking/bin/python rear_parking/scripts/audit_live_curvature.py \
  rear_parking/reports/morai_active_v1/active_trial_002/events.jsonl \
  rear_parking/reports/morai_active_v1/active_trial_003/events.jsonl \
  --output rear_parking/reports/morai_active_v1/curvature_audit.json
```

마지막 실제 read-only 확인은 `final_readonly_audit.json`이다. 차량은
`(16.72677,1025.16760)`,P,속도 약0.000006m/s였다. 기존 도로 bridge PID283777은
시험을 위해 **계속 SIGSTOP 상태**다. 그 밖의 ROS/학습 작업은 중지하지 않았다.
도로 제어 활성화 여부를 확인하지 않고 해당 bridge를 자동 재개하지 않는다.
다음 실제 구동에는 이 최종 자세에서 새 경로 검증이 필요하다. 이전 시작 보고서로
현재 차량을 강제로 주행시키지 않는다.
