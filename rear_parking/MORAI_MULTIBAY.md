# 지도 기반 여러 주차칸 선택 — 2026-11-09

현재 기본은 칸 밖 자세 잡기 후 PPO가 진입하는 구성이다. 0.25m/s 목표 속도 명령으로
재검사한 `angled_01~06,11`만 허용한다. 아래8개 칸 목록은 이전 구성의 기록이며,
최신 분담·검증·실제 성공은 [PPO_POSITIONING.md](PPO_POSITIONING.md)를 참조한다.

고정 목표 `angled_01`만 실행하던 명령을 칸 지정/자동 후보 선택으로 확장했다.
카메라 인식·새 주차장 생성·가중치 재학습은 이번 변경에 포함하지 않는다.

## 실행

칸 번호 대신 RViz에서 선택하려면 [RVIZ_PARKING.md](RVIZ_PARKING.md)를 따른다.
주차 전용 `2D Goal Pose`는 도로용 `/goal_pose`와 분리돼 있다.

MORAI와 현재 ROS 입력 스택이 켜진 상태에서,차량을 지도상 주차장 통로에 정차한다.
기존 칸 안에서 다른 칸으로 출차하는 경로는 아직 지원하지 않는다.

```bash
cd /home/a/morai_ws
# 검증 통과한 목표 목록
./rear_parking/scripts/run_morai_parking.sh --list-targets
# 지정 칸: 수신·경로 계산·2D 검증·실제 무구동 점검
./rear_parking/scripts/run_morai_parking.sh --target angled_03
# 같은 검사를 통과하면 실제 MORAI 구동
./rear_parking/scripts/run_morai_parking.sh --target angled_03 --active
# 가까운 후보부터 장애물/경로/2D 결과를 검사해 선택
./rear_parking/scripts/run_morai_parking.sh --target auto --active
```

다른 칸 지정 후 선 접촉 감점 때문에 구동 전체가 막히던 조건을 수정했다.
기본 모드에서 선 접촉은 감점·기록이며,충돌·영역 이탈·최종 차체 포함 실패는 계속
구동을 차단한다. `--strict-paint`를 추가하면 선 접촉0 조건을 유지한다.
수정 증거: [실행 실패 원인과 재검증](reports/morai_target_fix_v1/NOTES.md).

기본값은 `--target auto`이며 `--active`를 생략하면 명령을 보내지 않는다.
선택된 칸에 이미 주차돼 있으면 명령 없이 종료한다. `Ctrl+C`는 기존 구동기의
제동·정지 확인·P 요청 종료 처리를 사용한다. ROS 입력 스택을 새로 시작하는 방법은
[MORAI_PARKING_V2.md](MORAI_PARKING_V2.md)를 따른다.

`reports/morai_run_XXXXXX`를 매번 새로 생성한다. 핵심 결과는
`selection/selection.json`,실제 실행은 `active/latest.json`과 `active/summary.json`이다.
후보별 실패 이유와 경로/재생 보고서를 보존하며 실패한 보고서로 구동하지 않는다.

## 선택 기준과 실제 검증 범위

1. 현재 지도와 주차선135개가 기존 설정과 일치해야 한다.
2. 차량 자세·조향/기어 피드백과 canonical 장애물 snapshot이 유효해야 한다.
3. 해당 칸의 후면 정책이54개 유한2D 사례를 모두 성공해야 한다.
4. `auto`는 차량과 칸 중심의 거리가 가까운 순서로 후보를 검사한다.
5. 관측 장애물이 최종 주차 차체 영역과 겹치면 후보를 제외한다.
6. 새 현재 자세에서 원호/직선 연결을 계산하고,전체 차체의 지도 영역·정적 장애물
   검사를 한다. 기존 Gym 동역학으로 접근→정지 정렬→고정 후면 정책→주차 완료까지
   재생해 성공을 확인한다. 선 접촉은 기존 보상에서 감점하고 횟수와 감점을 기록한다.
   `--strict-paint`를 지정한 경우에만 선 침범0을 추가로 요구한다. 전체 재생 경로의
   관측 장애물 겹침도 검사한다.
7. 실제 구동 직전과 구동 중에는 기존 실시간 어댑터가 새 ROS 입력으로 다시 검사한다.

장애물이 관측되지 않았다는 사실로 가려진 공간이 비었다고 확정하지 않는다.
카메라 빈 칸 판정/주차칸 추적은 별도이며,MORAI 엔진 충돌 이벤트도 아직 미검증이다.

`reports/morai_multibay_v1/catalog/catalog.json` 결과:

| 칸 | 후면 정책 2D 격자 | 선택 허용 |
|---|---:|---|
| angled_01~angled_06 | 각각54/54 | 허용 |
| angled_07 | 0/54 | 제외 |
| angled_08 | 0/54 | 제외 |
| angled_09 | 12/54 | 제외 |
| angled_10~angled_11 | 각각54/54 | 허용 |

`angled_01`은 이전의 동일 장면/동일 고정 모델 검사 증거를 해시 검증해 재사용했다.
나머지10개 칸은 이번에540개 후면 에피소드를 실제2D로 실행했다. 이 중390개가
선 침범 없는 성공이었고,허용 범위8개 칸의 기존/신규 증거는 각54/54다.
이는 실제 MORAI540회 주차 시험이나 모든 연속 상태의 성공률이 아니다.

- `target03_replay/report.json`: 이전 실제 통로 출발 관측에서 다른 칸 `angled_03`까지
  전체2D 연결 성공.115.18초,기어 전환1회,선 침범0,최종 위치 오차0.02407m.
- `live_runner_check.log`: 실제 ROS 수신·장애물 snapshot·현재 칸 자동 식별·이미
  주차됨 처리까지 실행했고 명령0이다. 현재 다른 칸으로 차를 이동시키지 않았다.
- 실제 MORAI 성공을 확인한 칸은 여전히 `angled_01` 1개다. 다른7개 허용 칸은
  구동 전 검증 경로를 제공하지만 실제 성공까지 보증하지 않는다.

관련 최종 테스트 **42개가24.20초에 통과**했다(`final_tests.xml`).

## 변경 파일

- `morai_targets.py`: 칸별 정책 격자 실행·허용 목록·지도/모델/증거 해시 확인.
- `morai_target_select.py`: 직접 지정/거리 순 후보·관측 점유·전체2D 경로 선별·복수 경로 재시도.
- `tools/capture_rviz_parking.py`: `--with-obstacles`와 캡처 종료 시점의 source age 저장.
- `scripts/run_morai_parking.sh`: `--target`, `--list-targets`, `--catalog` 추가.
- `tests/test_morai_targets.py`: 미승인 칸/변경된 증거/오래된 관측/점유된 칸/자동 다음
  후보 검사/이미 주차된 상태의 무구동 검증.

환경·보상·PPO 설정·모델 체크포인트·정규화 통계를 바꾸거나 삭제하지 않았다.

```bash
# 지도/모델을 변경했다면 기존 증거를 재사용하지 말고 새 카탈로그를 생성한다.
.venv-parking/bin/python -m parking_rl.morai_targets build \
  --output rear_parking/reports/catalog_NEW
# 새 카탈로그 선택
./rear_parking/scripts/run_morai_parking.sh \
  --catalog rear_parking/reports/catalog_NEW/catalog.json --target auto
# 관련 테스트는 MORAI 제어 포트를 쓰지 않는다.
.venv-parking/bin/python -m pytest rear_parking/tests/test_morai_targets.py \
  rear_parking/tests/test_morai_live.py rear_parking/tests/test_morai_current_start.py \
  rear_parking/tests/test_morai_connector.py rear_parking/tests/test_response_reference.py -q
```


접근 중 MORAI 경계 여유 위반 이후 새 경로에는 추가20cm 추종 여유를 요구한다.
기하 계획과 명목 접근2D 재생에 적용하고,실제 경계 검사·지도 영역은 유지한다.
같은 출발에서 여유를 만족하는 경로를 찾지 못하면 구동하지 않는다.
증거와 한계: [경계 정지 감사](reports/morai_boundary_fix_v1/NOTES.md).
