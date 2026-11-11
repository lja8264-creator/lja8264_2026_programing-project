# MORAI Lattice 주행 정지 분석 및 수정 기록

작업 환경: `/home/a/morai_ws`, ROS 2 Jazzy, MORAI 시뮬레이터, ROS_DOMAIN_ID=13. 실제 차량이나 네트워크·보안 설정은 변경하지 않았다. 기존 소스·테스트·도구·설정은 `multiagent_baseline_20261029.tar.gz`와 SHA256 manifest에 보존했다. GitHub에는 올리지 않았다.

**실제 ALL RED 장면의 핵심 원인:** 차량이 X=182.82, Y=1541.58 부근에 도착했을 때, 53점 중 도로 점 51개와 기둥 점 2개가 하나의 8m 장애물로 합쳐졌다. 전역 RANSAC이 차량 기준 예상 바닥 −0.5m보다 낮은 도랑 평면을 선택했고, 실제 도로 띠를 약 0.38m 높이 장애물로 오인했다. 잘못된 입력에 대한 충돌 판정과 RViz 색상은 서로 일치했다. 같은 스캔에서 정상 바닥 평면을 사용하면 가짜 횡단 벽이 사라지고 차량·수직 기둥은 남는다. 그림은 `ground_anchor_comparison.png`다.

## 확인한 사실과 원인

1. **최초 조사 시점에는 모든 후보 RED가 아니었다.** 당시에는 RED 4개, YELLOW 2개, BLUE 1개였다. 후보 마커와 판정 토픽의 색상이 일치했다. 이후 실제 ALL RED 장면도 따로 확보했다. 정지 원인이 시점마다 달랐으므로 모든 정지를 같은 원인으로 단정하지 않았다.
2. 최초 차량 정지는 이전 비상 제동의 **안전 래치**였다. 기존 로그가 래치 발동 전 원인을 덮어써 최초 사건의 직접 원인은 복원하지 못했다. 첫 발동 당시의 원본 정보를 보존하도록 수정했다.
3. 래치를 해제하고 실제로 주행하자 **고정 횡방향 오프셋 경로가 약 35m 끝의 도로 경계를 벗어나는 문제**를 재현했다. 고정 목표 오프셋·전이 길이를 촘촘히 바꿔도 해당 입력은 실패했다. 같은 차체·안전거리·충돌·도로·곡률 검사에서 장애물 통과 후 Global Path에 합류하는 곡선은 통과했다.
4. 정상 입력이 늦어져 원본 시각 기준 **0.5초를 초과하는 정지**도 실제로 관찰했다. 동일 스캔을 반복 변환·다각형 계산하는 작업을 캐시했다. 센서 시각을 새로 쓰거나 타임아웃을 늘리지는 않았다.
5. 수정 후 실제 재주행에서 **계획 주기의 오래된 위치와 현재 감속 속도를 비교해 정상 이동을 순간이동으로 오인하고 Global Path를 삭제**했다. 연속 차량 상태의 센서 시각·이전/현재/설정 속도를 기준으로 바꾸고, 이전 패킷과 잘못된 미래 시각에서의 복구를 검증했다.
6. 이후 급커브 구간에서 새 안전 래치의 정확한 입력을 확보했다. 실제 속도 2.542m/s, 독립 제동 여유 3.8m, 제동 가능 속도 1.994m/s로 비상 조건을 충족했다. 측정 곡률과 이상적인 경로 곡률 차이가 결과에 영향을 주었다. 독립 안전 검사를 유지하고, 앞으로 만나게 될 제동 조건을 속도 계획에서 미리 검사하도록 보완했다.
7. 별도 재현에서는 **중앙 후보의 작은 횡방향 보정 탐색이 빠진 문제**를 확인했다. 기존 1.3m 격자에서는 실패하지만 0.25m 보정은 같은 안전 검사에서 통과했다. 이는 보완한 별도 결함이며 최초 실제 정지의 단독 원인으로 주장하지 않는다.
8. 실제 인접 차선 `LN000000/LN000002`의 중심선 간격은 3.8825m인데 기존 내부 틈 허용은 3.85m였다. 같은 경계선을 공유하는 합법적인 차선 사이가 도로 밖으로 판정됐다. 공유 ID·같은 도로·상호 차선 변경 허용·실제 좌우 방향·제한된 내부 간격을 모두 확인해 차선 중심 사이만 연결했다. 바깥 경계와 충돌 검사는 유지했다.
9. 실제 ALL RED의 바닥 오인은 전역 바닥이 설정 높이와 불일치할 때만 가까운 도로 평면으로 대체하도록 수정했다. 가까운 영역과 그보다 먼 영역에 모두 기존 최소 점 수·지지 비율이 있어야 한다. 설정 높이와 일치하는 정상 전역 평면은 유지한다. 실제 점이 2~5개뿐인 먼 수직 기둥은 충분한 높이 차이·좁은 XY 범위·지면 위 높이를 확인해 보존한다. 차량의 넓은 XY 관측을 임의로 잘라내는 높이 투영 방식은 적용하지 않았다.

## 역할과 파일 담당

실제로 하위 에이전트 4개가 실행됐다. 처음 3개 담당을 병렬로 투입했고 시각화 담당이 작성자와 별도로 통합 코드를 검토했다. 바닥 분류 수정에는 새 독립 검토 에이전트를 추가했다. 총괄을 포함한 동시 실행 한도 4개를 유지했다.

| 담당 | 수행 내용 | 수정 파일 |
|---|---|---|
| 입력·좌표계 | 실제 입력 갱신·빈 입력/중단·TF·시간 조사, 최초 래치 증거, 반복 계산 캐시, 제동 속도 예측, 바닥 분류 수정 | `vehicle_command_bridge.py`, `execution_obstacle_bridge.py`, `guard_speed_preview.py`, `detection_core.py` 및 담당 테스트 |
| 경로·충돌 | 후보별 탈락 사유, 고정 오프셋 반례, 작은 중앙 보정, 통과 후 복귀 곡선, 위치 오인 반례 | `lattice_core.py`, `maneuver_connector.py`, 관련 테스트·고정 입력 fixture |
| 시각화·재현 / 독립 검토 | 실제 마커·판정 일치 조사, 입력 저장·재생·비교 그림, 별도 테스트·반례 검토 | `tools/audit_lattice_replay.py`, `tests/test_audit_lattice_replay.py` |
| 새 독립 검토 | 경사진 상판을 바닥으로 지우는 반례 2개 발견·재현, 수정 후 차량·경사로·상판·기둥 보존 검증 | `tests/test_ground_anchor_independent.py` |
| 총괄 | 변경 통합, 복귀 상태·3회 스캔 확인, 입력 증거, 위치 감지 수정, 공유 제동 설정, 빌드·설치본·모의 ROS·MORAI 검증 | `local_route_core.py`, `lattice_route_planner.py`, `lattice_inspector.py`, `navigation.launch.py`, `vehicle.yaml`, `lattice_follow.yaml`, `lidar.yaml`, 통합 테스트·검증 도구 |

프로덕션 파일은 `src/<package>/<package>/`와 `src/morai_bringup/`에 있다. 알고리즘을 test 폴더에 구현한 것이 아니다.

## 주행·색상·안전 흐름

```text
MORAI 상태/라이다 → 스캔 시각의 좌표 변환 → 현재 안전 점유 영역
Global Path → Lattice 후보·충돌 분류 → 단일 선택 LocalPlan
            → 최신 입력 전체 차체/도로/진입/곡률 검사
            → 제동 조건을 미리 반영한 목표 속도
            → 빠른 LocalPathExecutor 재검사 → Pure Pursuit
            → 독립 실제 운동 기반 안전 제어기 → MORAI UDP
```

YELLOW는 객체와 충돌하지 않는 후보이며, 자동 주행에는 도로·차체·곡률·입력 유효성 검사도 필요하다. RED는 후보의 새 차량 점유 영역과 객체의 충돌이다. BLUE는 검증한 회피 Local Path다. 객체 0개라는 이유만으로 도로 밖·잘못된 곡률·오래된 입력을 유효 처리하지 않는다.

새 복귀 연결 곡선은 현재 위치·방향에서 회피 오프셋을 유지하다가, 기억한 장애물 끝과 자차 후미·통과 여유를 넘은 위치 이후 Global Path에 합류한다. 복귀 곡선 전체를 0.3초 이상, 서로 다른 정상 스캔 3개에서 검사한 뒤 선택한다. 선택 후 월드 좌표 곡선을 유지하며 재검사한다. 새 장애물이 막으면 폐기한다. 센서에서 객체가 잠깐 사라져도 통과 위치를 지우지 않는다.

기존 차량 폭·길이·충돌 여유·조향 한계·비상 래치 해제 정책은 축소하거나 비활성화하지 않았다. 원본 스캔의 기준 시각도 유지했다.

## 재현 및 검증 명령

```bash
cd ~/morai_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash

colcon build --packages-select morai_navigation morai_vehicle_interface morai_bringup morai_lidar_perception
ROS_DOMAIN_ID=130 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1 \
  python3 -m pytest --import-mode=importlib -q tests src/morai_lidar_perception/test \
  src/morai_vehicle_interface/test/test_vehicle_state.py

# 실제 차량 포트를 사용하지 않는 별도 ROS 도메인 + 임시 UDP 모의 차량
python3 tools/verify_lattice_follow.py
python3 tools/verify_lattice_stage1.py

# 고정된 실제 정지 장면의 후보/실행 판정 재생. 이 명령은 제어 명령을 발행하지 않는다.
python3 tools/audit_lattice_replay.py replay verification/audit_timing_before.json \
  --execution --cycles 4 --output verification/audit_execution_after

# 저장된 Global Path와 고정 객체를 사용한 ROS 없는 운동학 모의 주행
python3 tools/verify_recorded_route.py verification/audit_morai_before_original_route.json \
  --scene tests/fixtures/avoid_return_stop.json --output verification/audit_recorded_scene_after.json
```

`--cycles 4`는 같은 저장 장면에 가상 시각과 서로 다른 스캔 키를 적용한 모의 연속 입력이다. 실제 센서 4회 관측이나 실제 MORAI 주행으로 표시하지 않는다. 고정 객체 모의 주행도 기록 범위 밖의 실제 환경을 증명하지 않는다.

실행과 상태 확인:

```bash
cd ~/morai_ws
./run_lattice_follow.sh
# RViz에서 목적지를 지정한다. 명시적 follow 모드의 신규 유효 목적지는 자동 출발한다.
# 토픽 확인은 별도 터미널에서 아래 환경을 설정한 뒤 실행한다.
source /opt/ros/jazzy/setup.bash
source ~/morai_ws/install/setup.bash
export ROS_DOMAIN_ID=13 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 topic echo /planning/decision_status --field data
ros2 topic echo /planning/execution_status --field data
ros2 topic echo /safety/status --field data
./stop_map_obstacles.sh
```

이전 비상 정지가 남아 있으면 정지 상태·신선한 입력·제동 공간을 확인해야 `/safety/reset`이 허용된다. 코드가 이를 자동으로 무시하거나 반복 해제하지 않는다.

## 증거와 검증 한계

- `audit_execution_before.png`, `audit_execution_after.png`: 같은 저장 입력의 전후 비교. Global Path·객체·후보·선택 경로를 함께 표시한다.
- `audit_morai_before_result.json`: 실제 초기 재현, 입력 지연 및 고정 오프셋 도로 경계로 정지.
- `audit_morai_after_result.json`: 실제 재주행 중 위치 오인으로 Global Path 삭제, 완주 실패.
- `audit_morai_final_result.json`: 실제 급커브에서 제동 조건 래치, 완주 실패. 이는 제동 속도 예측 추가 전 기록이다.
- `audit_guard_latch_event.json`: 정확한 첫 비상 입력과 다각형·운동·정책을 저장해 재현 가능.
- `input_frame_alignment.json`: 일치 스캔 4개에서 raw→world 다각형 좌표 오차 0.0m.
- `input_latency_comparison.json`: 서로 다른 위치·부하에서 관측한 전후 지연. 원본 중앙값 204→156ms, 안전 입력 257→203ms. 통제 실험이 아니므로 캐시 하나의 효과나 모든 상황의 개선으로 단정하지 않는다.
- `execution_obstacle_cache_benchmark.json`: 같은 입력 고정 시각 반복 타이머 CPU 미세 측정 16.70→0.024ms. 전체 시스템 지연이나 주행 완주 결과와 다르다.

## 실제 MORAI 최종 주행

`audit_morai_ground_fixed_result.json`에서 **목적지 도착을 확인했다.** 마지막으로 멈췄던 위치에서 같은 사용자 목적지 `[157.6497, 1372.1931, yaw=2.9803]`를 복원해 생성한 Global Path는 189.01m였다. 실제 이동 188.45m, 관측 63.40초 후 `FINISHED`가 됐고 경로 종점 오차는 약 0.586m였다. 이는 재현 중 여러 번 재계획한 뒤의 최종 189m 경로 검증이며, 최초 249m 또는 중간 416m 경로를 한 번에 무정지 주행했다는 뜻은 아니다.

- 실제 상태 전환: `FOLLOW_LOCAL → RETURN_GLOBAL → FOLLOW_GLOBAL → FINISHED`.
- 실제 안전 래치 발생: 0회. MORAI 자체 충돌 이벤트를 별도 계측하지 않았으므로 이를 모든 상황의 무충돌 증명으로 표현하지 않는다.
- 설정 최대 속도: 30km/h. 관측 최고 속도는 약 30.46km/h로 시뮬레이터 속도 응답의 작은 오버슈트가 있었다.
- 도착 후 별도 확인: `active=false`, 상태 `FINISHED`, 속도 약 0m/s. 증거 `audit_final_stopped.json`.
- 출발·도착 부근에 짧은 제어 재검증 대기 3회(약 0.82초, 0.42초, 0.11초)가 있었다. 원인은 일시적 최신 충돌 재검사·입력 시간 조건이며 자동으로 재검증 후 계속 진행했다. **완전한 무정지·일정 속도 주행은 아직 아니다.**
- 실제 경로·속도 그림: `audit_morai_finished_trajectory.png`. 실제 MORAI 위치 기록으로 만든 그림이며 운동학 모의 결과가 아니다.

## 최종 실행 검증 결과

| 구분 | 실제 실행 결과 | 증거 |
|---|---|---|
| 빌드·설치 | 변경 패키지 4개 빌드 성공, 프로덕션 소스·설정 14개 설치본과 SHA256 일치 | `audit_build_final_ground.log`, `audit_build_ground_confirmed.log`, `audit_installed_source_match.json` |
| 전체 단위·고정 입력·ROS 노드 회귀 | **434개 통과, 65.57초**. 위에 적은 전체 pytest 명령을 최종 설치본에 실행했다. | `audit_final_all_tests.log` |
| 독립 바닥 검토 | 실제 스캔, 차량·기둥, 경사 상판 반례, 높이 변경, 비지원 바닥 fallback 등 123개 통과 | `audit_ground_confirmed_installed_tests.log` |
| 1단계 모의 ROS | YELLOW/RED/BLUE, 객체 없음·출현·소멸·전체 차단, stale/invalid/frame 거부, 예전 마커 삭제, 제어 발행 0·UDP 명령 0 | `audit_stage1_final.log` |
| 자동 추종 모의 ROS | 임시 UDP·별도 domain114에서 회피→복귀→Global 추종 통과. 계획기 0.65초 일시 정지 중 유효 경로 추종 유지 | `audit_ros_follow_guard.log`, `lattice_follow_integration.json` |
| 고정 장면 운동학 모의 | 기록된 도로·장애물에서 통과 후 복귀, 목적지 도착. 실제 차량 센서를 모사한 결과와 구분 | `audit_recorded_scene_after.json` |
| 실제 MORAI | 최종 Global Path 189.01m에 대해 실제 이동 188.45m 후 목적지 `FINISHED`, 후속 정지 확인 | `audit_morai_ground_fixed_result.json`, `audit_final_stopped.json` |

최종 수정 프로덕션 파일 전체 목록은 `audit_changed_source_files.json`에 있다. 그 목록에는 테스트 실행으로 생긴 `.pytest_cache`나 `__pycache__`를 포함하지 않는다.

## 독립 검토에서 해결한 반례

- 복귀 연결 경로를 한 번의 사라진 객체 입력만 보고 확정하는 문제 → 장애물 통과 위치 기억 + 0.3초/3개 독립 스캔 확인.
- 지연된 이전 차량 상태가 최신 상태를 되돌리는 문제, 잘못된 미래 시각이 회복을 막는 문제 → 순서·유효 시각 확인과 정상 시각 복귀 테스트.
- 공유 경계 ID가 문자열일 때 글자 집합으로 잘못 비교되는 문제, 거짓 좌우 관계·20m 떨어진 차선까지 연결하는 문제 → 자료형·상호 관계·방향·유한 간격 확인.
- 경사진 상판을 가까운 도로 평면으로 지우는 문제 → 정상 전역 바닥 우선, 독립된 먼 점 수·비율·전방 공간 범위 추가 확인. 상판이 ROI 밖으로 이어지거나 바닥 높이가 15cm 달라도 실제 장애물을 보존하는 회귀 테스트를 추가했다.

## 남은 위험과 미검증

- 초기 조사 이전에 이미 걸려 있던 래치의 최초 원인은 기존 기록이 없어 확정하지 못했다. 이후 실제 발생한 두 래치는 원본 입력으로 재현했다.
- 한 최종 목적지의 MORAI 주행과 기록된 장면·모의 시나리오를 검증했다. 모든 교차로, 고밀도 교통, 악천후, 다른 차량/센서 배치, 고속도로 고속 주행을 검증한 것은 아니다.
- 바닥은 기하 추정이다. 설정된 `ground_z`, 근거리 및 충분히 긴 원거리 지지가 필요하며, 근거가 없으면 기존 추정으로 돌아간다. 모든 긴 경사 구조물과 바닥의 의미적 구분을 보장하지 않는다.
- 독립 검토의 원거리 후보 하나는 도로 점 제거 후 같은 높이의 점 2개만 남아 기존 최소 근거 조건으로 박스가 없어졌다. 실제 물체 종류는 확인하지 못했다. 모든 먼 물체가 보존됐다고 주장하지 않는다.
- 제동 속도 예측은 제한된 지점·곡률 오차를 쓰는 근사다. 독립된 실제 운동 기반 감시기를 계속 우선하며, 연속 반대 곡선의 모든 추종 지연까지 보장하지 않는다.
- 도로 내부 틈은 제한된 MGeo 경계 ID·인접 관계를 신뢰한다. 실제 경계 좌표를 전부 측량·검증한 기능은 아니다. 잘못된 지도 자체를 임의로 주행 가능으로 만들지는 않는다.
- 입력 지연이나 실제 막힘이면 여전히 정지한다. 짧은 출발·도착 재검증 대기와 원거리 희소 입력은 추가 검증 대상이다.
