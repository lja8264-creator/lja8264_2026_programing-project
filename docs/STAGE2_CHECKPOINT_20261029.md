# 2026-10-29 Lattice 2단계 저장점

현재 코드를 보존한 실험 버전입니다. 최신 전체 경로의 복귀 정지는 미해결입니다.

## 확인한 원인과 수정

- `local_route_core.py`: 막힌 Global 앞에서 끝나는 짧은 중앙 잔여 경로를 LOCAL/BLUE로 유지해 실제 측면 탐색을 건너뛰던 문제를 수정했습니다. 실제 Global 차단 시 새 회피에서 0m 목표를 제외하고, 안전한 측면 경로를 먼저 선택합니다. 모든 후보 충돌 시 정지는 유지합니다.
- 같은 파일: 오래된 후보 끝을 현재 위치의 긴 경로 끝으로 기록하던 문제를 수정했습니다. 새 제안만 현재 위치에서 같은 Frenet 생성기로 다시 연결하며 기존 추종 곡선은 지도 좌표에 유지합니다. 목적지 좌표를 옆으로 옮기지 않습니다.
- `lattice_route_planner.py`: 실제 Global 안전성을 측면 RED 개수와 분리했습니다. 계산 중 들어온 최신 입력으로 실행 경로를 선택·재검증하고 원본 시각·분류 근거를 구분합니다. 기존 곡률 속도 정책을 실제 추종 경로에 적용합니다. 직선 목표는 30km/h입니다.
- `guard_speed_preview.py`: 기존 모든 표본을 보존한 근거리 추가 표본과 실제 차량 방향에서 시작하는 제한된 Pure Pursuit rollout을 추가했습니다. 속도 상한을 낮추기만 하며 실제 guardian을 해제하지 않습니다.
- `local_path_executor.py`: 최신 입력 보관함과 한 번의 전체 재검사로 계산 중 입력 만료를 처리합니다. 새 제안의 정확한 ENTRY 실패만 기존 안전 경로 재검사로 연결합니다. 충돌·지도·입력 단절·정지 권한은 유지합니다.
- `global_curve_seed.py`: 재시작용 기하 좌표만 비동기로 저장합니다. 지도·목적지·진행 방향·경로 문맥 및 최신 장애물·차체·도로 전체 검사 없이 채택하지 않습니다. 센서 시각이나 주행 허가는 저장하지 않습니다.
- `path_tracker.py`, `vehicle_command_bridge.py`: 제어 활성 상태, 실제 전송 명령 및 최초 비상정지 근거를 진단에 추가했습니다.

이번 요청 시작 이후 보호한 1단계 파일 28개는 해시가 같습니다. 이전 Git 저장점 이후의 다른 로컬 변경도 함께 보존했으므로 Git diff의 모든 변경이 이번 요청에서 발생한 것은 아닙니다.

## 실제 검증 결과

- 빌드: `morai_navigation`, `morai_vehicle_interface`, `morai_bringup` 통과.
- 원래 작업 폴더 전체 pytest: **971 passed, 0 failed, 85.13초**. 실제 주행 성공과 다른 검사입니다.
- 이전 짧은 실제 시험: 약 163m/48.47초, Global → LOCAL 회피 → RETURN → Global → 목적지 도착, 비상 래치 없음. 짧은 정차는 있었습니다.
- 최신 전체 실제 시험: 출발점 약 (13.55,1100.09), 약 385m/78.12초 후 (142.46,1451.87)에서 `PERSISTENT_STOP`. 제어 상태 `PREVIEW: ALIGN_STEERING, target=0.00km/h`, 안전 상태 `CLEAR`, 계획 이유 `Keep validated return curve until aligned`. **전체 복귀 정지는 해결되지 않았습니다.**
- 속도 준비만으로 복귀가 해결된다는 재생 증거가 없어 임의 속도·진입 임계값 변경은 적용하지 않았습니다.

![같은 입력의 중앙 경로 선택 수정](../verification/stage2_blocked_global_comparison.png)

위 그림은 같은 저장 입력의 오프라인 비교입니다. 실제 주행 궤적은 아래에 구분했습니다.

![이전 짧은 실제 도착 시험](../verification/stage2_rollout_morai.png)
![최신 전체 시험: 복귀 정지](../verification/stage2_current_window_morai.png)

## 실행과 진단

```bash
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
./run_lattice_stage1.sh  # 기본 수동 검사
# 별도 MORAI 시뮬레이션 자동 추종
./run_lattice_follow.sh
# 정지
./stop_map_obstacles.sh
```

MORAI는 실행 상태, 키보드 조작은 중단하고 RViz의 2D Goal Pose로 목적지를 지정합니다. 상태는 `/planning/selection_status`, `/planning/decision_status`, `/planning/execution_status`, `/navigation/controller_status`, `/safety/status`에서 확인합니다. 활성 경로는 `/planning/local_path`입니다. 단위는 m·rad·m/s, 지도 프레임은 `mgeo_local`, 원본 scan 시각을 보존합니다.

경로 흐름은 Global route → 단일 Global/LOCAL/RETURN 선택 → 빠른 executor → Pure Pursuit → 독립 안전 브리지 → MORAI velocity UDP입니다. 자체 PID 노드는 없고 신호등·보행자·정지선 상위 FSM은 아직 연결되지 않았습니다.

## 협업과 재현 범위

총괄이 현재 입력·실행 파일 확인, 통합, 실제 MORAI 주행 및 저장을 담당했습니다. planning 담당은 경로 선택·진입 실패·최신 입력 검사를, control 담당은 제동 예측·Pure Pursuit 재생을, 독립 검토 담당은 반례·목적지·타임스탬프·기존 검사 보존을 검토했습니다. 같은 파일을 동시에 편집하지 않았습니다.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ROS_DOMAIN_ID=188 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST OPENBLAS_NUM_THREADS=1 python3 -m pytest -q
```

큰 원시 기록·로그·개인 런타임 캐시는 Git에 포함하지 않습니다. 원래 `/home/a/morai_ws/verification`에 남겨뒀습니다. 로컬 기록 기반 선택형 재생 테스트는 해당 입력이 없으면 skip하므로 fresh clone에서 971개 모두 재현된다고 주장하지 않습니다. 빌드·설치 산출물·인증 정보는 제외했습니다. 최신 전체 주행의 정지 입력과 다음 진단 자료는 작업 폴더에 보존되어 있습니다.
