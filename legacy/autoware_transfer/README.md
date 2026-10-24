# 기존 MORAI 지도·경로의 Autoware 이전

원본 파일은 수정하거나 삭제하지 않았습니다. `katri_v2`가 사용할 결과 폴더입니다.
`katri_v1`은 첫 변환 중 중복 끝점을 발견하여 중단된 빈 폴더이며 보존했습니다.

## 변환한 자료

- `map_selection.json`에서 현재 선택된 **R_KR_PG_KATRI/MGeo**.
- 지도에서 실제 주행 링크 342개를 Lanelet2로 변환했습니다. 차선 변경용 lazy 링크는 제외합니다.
- `last_plan.json`의 경로: 연속 중복 링크를 합친 31개 링크, XY 4,612점.
- `lanelet2_map.osm`, `map_projector_info.yaml`, `route.json`, `recorded_route.csv`, 링크 ID 대응표.
- `source_mgeo`, `original_routes`, `original_vector_map`, `original_plan.json`에 기존 자료 복사본.
- `pointcloud_candidates`: 기록 PCD 6개를 녹화 원점과 MORAI/MGeo 원점 차이로 보정한 복사본.
  빈 점군 1개도 보존합니다. 지도 일치 여부 미검증이므로 자동으로 localization에 사용하지 않습니다.

`map`은 선택된 MGeo 원본 로컬 XYZ입니다. 이 지도 원점과 제공된 MORAI 원점은
둘 다 `(302459.942, 4122635.537, 28.991)`로 상태 변환 오프셋은 0입니다.
Local 투영을 사용하므로 GNSS 기반 위치 추정용 설정은 아닙니다.
PCD 변환식은 `저장점 + 녹화 origin_xyz + MORAI 원점 - MGeo 원점`입니다.

## 실행

Runtime Manager에서 실행·종료하려면 `./openplanner_runtime/start.sh`를 열고
**Computing → MORAI ROS 2 Transfer → MORAI preview (no vehicle commands)**를 체크합니다.
체크 해제나 창 종료로 ROS 2 세션을 종료합니다. 제어 허용 실행은 같은 그룹의
**MORAI drive-enabled (manual engage)**를 선택합니다. 두 모드는 동시에 실행할 수 없습니다.
경로 설정과 주행 시작 절차는 아래와 동일합니다.
Runtime Manager는 실행을 관리하며 지도·제어기·브리지는 기존 ROS 2 구현을 사용합니다.

MORAI Ego Vehicle Status Destination은 `127.0.0.1:9094`로 유지합니다.
9094를 쓰는 기존 경로 추종/녹화 프로그램은 종료해야 합니다.

```bash
cd /home/a/morai_tools
bash autoware_transfer/start.sh
```

실제 Autoware 지도 로더·Mission Planner·Simple Pure Pursuit 제어기, MORAI 상태/제어 브리지, RViz를 실행합니다.
기본 실행은 명령 미리보기이며 MORAI 제어 패킷을 보내지 않습니다.
기존 ROS 세션과 분리된 **ROS_DOMAIN_ID=87**을 사용합니다.
흰색/노란색은 MGeo 원본 차선, 초록색은 기존 경로입니다.
추정 Lanelet 경계는 RViz의 `Estimated Lanelet boundaries`를 켜면 파란색으로 표시합니다.
Ctrl+C로 이 명령이 실행한 프로세스들을 종료합니다. 파일은 삭제하지 않습니다.

기존 경로를 Autoware에 설정하려면 차량을 경로 시작점 부근에 배치하고 방향을 맞춥니다.
시작 위치/방향은 `katri_v2/route.json`의 `start` 값입니다:
`X=140.613151, Y=1419.597899, Z=-0.555127, yaw=89.8697도` (yaw는 파일에 라디안).
3m 이내, 방향 차이 45도 이내, 최신 상태가 있어야 합니다.

```bash
bash autoware_transfer/import_route.sh
```

실제 `/mission_planner/set_lanelet_route`에 링크 순서대로 요청하고,
게시된 `/mission_planner/route`의 Lanelet 순서와 요청 UUID를 확인합니다.
기존 Autoware 경로가 있으면 덮어쓰거나 해제하지 않고 종료합니다.
지도 미리보기 세션을 Ctrl+C로 종료 후 재시작하면 새 planner 세션이 됩니다.

## 기록 경로를 Autoware 제어기로 추종

미리보기 실행을 Ctrl+C 또는 `bash autoware_transfer/close.sh`로 종료하고 다음과 같이 다시 실행합니다:

```bash
bash autoware_transfer/start.sh --drive-enabled
```

이 플래그만으로 움직이지 않습니다. 차량을 원래 경로 시작점에 배치하고
MORAI `Ego Ctrl Cmd`를 `MoraiCmdController`, Host `127.0.0.1:9093`,
외부 제어 모드로 설정합니다. 시작 위치와 방향을 확인한 뒤 별도 터미널에서:

```bash
bash autoware_transfer/import_route.sh
bash autoware_transfer/drive_start.sh
# 정지
bash autoware_transfer/stop.sh
```

`drive_start.sh` 응답의 success가 true일 때만 주행합니다. 실제 Autoware
`autoware_simple_pure_pursuit`가 조향각(rad)·속도(m/s)를 계산하고, 브리지가
기존 MORAI 속도 제어 UDP 형식으로 변환합니다. 최대 3km/h이며 속도 상승은
초당 1m/s로 제한합니다. 원본 XY를 유지한 진행도 주변 50m trajectory를
매번 제공하여 교차로에서 뒤쪽 경로로 건너뛰지 않도록 구성했습니다.
상태/명령이 0.3초 이상 끊기거나 지도 변경·경로 이탈·위치 점프·종점에서는
주행을 중단하고 제동을 요청합니다. 재출발은 수동 시작이 필요합니다.
프로세스 강제 종료나 통신 단절 시 제동 전달은 보장되지 않습니다.

차량 파라미터는 기존 설정인 축거 2.7m, 최대 조향각 36.25도, MORAI 조향 부호 -1입니다.
실제 차량 모델과 맞는지 확인해야 하며 실제 주행 검증 전입니다. 장애물/신호등 판단은 없습니다.

## 확인된 검증과 남은 작업

- 실제 Autoware 지도 로더에서 지도 읽기 및 `/map/vector_map` 게시 성공.
- 실제 Lanelet2 vehicle routing graph에서 기존 경로의 30개 연결 구간 모두 확인.
- 격리된 테스트 시작 위치로 실제 Mission Planner에 31개 Lanelet을 설정하고
  게시 순서가 원본과 일치함을 확인했습니다 (`mission_planner_test.json`).
- MORAI 실제 상태 5초 동안 254개 수신, 현재 위치 변환 확인 (`live_status_test.json`).
- 원본 SHA256 및 기존 경로 XY 보존 검증 (`integrity_check.json`).
- 공식 Autoware 제어기의 직진/조향 보정/종점 제동/기존 경로 출력 확인 (`official_controller_test.json`).
- MORAI 대신 별도 테스트 UDP 수신기를 사용하여 시작 게이트 및 상태 끊김/맵 변경/위치 점프 제동 확인 (`bridge_safety_test.json`).
- MORAI 패킷 단위/조향 부호/구버전·신버전 레이아웃, 경로 교차점 진행도 및 이탈 검사 4개 테스트 통과.

**기존 맵·경로 이전, 실제 Autoware 제어기, MORAI 명령 연결 구현을 완료했습니다. 실제 차량 주행 검증과 완전한 자율주행 스택 구축은 남아 있습니다.**
Lanelet 경계는 전 구간에서 중심선/MGeo 폭을 이용한 추정입니다. 원본 차선 표시는 따로
보존했으며 실제 경계 대응, 교차로 겹침/차로 폭 검증, 신호등/정지선/횡단보도 규칙 변환은
아직 필요합니다. 전체 MORAI 맵 버전 일치도 미검증입니다.
Autoware behavior/motion planner는 포함되어 있지 않습니다. 현재는 기존에 계획한
경로를 외부 trajectory로 제공하고 공식 Simple Pure Pursuit 제어기로 추종합니다.
Mission Planner의 Lanelet 경로 자체는 제어 trajectory가 아니므로 원본 경로 순서와
일치하는 경로가 설정되어야 시작을 허용합니다.
기본 실행은 차량 제어 패킷이나 engage 명령을 보내지 않습니다.

현재 실제 차량 위치는 저장 경로에서 약 40m 떨어져 있습니다.
실제 상태로 원래 경로를 설정/주행한 검증은 완료하지 않았습니다.

## 재현 가능한 검사

```bash
source autoware_transfer/env.sh
./autoware_transfer/check_graph autoware_transfer/katri_v2/lanelet2_map.osm autoware_transfer/katri_v2/route_ids.txt
```

새 변환은 기존 폴더를 덮어쓰지 않습니다:

```bash
python3 autoware_transfer/export.py --output autoware_transfer/katri_v3
```

`start.sh`의 기본 결과 폴더는 katri_v2입니다. 새 변환 폴더를 실행하려면 launch/bridge/preview의
지도 경로와 원본 복사본도 새 폴더에 맞춰야 합니다.

공식 형식 근거:
- https://github.com/autowarefoundation/autoware_core/blob/main/map/autoware_map_projection_loader/README.md
- https://github.com/autowarefoundation/autoware_lanelet2_extension/blob/main/autoware_lanelet2_extension/docs/lanelet2_format_extension.md

제어 패키지는 공식 Jazzy APT 패키지 2개를 `control_runtime/root`에 추가했습니다.
`control_runtime/packages.lock.json`에 버전·다운로드 URL·SHA256을 기록했으며 시스템 설치는 변경하지 않았습니다.
공식 제어기 근거: https://github.com/autowarefoundation/autoware_core/tree/1.9.0/control/autoware_simple_pure_pursuit
