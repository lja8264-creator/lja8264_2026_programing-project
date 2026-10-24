# 경로점 연결/편집기

```bash
cd /home/a/morai_tools
python3 vector_map/editor.py
```

- Tab: 편집할 구간 전환
- 왼쪽 클릭: 현재 구간에서 점 선택
- 오른쪽 클릭: 선택한 점을 클릭 위치로 이동
- U: 편집 취소
- C: 연결할 출발 구간 선택 → Tab으로 도착 구간 선택 → C로 연결
- X: 현재 구간에서 나가는 연결 해제
- S: network.json 저장 및 network_route.csv 출력
- 창 위 도구 모음으로 확대/이동. 점 편집 시 확대/이동 버튼을 해제합니다.
- 종료 전 S를 누르세요. 종료 시 자동 저장하지 않습니다.

원본 녹화 CSV는 수정하지 않습니다. network.json은 자체 중간 도로망 형식이며
OpenPlanner KML/AISAN 또는 Lanelet2가 아닙니다. network_route.csv는 기존
practice1 follow로 미리 볼 수 있는 단일 연결 경로입니다. 분기나 순환이 있으면
CSV 내보내기를 거절합니다. 내보내기 실패 시 기존 CSV는 이전 버전이므로 사용하지 마세요.
지도 좌표는 MORAI XY를 그대로 사용합니다. 고도/차선 경계/교통규칙 데이터는 없습니다.

초기 구간: new_lane_01 (우회전) → new_lane_02 (좌회전).
연결은 사용자 지정 순서이며 2m 이하 연결 거리 및 동일 map_id를 확인합니다.
실제 도로에서 주행 가능한 연결인지는 사람이 확인해야 합니다.

## Legacy Vector Map CSV 변환

현재 저장된 network.json을 검증해 단일 경로의 point.csv, node.csv, dtlane.csv,
lane.csv를 생성합니다. 기존 출력 폴더는 덮어쓰지 않습니다.

```bash
python3 vector_map/export_vector_map.py --output vector_map/openplanner_csv_v2
```

첫 변환 결과는 openplanner_csv_v1/에 있습니다. 편집 후 재변환하면 새 폴더명을 사용하세요.
이것은 ROS 1 Autoware 계열의 legacy Vector Map 형식 후보입니다. 현재 PC는 ROS 2
Jazzy이며 OpenPlanner 설치가 없어 실제 로더 검증은 하지 않았습니다. ROS 2
Autoware Mission Planner의 Lanelet2 입력으로 바로 사용할 수 없습니다.
높이는 미측정으로 0, 차로 폭은 사용자 추정 3.33m, 속도는3km/h를 임시 기입했습니다.
차선 경계/신호등/정지선/교차로 의미 정보는 없으며 곡률도 미산출입니다.
실차/시뮬레이터 자동 제어용 검증이 완료된 지도가 아닙니다.

필드 기준:
https://github.com/Autoware-AI/messages/tree/master/vector_map_msgs/msg
좌표 순서 기준 (Ly=x, Bx=y):
https://github.com/Autoware-AI/common/blob/master/vector_map/lib/vector_map/vector_map.cpp
