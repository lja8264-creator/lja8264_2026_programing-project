# LiDAR 검출·추적·지도 표시

ROS 2 Jazzy 패키지입니다. 지면 제거, 군집화, 관측 형상 피팅, 지도 좌표계 추적과
회전 예측을 수행합니다. 차량 제어·충돌 회피는 구현되어 있지 않습니다.

- 현재 알고리즘·설정·한계: [docs/LIDAR.md](../../docs/LIDAR.md)
- 빌드·실행: [docs/SETUP.md](../../docs/SETUP.md)
- 토픽: [docs/TOPICS.md](../../docs/TOPICS.md)
- 검증: [docs/VALIDATION.md](../../docs/VALIDATION.md)
- 설정: [config/lidar.yaml](config/lidar.yaml)

차량 등 수직 두께가 관측된 장애물은 박스, 벽은 관측 윤곽선, 낮은 표면과
수직 폭 0.35m 미만 관측은 실제 지지점으로 표시합니다. 낮은 표면을 사각형으로
채우지 않지만, 점군만으로 인도·노면·작은 물체를 의미적으로 구별하지는 못합니다.

활성 개발 폴더에서 누적된 과거 메모는 docs/history/lidar_workspace_notes_20261025.md에
보존했습니다. 과거 수치·중간 설정은 현재 설정과 다를 수 있습니다.
