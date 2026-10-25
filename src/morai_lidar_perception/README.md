# LiDAR 검출·추적·지도 표시

ROS 2 Jazzy 패키지입니다. 지면 제거, 군집화, 관측 형상 피팅, 지도 좌표계 추적과
회전 예측과 공통 추적 점유 메시지를 제공합니다. lattice 경로 선택은 `morai_navigation`,
최종 제동 검사는 차량 인터페이스가 담당합니다. [lattice 구조](../../docs/LATTICE_PLANNING.md)를 참고하세요.

- 현재 알고리즘·설정·한계: [docs/LIDAR.md](../../docs/LIDAR.md)
- 빌드·실행: [docs/SETUP.md](../../docs/SETUP.md)
- 토픽: [docs/TOPICS.md](../../docs/TOPICS.md)
- 검증: [docs/VALIDATION.md](../../docs/VALIDATION.md)
- 설정: [config/lidar.yaml](config/lidar.yaml)

차량 등 장애물은 박스, 건물 후보는 지도 좌표에서 안정화한 관측 벽면,
낮은 표면은 실제 지지점으로 표시합니다. 높은 위치의 얇은 관측은 `partial`
박스로 유지합니다. 전방 처리 범위는 50m이나 검출 보장 거리는 아닙니다.
경로에 따른 건물 숨김은 기본 해제했습니다.

현재 구현·한계는 docs/LIDAR.md, 딥러닝·라벨링·고속도로 검토 계획은
[docs/PERCEPTION_PLAN.md](../../docs/PERCEPTION_PLAN.md)를 참고하세요.
딥러닝 검출·학습은 구현하지 않았습니다. lattice와 제동 검사의 실제 MORAI 주행 성능은 별도 검증이 필요합니다.
