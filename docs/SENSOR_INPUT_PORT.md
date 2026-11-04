# 인지·센서 수신 부분 이식 (2026-11-05)

원본: `https://github.com/lja8264-creator/lja8264_2026_programing-project`, 브랜치 `latency-input-only`, 커밋 `f0b7a63`.

이식 안내는 해당 커밋의 본문이다. 완전한 75패킷 MORAI VLP16 single-return 프레임, Linux 64-bit 커널 수신 시각, `use_sim_time=false`, 단일 UDP 수신기, 수신 PC의 포트와 보정값 보존을 요구한다. main의 추가 주행·제동·CPU affinity·카메라 프리셋 변경은 가져오지 않았다. 기존 로컬 작업은 `/home/a/project-backups/before-sensor-input-20261104T155724Z/`에 백업했다.

## 반영 범위

- `morai_common/udp_timing.py`: 실제 커널 수신 시각·드롭 메타데이터 해석.
- `morai_lidar_perception/morai_burst.py`, `morai_burst_receiver.py`: 순서·반환 형식을 검사해 완전한 75패킷 프레임만 기존 `/velodyne_packets` 디코더로 전달. 실제 원본 패킷과 시각을 유지한다.
- `lidar_obstacle_detector.py`: 중복 처리 wakeup 예산 소모 방지 및 자세가 준비된 스캔 선택 큐.
- `vehicle_state_publisher.py`: 대기 중 자세 이력 보존, 커널 수신 시각, 실제 패킷의 5ms 수신 폴링 설정.
- 위 코드의 패키지 등록·의존성·라이다 launch·전용 회귀 검사.

현재 MORAI 수신 형식은 기존 `/velodyne_packets` 구독으로 확인했다. 기존 드라이버가 76패킷씩 나눴지만 그 스트림 안에서 정상 75패킷 프레임 6개를 조립했고 invalid는 0이었다.

## 이 컴퓨터 연결

통합 `map_obstacles.launch.py`는 `morai_bursts:=true`를 라이다 launch에 전달하며, `run_lidar.sh`도 같은 모드를 사용한다. MORAI 수신기와 기존 `velodyne_driver_node`를 동시에 시작하지 않는다. 디코더와 기존 인지 파이프라인은 유지한다. 구형 드라이버로 되돌릴 때는 `morai_bursts:=false`를 명시한다.

- LiDAR UDP: 2368, source device IP 127.0.0.1.
- 차량 상태 UDP: 9094.
- ROS 도메인: 이 컴퓨터의 23 유지.
- `base_link → velodyne`: X=1.07, Y=-0.01, Z=1.38m 및 회전 0 유지.
- 카메라 포트·보정·모델, 차량 제어 브리지, 주행·Lattice 알고리즘은 유지.

입력이 없거나 프레임이 불완전하면 주행 가능한 빈 장애물 관측으로 바꾸지 않는다. 수신 시각은 Linux host receipt 기준이며 센서 촬영 시각을 복원했다는 뜻은 아니다.

HEAD 전체를 main으로 교체하지 않고 input-only 변경만 적용했다. 설치된 수정과 원본의 관계는 이 문서와 로컬 diff를 기준으로 확인한다.

검증 결과: 입력 전용 신규 검사 38개 통과, 전체 회귀 1,912개 통과/58개 건너뜀. 별도 도메인 118·임시 UDP의 새 수신기 → 기존 native 디코더 통합도 통과했다. 실제 적용 후 완전 프레임 167개, 드롭/메타데이터 오류/불완전 프레임 0, 6초 관측 점군 21개를 확인했다. 이는 관측 시점 결과이며 이전과 일치한 주행 장면의 지연 개선율을 측정한 것은 아니다.

실행 그래프는 원래 비상 정지 이벤트를 log/sensor-input-port/preserved-latch.json으로 복원한 상태다. 수신기 교체 때문에 비상 정지를 해제하거나 자동 출발 서비스를 호출하지 않았다. 원래 경로도 같은 폴더에 보존했다.

후속 확인: 경로 표시 복원 직전 실행 세션이 다른 PID로 재시작됐고 잠금이 false로 관측되어 자동 경로 복원을 중단했다. 기존 정지 해제 서비스는 호출하지 않았다. 새 세션에서도 UDP 2368의 morai_burst_receiver와 UDP 9094의 상태 수신기는 각각 하나만 실행 중이었다.
