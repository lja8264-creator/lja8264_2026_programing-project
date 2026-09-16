# 센서 파일은 어디에 넣나요?

| 종류 | 프로젝트 내 위치 |
| --- | --- |
| MORAI 센서 수신·ROS 메시지 변환 | src/autonomous_car/interfaces/sensors/ |
| 카메라 이미지 처리 | src/autonomous_car/perception/camera/ |
| LiDAR 처리 | src/autonomous_car/perception/lidar/ |
| 객체 탐지 | src/autonomous_car/perception/detection/ |
| 센서 융합 | src/autonomous_car/perception/fusion/ |
| GPS·IMU 위치 추정 | src/autonomous_car/planning/localization/ |
| 센서 설정 | configs/sensors/ |
| 센서 인터페이스 테스트 | tests/interfaces/sensors/ |
| 인지 테스트 | tests/perception/ |
| 위치 추정 테스트 | tests/planning/localization/ |
| 작은 합성 테스트 데이터 | tests/fixtures/sensors/ |
| 원본 측정 데이터 (업로드 제외) | data/ |

현재 추가된 것은 폴더 구조와 작성 양식입니다. 실제 센서 수신·인지·위치 추정 기능은 아직 없습니다.

## 구현 전 확인할 내용

MORAI 버전, 브리지 종류, 센서별 토픽과 메시지 타입, QoS, 주기, frame_id 및 시간 기준을 기록합니다.
카메라는 해상도·인코딩·캘리브레이션, LiDAR는 필드·거리 단위, GPS는 좌표 기준,
IMU는 축 방향·자세 표현·각속도와 가속도 단위를 추가로 확인합니다.
수신 계층과 알고리즘을 분리하고 내부 단위는 m, s, rad로 맞춥니다.

## 처음 파일을 추가할 때

센서 수신 코드는 해당 interfaces 파일에 넣고 처리 알고리즘은 perception 또는 localization에 둡니다.
configs/sensors/example.toml을 복사해 실제 설정을 기록합니다. 설정 로더는 추후 구현합니다.
테스트는 작은 합성 입력으로 먼저 작성하며 실제 센서 테스트는 별도로 구분합니다.
차량 명령 없이 수신만 확인한 뒤 다음 단계로 진행합니다.
