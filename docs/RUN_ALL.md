# 전체 프로젝트 화면 실행

MORAI를 먼저 켜고 아래 명령을 실행합니다.

```bash
cd ~/morai_ws
./run_all.sh
```

지도·경로·라이다 RViz, 5개 카메라 통합 화면, 6종 신호등 검출 화면, 차선 및 BEV 화면을 시작합니다. 기존 지도/라이다·카메라 세션은 재사용합니다. 전방 UDP 9212는 카메라 수신기 하나만 사용하고 신호등과 차선 노드는 ROS 영상을 공유합니다. ROS 도메인은 23입니다. 앱 메뉴의 `MORAI Project All`로도 실행할 수 있습니다.

자동 추종 실행에서는 새 경유점 경로가 준비되면 별도 출발 명령 없이 추종합니다. 신호등·장애물·센서·조향 정렬 검사는 계속 적용하며, 수동 정지는 /mgeo/stop을 사용합니다. 신호등 검출 화면과 주행 FSM의 신호 소스는 별개이며, 기존 자동 추종 기본값은 simulator_udp입니다.

```bash
./run_all.sh status
./stop_all.sh
```

종료 명령은 전체 실행기가 시작한 프로세스만 종료합니다. 별도로 먼저 실행한 지도/라이다는 `./stop_map_obstacles.sh`로 종료합니다. MORAI 자체는 유지됩니다. 로그와 PID 식별 정보는 `log/all/`에 있습니다. 프로세스 실행과 실제 영상/센서 수신은 별도로 확인해야 합니다.

신호등 모델은 이 컴퓨터의 `~/morai_camera/runs/traffic_light_final_6class/weights/best.pt`에서 복원했으며 6종 클래스 순서를 확인했습니다. 다른 컴퓨터에서 Git에 올린 최신 학습 가중치와 같다는 의미는 아닙니다. 모델은 Git에 올리지 않습니다. Python 3.12의 `.venv-traffic` 환경을 사용합니다.

카메라 화면이 WAITING이면 MORAI Sensor Settings에서 실제 센서 구성을 확인합니다. `parking_sensor` 저장 설정은 MORAI 설치의 SaveFile/Sensor/26.R1.H3 안에 있습니다. 송신 목적지는 127.0.0.1, 전방 9212(송신 Host Port 9211) 및 보조 카메라 9202/9204/9206/9208입니다. 저장 파일 변경만으로 실행 중인 센서 설정이 바뀌지는 않습니다.

전방 포트를 분리한 이유: 이 세션에서 기존 UDP 9092로 `#CollisionData$` 충돌 패킷이 수신되어 카메라 영상이 없었습니다. 카메라 ID 1을 Host 9211 → Destination 9212로 분리했습니다. 저장 파일 3개의 변경 전 사본은 `log/all/sensor-backup/`에 보존했습니다. 실행 중인 MORAI에는 Sensor Settings에서 같은 값을 적용하고 Connect해야 합니다.
