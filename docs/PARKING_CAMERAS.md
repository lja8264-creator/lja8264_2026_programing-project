# 주차 카메라 센서 프리셋

`config/parking_cameras.json`은 위치·회전·UDP 포트 목록이며 MORAI 직접 로드 형식이 아닙니다.
`config/parking_sensor.json`은 설치된 26.R1.H3의 `github_map_lidar_setup.json`을 기반으로 만든 MORAI 센서 프리셋입니다.
기반 파일의 LiDAR·GPS·IMU 설정을 유지하고 카메라를 아래 5개로 구성했습니다.

| ID | 이름 | UDP 수신 포트 |
|---|---|---|
| 1 | front_original | 9092 |
| 5 | front | 9202 |
| 6 | right | 9204 |
| 7 | left | 9206 |
| 8 | rear_mount | 9208 |

송신·수신 IP는 `127.0.0.1`, 송신 측 hostPort는 각 수신 포트에서 1을 뺀 값입니다.
640×480, FOV 90도, 약 30Hz 등 원본에 없는 카메라 속성은 기반 프리셋 값을 사용합니다.
위치는 MORAI 차량 기준 센서 장착 좌표(m), 회전은 원본 MORAI roll/pitch/yaw(degree) 값을 그대로 보존합니다.
ROS 라디안으로 변환한 값이 아닙니다. 특히 rear_mount의 yaw=0도도 그대로이므로 실제 후방 시야 여부는 로드 후 확인해야 합니다.

설치 위치:

```text
/home/a/MORAI/MoraiLauncher_Lin/MoraiLauncher_Lin_Data/SaveFile/Sensor/26.R1.H3/parking_sensor.json
```

MORAI 센서 설정의 불러오기 기능에서 `parking_sensor`를 선택해 적용합니다.
파일 설치만으로 실행 중인 차량에 자동 적용되지는 않습니다.
이 프리셋은 기반 파일의 센서를 포함하며, 현재 장면에서 별도로 수정한 센서 설정과 자동 병합하지 않습니다.

현재 ROS 카메라 수신 노드의 기본 입력은 UDP 9092 → `/camera/image_raw`입니다.
추가 포트 9202/9204/9206/9208의 영상은 수신 노드를 각각 다른 포트·토픽으로 구성해야 ROS에 표시됩니다.
ROS 기본 frame_id는 `camera_link`이며 ROS 영상 timestamp는 수신 노드의 ROS clock 기준입니다.
MORAI 로드·센서 표시와 ROS 영상 표시는 별도 확인이 필요하며, 파일 형식 검사만으로 실제 렌더링·영상 수신을 검증하지 않습니다.
차량 제어 설정이나 제어 명령을 활성화하지 않습니다.
