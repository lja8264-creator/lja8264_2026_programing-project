# 기존 프로젝트·실행 환경 조사 (2026-11-07, Asia/Seoul)

소스·설정, 현재 프로세스의 ROS 환경, 읽기 전용 ROS 구독, 공식 문서를 구분해 조사했다.
실행 중인 주행 노드를 중지·재시작하거나 차량 명령을 보내지 않았다.

## ROS와 패키지

- `/opt/ros/jazzy`, Python 3.12, `ament_python`/`ament_cmake` 기반 ROS 2 워크스페이스다.
- `src`: morai_bringup, morai_common, morai_vehicle_interface, vehicle_state_interface_msgs,
  morai_navigation, morai_camera, morai_lidar_perception, morai_traffic_light.
- 실제 프로세스: map_obstacles.launch 및 vehicle_state_publisher/command_bridge/path_tracker 등.
- 프로세스 환경은 ROS_DOMAIN_ID=13, ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST,
  FASTRTPS_DEFAULT_PROFILES_FILE=/home/a/morai_ws/config/fastdds_local.xml 이었다.
- 사용자가 확인한 터미널은 ROS_DOMAIN_ID=0이고 /parameter_events, /rosout만 보였다.
  위 세 환경을 맞추니 상태·계획·제어 토픽을 모두 발견했다.
- root에 Git 메타데이터는 없었다. 변경 전 기존 구현은 유지하며 새 코드는 `rear_parking`에 분리했다.

## 상태·제어 인터페이스

| 인터페이스 | 코드/실제 확인 |
|---|---|
| UDP state | 기존 수신기 9094, 181/245 byte 지원; 실제 telemetry는 245 byte |
| `/vehicle/state` | vehicle_state_interface_msgs/msg/CmdAndPoseVel; m, quaternion, signed speed m/s, status/map ID |
| `/localization/kinematic_state` | nav_msgs/msg/Odometry, kernel receipt stamp |
| `/localization/source_kinematic_state` | 원본 MORAI timestamp가 유효한 경우에만 source stamp로 게시 |
| `/vehicle/parking_telemetry` | std_msgs/msg/String JSON; gear, 치수, frame, map, stamp |
| `/vehicle/control_cmd` | VehicleControl: target_speed_mps, steering_tire_angle(rad, 좌측 양수), stop/active |
| road command bridge | 9093 UDP, 기본 drive gear 고정 및 속도 음수 clamp; 후진 학습 연결에 직접 사용 불가 |
| 기존 parking transport | `parking_transport.parking_packet`: wire R=2/D=4, 후진 signed km/h, 조향 정규화 |
| 기존 parking mission | 0.05초 timer, /parking/slots·state·telemetry·LiDAR 구독; 별도 임무 제어 |

`control_packet`/`parking_packet`의 조향 변환은 `-angle_rad/radians(36.25)`다.
이는 코드가 정의한 변환이며 실제 바퀴 응답의 비선형성·부호·최대각·지연이 검증됐다는 뜻은 아니다.
[26.R1 UDP 문서](https://help-morai-sim.scrollhelp.site/ko/morai-sim-drive/26.R1/udp-1)는
59바이트 제어 패킷, km/h 속도, 정규화 조향 입력, 245바이트 상태와
offset 137/141의 현재 전/후륜 조향각(deg)을 명시한다.
문서의 data_length 표기와 실제 길이 표현이 일부 다르므로 로컬 파서의 기존 검증 규칙을 유지했다.

새 source parser는 이 두 조향 필드를 원시 부호 그대로 telemetry에 추가한다.
synthetic packet 테스트를 통과했지만 재빌드·기존 노드 재시작을 하지 않았으므로
**확장 필드의 live 게시 및 조향 동특성은 미검증**이다.
기존 181바이트 패킷에 이 26.R1 확장을 추정 적용하지 않는다.

## 실제 수신 치수

`reports/live_interfaces.json`: 8초 동안 vehicle/state 230개,
parking_telemetry 177개, source pose 177개 수신. 이 시간에 /parking/slots는 수신하지 못했다.

| 값 | telemetry (반올림) |
|---|---:|
| 길이 | 4.47m |
| 폭 | 1.82m |
| 높이 | 1.45m |
| 축간거리 | 2.70m |
| 앞 오버행 | 0.88m |
| 뒤 오버행 | 0.89m |
| 당시 기어 | D (wire 4) |
| map_id / frame | 1 / mgeo_local |

`config/auto_parking.json`의 wheelbase=2.7/front=3.58/rear=.89/width=1.82와 일치한다.
반면 `morai_bringup/config/vehicle.yaml`의 front=3.5/rear=1.2/width=2.1은
별도 계획/안전 envelope이므로 실물 치수로 혼합하지 않았다.
[기존 공식 차량 좌표 문서](https://morai-sim--drive-user-manual--en-22-r2.scrollhelp.site/msdume2/vehicle-coordinate-system)는
원점을 뒤 차축 중점으로 정의한다. 이 문서는 22.R2이므로 현재 26.R1 차량의 장착·offset은
실측 회전 기록으로 추가 확인해야 한다. 새 2D 환경의 기준점은 명시적으로 뒤 차축 중심이다.

## 카메라·인식·TF·시간

기존 `parking_core.load_cameras`는 저장 pinhole calibration으로 K와 optical→vehicle 변환을 만든다.
distortion 또는 지원하지 않는 camera type은 거부한다. `parking_pose_fusion.PoseTimeline`은
동일 source time의 자세를 보간하고 bracket 밖으로 extrapolation하지 않는다.
GroundAnchor는 configured ground height와 자세를 사용한다. 현장 측정 지면 fit과 다르다.

현재 디스크 센서 파일은 `config/auto_parking.json.sensor_file`이 가리키는
SensorInfo_2016_Hyundai_Ioniq.json이다. `reports/asset_audit.json`에 hash·K·장착을 기록했다.
모든 해당 RGB 카메라의 저장 K는 fx=fy=320, cx=320, cy=240, 640×480, distortion=[0,0,0]이다.
ID 1의 period는 .05s, 5/6/7/8은 .1s다. 디스크 preset을 simulator가 실제로 로드했는지는 미검증이다.

현재 디스크의 우측 카메라 ID6은 (1.094,-.804,.939)m, roll/pitch/yaw=(357.865,27.109,265.323)deg,
좌측 ID7은 (1.092,.753,.857)m, (0,25.929,88.438)deg다.
`config/parking_cameras.json`과 과거 기록에는 다른 좌/우 장착이 있으므로 혼용하면 안 된다.
현재 센서 hash는 `578d18dd3fd24ba1b4602b5033caac60dcbb0cda315572cab06024950d59f9c4`,
기존 pose-fusion 최종 보고서의 hash는 `e7426cf837032a7375d2cf02ba5efb3e067fb5f47d25e92c59928d14a46dfd9f`다.
이 hash 차이만으로 현재 simulator의 실제 장착 변경 여부를 확정하지 않는다.

기존 출력 `/parking/slots`는 String JSON이다. world_corners/world_frame/input_stamp_sec,
extent_complete, observed_edges, open_ends_verified, occupancy, viewpoint span,
geometry residual 등을 제공한다. 기존 `WorldSlotTracker`의 MARKING_CONFIRMED에는
complete_hits/confidence 조건이 쓰이고 절대 공분산은 없다. 이번 작업에서는 이를
행동 정책의 유효 목표로 바로 승격시키지 않고 별도 SlotMemory 검증을 추가했다.

기존 `verification/parking_pose_fusion/final_verification.json`의 주행 재생 jitter는
약 .003~.031m 수준이지만 이는 **추정 안정성**이며 측량 기준 절대 오차가 아니다.
기존 latest snapshot도 `geometry_calibration_validated=false`, `ready_for_planning=false`다.
따라서 새 noisy 설정의 표준편차를 그 기록에서 측정한 절대 오차라고 표시하지 않았다.

`vehicle.yaml`은 frame=mgeo_local, child=base_link, offset/yaw_offset=0,
publish_tf=false다. 런타임에는 /tf와 /tf_static가 있으며 타 노드의 게시일 수 있다.
`reports/tf_sample.yaml`은 /tf의 1회 실제 샘플로서 전체 TF 트리를 보증하지 않는다.
카메라 장착은 기존 코드가 계산하므로 카메라 TF가 모두 게시된다고 가정하지 않는다.
receipt stamp와 source stamp, ROS clock을 혼용하지 않는다. Sync mode의 상대 timestamp는
현재 epoch 기반 source 정합이 지원한다고 가정할 수 없다.

## 주차장과 장애물

KATRI `parking_space_set.json`에는 38개 polygon이 있다.
전체 XYZ 범위는 대략 (-15.20,1016.46,-.963)~(47.14,1128.39,.351)m다.
첫 polygon의 변 길이는 약 3.304/4.971/3.340/4.986m로 완벽한 직사각형이 아니다.
이 첫 polygon은 지도 영역 외곽으로, 위 변 길이를 개별 주차칸 폭·깊이로 확정하면 안 된다.
MGeo 데이터에는 여러 칸을 포함한 영역과 개별 칸이 혼재한다.
이 좌표는 지도 데이터이며 현재 검출 위치의 정답으로 사용하지 않았다.
별도 topdown/observed paint 설정과 LiDAR/맵 장애물 표현도 있다.
이들의 현재 정합과 주차칸 주변 정적 장애물의 완전한 배치는 확인하지 못했다.
초기 2D 환경의 5.5×2.8m 칸과 벽/기둥/주변 차량은 별도 **예시 배치**였고
현재 `configs/example.yaml`에 보존했다. 이후 사용자 요청으로 다시 읽은 차량 위치
(19.829,1052.571)m 주변의 지도 정합 개별 칸을 기본 배치로 반영했다.
주변 MGeo 영역은 단일 칸 크기로 확정할 수 없어, 기존 `topdown_parking_lines.json`의
개별 `angled_01/03/05` 주차선 polygon을 사용했다. 이는 지도 정합 사용자 trace이며
현재 simulator 영상/차선과의 절대 정합을 새로 검증한 결과는 아니다.
선택 기준과 수치·원본 hash는 `reports/parking_layout_import.json`에 기록했다.

## 초기화·충돌·시나리오

MORAI 공식 문서에는 Collision Data 및 Ghost 제어가 있다. 그러나 이 워크스페이스에서
이들을 주차 학습용 reset/collision adapter로 쓰는 현재 포트·확인 응답은 확인하지 못했다.
기존 `/parking/reset`은 미션 상태 reset이고 시뮬레이터 물리 상태 reset이 아니다.
현재의 충돌 예방 envelope은 simulator contact event와 별개다.
시나리오 변경·배치 초기화 API와 완료 확인도 로컬 연결 미확인이다.
이 기능들을 추측해 가짜 토픽이나 명령을 만들지 않았다.

## 컴퓨터와 Python

Intel i9-11900H, 8코어/16논리 CPU, 약 31GiB RAM, RTX 3070 Laptop 계열 8GiB가 보인다.
GPU는 MORAI simulator가 사용 중이다. 시스템 Python은 3.12.3, 기존 `.venv-traffic`에는
torch 2.7.1+cu128이 있으나 새 실험은 별도 `.venv-parking`의 torch 2.7.1+cpu, 1 thread로 실행했다.
설치된 Gymnasium 1.2.2/SB3 2.7.1/Pygame 2.6.1과 나머지 버전은 lock 증거 파일을 참고한다.
[Gymnasium API](https://gymnasium.farama.org/v1.3.0/api/env/)의 reset/terminated/truncated 계약과
[SB3 VecNormalize](https://stable-baselines3.readthedocs.io/en/v2.7.1/guide/vec_envs.html)의
통계 저장·복원 및 평가 모드 원칙에 맞춰 구현했다.

## 연결 전 남은 필수 검증

1. source의 조향 telemetry 확장 배포 후 실제 raw angle의 부호·크기·타임스탬프 확인.
2. 뒤 차축 기준·장착·MGeo 원점/축 정합 교차 검증, 일정 조향/속도/기어 전환 기록.
3. 현재 센서 preset에 맞춘 지면/카메라 보정과 주차칸 절대 오차·지연·dropout 측정.
4. 실제 빈 공간/장애물 공급자의 가용 영역·freshness, collision/reset/scenario 계약 확정.
5. 2D acceptance 통과 후 별도 제어 소유권 아래 MORAI 정답 입력 시험, 이후 인식 입력 시험.

사용자에게 차동 모델 내부값을 추측해서 입력하도록 요구하지 않았다. 먼저 확인된 인터페이스의
측정 자료를 모으고, 아직 알 수 없는 값은 설정에서 미검증 상태로 유지한다.
