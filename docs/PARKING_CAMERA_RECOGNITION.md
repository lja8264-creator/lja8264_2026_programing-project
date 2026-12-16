# 카메라 주차선 인지

## 실행

```bash
cd ~/morai_ws
./run_parking_recognition.sh --exclude-camera-id 5 --focus-camera left
```

카메라는 RViz가 아닌 별도 인식 창에 표시한다. Q/ESC 또는 창 닫기로 종료한다.
기본 실행은 `--pose-fusion`을 사용한다. 차량 제어 명령은 발행하지 않는다.
화면 없이 저장하려면 `--headless --output-dir verification/parking_live`를 추가한다.
해당 폴더의 latest.png/latest.json/status.json은 5초마다 덮어쓴다.

현재 센서는 사용자가 MORAI에서 직접 조정한 자동 저장 파일을 읽는다.
`config/auto_parking.json.sensor_file`과 `config/parking_cameras.json.sensor_file`을
실제 적용 파일에 맞춘다. 당시 사본은 `config/parking_sensor_user_current.json`이다.
왼쪽 ID7은 위치 (1.092, 0.902, 0.564)m, 회전 (0,40,90)도, HFOV 105도다.
예전 left_wide/left_side 프리셋으로 덮어쓰지 않는다. 센서 파일 내용이 바뀌면
`SENSOR_PRESET_CHANGED_RESTART_RECOGNITION`으로 관측을 비우므로 재시작한다.
카메라 1/6/7/8만 사용하며 5번은 수신·인지·미션 목표에서 제외한다.

별도 카메라 수신기가 없으면 실행기가 창 없는 수신기를 소유한다.
UDP 9094가 비어 있으면 읽기 전용 차량 상태 수신기도 시작한다.
이미 수신기가 있으면 재사용한다. 종료 시 자신이 시작한 프로세스만 종료한다.
`run_navigation.sh`/`run_map_obstacles.sh`는 등록된 독립 상태 수신기를 먼저 종료하고
포트를 넘겨받는다. 자동 주차 실행기는 `PARKING_POSE_RECEIVER=external`로
인식기를 실행한다. PID·UID·프로세스 시작 시각·실제 모듈을 확인해 임의 프로세스를 종료하지 않는다.

## 영상과 위치의 시각 정렬

카메라 MOR 헤더와 차량 상태 패킷의 원본 sec/nsec 시각을 사용한다.
영상 디코드가 끝난 시각을 촬영 시각으로 대체하지 않는다. `/parking/camera_timing`의
원본 시각 증거가 있어야 위치 누적을 허용한다. 원본 시각이 잘못됐으면 대기한다.
기존 제어용 receipt-stamped `/localization/kinematic_state`와 `/vehicle/state`는 유지하고,
새 `/localization/source_kinematic_state`만 원본 시각으로 발행한다.

영상 시각 앞뒤의 실제 위치·자세를 선형 보간/SLERP한다. 0.12초를 넘는 위치 표본 간격이나
외삽은 허용하지 않는다. 위치 입력이 0.3초 이상 오래되거나 영상이 0.6초 이상 오래되면
새 관측으로 사용하지 않는다. 짧은 수신 순서 차이는 대기열로 흡수하되 지난 영상 stamp를
현재 시각으로 바꾸지 않는다. 위치 점프·프레임 변경·시간 역행에는 누적을 초기화한다.

위치와 시각 메타데이터는 별도 ROS executor에서 수신해 한정된 대기열로 전달한다.
YOLO/Qt 처리가 위치 콜백을 막아서 정상 입력을 STALE로 오인하지 않도록 했다.
상태 추정·누적 지도 변경은 인식 처리 스레드 한 곳에서 수행한다.

## 칸 인식과 누적

`parking_core.py`의 강한 흰 도색 마스크와 평행 측선·연결선 기하 검출을 사용한다.
직각·사선·평행사변형·열린 U자 구획을 지원한다. 노란 사선 구역, 도색으로 채운 영역,
횡단보도 형태를 거르지만 모든 흰 도형의 의미를 분류하는 모델은 아니다.
객체 검출에는 로컬 `training/yolo11n.pt`를 사용한다. 주차선 자체는 영상 처리다.

`parking_pose_fusion.py`는 카메라별 고정 월드 XY 격자에 실제로 본 도색을 누적한다.
해상도 0.04m, 800×800 셀이며 차량 이동에 따라 정수 셀만큼 재중심화한다.
이전 그림을 프레임마다 광학 흐름으로 반복 변형하지 않는다. 6축 차량 자세로 피치·롤을
보정한다. 설정 지면 높이 `[0,0,-0.4]`는 고정 기준이며 실시간 지면 측정값은 아니다.
출력은 `CONFIGURED_REFERENCE_NOT_LIVE_MEASUREMENT`를 명시한다.

도색 정렬은 현재 선과 과거 선의 일치율뿐 아니라 주변 노면의 우연 일치율도 검사한다.
어두운 희미한 선은 정렬 재확인과 실제 끝점 검증에만 사용하고 새 칸 도색으로 학습하지 않는다.
정렬이 불확실하면 새 도색을 누적하지 않는다. 이미 확정된 칸은 현재 두 측선 각각이
0.6m 이상 관측되고 엄격한 국소 정합을 통과할 때만 유지하며, 이때 빈자리 상태는 UNKNOWN이다.

확정 조건은 다음과 같다.

- 닫힌 칸: 네 도색 경계의 반복 관측, 최소 3프레임/0.3초, 실제 시점 이동 0.3m,
  내부 관측 98% 이상, 현재 영상의 도색 일치가 필요하다. 단일 프레임에서 전체가 보이는
  닫힌 칸은 기존 반복 검출 경로로 정차 중에도 확정할 수 있다.
- 열린 U자: 세 실제 도색 경계와 양 측선의 끝점을 확인한다. 끝점 직전 도색과
  끝점 너머 0.2~0.65m 노면을 각각 반복 관측해야 한다. 끝 너머에 희미한 선이
  계속되거나 화면 밖/가림/어두운 미관측이면 확정하지 않는다. 굵은 선의 가장자리로
  Hough 선이 잡혀도 실제 도색 중심을 찾아 그 연장 방향을 검사한다.
- U자 전체가 현재 화면에서 보이면 이동 없이도 반복 확인으로 확정할 수 있다.
  여러 부분 영상에 걸쳐 복원하면 실제 0.3m 이동 조건을 유지한다. 없는 네 번째 도색선을
  만들어내지 않으며 `observed_edges`는 3개, `open_ends_verified=true`로 구분한다.
- 완전한 형태를 반복 확인한 뒤 월드 기준 ID와 기준 윤곽을 고정한다. 측정의 중심·꼭짓점·
  폭·길이 변화가 허용치를 벗어나면 같은 칸을 옆 칸으로 조금씩 이동시키지 않는다.
  이 ID는 카메라별이며 카메라 사이의 공통 ID를 보장하지 않는다.

기하 증거는 최대 12초 보존한다. 이미 확인한 전체 경계를 새 부분 도색으로 재확인하는
`POSE_PAINT_RECHECK`는 마지막 실제 전체 경계/끝점 관측에서 최대 8초까지다.
부분 관측으로 보이지 않는 끝점의 시각을 새롭게 만들지 않는다. 현재 도색이 없으면
저장한 칸을 새로운 관측으로 발행하지 않는다.

화면의 주황색 PARTIAL/CANDIDATE는 미확정, 청록색 MARKING은 현재 완전 검출,
FUSED는 검증된 누적 관측이다. 보라색은 선택 미리보기이며 주차 실행 승인이 아니다.

## 빈자리와 주차 연결

기하 누적 수명과 빈자리 수명을 분리한다. VISUALLY_CLEAR는 최근 1초 안에 칸 내부의
98% 이상이 보이고 카메라 객체 검출상 비어 있을 때만 허용한다. 현재 객체는 OCCUPIED,
가림·미관측·오래된 내부 관측·객체 검출기 부재는 UNKNOWN이다. VISUALLY_CLEAR는
객체 검출기 기준이며 실제 빈자리의 보증이 아니다.

이 인식기는 `ready_for_planning=false`이고 차량을 움직이지 않는다. 미션은 검출 꼭짓점과
센서 설정, 현재 LiDAR 지면으로 목표 좌표를 별도 검증한다. LiDAR로 주차칸을 대신 찾지 않는다.
정적 주차면은 예약구역 제외·연관에만 사용한다. 전후진 기동과 실제 주차 실행은
[AUTO_PARKING.md](AUTO_PARKING.md)를 참고한다.

## ROS 인터페이스

프로젝트 기본 도메인 13, 로컬호스트 검색을 사용한다.

| 방향 | 토픽 | 의미 |
|---|---|---|
| 입력 | `/parking/camera/{front_original,right,left,rear_mount}/image_raw` | 원본 시각의 Image, best-effort/depth 1 |
| 입력 | `/parking/camera_timing` | 원본 패킷 시각·커널 수신·디코드 지연 JSON |
| 입력 | `/localization/source_kinematic_state` | 원본 차량 시각의 Odometry |
| 출력 | `/parking/slots` | schema 2, 원본 stamp·카메라별 ID·월드 윤곽·누적 증거·점유 상태 |
| 출력 | `/parking/recognition_status` | 입력 상태·정합 상태·누적/대기 이유 |
| 출력 | `/parking/target_preview` | 선택 미리보기 |
| 출력 | `/parking/recognition/image_raw` | 구독 시에만 합성 표시 영상 |

영상 꼭짓점·미터 단위 추정치와 함께 `pose_stamp_sec`, `world_frame`, `world_corners`,
`alignment_source`, `open_ends_verified`, `occupancy_fresh_coverage_fraction`을 제공한다.
좌표의 절대 거리 정확도는 독립 측량으로 검증되지 않았다. 실제 주차 목표는 별도 미션 보정을 거친다.

## 검증과 재현

검사는 실제 도메인과 분리된 189에서 실행한다.

```bash
ROS_DOMAIN_ID=189 pytest -q tests/test_parking_pose_fusion.py tests/test_parking_source_timing.py tests/test_parking_pose_owner.py
```

실제 원본 시각 영상과 위치를 함께 기록하고 같은 시간 간격으로 재생한다.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ROS_DOMAIN_ID=13 python3 tools/record_parking_fusion.py --output verification/my_drive --seconds 120
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 .venv-traffic/bin/python tools/replay_parking_fusion.py verification/my_drive --output verification/my_replay --weights training/yolo11n.pt
```

기록은 최대 600초/250MB로 제한한다. 센서 파일·해시·기준 지면·원본 시각을 함께 저장한다.
재생은 주행 명령을 보내지 않으며 객체 검출기 없이 재생한 점유 상태는 UNKNOWN이다.
최종 결과와 검증 범위는 `verification/parking_pose_fusion/final_verification.json`에 정리한다.
이전 KLT 누적의 FUSED 0건 기록은 수정 전 결과다. 현재 기본 모드는 원본 시각 기반 위치 누적이다.
