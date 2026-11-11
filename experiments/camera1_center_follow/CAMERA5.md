# Camera 5 차선 테스트

기존 lattice/합류/제어와 신호등·표지판 인식 소스는 유지한다.
공유 실험 폴더 이름은 호환성을 위해 `camera1_center_follow`를 유지하지만,
아래 실행기는 실제 5번 영상/장착 위치/보정/ROI/토픽만 사용한다.

```bash
# 실제 명령 없이 차선/중앙선 미리보기
./run_camera5_center_test.sh

# 60km/h 목표 시험: 창에서 S 출발, SPACE 정지, Q 종료
./run_camera5_center_test.sh --drive --speed-kmh 60

# 테스트 종료. 신호등·표지판 인식 프로그램은 계속 유지
./stop_camera5_center_test.sh
```

실행 중인 다른 중앙선 테스트는 먼저 종료해야 한다. 명령 소유권/기존 주행 잠금,
PID 게인/주시거리/조향 필터와 속도 제한은 유지한다. 자동 출발하지 않는다.

차선 인식만 따로 실행하거나 폭을 바꾸려면 기존 창을 Q로 종료한 뒤:

```bash
./run_lane_roi_far.sh camera_id:=5 width_m:=10.0
```

ROI 편집기의 기본 카메라는 5번, 탐색은 전방 0.8~15m/폭 8m다.
중앙선 주행 시험 `run_camera5_center_test.sh`의 기본 탐색은 전방 0.8~20m/폭 8m다.
5번용 ROI 편집 창에서
꼭짓점을 드래그하고 S로 저장한다. `config/camera5_lane_far_roi.json`만 사용하며
기존 1번 ROI를 불러오거나 덮어쓰지 않는다.

## 실제 입력과 보정

현재 차선 시험은 촬영 시각의 차량 자세로 지면 투영을 보정하고, 원본 영상의
0.5초 만료 제한을 유지한다. 검출 범위·곡률에 따른 속도 제한과 최종 검증 한계는
[최신 체크포인트](../../docs/CHECKPOINT_20261112.md)에 있다.

- Simulator 저장 설정의 5번: UDP 9202, FOV 90°, 640×480.
- 장착 위치 x=1.776m, y=−0.025m, z=1.094m, roll/pitch/yaw=0°.
- `config/camera5_sensor.json`은 실제 5번 설정에서 복사한 실험용 보정이다.
  원본 Simulator 센서 JSON은 수정하지 않는다.
- 실제 연결 확인에서는 **1920×1080** 입력을 수신했다. 같은 HFOV 90°와 장착 위치를 유지한
  `config/camera5_sensor_1080p.json`을 선택한다. 입력을 임의 확대하지 않는다.
- 1번 영상을 5번으로 이름만 바꾸지 않는다. 다른 frame_id 영상은 거부한다.

## 신호등·표지판 프로그램과 영상 공유

기존 `LABELING_FINAL.py`가 UDP 9202를 점유하고 있으면 시작 때 한 번 재시작해
`camera5_share.py run-labeler`로 감싼다. 기존 파일·모델·인식 설정은 변경하지 않는다.
원래 recvmsg 데이터와 원래 커널 수신 시각은 그대로 돌려주고 별도 루프백 UDP 9213에
복사한다. 차선 수신기는 원래 수신 시각을 보존해 영상 지연을 판단한다.
오래된 영상을 새 영상으로 취급하지 않는다.

신호 인식이 실행 중이지 않으면 차선 수신기가 UDP 9202를 직접 사용한다.
테스트 종료 시 공유 신호 인식 프로그램은 종료하지 않는다. 신호 인식 창 자체는 Q로
종료할 수 있다. 공유 프로세스 정보는 `.camera5_share.pid`, 로그는
`experiments/camera1_center_follow/logs/camera5_shared_labeling.log`에 있다.

## 분리된 토픽과 서비스

- `/camera5/image_raw`, `/camera5/status`
- `/camera5/lane_detection`, `/camera5/lane_overlay`
- `/camera5/lane_bev`, `/camera5/lane_bev_metric`, `/camera5/lane_masks_metric`
- `/camera5/lane_windows_metric`: 실제 슬라이딩 윈도우 탐색 경계/검출 픽셀 표시
- `/camera5_test/status`, `/camera5_test/local_path`, `/camera5_test/lookahead`
- `/camera5_test/start`, `/camera5_test/stop` (`std_srvs/srv/Trigger`)

1번 카메라의 차선 인식·추종 실행 명령과 기본 주행의 자동 실행 연결은 제거했다.
공통 영상 처리/수학 클래스는 Camera-5에서 재사용하므로 유지한다.

## 가속 설정

목표 속도 상승률과 PID 가속 상한은 모두 2.5m/s²다(이전 1.5m/s²).
PID 게인 P=1.2, I=0.25, D=0.08과 감속 상한 2m/s²는 유지한다.
실제 목표 속도는 관측한 차선 범위와 곡률에도 제한되며, 가속 설정을 높인 것만으로
모든 구간에서 60km/h 도달을 보장하지 않는다. 검증은 `verification/acceleration_25/` 참고.

## 슬라이딩 윈도우 표시

`Camera 5 - Sliding Windows` 창은 실제 탐색 경계가 있는 디버그 영상을 가까운/먼
미터 비율로 표시한다. 초록색 외곽선은 실제 탐색창, 빨강/파랑은 좌우 검출 픽셀과
차선이다. 마스크만 보여주던 연결을 수정했으며 감지/경로/제어 값은 변경하지 않았다.
