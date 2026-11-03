# 6종 신호등 학습과 MORAI 실시간 OpenCV 표시

사용자 제공 traffic_dataset_6class.tar.gz의 YOLO 라벨을 사용했다. 모델 출력 순서는 red, yellow, green, left_only, left_and_green, red_yellow다.

## 실행

```bash
cd /home/a/morai_ws
./run_traffic_camera.sh
```

한 명령으로 카메라 수신·신호등 검출·OpenCV 표시를 실행한다. UDP 9092가 비어 있으면 카메라 수신기를 창 없이 함께 켠다. 사용 중이면 수신기를 추가하지 않고 기존 /camera/image_raw 토픽을 사용한다. 같은 작업 공간에서 중복 실행하면 잠금으로 거부한다.

창 이름은 `MORAI Traffic Lights - 6 classes`다. Q / Esc / 닫기 또는 터미널 Ctrl+C로 이 실행이 시작한 노드들을 함께 종료한다. 외부에서 이미 실행한 카메라 수신기는 계속 실행된다.

```bash
# 신뢰도 변경
./run_traffic_camera.sh confidence:=0.5
# GUI 없이 토픽만 제공
./run_traffic_camera.sh show_window:=false
# 기존 -p 사용법도 허용
./run_traffic_camera.sh -p confidence:=0.5
```

## 노드와 코드 구조

전용 ROS 패키지는 `src/morai_traffic_light`다.

| 구성 | 담당 |
|---|---|
| morai_camera / camera_receiver | MORAI UDP 영상 수신 → /camera/image_raw |
| morai_traffic_light / traffic_light_detector | 신선한 영상의 6종 YOLO 추론·검출 JSON·오버레이 발행. GUI 없음 |
| morai_traffic_light / traffic_light_viewer | 오버레이 토픽의 OpenCV 표시와 영상 만료 표시. 모델·UDP 소켓 없음 |
| model.py | ROS/UI와 독립된 가중치 검증·준비·추론 |
| overlay.py | BGR 픽셀 단위 검출 표시 |
| config/traffic_light.yaml | 신뢰도·입력 크기·장치·추론 주기·만료 시간 |
| launch/traffic_lights.launch.py | 노드 시작·종료 관리 |

기존 morai_camera.traffic_detector와 traffic_overlay는 호환용 import만 유지한다. 구현은 전용 패키지에 한 번만 존재한다. 모델 가중치와 학습 클래스 순서는 변경하지 않았다.

독립 실행 파일은 `ros2 pkg executables morai_traffic_light`로 확인할 수 있다. 직접 launch할 때는 weights와 inference_python에 학습 모델과 `.venv-traffic/bin/python`의 절대 경로를 지정한다.

## 인터페이스

- 입력: /camera/image_raw (sensor_msgs/Image, BGR 변환, 최신 프레임 depth 1).
- 검출: /camera/traffic_detections (std_msgs/String JSON). 원본 stamp·frame_id·width·height 및 detections의 class_id·name·confidence·xyxy. 좌표는 원본 영상 픽셀이다.
- 표시: /camera/traffic_overlay (sensor_msgs/Image). 원본 영상 헤더 유지.
- 상태: /camera/traffic_status (std_msgs/String JSON). WAITING / RECEIVING / STALE / INFERENCE_STALE / INVALID_IMAGE, frames, model_sha256, 추론 ms.
- ROS host 시각 기준 image_timeout_s 기본 0.5 s. 미래 시각·만료된 영상·늦게 끝난 추론은 검출로 발행하지 않는다. 중복 시각의 이미지는 재추론하지 않는다. 상태는 0.5 s마다 heartbeat를 보낸다.
- 표시는 독립적으로 영상 원본 시각과 수신 시각을 검사하고, 만료되면 마지막 상자를 계속 보여주지 않는다. 이 노드는 차량 제어에 연결하지 않았다.

## 데이터와 학습

- train 1934 / val 512 / test 338장. 이미지·라벨 검사를 통과했으며 완전히 같은 이미지 및 원본 파일명 중복은 분할 간 없었다. 시간상 인접 장면까지 완전히 독립이라는 보장은 아니다.
- YOLO11n 사전학습 모델에서 640 px, batch 8, 최대 20 epochs로 전이학습한다. 장치: RTX 3070 Laptop 8 GB.
- 좌우 반전과 색상 hue 변경은 끈다. rare class 4가 포함된 학습 이미지는 6회, class 5는 3회 등장하도록 학습 목록만 구성한다. 원본 라벨·검증·테스트 분할은 변경하지 않는다. 최종 학습 목록은 2018 샘플이다.
- 모델은 models/traffic_6class/best.pt, 학습 기록은 training/traffic_6class, 테스트 결과는 training/traffic_6class_test에 보존한다.
- 검증·테스트에는 빨강·노랑·초록만 있으므로 전체 mAP 수치를 여섯 종류 모두의 성능으로 해석하면 안 된다. left_and_green은 원본 학습 객체 14개뿐이며 세 희소 클래스의 독립 성능은 아직 검증하지 못했다.

재학습:

```bash
cd /home/a/morai_ws
.venv-traffic/bin/python tools/train_traffic_6class.py --epochs 20 --batch 8 --image-size 640
```

PyTorch 2.7.1+cu128 / torchvision 0.22.1+cu128 / Ultralytics 8.4.198 / NumPy 1.26.4 / OpenCV 4.11.0은 .venv-traffic에 격리했다. ROS Python 환경은 변경하지 않았다. 추가 설치 버전은 config/traffic_environment.lock.txt에 있다.

구현 참고: [Ultralytics Python 사용법](https://docs.ultralytics.com/usage/python/), [YOLO11 모델](https://docs.ultralytics.com/models/yolo11/), [PyTorch 설치](https://pytorch.org/get-started/locally/). 외부 라이브러리와 사전학습 모델의 권리는 원본 라이선스를 따른다.

## 최종 확인

실제로 20회 학습을 완료했다. 학습 시간은 457.2 s(설치·평가 제외)다. 별도 테스트 338장의 공통 세 클래스 기준 mAP50=0.9942, mAP50-95=0.8321다. 희소 세 클래스는 독립 평가 자료가 없어 점수를 제시하지 않는다.

실제 MORAI 카메라에서 빨간 신호등 두 개를 신뢰도 약 0.86 / 0.83으로 검출했고, 원본 카메라 위에 상자를 표시했다. 실시간 노드가 불러온 모델 SHA256과 최종 평가 모델 SHA256의 일치를 확인했다. verification/traffic_6class_summary_20261102.json 및 traffic_live_detection_20261102.jpg에 근거를 남겼다.

## 노드 분리 검증 (2026-11-02)

전체 회귀 검사 1698개 및 추가 경계 검사 9개를 통과했다. 원본 시각 보존, 중복 영상 재추론 방지, 만료된 입력/추론 결과 거부, 잘못된 영상 인코딩 보고, 표시 노드의 오래된 프레임 제거를 확인했다.

격리 도메인 191에서 실제 가중치로 양성 이미지 3프레임을 추론한 뒤 영상 공급을 중단했고, STALE 전환과 추가 검출 발행 중단을 확인했다. 실행 프로세스도 정상 종료했다. 실제 MORAI 연결에서는 새 수신·검출·표시 3개 노드로 신호등 검출을 확인했고 모델 SHA256은 기존 최종 모델과 동일하다. 실행 중 두 번째 명령은 잠금으로 거부된다.
