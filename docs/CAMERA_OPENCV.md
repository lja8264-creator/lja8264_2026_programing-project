# MORAI 카메라 OpenCV 원본 영상

1번 카메라의 차선인식과 버드아이뷰는 `./run_lane_camera1.sh`로 실행한다.
설정과 출력 토픽은 [LANE_CAMERA1.md](LANE_CAMERA1.md)를 참고한다.

실행:

```bash
cd /home/a/morai_ws
./run_camera.sh
```

`MORAI Camera - OpenCV` 창에서 MORAI 카메라의 BGR 원본 영상을 표시한다. Q / Esc / 창 닫기로 뷰어 프로세스만 종료한다. UDP 9092 전용 수신이며 기존 주행 노드를 재시작하지 않는다. 이 뷰어는 차량 제어·객체 인식·차선 검출을 실행하지 않는다. ROS 영상은 /camera/image_raw, 수신 상태는 /camera/status다.

MORAI 카메라는 기존 MOR/JPEG UDP 분할 패킷 형식을 사용한다. 동일 PC이면 센서 목적지 IP는 127.0.0.1, UDP 목적지 포트는 9092로 설정한다. 별도 시뮬레이터 PC에서는 뷰어 PC의 실제 IP를 지정해야 한다. 다른 포트 사용 시 `./run_camera.sh -p camera_port:=포트번호`로 맞춘다. 같은 포트의 수신기를 중복 실행하지 않는다.

영상이 아직 없으면 WAITING FOR MORAI CAMERA UDP, 마지막 프레임 후 0.5 s가 지나면 CAMERA STREAM LOST 화면을 표시한다. 오래된 마지막 영상을 실시간 영상처럼 표시하지 않는다. show_window 기본값은 false여서 기존 headless ROS 실행에는 창이 생기지 않는다.

2026-11-02 실제 MORAI 연결에서 RECEIVING, 467 frames / 474 packets를 확인했다. 관련 테스트 28개 통과. 센서 설정을 추가 변경하지 않고 기존 송신 스트림에 연결했다.
