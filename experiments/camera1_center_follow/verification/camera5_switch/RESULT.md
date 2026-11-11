# Camera 5 전환

- 실행: `./run_camera5_center_test.sh`; 주행 모드는 `--drive --speed-kmh 60`.
- 기존 Camera-1 실행기는 보존. 순수 계산/지연 보상/조향/PID 설정은 공용이며 카메라 ID만 선택.
- 실제 Camera-5 UDP 9202 영상을 `/camera5/image_raw`로 수신. 전용 frame_id/보정/ROI/토픽 사용.
- 실제 수신 영상 1920×1080 확인. 5번용 HD 내부 파라미터와 실제 장착 위치
  [1.776, -0.025, 1.094]m 사용. 1번 영상을 재명명하지 않음.
- 신호·표지판 인식은 사용자 요청에 따라 유지. 기존 소스/모델을 수정하지 않고
  수신 경계에서 원래 패킷/커널 시각을 보존하며 별도 루프백 9213으로 복사.
- 공유 프로그램 모델 로딩과 red 인식 출력 확인. 기존 lattice 실행기 PID 유지.
- 기존 lattice가 동작 중이라 Camera-5 시험은 PREVIEW로 적용, 차량 명령 전송 없음.
- 현재 영상은 교차로/횡단보도이며 양쪽 차선 미검출. Camera-5 실제 주행은 미검증.

검사: 83 passed (`regression.txt`). 원본 수신 데이터/시각 보존, Camera-1 혼동 거부,
Camera-5 실제 장착값/두 해상도, 독립 ROI 저장, 입력 토픽 분리 및 기존 검사 포함.
Python/셸 문법 검사 통과. 기존 소스·보정 파일 226개 해시 변경 0개.
실제 상태/픽셀은 `live_applied.json`, `live_input.png`, `live_overlay.png` 참조.
