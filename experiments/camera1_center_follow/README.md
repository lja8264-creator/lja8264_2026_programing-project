# 카메라 5 차선 테스트

1번 카메라 차선 인식과 추종 실행은 제거했습니다. 차선 테스트는 5번 전용입니다.
기존 폴더 이름은 기록·공통 처리 코드 호환성을 위해 유지합니다.

```bash
# 차선 인식/중앙선 미리보기
./run_camera5_center_test.sh

# 주행 시험: S 출발, SPACE 정지, Q 종료
./run_camera5_center_test.sh --drive --speed-kmh 60

# 종료
./stop_camera5_center_test.sh
```

상세 입력·보정·독립 ROI·신호 인식 영상 공유는 [CAMERA5.md](CAMERA5.md)를 참고하세요.

현재 Camera-5 기본 인지 범위는 전방 20m, 폭 8m입니다. 실제 검출된 연속 구간만
제어에 사용합니다. 영상은 촬영 시각에 맞는 차량 자세가 수신될 때까지 최신 한 장만
대기하며 원본 시각의 0.5초 만료 제한은 유지합니다. 속도 제한 사유와 각 상한은
`controller.jsonl`의 `preview.speed_limit_reason`, `preview.speed_caps_mps`에 기록됩니다.
자세 동기화 및 거부 사유는 `motion_alignment.camera_synchronization`에서 확인할 수 있습니다.

기존 lattice/제어/신호·표지판 인식은 유지합니다. 기본 주행의 카메라 옵션도
1번 차선 검출을 자동으로 켜지 않으며, 원본 영상 수신 기능은 유지합니다.

이전 1번 전용 실행 명령은 제거 안내 후 종료됩니다. 공통 차선 영상 처리 클래스는
5번에서 재사용하므로 유지합니다. 1번 센서 설정과 과거 기록은 삭제하지 않습니다.
