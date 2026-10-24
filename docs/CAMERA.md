# 카메라 차선 검출

MORAI RGB UDP 영상을 조립하고 OpenCV로 차선을 추출하는 기능입니다. 원래 `linedetect_opencv` 실험을 `morai_camera`로 이전했습니다. 지도 경로 추종의 조향 입력으로 사용하지 않습니다.

## 처리 흐름

1. `MOR + timestamp + 조각 index/size + JPEG + AI/EI` 패킷을 프레임 단위로 조립
2. Gaussian blur와 HSV 흰색/노란색 마스크
3. 영상 아래쪽 40% 및 사다리꼴 ROI로 도로 후보 제한
4. median/morphology 처리를 통한 작은 잡음·넓은 밝은 영역 정리
5. connected components를 통한 후보 형태 필터
6. 원근 변환(BEV)
7. 슬라이딩 윈도우와 강건한 2차 곡선 피팅
8. 관측 신뢰도·최근 중심·차선 폭 정보의 제한된 유지

색상과 좌우 차선 위치는 별개입니다. 노란색/흰색 모두 어느 쪽에도 나타날 수 있습니다. 색만으로 도로 차선과 표지판·건물 반사·횡단보도를 완벽하게 구분하는 기능은 아닙니다.

## 파일과 출력

- `src/morai_camera/morai_camera/camera_receiver.py`: UDP 수신과 ROS Image
- `lane_core.py`: 필터·BEV·검출 핵심
- `lane_detector.py`: ROS 노드와 출력 토픽
- `/camera/lane_overlay`, `/camera/lane_bev`: 확인용 영상
- `/perception/lane_detection`: BEV 픽셀 좌표·곡선 JSON

픽셀 곡선은 미터 경로나 실제 조향 명령이 아닙니다. 카메라 자세가 달라지면 BEV 보정과 ROI를 다시 확인해야 합니다. 차선이 아닌 부분의 오검출은 남아 있으며 의미 분류 딥러닝 모델은 없습니다.
