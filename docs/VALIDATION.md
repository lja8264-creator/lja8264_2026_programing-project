# 검증과 기록 해석

## 단위·회귀 테스트

메시지 패키지를 빌드/source한 환경에서 순수 로직·ROS 메시지 테스트를 실행합니다.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=98
export PYTHONPATH="$PWD/src/morai_lidar_perception:$PWD/src/morai_navigation:$PWD/src/morai_camera:$PWD/src/morai_vehicle_interface:$PYTHONPATH"
python3 -m pytest -q tests src/morai_lidar_perception/test src/morai_vehicle_interface/test/test_vehicle_state.py
```

2026-10-25 갱신 저장소에서 위 명령으로 **122개 테스트가 통과**했습니다. 지역 지면 확장, 연석 단차·낮은 고형 물체 유지, 경사진 단일 링, 삼각형 표면의 실제 점 표시, 정확한 quaternion 보간, 회전 예측, 자차 이동 보정 및 표시 연속성을 포함합니다. 생성 템플릿 스타일 테스트는 이 동작 검증에 포함하지 않습니다.

패키지 6개 전체 colcon 빌드를 확인했습니다. 최신 결과는 `verification/github_update_validation_20261025.json`을 참고합니다. 이전 `repository_validation.json`은 최초 정리본의 기록입니다. 테스트 통과는 모든 실제 환경의 검출 정확도나 바닥 오검출 완전 해소를 보장하지 않습니다.

## 통합 검증

| 스크립트 | 도메인 | 검사 |
|---|---:|---|
| tools/verify_migration.py | 91 | 이전된 실제 노드·UDP 분할 영상·상태·명령 sink |
| tools/verify_lidar.py | 92 | 원시 후보·stale·TF 누락/복구·오래된 시각 |
| tools/verify_map_scene.py | 93 | 지도 변환·스캔 시각 자세·오류 시 제거 |
| tools/verify_stable_obstacles.py | 95 | ID·각도/위치 안정·벽·낮은 면 표시 |
| tools/verify_flicker_recovery.py | 97 | 짧은 단절 ID 유지·긴 단절 제거·맵 변경 즉시 제거 |
| tools/verify_turn_prediction.py | 99 | 회전율·곡선 예측선·동일 ID |
| tools/verify_ego_motion_prediction.py | 100 | 자차 이동·회전 중 정적 벽/이동 차량 예측 분리 |
| tools/verify_stop_start_visibility.py | 102 | 독립 입력 producer, 350ms 처리 부하, 정지·저속·재출발 표시 유지 |

합성 데이터 검증은 실제 MORAI로 제어 명령을 보내지 않습니다. control sink 검증도 별도 수신기로만 전송합니다. 현재 작업 중인 domain 13 장면과 분리합니다.

## 실제 장면 기록

`verification/` JSON은 특정 시점 관측 기록이며 항상 현재 상태를 뜻하지 않습니다. 옛 `WAITING_FOR_LIDAR` 기록은 이후 복구 여부와 별개입니다. source_snapshot.json은 정리 원본의 파일 SHA256 목록이고, 현재 배포 문서/정리 과정에서 다시 작성한 파일과는 다를 수 있습니다.

`flicker_failure_capture.json`은 실제 재현된 전체 삭제를, `flicker_final_live.json`은 최종 수정 뒤의 20초 기록을 담습니다. 장면과 이동이 달라 두 수치를 통제된 A/B 성능 실험으로 주장하지 않습니다. 전체 삭제 0회여도 개별 대상의 분리·합침·추적 종료가 없다는 뜻은 아닙니다.

## 문제 재현 시 필요한 정보

- 발생 시각과 RViz 물체 `#ID`가 바뀌는지
- 자차와 상대 차량이 각각 정지·직진·회전 중이었는지
- MORAI의 활성 센서 X/Y/Z·Roll/Pitch/Yaw와 차량 모델
- `/velodyne_points`, 차량 Odometry·상태, raw obstacles, `/lidar/status`, `/map_scene/status`의 같은 시간대 기록

비밀번호·GitHub 토큰은 진단에 필요하지 않습니다.
