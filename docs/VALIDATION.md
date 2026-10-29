> 최신 2026-10-29 상태: [2단계 저장점](STAGE2_CHECKPOINT_20261029.md). 작업 폴더 회귀 971개 통과, 최신 실제 전체 주행은 복귀 정지 미해결입니다. 아래 과거 기록을 최신 성공으로 해석하지 마세요.

# 검증과 기록 해석

현재 저장 기준은 **Lattice 1단계 수동 검사**입니다. 저장소에서 7개 패키지 빌드와 **263개 테스트**를 통과했습니다. `tools/verify_lattice_stage1.py`의 분리 ROS 통합 검사에서도 정상·측면·중앙·전체 차단·입력 누락을 검사했고 제어 발행자와 제어 UDP 패킷은 0개였습니다. 1단계 기준 파일 14개를 보존했으며 2단계 전용 구현은 포함하지 않습니다. 결과는 `verification/lattice_stage1_repository_validation.json`, `lattice_stage1_integration.json`, `lattice_stage1_restored.json`에 있습니다. 아래 이전 검증 기록은 현재 실행 범위를 대신하지 않습니다.

## 단위·회귀 테스트

메시지 패키지를 빌드/source한 환경에서 순수 로직·ROS 메시지 테스트를 실행합니다.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=98
export PYTHONPATH="$PWD/src/morai_common:$PWD/src/morai_lidar_perception:$PWD/src/morai_navigation:$PWD/src/morai_camera:$PWD/src/morai_vehicle_interface:$PYTHONPATH"
python3 -m pytest -q tests src/morai_lidar_perception/test src/morai_vehicle_interface/test/test_vehicle_state.py
```

2026-10-26 작업 워크스페이스와 업로드할 저장소 복사본에서 각각 **236개 테스트가 통과**했습니다. 저장소 복사본은 7개 패키지 빌드도 통과했습니다. 지역 지면 확장, 연석 단차·낮은 고형 물체 유지, 경사진 단일 링, 삼각형 표면의 실제 점 표시, 정확한 quaternion 보간, 회전 예측, 자차 이동 보정 및 표시 연속성을 포함합니다. 생성 템플릿 스타일 테스트는 이 동작 검증에 포함하지 않습니다.

현재 패키지는 `morai_common`을 포함해 7개입니다. `verification/github_update_validation_20261025.json`과 `repository_validation.json`은 이전 버전의 기록이며 최신 검사를 대신하지 않습니다. 테스트 통과는 모든 실제 환경의 검출 정확도나 바닥 오검출 완전 해소를 보장하지 않습니다.

## 통합 검증

| 스크립트 | 도메인 | 검사 |
|---|---:|---|
| tools/verify_lattice_navigation.py | 108 | 실제 ROS 노드·가상 점유·전용 UDP sink, 정상/회피/막힌 경로/복귀/입력 누락 |
| tools/verify_migration.py | 91 | 이전된 실제 노드·UDP 분할 영상·상태·명령 sink |
| tools/verify_lidar.py | 92 | 원시 후보·stale·TF 누락/복구·오래된 시각 |
| tools/verify_map_scene.py | 93 | 지도 변환·스캔 시각 자세·오류 시 제거 |
| tools/verify_stable_obstacles.py | 95 | ID·각도/위치 안정·벽·낮은 면 표시 |
| tools/verify_flicker_recovery.py | 97 | 짧은 단절 ID 유지·긴 단절 제거·맵 변경 즉시 제거 |
| tools/verify_turn_prediction.py | 99 | 회전율·곡선 예측선·동일 ID |
| tools/verify_ego_motion_prediction.py | 100 | 자차 이동·회전 중 정적 벽/이동 차량 예측 분리 |
| tools/verify_stop_start_visibility.py | 102 | 독립 입력 producer, 350ms 처리 부하, 정지·저속·재출발 표시 유지 |
| tools/verify_route_structure_display.py | 103 | 경로 숨김을 명시적으로 활성화한 실험 코드; 기본 해제 |
| tools/verify_static_wall_display.py | 104 | 자차 이동/회전, 분리·부분 벽 관측 연결·ID 유지·정육면체 대체 없음 |
| tools/verify_distant_lidar.py | 105 | 45m 4점 수직 물체·기존 stale/TF 처리 |
| tools/verify_partial_obstacle_display.py | 106 | 높은 얇은 관측의 박스·partial 라벨·표시 최소 높이 |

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

## 원거리·벽 표시 갱신 기록

`distant_clustering_comparison.json`은 같은 수신 점군의 오프라인 비교로서
분류 정답/검출률 벤치마크가 아닙니다. `distant_detection_live.json`은
15초 구간 raw 약 8.73Hz·검출 7Hz, 짧은 stale coasting과 개별 마커 삭제를
기록합니다. 50m 검출 보장이나 고속 주행 적합성을 입증하지 않습니다.
`static_wall_display_live.json`의 8점 벽면 검사는 정육면체 대체 표시 제거를
확인하지만 실제 건물 좌표/윤곽 정확도를 증명하지 않습니다. 합성 테스트의
벽 흔들림 수치를 실제 주행 성능으로 해석하지 않습니다.

최신 모델·라벨링·고속도로 검토 범위는 [PERCEPTION_PLAN.md](PERCEPTION_PLAN.md)에
정리했습니다. 계획과 현재 구현된 기능을 구분합니다.

이번 내보내기 검증 중 verify_ego_motion_prediction.py를 다른 통합 검사와
동시에 실행한 첫 시도에서 예측선 ID가 3개로 바뀌어 안정 ID 검사가 실패했습니다.
최종 관측에서 정적 벽에 예측선이 없고 이동 차량의 속도는 2m/s로 추정됐지만,
부하 상황의 추적 ID 유지가 보장된다는 뜻은 아닙니다. 단독 재검사와 별도로
이 첫 실패 사실을 남깁니다.

단독 재실행에서는 같은 검사를 통과했습니다. 부하에 따른 첫 실패는 삭제하지
않고 github_update_validation_20261025.json의 integration_attempt_failures에
함께 기록했습니다.

## lattice·공통 점유·독립 제동 검사 (2026-10-26)

`tests/test_canonical_safety.py`는 부분 관측, 첫 관측 전달, 표시 필터와 제어 점유의 분리,
이동 물체의 도착 시각별 충돌 및 잘못된 활성 주행 명령을 브리지가 제동하는 경우를 검사합니다.
`test_motion_decisions.py`는 이전의 짧은 글로벌 직진 경로가 새 전방 장애물을 가리지 못하게 합니다.
`test_thirty_kmh_avoidance.py`는 기본 25m 후보·초기 30km/h·가감속 제한의 운동학 회피와 복귀를 검사합니다.

```bash
MORAI_TEST_RETURN_GLOBAL=true MORAI_TEST_SPEED=30 MORAI_TEST_FIXED=true \
  OPENBLAS_NUM_THREADS=1 python3 tools/verify_lattice_navigation.py
```

업로드할 저장소에서 위 ROS 통합 검사가 통과했습니다. 정면 회피, 옆 후보 충돌 표시, 막힌 복귀 구간 유지, 빈 글로벌 경로로 복귀, 센서 단절 제동을 확인했습니다.
이 검사는 domain108과 임의의 전용 UDP 수신기를 쓰며 실제 MORAI 제어 포트로 전송하지 않습니다.
운동학 검사와 가상 입력 ROS 결과는 실제 MORAI 충돌 회피 성공을 입증하지 않습니다.
실제 입력 79개 연속 스캔의 공통 점유 유효성을 미리보기에서 확인했으나 실제 회피·복귀 주행은 재검증하지 않았습니다.
