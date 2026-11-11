# 문서 목차

현재 시작점은 [2026-11-12 체크포인트](CHECKPOINT_20261112.md)와
[루트 실행 안내](../README.md)입니다. 과거 날짜의 기록은 당시 설정과 관측을 설명합니다.

| 주제 | 안내 |
|---|---|
| 설치·센서 연결 | [SETUP](SETUP.md), [센서 포트](SENSOR_INPUT_PORT.md) |
| 전체 구성·인터페이스 | [아키텍처](ARCHITECTURE.md), [토픽](TOPICS.md) |
| Lattice 표시·주행 | [1단계](LATTICE_STAGE1.md), [추종](LATTICE_FOLLOW.md) |
| 합류·고속도로 | [합류 판단](MERGE_ADVISOR.md), [고속도로 표지판](HIGHWAY_SIGN_MODE.md) |
| 제어 | [Pure Pursuit/PID](CONTROL_PP_PID.md) |
| Camera-5 차선 시험 | [최신 카메라 안내](../experiments/camera1_center_follow/CAMERA5.md) |
| 신호·표지판 | [인식 모델](TRAFFIC_6CLASS_CAMERA.md), [정지선 FSM](TRAFFIC_LIGHT_FSM.md), [사용자 표지판](MORAI_LABELING_PARKING_SIGN.md) |
| 주차 | [주차 인지](PARKING_CAMERA_RECOGNITION.md), [자동 주차](AUTO_PARKING.md), [주차 프로젝트](../rear_parking/README.md) |
| 검증·개발 | [검증 안내](VALIDATION.md), [개발](DEVELOPMENT.md), [이번 저장 검사](../verification/project_snapshot_20261112/README.md) |
| 저장 범위·복원 | [REPOSITORY_SNAPSHOT](REPOSITORY_SNAPSHOT.md) |
| 이전 전체 저장 | [2026-11-11](CHECKPOINT_20261111.md), [2026-11-08](CHECKPOINT_20261108.md) |
| 과거 프로젝트 | [legacy](../legacy/README.md) |

`LANE_CAMERA1.md` 등 카메라 1번 차선 안내는 과거 기록입니다. 현재 차선 실행기는
5번 전용이며, 일반 카메라 영상 수신 기능과 구분합니다.
