# 과거 morai_tools 실험 소스

현재 개발 중심은 루트의 `src/` ROS 2 Jazzy 패키지입니다. 이 폴더는 그 이전에 수행한 실험을 보존하며, 현재 바로 실행 가능한 별도 완제품으로 보장하지 않습니다. `COLCON_IGNORE`로 현재 빌드에서 제외했습니다.

| 폴더 | 이전 작업 |
|---|---|
| openplanner_runtime | ROS 1 Autoware.AI Runtime Manager·감독 프로세스·ROS 2 실행/종료 연계·ROS 1 실험 |
| autoware_transfer | MGeo/경로의 Lanelet2 변환·이전 경로 연결·상태/제어 브리지 실험 |
| autoware_runtime | 이전 Autoware ROS 2 실행 환경과 잠긴 패키지 정보 |
| mgeo_lanes / vector_map | MGeo 뷰어·벡터 지도 편집/변환·경로 계획 실험 |
| lidar | 이전 LiDAR 인지 실험 |
| camera | 원래 OpenCV 카메라/차선 실험 |
| tests | 이전 실험의 회귀 테스트 |

Runtime Manager에서 **ROS 2 구현은 유지하고 실행·종료만 제어하는 방식**을 다뤘습니다. 과거 설명에는 `Computing → MORAI ROS 2 Transfer` 항목이 등장하지만, 해당 항목이 현재 정리본의 `run_map_obstacles.sh`를 자동으로 가리키는 것은 아닙니다.

8GB 이상의 컨테이너 rootfs·설치 바이너리·빌드 폴더·중복 변환 지도·녹화 점군은 포함하지 않았습니다. 소스 내 예전 절대 경로와 외부 의존성은 역사적 맥락 그대로일 수 있습니다. 현재 구성을 사용하려면 루트의 실행 문서를 따르세요.
