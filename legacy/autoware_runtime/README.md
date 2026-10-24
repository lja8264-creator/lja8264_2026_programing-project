# 로컬 Autoware 실행 환경

## Autoware 시각화 창

```bash
/home/a/morai_tools/autoware_runtime/view.sh
```

Autoware 지도, 경로 마커, localization, pointcloud 토픽을 보는 RViz 창을 엽니다.
이 명령은 시각화만 실행합니다. 지도 로더와 Mission Planner 등을 시작하지 않습니다.
해당 노드가 실행되지 않으면 화면이 비어 있거나 `map` TF 오류가 표시됩니다.
목적지 요청은 아래 `practice1.py autoware --goal ...` 명령을 사용합니다.

Ubuntu 24.04 / ROS 2 Jazzy용 공식 APT 패키지 112개를 이 폴더의
`root`에 설치했습니다. 다운로드 파일은 APT 인덱스의 SHA256으로 검증했습니다.
정확한 버전과 다운로드 주소는 `packages.lock.json`에 있습니다.
시스템 패키지는 변경하지 않았습니다.

`practice1.py autoware`는 `env.sh`를 자동으로 불러옵니다.

```bash
python3 /home/a/morai_tools/__pycache__/camera/practice1.py autoware --goal 100 200 0 90
```

위 좌표는 입력 형식 예시이며 현재 MORAI 맵의 유효한 목적지로 확인된 값이 아닙니다.
일반 ROS 도구를 사용할 때에는 다음 명령을 먼저 실행합니다.

```bash
source /home/a/morai_tools/autoware_runtime/env.sh
ros2 node list
ros2 service list
```

## 확인된 상태

- `autoware_adapi_v1_msgs` import 및 ROS 타입 지원 로딩 성공.
- Mission Planner, default AD API, map loader, map projection loader 패키지 설치.
- practice1에서 자동 환경 설정 후 서비스 연결 단계까지 실행 확인.
- 현재 `/api/routing/set_route_points` 서버는 실행되지 않았음.
- 현재 MORAI 맵과 일치하는 Lanelet2 지도 및 좌표 변환은 확보하지 못했음.

따라서 아직 실제 경로 계획이나 차량 자율주행이 완료된 상태는 아닙니다.
다음 구성에 필요한 입력은 MORAI 맵 이름, 해당 Lanelet2 `.osm`과
projection 정보, MORAI 위치와 지도 좌표 사이의 대응입니다.
기존에 기록한 경로 CSV는 Lanelet2 도로 지도를 대체하지 않습니다.
경로 계획 이후에도 MORAI로 명령을 보내는 차량 제어 연결이 필요합니다.
