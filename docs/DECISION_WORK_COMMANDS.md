# 판단 작업 명령

작업 폴더는 `~/morai_decision_ws`, 기준 브랜치는
`work/rolling-navigation-20261105` (`736019b`)다. 주차 코드는
`work/parking-camera-pose-fusion-20261105`와 `~/morai_ws`에 보존했다.

```bash
cd ~/morai_decision_ws
./decision.sh preview       # 지도·차량·라이다·후보경로 RViz, 수동 주행용 1단계 판단
./decision.sh status        # 노드와 판단 JSON 1회 확인
./decision.sh stop          # 현재 폴더에서 시작한 지도·라이다 세션 종료
./decision.sh drive         # 최신 Rolling 판단·실행기·자동 추종·RViz
```

`preview`는 차량 제어 노드를 만들지 않는 1단계 표시다. 최신 Rolling의
GLOBAL/APPROACH/AVOID/PROGRESS/RETURN 실행 판단은 `drive`에서 동작한다.
미리보기를 종료한 뒤 drive를 실행한다. drive의 기존 프로필은 최대 50km/h이며,
유효한 RViz 목적지/경유점 경로가 준비되면 자동으로 추종한다.

사용자 요청으로 `decision.sh drive`는 MORAI 판단 시험에서
`emergency_braking_enabled:=false`를 전달한다. 별도 실측 곡률 기반 제동기와
그 제동기의 수동 리셋 잠금이 비활성화된다. Rolling 경로의 충돌·차체·관측 검사,
실행기 경로 재검증과 속도 제한, 신호 정지, 상태/명령 누락 시 정지와 수동 정지는 유지한다.
따라서 경로가 막히거나 입력이 무효일 때는 여전히 정지할 수 있다.
독립 제동기를 다시 켜려면 세션 종료 후
`./decision.sh drive emergency_braking_enabled:=true`를 사용한다.
기본 미리보기와 원래 `run_lattice_follow.sh`의 기본 설정은 유지한다.

다른 터미널의 명령도 같은 폴더에서 실행한다.

```bash
./decision.sh pause         # /mgeo/stop: 차량 주행 정지, 세션 유지
./decision.sh start         # /mgeo/start: 조건을 만족할 때 주행 시작/재개
./decision.sh stop          # 지도·라이다·판단 세션 종료
./decision.sh build         # 수정 후 필요한 패키지 빌드
./decision.sh rviz          # RViz 창만 별도로 다시 열기
```

직접 ROS 명령을 사용할 터미널에서는 환경을 먼저 적용한다.

```bash
source ~/morai_decision_ws/decision_env.sh
ros2 topic echo /planning/decision_status --field data
ros2 topic echo /navigation/controller_status --field data
ros2 topic echo /safety/status --field data
```

ROS 도메인 23, LOCALHOST 검색, 큰 점군용 Fast DDS 설정과 이 폴더의
Velodyne 런타임을 사용한다. 상태 UDP 9094·LiDAR 2368을 다른 세션이 점유하면
중복 실행을 거부한다. MORAI 프로그램은 이 명령으로 종료하지 않는다.
이 작업용 명령은 카메라 창을 시작하지 않으며 현재 센서 장착 위치를 바꾸지 않는다.
신호등 영상 검출 없이 기존 drive 프로필의 MORAI UDP 신호 소스를 사용한다.

주요 수정 위치:

- `src/morai_navigation/morai_navigation/rolling_route_core.py`: Rolling 판단 단계와 경로 선택
- `src/morai_navigation/morai_navigation/lattice_route_planner.py`: 센서·전역 경로 연결과 판단 출력
- `src/morai_navigation/morai_navigation/local_path_executor.py`: 최신 관측 기반 실행 경로 검사
- `src/morai_bringup/config/lattice_follow.yaml`: 판단·실행·추종 설정

현재 카메라 원본 포트는 주차 때의 9092이고 이 브랜치의 전체 화면용 설정은 9212다.
카메라까지 다시 켤 때는 실제 MORAI 송신 포트를 먼저 맞춘다. 판단 작업에는
`run_all.sh` 대신 위의 전용 명령을 사용한다.

## 세팅 확인

2026-11-05: 이 폴더의 8개 패키지 빌드와 전체 pytest 1927 통과/58 건너뜀을 확인했다.
실시간 10초 미리보기에서 차량 상태 340회, 라이다 61회, 판단 77회를 수신했다.
차량 입력은 유효하고 라이다 상태는 OK, 판단 상태는 NORMAL이었다.
`/vehicle/control_cmd`, `/safety/safe_control_cmd` 발행자는 각각 0개였다.
이는 정지 장면의 입력·표시 확인이며 자동 회피·주행 성공 검증은 아니다.
실시간 확인은 도메인 23, 합성 회귀 검사는 별도 도메인 190에서 수행했다.
