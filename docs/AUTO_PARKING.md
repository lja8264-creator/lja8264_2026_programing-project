# RViz 입구 좌표로 전환하는 자동 주차

## 실행과 입구 등록

사용한 센서 프리셋 사본은 `config/parking_sensor_last.json`에 포함했다. MORAI에서 이 파일을
불러오면 같은 센서 구성을 재현할 수 있다. 설치 경로가 다르면 `config/auto_parking.json`의
`sensor_file`도 실제 프리셋 경로로 맞춘다. 입구 좌표와 실행 중 기록은 저장소에 포함하지 않는다.

```bash
cd ~/morai_ws
./run_auto_parking.sh --preview
```

기본값은 미리보기다. 지도·차량 상태·실제 LiDAR·기존 주차선 인식을 연결하고 경로와
제어 의도를 표시하지만 MORAI 제어 포트로 차량 명령을 보내지 않는다.
다른 주행 세션이 실행 중이면 먼저 그 세션을 종료한다. 별도로 실행한 카메라는 재사용한다.

정차 상태에서 RViz 상단 **Publish Point**로 주차장 입구 한 점을 찍는다.
`/parking/entrance`의 `PointStamped`를 받아 `mgeo_local` 좌표와 현재 지도 ID로 저장한다.
지금 구성은 MORAI KATRI 지도 ID 1, 미터 단위다. 도로명 주소를 임의로 시뮬레이터
좌표로 해석하지 않는다. 사용자 선택에 따라 RViz의 입구 좌표를 사용한다.

저장 파일은 `~/.ros/morai_parking/entrance.json`이며 재실행해도 유지된다.
다른 지도 ID에서는 재사용하지 않는다. 새 입구를 찍으면 이전 입구를 대체한다.
일반 주행 목적지도 이 점으로 설정한다. 시작 차로 방향이 맞지 않거나 도로 그래프에서
연결되지 않으면 기존 도로 플래너의 실패 이유를 표시하고 주행을 시작하지 않는다.

실제 MORAI 제어를 활성화하는 별도 실행 옵션은 다음과 같다.

```bash
./stop_auto_parking.sh
./run_auto_parking.sh --drive
```

일반 도로 경로가 유효하면 기존 `/mgeo/start`를 요청해 입구로 접근한다. 입구 3 m 안에서
서로 다른 차량 관측 2회가 확인되면 주차 모드가 소유권을 가져온다. 정지 후 0.4초를 확인하고
보이는 칸을 탐색한다. 모드 전환 반경과 차량 제원은 `config/auto_parking.json`에 있다.

종료는 실행 터미널의 Ctrl+C 또는 `./stop_auto_parking.sh`다. 자신이 시작한 프로세스 그룹만
정리하고, 실제 명령을 보내던 최종 송신기는 정지 명령 후 닫는다. 별도로 실행했던 카메라는
종료하지 않는다. RViz를 닫으면 함께 실행한 주차·주행 스택도 종료된다.

## 동작 순서

`NORMAL → ENTRY_BRAKE → SEARCH → PLANNING → FOLLOW → FINALIZE → PARKED`

- `NORMAL`: 기존 도로 주행. 도로 목표는 저장한 입구이며, 차로 방향·연결성 검사를 유지한다.
- `ENTRY_BRAKE`: 일반 추종기의 `/mgeo/stop`을 요청하고 차량 정지를 확인한다.
- `SEARCH`: 반복 확인한 완전한 주차선 형태만 사용한다. 부분 검출은 주차 목표로 쓰지 않는다.
  새 LiDAR 관측으로 빈 공간이 확인되고 차체와 여유 공간이 맞는 칸을 입구 거리순으로 고른다.
  보이는 유효 칸이 없으면 정지한 채 탐색한다. 주차장 전체를 자율 순회하는 탐색은 포함하지 않는다.
- `PLANNING`: 선택한 칸을 지도 좌표에 고정하고 전체 차체의 충돌·가시성을 검사한다.
  Bicycle 모델의 Hybrid A*와 후진 원호 연결을 사용하며, 마지막 1.5 m는 직선 후진으로 정렬한다.
  막힌 목표는 잠시 제외해 다른 가까운 유효 칸도 시도한다.
- `FOLLOW`: 저속 전후진 경로 추종. 주차 속도는 최대 0.5 m/s, 일반 접근 프로필은 최대 15 km/h다.
  방향 전환점에서는 완전히 정지한 뒤 기어를 요청하고 실제 상태 패킷의 기어 응답을 기다린다.
- `FINALIZE`: 위치·방향 오차와 차체 전체가 칸 안에 들어왔는지 검사하고 정차·P기어 응답을 확인한다.
- `PARKED`: P기어와 제동을 유지한다. 자동으로 기존 도로 명령에 소유권을 돌려주지 않는다.

입구 반경에 들어왔다는 이유만으로 빈칸·공간 확인을 생략하지 않는다. 모드 전환 이후
위치가 갑자기 재배치되거나 지도가 바뀌면 현재 주차 경로를 취소하고 제동한다.

```bash
ros2 service call /parking/cancel std_srvs/srv/Trigger '{}'
ros2 service call /parking/reset std_srvs/srv/Trigger '{}'
```

취소 후에는 정지 상태를 유지한다. 정차 상태에서 reset하면 일반 도로 모드로 돌린다.
같은 입구에서 반복 실행되지 않도록 반경 밖으로 나간 뒤 다시 진입해야 자동 전환한다.

## 좌표 보정과 빈칸 판단

기존 인식 화면의 지면 좌표는 z=0 가정에 따른 추정치다. 주차 제어는 그 좌표를 그대로 쓰지 않는다.
기본 MORAI 구성에서는 `parking_sensor_last.json`의 카메라 내부 파라미터·장착 위치·회전과
현재 LiDAR에서 맞춘 지면 평면의 교점으로 영상 꼭짓점을 다시 계산한다. 센서 파일 해시가
인식 노드와 일치해야 한다. 이것은 **시뮬레이터 센서 설정 기반 보정**이며 실제 계측점으로
외부 검증한 보정과 구분된다. 모델 오차가 없거나 모든 장면에서 정확하다는 보장은 아니다.

2026-11-05 실제 지면 절편은 차량 기준 약 -0.33 m였다. 이를 z=0으로 가정하면 칸의 거리와
크기가 축소된다. 실제 차량 상태에서 길이 4.47 m, 폭 1.82 m, 축간거리 2.70 m도 수신했다.
설정과 실제 제원이 0.12 m 넘게 다르면 주차 주행을 보류한다.

LiDAR 점은 동일한 센서 파일의 장착 좌표로 변환한다. 지면과 장애물을 나누고, 각 방향의
가장 가까운 장애물에서 광선을 막아 가려진 곳을 빈 공간으로 지우지 않는다.
격자는 `free=0 / occupied=100 / unknown=-1`이며 관측하지 못한 곳은 경로에서 막힌 것으로 쓴다.
칸 내부가 98% 이상 관측된 빈 공간이고 점유 셀이 없어야 `FREE` 후보로 사용할 수 있다.
새 LiDAR 자료 없이 비어 있는 장애물 목록만으로 빈자리로 판정하지 않는다.

영상은 호스트 디코드 시각, 차량·LiDAR는 호스트 수신 시각을 사용하므로 완벽한 노출 동기화는 아니다.
차량 위치 이력에서 영상·스캔 시각의 자세를 보간해 지도 좌표로 변환한다. 정지 상태에서 목표를
선정하고 저속으로 실행한다. 차체 여유·격자 팽창은 오차를 줄이는 보조이며 검증을 대체하지 않는다.

다른 카메라 모델이나 실측 보정값을 쓸 경우 `use_simulator_sensor_preset=false`로 설정하고,
카메라별 픽셀↔차량 지면 대응점으로 보정 파일을 만든다. 피팅점 최소 6개와 서로 다른 검증점
최소 4개가 필요하며 검증 최대 오차는 0.1 m 이하여야 한다.

```bash
source /opt/ros/jazzy/setup.bash
source ~/morai_ws/install/setup.bash
python3 tools/calibrate_parking_camera.py \
  --sensor-file /path/to/parking_sensor_last.json \
  --measurements /path/to/measured_camera_points.json
ros2 service call /parking/reload_calibration std_srvs/srv/Trigger '{}'
```

대응점 JSON 키는 `camera`, `fit_pixels`, `fit_vehicle`, `validation_pixels`,
`validation_vehicle`, `ground_plane=[a,b,c]`다. 지면은 `z=a*x+b*y+c`다.
보정 시의 지면과 현재 지면이 달라지면 고정 호모그래피를 사용하지 않는다.

## 제어 소유권과 ROS 인터페이스

기존 도로 제어기는 전진 D기어를 사용한다. 이를 주차용 후진 제어와 동시에 MORAI에 보내지 않는다.
새 실행기는 기존 보호 제어기의 목적 포트를 **로컬 19093**으로 바꾸고, 주차 모드 노드만
최종 9093 포트로 전송한다. 일반 주행 때는 검증된 도로 명령을 전달하고 주차 모드 때는 무시한다.
실제 제어 전 보호 제어기의 `command_port`가 이 프록시를 가리키는지 ROS 파라미터로 확인한다.
기존 lattice 구현과 공용 `VehicleControl` 메시지 형식은 바꾸지 않았다.

MORAI 기어 값은 P=1, R=2, N=3, D=4다. 후진은 음수 속도 명령을 기존 전진 제어기에 넣는 대신
R기어와 양수 속도 크기를 사용한다. [MORAI UDP 프로토콜](https://help-morai-sim-en.scrollhelp.site/morai-sim-standard-en/udp-network-settings)

| 토픽 | 의미 |
|---|---|
| `/parking/entrance` | RViz 입구 PointStamped, mgeo_local |
| `/parking/mission_status` | 모드·이유·선택 칸·센서 유효 상태·제어 소유권 JSON |
| `/parking/mode` | 현재 모드와 parking_active |
| `/parking/control_preview` | 전후진 기어·속도·조향·정지 의도, 실제 전송 여부와 구분 |
| `/parking/local_grid` | 관측한 주차 격자, OccupancyGrid |
| `/parking/path` | 선택한 지도 좌표 주차 경로 |
| `/parking/mission_markers` | 입구 반경·현재 모드·선택한 칸 |
| `/vehicle/parking_telemetry` | 실제 수신 패킷의 기어·차체 제원·원본 수신 시각 |

카메라 창의 보라색 `TARGET PREVIEW`는 가까운 주차선 후보다. 실제 빈칸·차체 크기·경로를
검사해 고정한 **주차 모드 목표**는 RViz의 선택 칸과 `/parking/mission_status.selected_slot`을 본다.
격자 표시 토픽은 준비되어 있지만, 이 PC의 RViz indexed-map GLSL 오류 때문에 격자 화면은 기본 비활성화다.
입구·선택 칸·주차 경로 표시는 별도 마커를 사용한다.

## 검증과 현재 한계

```bash
source /opt/ros/jazzy/setup.bash
source ~/morai_ws/install/setup.bash
ROS_DOMAIN_ID=189 pytest -q tests/test_auto_parking.py
ROS_DOMAIN_ID=190 python3 tools/validate_auto_parking.py
```

단위 테스트는 입구 중복 시각·지도 변경·재배치·가려진 빈 공간·미관측 영역·후진 곡률·
기어 정지와 응답·차체 수용·제동과 프록시 소유권을 검사한다. 네트워크 송신 검사는
메모리 캡처를 사용하며 MORAI에 차량 명령을 보내지 않는다.

주차 전용 테스트 31개, 전체 테스트 2,097개가 통과했다. 주차 합성 ROS 통합 검증은
격리 도메인 190에서 약 17초 만에 `FINALIZE→PARKED`와 P기어 확인까지 완료했고,
MORAI로 보낸 차량 패킷은 0개였다. 이는 합성 Bicycle 모델 결과다.

별도 ROS 합성 환경은 실제 토픽으로 차량 상태·LiDAR 지면·카메라 칸 관측을 발행하고,
생성한 제어 의도로 Bicycle 모델을 움직여 주차 완료와 P기어 확인까지 검사한다.
라이브 도메인 13에서는 실행을 거부한다. 결과는
`verification/auto_parking/synthetic_end_to_end.json`에 저장된다.

실제 MORAI에서 확인한 것은 입구 좌표 저장, 지도·차량·LiDAR 수신, 지면 격자와 보정 입력,
미리보기 실행이다. 합성 모델 검증을 실제 MORAI 차량의 후진 주차 완료 검증으로 해석하면 안 된다.
현재 시작 차량 방향은 가까운 지도 차로 방향과 약 173도 차이가 나 일반 경로가 생성되지 않았다.
해당 조건을 임의로 무시해 역방향 차로 경로를 만들지 않는다. 실제 실행은 유효한 시작 차로·
접근 경로와 관측 가능한 빈칸이 있는 상태에서 확인해야 한다.

실행기 종료도 검증했다. `stop_auto_parking.sh`로 자신이 실행한 지도·LiDAR·주차 프로세스를
정리한 뒤 UDP 9094/2368/19093 포트가 해제되고 기존 카메라가 유지되는 것을 확인했다.
