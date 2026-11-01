# MORAI 단일 PC ROS 연결

run_map_obstacles.sh, run_navigation.sh, run_lidar.sh는 기본적으로
ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST와 ROS_DOMAIN_ID=13을 사용하고
외부 ROS_STATIC_PEERS를 제거합니다. 같은 도메인인 다른 실행의 상태/검출/
마커 삭제가 섞이던 현상을 막기 위한 프로젝트 실행 설정입니다.
MORAI 센서 UDP 입력 자체의 설정은 변경하지 않습니다.

rqt/토픽 CLI도 동일하게 실행합니다. 기존 SUBNET 기반 ROS CLI daemon은
다른 노드 목록을 캐시할 수 있으므로 --no-daemon을 사용하거나 같은 도메인의
daemon을 재시작합니다.

```bash
source /opt/ros/jazzy/setup.bash
source ~/morai_ws/install/setup.bash
export ROS_DOMAIN_ID=13
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
rqt --standalone rqt_topic
```

분산 ROS 연결이 의도된 경우에만 MORAI_DISCOVERY_RANGE=SUBNET으로
실행합니다. 이때 노드별 토픽 이름/namespace/도메인과 발행자 중복을 검증해야
합니다. LOCALHOST는 보안 인증이나 하드웨어 방화벽을 대체하지 않습니다.
