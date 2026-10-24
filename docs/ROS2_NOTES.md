# ROS 2 학습 기록과 오류 해결

## 배포판과 환경

Humble과 Jazzy는 다른 ROS 2 배포판입니다. 현재 개발 환경은 Jazzy이므로 존재하지 않는 `/opt/ros/humble/setup.bash`를 source하면 안 됩니다. `humble`이라는 alias를 정의했다고 Humble이 설치되는 것도 아닙니다.

`~/.bashrc` 열기:

```bash
code ~/.bashrc
# 또는
nano ~/.bashrc
```

`code~/.bashrc`처럼 명령과 경로를 붙이면 다른 명령으로 해석됩니다.

```bash
alias sb='source ~/.bashrc && echo "bashrc is reloaded"'
alias jazzy='source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=13 && echo "ROS Jazzy is activated!"'
alias moraiws='source /opt/ros/jazzy/setup.bash && source ~/morai_ws/install/setup.bash && export ROS_DOMAIN_ID=13'
```

alias 정의의 `=` 앞뒤에 공백을 넣지 않습니다. 처음 등록한 뒤에는 `sb`도 아직 없으므로 먼저 `source ~/.bashrc`를 직접 실행해야 합니다. 활성화 문구는 ROS가 자동으로 출력하는 것이 아니라 `echo`로 작성한 문구입니다. 새 저장소 위치를 작업공간으로 쓴다면 alias의 경로도 그 위치로 바꿉니다.

`ROS_DOMAIN_ID`는 같은 네트워크에서 ROS 2 노드가 발견되는 그룹을 구분합니다. 보안 경계나 암호화 기능은 아닙니다.

## 패키지·노드 생성

```bash
mkdir -p ~/morai_ws/src
cd ~/morai_ws/src
ros2 pkg create --build-type ament_python --node-name vehicle_state_publisher morai_vehicle_interface
```

- `ament_python`을 `ament_py thon`처럼 나누지 않습니다.
- 옵션은 `--node-name`, `--node_name`이 아닙니다.
- 패키지 하나에 publisher·subscriber 등 노드 여러 개를 둘 수 있습니다.
- 새 Python 실행 파일은 `setup.py`의 `console_scripts`에 등록하고 다시 빌드해야 합니다.
- 메시지는 rosidl 생성이 필요하므로 별도 `ament_cmake` 인터페이스 패키지로 분리했습니다.

## 빌드·실행

```bash
cd ~/morai_ws
colcon build
source install/setup.bash
ros2 pkg executables morai_vehicle_interface
ros2 run morai_vehicle_interface vehicle_state_publisher
```

`ros2 run 패키지명`만 입력하면 실행 파일이 빠져 오류가 납니다. 자동 완성은 Tab을 사용하며 목록 조회는 `ros2 pkg executables 패키지명`입니다. 실행명은 파일명과 반드시 같지는 않고 entry point가 정합니다.

`No executable found`는 실행명·entry point·빌드·source 상태를 확인합니다. `Unknown package`도 메시지 빌드 성공 여부와 올바른 workspace source부터 확인합니다. msg를 바꾸면 생산자·소비자 모두 재빌드·재시작해야 합니다.

## 자주 발생한 오류

| 오류 | 원인과 조치 |
|---|---|
| `/opt/ros/humble/setup.bash: No such file` | 설치된 Jazzy 환경을 source |
| `python3-colcon-common-extenstions` 패키지 없음 | `extensions` 철자 확인 |
| `sb: Command not found` | alias 문법 확인 후 `.bashrc` 직접 source |
| `/turtle`/pose` InvalidTopicName | 백틱 오타를 `/turtle1/pose`로 수정 |
| `tree: Command not found` | `sudo apt install tree` 또는 `find` 사용 |
| TODO license 경고 | 코드 생성 실패는 아니지만 배포 전 실제 라이선스 결정 필요 |
| rqt_graph가 비어 있음 | 노드 실행·도메인·환경 source·실제 pub/sub 연결 확인 |
| src에서 실수로 build | 생성된 src/build, src/install, src/log만 확인 후 정리; 원본 패키지 삭제 금지 |

Python 편집기의 빨간 줄은 미해결 import/환경 선택일 수도 있고 실제 오류일 수도 있습니다. ROS 환경을 source한 터미널에서 실행 결과와 traceback으로 확인해야 합니다.
