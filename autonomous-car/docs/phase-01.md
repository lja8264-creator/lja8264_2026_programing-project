# Phase 1 — Python 전용 개발환경

직접 작성하는 인지·계획·제어 및 연동 코드는 Python으로 통일합니다.
ROS 2와 OpenCV 등 외부 프로그램 내부의 C/C++ 구현까지 제거한다는 의미는 아닙니다.
이번 단계는 기본 환경 확인까지입니다. 차량 명령을 보내지 않습니다.

## 현재 확인 결과 (2026-09-16)

| 항목 | 결과 | 필요한 이유 |
| --- | --- | --- |
| Ubuntu | 24.04.4 LTS | ROS 2 Jazzy 개발 기반 |
| 시스템 Python | /usr/bin/python3, 3.12.3 | ROS Python 바이너리와 버전 일치 |
| 프로젝트 Python | .venv/bin/python, 3.12.3 | 프로젝트 실행 환경 선택 |
| 기본 셸 Python | Conda 3.14.7 | 프로젝트 실행 전 환경 선택 필요 |
| Git | 2.43.0 설치 | 이후 코드 변경 이력 관리 |
| pip / venv | 설치됨 | 패키지 설치 / 가상환경 구성 |
| VS Code | 실행 파일 있음 | 편집·중단점 디버깅용, GUI 실행은 미검증 |
| 기존 pytest | 11 passed | 기존 알고리즘 회귀 확인 |

프로젝트는 아직 Git 저장소가 아닙니다. GitHub 연결은 Phase 2에서 진행합니다.
현재는 필요한 기본 도구가 있어 추가 시스템 설치가 필요하지 않습니다.

## 지금 실행할 명령

```bash
cd ~/autonomous-car
source .venv/bin/activate
python scripts/check_environment.py
python -m pytest -q
```

모든 필수 항목이 PASS이고 테스트가 통과하면 Phase 1 완료입니다.
환경 검사는 센서 수신이나 MORAI 연결 성공을 의미하지 않습니다.
활성화를 생략하려면 `.venv/bin/python scripts/check_environment.py`로 실행합니다.

## 파일 구성과 편집기

```text
autonomous-car/
├── .venv/                       # 기존 Python 3.12 환경
├── .vscode/settings.json        # 인터프리터 및 pytest 선택
├── scripts/check_environment.py # 읽기 전용 환경 검사
├── src/autonomous_car/          # 기존 알고리즘 및 인터페이스
├── tests/                       # 기존 단위 테스트
└── docs/phase-01.md
```

`code ~/autonomous-car`로 폴더를 엽니다. Python 확장이 설치되어 있다면
명령 팔레트의 `Python: Select Interpreter`에서 `.venv/bin/python`을 선택합니다.
이미 다른 인터프리터를 선택했던 편집기는 기본 설정만으로 바뀌지 않을 수 있습니다.

## 새 Ubuntu에서만 필요한 설치 방법

현재 PC에서는 실행할 필요가 없습니다. 재구축 시 아래 패키지를 설치합니다.
Git은 이력 관리, venv는 가상환경 생성, pip는 Python 의존성 설치에 필요합니다.

```bash
sudo apt update
sudo apt install git python3-venv python3-pip
```

프로젝트 폴더에 `.venv`가 없는 경우에만 다음을 실행합니다.
`--system-site-packages`는 나중에 apt로 설치한 ROS Python 패키지를 사용하기 위한
설정입니다. 시스템 패키지가 보이므로 완전히 격리된 환경은 아닙니다.

```bash
cd ~/autonomous-car
/usr/bin/python3 -m venv --system-site-packages .venv
.venv/bin/python -m pip install -e . pytest
```

## 문제 해결

| 증상 | 해결 |
| --- | --- |
| Python 3.14 또는 3.11로 실행됨 | `.venv/bin/python`을 명시적으로 사용 |
| 가상환경 검사 FAIL | 프로젝트 폴더에서 `source .venv/bin/activate` 실행 |
| No module named pytest | `.venv/bin/python -m pip install pytest` |
| externally-managed-environment | 시스템 pip 대신 `.venv/bin/python -m pip` 사용 |
| ensurepip / venv 없음 | `sudo apt install python3-venv` 후 환경 생성 |
| ROS import 오류 | Phase 4에서 ROS setup과 Python 버전을 함께 확인 |

## 이후 진행 순서

1. Phase 2: Git 초기화, 제외 파일 검토, GitHub 저장소 연결.
2. Phase 3: Python 의존성 정의와 디버깅 구성.
3. Phase 4: ROS 2 Jazzy, Python 노드와 메시지 경계, launch 및 통신 테스트.
4. Phase 5: MORAI 버전·브리지 확인, 센서 수신 및 제어 인터페이스 검증.
5. Phase 6–8: 인지, 규칙 기반 계획, PID·Pure Pursuit·Stanley 구현과 테스트.
6. Phase 9–10: 통합 테스트, 시뮬레이터 테스트 분리, GitHub Actions와 개발 규칙.
7. Phase 11: 알고리즘·테스트용 Docker와 호스트 시뮬레이터 통합.

이는 진행 예정이며 이번 단계에서 전체 자율주행 시스템을 구현한 것은 아닙니다.

## 공식 문서 확인

- [ROS 2 Jazzy Ubuntu 지원](https://docs.ros.org/en/jazzy/Installation/Alternatives/Ubuntu-Install-Binary.html): Ubuntu 24.04 지원.
- [ROS Python 환경](https://docs.ros.org/en/jazzy/How-To-Guides/Using-Python-Packages.html): 배포 바이너리와 Python 인터프리터 호환이 필요.
- [MORAI 설치 문서](https://help-morai-sim-en.scrollhelp.site/morai-sim-standard-en/installation-and-setup): 요구사항 표는 Ubuntu 16.04/18.04를 기재하므로 24.04 공식 지원을 이 문서만으로 확정하지 않음.
- [MORAI 공식 ROS 2 예제](https://github.com/MORAI-Autonomous/MORAI-Example-ROS2): 연동 단계에서 실제 설치 버전과 대조할 자료. 로컬 브리지를 공식 패키지와 동일하다고 간주하지 않음.
