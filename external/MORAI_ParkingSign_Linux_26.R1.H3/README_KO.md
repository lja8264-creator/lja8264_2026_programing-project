# 주차장 표지판 다른 PC에 설치

대상: **Linux MORAI SIM 26.R1.H3 (`v.R1.260701.H3`)**.
Windows 및 다른 MORAI 버전에는 이 압축파일을 설치하지 마세요.
다른 PC에 Unity나 ROS 설치는 필요하지 않습니다. Python 3와 정상 사용 가능한 MORAI 라이선스가 필요합니다.
라이선스나 계정 정보는 포함하지 않습니다.

1. 압축파일을 다른 컴퓨터로 옮겨 풀고 해당 폴더에서 터미널을 엽니다.
2. MORAI Simulator를 종료합니다. Launcher는 열어도 됩니다.
3. 아래 경로를 **그 컴퓨터의 MoraiLauncher_Lin_Data 경로**로 바꿉니다.

```bash
python3 install.py "/설치경로/MoraiLauncher_Lin_Data"
python3 install.py "/설치경로/MoraiLauncher_Lin_Data" --install
```

첫 명령은 검사만 하고, 두 번째 명령이 설치합니다.
파일 해시와 버전을 확인하고 기존 파일을 백업한 다음 설치합니다.
다른 Extra 객체가 이미 설치되어 있으면 공용 manifest 충돌을 피하기 위해 중단합니다.
센서 저장 파일과 시나리오는 변경하지 않습니다.

Simulator를 실행하고 객체 편집의 Extra 목록에서 `parking_sign.obstacle`을 선택해 배치합니다.
표지판 크기는 폭 1.5 m, 전체 높이 2.25 m이며 흰 바탕/검정 P·PARKING 글씨입니다.
물리 이동과 회전을 고정하며 편집 도구로 위치는 바꿀 수 있습니다.
기존에 저장한 시나리오의 배치 위치는 포함되지 않으므로 새 PC에서 직접 배치해야 합니다.

설치 출력에 표시된 백업 경로로 복구할 수 있습니다. Simulator를 먼저 종료하세요.

```bash
python3 install.py "/설치경로/MoraiLauncher_Lin_Data" --restore "/출력된/백업경로"
```

번들 4개와 자체 호환 DLL, 시작 설정 등록을 포함합니다. MORAI 원본 DLL은 포함하지 않습니다.
자체 호환 모듈은 비공식이며 버전 한정입니다. 타 PC의 실제 표시·배치는 아직 확인되지 않았습니다.
현재 번들은 기존 PC에서 사용한 파일입니다. 격리 Unity 검증 이력과 실제 MORAI 동작 검증은 별개입니다.
