# 저장 범위와 복원

2026-11-12 전체 저장 브랜치는 `work/project-snapshot-20261112`다.
11월 11일 전체 저장 이력과 이전 `legacy/`, 판단 작업 스크립트를 이어받고,
현재 작업 디렉터리의 활성 소스와 주차 프로젝트를 반영했다.

```bash
git clone --branch work/project-snapshot-20261112 https://github.com/lja8264-creator/lja8264_2026_programing-project.git morai_ws
cd morai_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

의존성과 센서 연결은 [설치 안내](SETUP.md)를 따른다. 저장소 경로를 바꾼 경우
센서·지도 설정에 남아 있는 로컬 절대 경로를 새 설치에 맞춘다.
MORAI 본체와 별도 라이선스 자료는 원래 설치 경로에서 준비한다.

## 포함

- 현재 ROS 소스·설정·지도 자료, Python/C#/셸 소스와 실행 명령.
- 배포 신호/표지판 모델과 주차 정책, 사용자 제공 주차장 표지판 자산.
- 차선 시험의 고정 입력 영상, 회귀 테스트와 선별한 날짜별 진단 요약.
- 과거 소스는 `legacy/`와 Git 이력에 보존한다.

## 로컬에 유지

- `build/`, `install/`, 로그, PID·잠금 파일, 가상환경과 캐시.
- 원시 ROS/UDP 녹화·점군·주행 JSONL, 크래시 덤프와 중복 소스 백업.
- 변환 학습 데이터셋, 주차 학습 실행/보고서, 학습 중간 체크포인트.
- 추출한 외부 실행 바이너리와 Simulator 본체, 인증정보.

배포 모델·고정 시험 영상은 위 실행 산출물 제외의 예외다.
차선 타이머 회귀 검사에 필요한 과거 `app.py` 한 파일도 작은 비교 fixture로 보존한다.
진단 요약에 언급된 원시 녹화·로컬 복원 백업 경로는 이 저장소에 없는 경우가 있다.

이번 원본 복사 검증의 SHA256 목록은
`verification/project_snapshot_20261112/source_manifest.json`에 있다.
업로드용 README·문서 목차·저장 규칙은 별도 정리 파일이며, 실행 코드는 원본 복사를
검증한 뒤 저장한다. 원본 작업 디렉터리와 실행 중인 프로세스에는 영향을 주지 않는다.
