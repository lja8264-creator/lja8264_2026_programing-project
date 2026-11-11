# 2026-11-12 저장본 검사

이번 작업은 현재 구현을 정리해 GitHub에 보존하는 작업이다. 검사 실패를 해결하기 위한
주행 코드 변경은 하지 않았다. 원본 작업 폴더와 실행 중인 프로그램도 변경하지 않았다.

## 결과

| 검사 | 결과 | 기록 |
|---|---|---|
| Camera-5 차선/타이머/자세·밝은 노면 및 박스 중복 제거 | **125 통과** | [출력](camera_and_box_tests.txt) |
| 기본 전체 `pytest -q` | `body_checked_local` import 오류로 수집 중단 | [출력](full_tests_initial.txt) |
| ROS launch 수집 플러그인을 끄고 나머지 검사 계속 | **2461 통과, 108 실패, 12 건너뜀, 수집 오류 4개, 경고 1개** | [전체 출력](full_tests_continued.txt) |
| 활성 Python 문법 / 루트 셸 문법 | **710파일 / 32스크립트 통과** | [결과](syntax_check.json) |
| 업로드 파일 인증정보 패턴 / 파일 크기 검사 | [결과](security_scan.json) | 패턴 검출은 자격증명 부재의 절대 보증이 아님 |

전체 검사는 성공하지 않았다. 수집 오류는 현재 `plan_contract.py`에 없는
`body_checked_local`, `returning_path`를 기존 회귀 검사가 import하면서 발생했다.
별도 진행한 검사에도 후보 인계·가속 설정·복귀 등에서 108개 실패가 남았다.
이 결과를 모두 오래된 테스트 탓으로 판단하거나 현재 주행이 정상이라고 설명하지 않는다.

## 명령과 환경

ROS 2 Jazzy와 기존 빌드의 생성 메시지 환경을 사용했다. Python 소스는 이번 저장본에서
불러왔다. 일반 검사 도메인은 187, 카메라/박스 검사는 188이며 LOCALHOST 검색을 사용했다.
실행 중인 MORAI 도메인 13에 합성 테스트를 연결하지 않았다.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=187 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1
unset ROS_STATIC_PEERS
python3 -m pytest -q
# 전체 수집 플러그인의 첫 import 실패 이후 나머지 실패 범위도 조사
python3 -m pytest -q -p no:launch_testing -p no:launch_ros --continue-on-collection-errors

export ROS_DOMAIN_ID=188
python3 -m pytest -q experiments/camera1_center_follow external/MORAI_LABELING_FINAL/test_box_selection.py
```

실제 MORAI 관측과 남은 차선 정지·그래픽 충돌 문제는
[체크포인트](../../docs/CHECKPOINT_20261112.md)에 별도로 기록했다.
소스 복사 SHA256은 [manifest](source_manifest.json)에 있다.
