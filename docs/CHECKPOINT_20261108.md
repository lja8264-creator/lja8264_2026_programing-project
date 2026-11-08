# 2026-11-08 작업 저장 상태

`/home/a/morai_ws`에서 작업한 현재 소스·설정·테스트를 저장한 체크포인트입니다.
기준 브랜치는 `work/decision-restored-20261105`이며 실행 중인 원본 워크스페이스를
이동하거나 덮어쓰지 않고 별도 체크아웃에서 저장했습니다.

## 포함한 변경

- Lattice 후보 선택 유지, 근거리 회피, 차체 검사에 따른 글로벌 경로 복귀.
- 신호 정지 감속 1.8m/s²·응답 여유 1초, 순항 목표 60km/h.
- 최소/최대 지역경로 창 50/100m, 목표 속도 상승률 3m/s²,
  실제 차량 인터페이스 가속·감속 한도 2m/s².
- 완만한 곡선과 급커브를 구분하는 속도 계산, 실제 선택 곡선의 급커브 미리보기.
- 비동기 곡선 계산, 실행 경로 인계·유지, 소진된 곡선 캐시의 우선권 해제,
  계산 성공 뒤 다음 연결 계산의 불필요한 재시도 대기 제거.
- 신호등·카메라·주차 관련 현재 소스와 센서 JSON 설정도 함께 보존.

## 실행

Ubuntu 24.04, ROS 2 Jazzy, Python 3.12 환경을 사용합니다.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
./run_lattice_follow.sh
```

경유점을 지정한 다음 `/mgeo/start`를 호출하는 방식입니다.
구체적인 실행·현재 제어 설정은 [LATTICE_FOLLOW.md](../LATTICE_FOLLOW.md)를 확인하세요.
MORAI용 follow 스크립트의 비상제동·잠금 비활성화 설정은 기존 사용자 요청 상태를
그대로 저장했습니다. 해당 상태를 일반 차량의 안전 검증 결과로 해석하지 않습니다.

## 검증 범위와 남은 문제

최종 회전교차로 수정 관련 회귀 검사 153개와 `morai_navigation`, `morai_bringup`
빌드가 통과했습니다. 이번 업로드 체크아웃의 전체 테스트 결과는
[pytest_upload_20261108.txt](../verification/pytest_upload_20261108.txt)에 있습니다.

전체 검사는 **2375 통과·8 실패·12 건너뜀**으로 끝났습니다. 이 중 주차 재생
fixture 1건은 업로드 준비 중 누락된 자료를 추가한 뒤 해당 검사 통과를 확인했습니다.
나머지 **7건은 미해결 상태로 보존**했습니다. 50km/h 상한을 전제한 검사 2건,
만료된 새 제안의 처리에 관한 검사 3건, 지연 응답에서의 코너 추종 오차 검사
2건입니다. 이 업로드는 전체 테스트가 통과한 완성본이 아닙니다.
[fixture 재검사](../verification/pytest_upload_fixture_recheck_20261108.txt)와
[검증 요약](../verification/upload_validation_20261108.json)을 함께 확인하세요.

실제 회전교차로 출구에서 정지한 입력과 소진 캐시를 테스트 fixture로 보존했습니다.
실행 중인 계획 노드 수정 후 약 22m를 이동해 목적지에 도착했습니다.
전체 곡선이 채택된 뒤에는 추가 경로 단절이 기록되지 않았지만, 채택 전에는
짧은 실행 경로의 반복 단절이 남았습니다. 마지막 재시도 대기 제거와 작업 예산
4초 설정 후의 구간 전체 재주행은 아직 확인하지 못했습니다.
60km/h 도달은 단순 모델에서 확인했으며 이번 실제 주행에서 확인한 결과는 아닙니다.

[실제 주행 결과](../verification/roundabout_live_stop_20261108/live_result.json),
[최종 수정·검증 범위](../verification/roundabout_live_stop_20261108/manifest.json)를 참고하세요.

빌드 산출물, 가상환경, 모델 가중치, 학습 데이터와 대용량 실행 로그는 업로드에서
제외했습니다. 선택적인 원본 재생 스트림 제외 목록은
[upload_exclusions_20261108.json](../verification/upload_exclusions_20261108.json)에 있습니다.
원본 자료는 `/home/a/morai_ws`에 유지했습니다.
