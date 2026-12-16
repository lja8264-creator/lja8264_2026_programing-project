# 기존 PPO로 MORAI 직접 구동

2026-11-15 현재 모델·실행은 [MORAI_POLICY_UPDATE.md](MORAI_POLICY_UPDATE.md)를 참조한다.
아래는 2026-11-09의 이전 구성과 실제 시험 기록이며, 현재 모델·학습 상태를 뜻하지 않는다.

최신 변경: **11개 칸·61입력·다른 칸 진입 금지·실시간 PPO 직접 제어**. 일반 `--active`도 이제 PPO 직접 모드다. [BOUNDARY_PPO.md](BOUNDARY_PPO.md). 아래 기록은 이전 구성의 이력을 포함한다.

2026-11-09 사용자의 실제 실행 요청에 따라 학습 대기/미리보기에서 끝내지 않고,
저장된 `parking_direct_ppo_v1/checkpoint_683606`을 복사·고정해 실제 MORAI 명령을 보냈다.
주차 목표는 기존에 선택된 `angled_04`를 유지했다.

## 후진 출발 수정 (추가)

후진 시작의 `VELOCITY_SIGN_MISMATCH`를 수정하고 실제 재시험했다. 강제 P→D→R
초기화를 없애 PPO가 실제 P 관측에서 R을 선택하게 하고,기어 응답 후1초 제동 유지,
조향 안정 확인,0.10m/s 출발 및 실제 방향 확인 후 속도 상승을 적용한다.
원래 반대 방향0.04m/s 중단 기준은 유지한다. 새 실제 시험은 P→R로 시작해8.09m 이동,
44.70초/PPO76회 판단을 수행했다. 출발 부호 오류는 없었고 최종 지도 경계 감시로
P 정지했다. 주차 완료는 아니다. 상세: [수정 및 검증](reports/direction_fix_v1/NOTES.md).

## 이전 실제 결과

- **주차 실패.** 약1.47m의 측정 이동 후 `PPO_BRAKING_SWEEP_OUTSIDE_MAP`으로 정지했다.
- PPO 조향/속도 판단17회,알고리즘 자세 잡기0회. 경로 추종기와 HandoffGate는 없다.
- 목표 속도 명령 상한0.25m/s,실제 측정 최고0.36744m/s. 명령과 실제 속도를 구분한다.
- 실제 실행 경과15.54초,초기 이동/제동 pilot 통과,재관측1회,watchdog fallback0.
- 제동 후 P 응답 확인. 별도 수신 검사에서 실제 속도약1.8e-7m/s,
  차체 전체가 주행 영역 안에 있음을 확인했다. 목표 위치 오차약9.91m이므로 주차 성공이 아니다.
- 원본: `reports/ppo_live_v1/active/summary.json`, `events.jsonl`, `actual_audit.json`.
  실패한2D 재생도 `report.json`/`trajectory.json`에 보존했다.
- 정규화 통계는 갱신하지 않았다. 학습과 시험의 가중치가 섞이지 않도록 복사한 모델로 구동했다.
- MORAI 엔진 충돌 이벤트·카메라 인식 주차는 이번 시험의 검증 범위 밖이다.

## 실행

```bash
cd /home/a/morai_ws
# 현재 저장 완료된 최신 모델을 고정하고,실제 상태 수신→모델 재생→입력 점검→PPO 구동
./rear_parking/scripts/run_morai_ppo.sh --active --target angled_04
# --active를 빼면 실제 차량 명령 없는 점검
./rear_parking/scripts/run_morai_ppo.sh --target angled_04
# RViz 칸 클릭으로 같은 PPO 직접 구동 실행
./rear_parking/scripts/start_morai_parking_rviz.sh --ppo-active
# PPO 예상 동작만 보기
./rear_parking/scripts/start_morai_parking_rviz.sh --ppo-only
```

기존 RViz 창은 종료하고 하나만 실행한다. 실제 구동은 `mode=ppo_active`다.
`--active`만 쓰는 기존 RViz 모드는 이전 혼합 제어이므로 PPO 단독 모드와 구별한다.
새 PPO 모드는 파란 알고리즘 경로를 생성하지 않고 보라색 PPO 예상 궤적만 표시한다.
그 궤적의 방향/위치를 따라가게 하는 제어기는 없다. 실제 매0.5초의 관측으로 PPO를 재호출한다.

## 실험 구동의 의미와 제한

이 모드는 원래 연결 경로의 성공 증명서를 위조하지 않는다. 별도
`ppo_only_experimental_replayed` 보고서에서2D 실패를 그대로 기록하고,
**성공 보장이 없는 MORAI 저속 시험**을 허용한다. 기존 혼합 제어의 성공 검증 조건은 유지한다.
현재 정책이 현재 출발 자세에서 실패한 것을 확인했으므로 같은 모델/자세를 반복 실행한다고
해결되지 않는다. 현재 실패는 입력 연결만의 문제가 아니라 학습된 행동의 한계다.

조향/속도는 PPO에서만 나오고,별도 제어 계층은 조향 단위 변환·속도 상한·제동·기어 확인을
담당한다. 안전 검사는 다른 주행 행동을 만들어 합성하지 않고 해당 명령의 실행을 거부한다.
현재/예상 제동 차체의 주행 영역,장애물 제동 영역,상태/센서 신선도,송신권 독점,
기어 응답·속도·조향 응답·통신 watchdog 검사를 유지한다.
실제 결과는 성공 시 `success`,실패 정지 시 `stopped_fault`와 구체적 이유를 남긴다.

변경 파일: `direct_live.py`(고정·재생·PPO 단독 controller), `morai_live.py`(직접 모드 선택),
`trial_core.py`(PPO 단독 예상 경로 추종 검사 제외), `morai_rviz.py`(PPO 실제 실행 모드),
`run_morai_ppo.sh`,`start_morai_parking_rviz.sh`,해당 테스트.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
.venv-parking/bin/python -m pytest rear_parking/tests/test_direct_live.py rear_parking/tests/test_morai_live.py rear_parking/tests/test_morai_rviz.py rear_parking/tests/test_direct_ppo.py -q
```

최종 관련 테스트39개 통과(33.54초),셸 구문 검사 통과. 원본 및 시험용 고정 모델 해시 일치를 확인했다.
현재 RViz는 `mode=ppo_active`로 대기 중이며,추가 클릭이 실제 PPO 구동을 요청한다.
