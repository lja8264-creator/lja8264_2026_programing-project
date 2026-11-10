후속 실행 설정: [v9 저속 명령 처리](LOW_SPEED_COMMAND_FIX.md). 아래 평가는 v8의 결과다.

# MORAI PPO 실행 모델 갱신 — 2026-11-10

실행 기본값은 `deployments/morai_ppo_v8_20261110`이다. 기존 학습 로그·체크포인트와
`configs/ppo_map_catalog_v4/warm_start`는 보존했다. SB3 PPO 학습 알고리즘·보상·하이퍼파라미터는
이번 갱신에서 바꾸지 않았다. 학습한 가중치를 실제 관측·행동 계약에 맞춰 실행하도록 갱신했다.

## 적용한 모델

| 모델 | 누적 학습 step | 입력 | 선택한 칸 |
|---|---:|---:|---|
| latest_68 | 5,405,618 | 68 | angled_03, angled_08, angled_09, bay_23, bay_26, bay_29, bay_32 |
| retained_68 | 4,615,090 | 68 | angled_04, angled_07, angled_10 |
| previous_61 | 704,086 | 61 | 나머지 11개 활성 목표 |

동일한 84개 검증 시작 상태에서 단일 모델의 성공은 기존24/84, retained_68 7/84,
latest_68 7/84였다. 최신 스텝 수만으로 좋은 정책이라고 판단하지 않았다.
각 칸의 기존 성공·충돌·선 침범 지표를 유지하는 후보 중 성공, 영역 이탈, 시간 초과,
중앙 오차 순으로 선택했다. 이 검증에 맞춰 선택한 조합의 성공은24/84로 기존과 같았다.
이 수치를 일반화 성능으로 해석하지 않는다. 선택에 쓰지 않은 별도84개 시작 상태의 결과는
`reports/morai_policy_update_v8/held_out/`에 기록한다. 이 결과로 다시 라우팅을 조정하지 않는다.

카탈로그는 목표에 맞는 **모델 하나**를 선택한다. 가중치를 섞거나, 주차 중 모델을 바꾸거나,
방향 전환 경로를 생성하지 않는다. 한 번 선택한 모델·정규화 통계를 복사하고 해시로 고정한다.
조향/전후진 속도는 그 PPO가 실제 관측을 보고0.5초마다 결정한다.
평행주차/임의 시작에서 성공을 보장하는 릴리즈가 아니다.

## 새 학습 계약의 실행 지원

- 68개 입력의 정확한 순서·정규화·행동 계약을 원본 메타데이터와 비교한다. 61개 입력을
  임의로0으로 늘려 새 모델에 전달하지 않는다.
- 이산형 PPO의 정수 출력은 학습 설정의 조향/속도 bins로 변환한다. 정수 인덱스를
  조향각·속도 값으로 오해하지 않는다.
- `ParkingEnv.command_targets()`를 학습 환경과 MORAI가 함께 사용한다.
- 새 모델은 학습 때의 `action_speed_scale=command_cap`을 유지한다. 최대0.5m/s,
  목표 근처0.35m/s와 학습에 정의된 거리별 전환을 유지한다. 기존 모델은0.25m/s다.
- 이전 목표 조향·속도를 학습과 같은 스케일로 보관하고, 실제 측정 시각과 정지 속도로
  정지 시간을 계산한다. 주차 완료 시 이산 행동의 **정지 bin**을 사용한다.
- `events.jsonl`의 `policy_command`에 원래 PPO 출력, 해석한 정규화 행동, 속도 명령,
  deadband 적용 여부를 기록한다. `command`는 기어/출발/제동 제한 후 실제 송신 명령이다.
- 사용자가 요청한 지도 영역 제동 해제는 유지한다. 실제 장애물·신선도·동기화·기어·통신
  검사는 계속 수행한다. 카메라 주차칸 인식은 이번 갱신에 포함되지 않는다.

## 실행

기존 명령 그대로 실행한다. 이미 실행 중인 이전 RViz는 종료 후 새로 실행한다.

```bash
cd /home/a/morai_ws
ROS_DOMAIN_ID=13 ./rear_parking/scripts/start_morai_parking_rviz.sh --active
# 2D Goal Pose로 하늘색 칸 선택
```

입력 노드는 별도로 정상 실행 중이어야 한다. 실행 중 RViz 상태와
`active/prepared/report.json`에서 입력 개수·학습 step·모델 라벨을 확인할 수 있다.

```bash
# 구동 없는 실제 입력·정책 검사
./rear_parking/scripts/run_morai_parking.sh --target bay_29
# 실제 주차 시도
./rear_parking/scripts/run_morai_parking.sh --active --target bay_29
# 이전 모델을 명시해서 비교 / 되돌리기
./rear_parking/scripts/run_morai_parking.sh --active --target angled_06 \
  --config rear_parking/configs/ppo_map_catalog_v4/config.yaml \
  --bundle rear_parking/runs/parking_map_catalog_v4
```

학습이 계속돼도 이 릴리즈는 자동 변경되지 않는다. 다음 모델 갱신도 별도 비교·새 릴리즈로 수행한다.

## 구현과 검증

- `src/parking_rl/policy_deployment.py`: 목표별 고정 모델·설정·정규화 해시 확인.
- `src/parking_rl/direct_live.py`: 61/68 입력 계약, 이산 행동, 실제 상태 이력 지원.
- `src/parking_rl/env.py`: 학습과 실행의 행동 변환 공유, 기존 동역학/보상 유지.
- `src/parking_rl/morai_live.py`: 원래 정책 명령과 실제 송신 명령을 분리 기록.
- `src/parking_rl/morai_rviz.py`, `scripts/run_morai_ppo.sh`: 새 기본 릴리즈와 모델 표시.
- `tools/compare_morai_policies.py`: 이번 작업 시작 시점 후보3개를 고정하여 공통 검증.
- `tools/build_morai_policy_release.py`: 검증 기준을 적용한 불변 배포 파일 생성.
- `tools/evaluate_morai_release.py`: 별도 held-out 평가. 실제 차량 명령은 보내지 않는다.

공통 모델 평가 결과와 테스트 XML은 `reports/morai_policy_update_v8/`에 저장한다.
MORAI에서의 새68입력 모델은 실제 입력을 사용하는 구동 없는 검사와 실제 주행 성공을 구분한다.

## 이번 실제 검사 결과

서로 다른 테스트 이름 기준 관련118개 통과(실행 어댑터78개, 환경/이력24개,
이산 행동/속도 프로필16개). 변경한 기본값을 이용한 RViz·새 모델 검사18개도 통과했다
(앞선118개와 중복되므로 합산하지 않는다).

| 별도 held-out 84회 | 기존61입력 | 칸별 갱신 조합 |
|---|---:|---:|
| 성공 | 27/84 (32.1%) | 27/84 (32.1%) |
| 충돌 | 0/84 | 0/84 |
| 시간 초과 | 3/84 | 15/84 |
| 영역 이탈 | 54/84 | 42/84 |
| 선 침범 | 3/84 | 4/84 |

성공률 개선은 입증되지 않았다. 영역 이탈은 줄었지만 시간 초과·선 침범은 증가했다.
검증에 사용하지 않은 이 결과를 보고 같은 시험에 맞춰 라우팅을 다시 조정하지 않았다.
결과 원본: `reports/morai_policy_update_v8/held_out/baseline_all_84.json`, `release.json`.

MORAI 실제 입력: 최초 조기 캡처는 장애물 입력의 지연 때문에 시간 초과됐다.
재캡처 후 `live_shadow_retry/prepared/report.json`에서 latest_68, 입력68,
5,405,618스텝 원본 모델을 확인했다. 실제 ROS preflight와 정책 추론1회 완료,
차량 명령 전송 없음. 짧은2초 검사이며 센서 지연에 따른 재관측 대기가 있었다.
새68입력 모델의 실제 MORAI 주차 성공은 아직 미검증이다. 모델 갱신이 센서 지연을 해결하지 않는다.
