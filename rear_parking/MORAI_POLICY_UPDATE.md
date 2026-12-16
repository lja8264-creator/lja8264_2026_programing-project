# MORAI PPO 주차 기능 갱신 — 2026-11-15

현재 기본 배포본은 `deployments/morai_ppo_v10_trained_20261115`다. 학습을 671회차,
33,251,746스텝에서 정상 저장 종료한 뒤 칸별로 좋은 학습 체크포인트를 복사·고정했다.
이번 작업에서 학습을 재개하거나 MORAI 차량 명령을 보내지 않았다.

## 적용 범위

- 새 학습 모델 적용: `angled_06`, `angled_11`, `bay_15`, `bay_16`, `bay_17`, `bay_19`, `bay_20`, `bay_21`.
- 나머지 13개 선택 가능 목표는 기존 정책을 유지한다. 전체 평행주차 성공이 없는 모델을
  마지막 정렬 성공만으로 배포하지 않는다.
- 각 칸에서 같은 시작 조건의 성공·충돌·선 넘김 지표가 기존보다 나빠지지 않는 후보를 선택했다.
  학습 스텝이 크다는 이유만으로 최신 모델을 덮어쓰지 않는다.
- 원본 학습 모델·정규화·과거 배포본은 보존했다. 주차 중 모델을 교체하거나 행동을 혼합하지 않는다.
- 새 정책의 68입력·정규화·이산 행동·속도 프로필을 원본 계약과 일치시켰다. 새 모델의 속도 명령
  상한은 3km/h이며 큰 조향 1.5km/h·마지막 정렬 0.9km/h 제한을 유지한다. 기존 정책을 유지한
  목표의 속도 설정은 그대로다.
- 기존 실행기의 지도 영역 제동 설정·저속 deadband 설정은 유지했다. 학습용 기동 영역 감점·종료를
  새로운 실제 제동 규칙으로 추가하지 않았다. 나머지 상태·장애물·신선도·기어·통신 검사는 변경하지 않았다.

## 검증 결과

기존 실행기의 정확한 설정으로 동일한 210개 시작 조건을 비교했다. 기존 배포본은 2/210,
갱신한 조합은 52/210이 성공했다. 이 조건은 모델 선택에 사용했으므로 일반화 성능이 아니다.
이전 문서의 84개 근거리 검증과도 서로 다른 조건이므로 직접 비교하지 않는다.

선택을 고정한 뒤 별도 210개 held-out 조건에서 **49/210(23.3%)**이 성공했다.
이 결과로 모델 선택을 다시 조정하지 않았다.

| 칸 | 선택용 검증 10개 | 별도 검증 10개 |
|---|---:|---:|
| angled_06 | 8/10 | 6/10 |
| angled_11 | 2/10 | 2/10 |
| bay_15 | 10/10 | 10/10 |
| bay_16 | 10/10 | 8/10 |
| bay_17 | 10/10 | 10/10 |
| bay_19 | 5/10 | 5/10 |
| bay_20 | 4/10 | 5/10 |
| bay_21 | 1/10 | 3/10 |

21개 목표의 모델·설정·정규화 해시와 RViz 칸 선택을 확인했다. 저장된 실제 입력으로
새 68입력 정책과 기존 61입력 정책의 로딩·한 번의 명령 계산도 확인했다. 차량에 명령을
송신하지 않았으며, 새 배포본의 실제 MORAI 주차 완료는 아직 검증하지 않았다.

## 현재 실행

```bash
cd /home/a/morai_ws
./rear_parking/scripts/run_morai_parking.sh --list-targets
# 차량 명령 없는 입력·모델 검사
./rear_parking/scripts/run_morai_parking.sh --target bay_15
# RViz에서 칸 선택, 기본은 미리보기
./rear_parking/scripts/start_morai_parking_rviz.sh
```

사용자가 실제 구동을 원할 때만 위 명령에 `--active`를 명시한다. 기존에 실행 중인 선택기는
재실행해야 새 기본값을 읽는다. 카탈로그는 목표 지도만 정의하며 각 칸의 실제 실행 설정은
`deployment.json`이 지정한 `policies/<모델>/runtime.yaml`이다.

이전 배포본을 구동 없이 비교하려면 다음처럼 명시한다.

```bash
./rear_parking/scripts/run_morai_parking.sh --target bay_15 \
  --config rear_parking/deployments/morai_ppo_v9_creep_20261110/catalog.yaml \
  --bundle rear_parking/deployments/morai_ppo_v9_creep_20261110
```

근거는 `reports/parking_release_update_20261115/`의 `training_stop.json`, `candidates.json`,
`selected_validation.json`, `held_out/evaluation.json`, `activation_check.json`에 있다.
관련 검사 27개 통과. 전체 주차 검사 실행은 558개 통과·기존 경계 제동 검사 2개 실패였고,
ROS 워크스페이스 전체 검사는 기존 `body_checked_local` 가져오기 오류로 수집 중단됐다.

---

## 아래는 2026-11-10 배포 이력

아래 모델·명령·평가는 이전 v8/v9 구성의 기록이며 현재 기본값은 아니다.
당시 후속 실행 설정: [v9 저속 명령 처리](LOW_SPEED_COMMAND_FIX.md).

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
