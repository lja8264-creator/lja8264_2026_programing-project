# Autonomous Reverse Parking RL System (`parking_v18`)

동결된 **자율 후진주차 강화학습 시스템 최종 개발 지시서 v1.8** 기준 구현 패키지입니다. 기존 `parking_rl` 코드와 체크포인트를 훼손하지 않도록 `rear_parking/src/parking_v18/`, `rear_parking/configs/v18/`, `rear_parking/tests/v18/` 아래에 완전 격리하여 단계별(Step 1 → Step 2 → Step 3 → Step 4 → Step 5 → Step 5.5 → Step 6~9)로 구현·검증합니다.

## 디렉터리 구조 (v1.8 제26장 기준)
- `configs/v18/default.yaml`: 차량 제원(확인/미확인 상태 포함), 멀티레이트 제어(`10Hz`/`100Hz`), 기어 FSM, 관측(`218 + 3L_q`), 성공·완료 시퀀스, 단일 `gamma` PBRS 보상, PPO/SAC 설정
- `src/parking_v18/`
  - `config.py`: 설정 로더 및 불변식 검사(전장=축거+전·후 오버행, `reward.gamma == training.gamma`, 관측 차원 `218 + 3L_q`)
  - `vehicle/`: 후륜 중심 Kinematic Bicycle Model, 4꼭짓점 차체 Polygon, 기준점별 회전반경 환산 (Step 1 완료)
  - `controllers/`: 5상태 기어 전환 FSM, 독립 조향 채널, 6단계 행동 로깅, 지연 명령 대기열, 수동 주행/재주행 제어기 (Step 1 완료)
  - `geometry/`: 차체·장애물·주차칸·주행영역 Swept Polygon 충돌 및 침범 판정, 순수 NumPy 독립 참조 판정기, 좌우 대칭 변환 (Step 2 완료)
  - `envs/`: 멀티레이트 시뮬레이터, GT/추정 분리, `PARKING_COMPLETED_HOLD` 완료 시퀀스, PBRS 보상, 6종 수동 주차 시나리오, 53개 칸 기하 감사 및 `ParkingV18Env` Gymnasium 환경 (Step 3~4 완료)
  - `perception/`: `218 + 3L_q` 관측 생성, 유효성 마스크 4상태, 지도 기반 금지 영역 센서, 고정 스케일 정규화, 좌우 반전 대칭 변환 (Step 4 완료)
  - `safety/`: 미래 이동 영역 예측 기반 `PredictiveSafetyMonitor` (Step 4 완료)
  - `curriculum/` & `datasets/`: 6종 다단 출차 초기 자세, 실제 물리 재주행 검증 전문가 데이터(17개 후진 목표칸 전수 확보), 출차 궤적 단위 Train/Val/Test 분할, 회복 스냅샷 및 5버킷 혼합 커리큘럼 샘플러 (Step 5 완료)
  - `training/` & `evaluation/`: SB3 PPO/SAC 기준 팩토리, Critic Warm-up, 재현성 메타데이터 번들러, 정체·실패 유형 분류 평가기 및 Step 5.5 환경 무결성 게이트(9개 전 항목 및 3-시드 단일 자세 PPO 학습 통과 완료; Step 6~8 본 학습 준비 완료)
  - `visualization/`: `pygame` 기반 2D 디버그 시각화 (`Parking2DRenderer`, 16개 필수 점검 항목 포함, Step 4 완료)
  - `morai/`: ROS 2 / UDP MORAI 실차 제어 및 관측 어댑터 (Step 9 예정)

## Step 1 재현 및 테스트 실행
```bash
cd /home/a/morai_ws
/home/a/morai_ws/.venv-parking/bin/python -m pytest -v rear_parking/tests/v18/test_step1_vehicle_fsm.py
```
