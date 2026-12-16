# 후면 자동주차 강화학습 개발 환경

현재 기본 주차 모델은 **`deployments/morai_ppo_v10_trained_20261115`**다.
학습 결과를 칸별로 검증해 8개 칸을 갱신하고, 나머지 13개 칸은 기존 정책을 보존했다.
CLI와 RViz 모두 같은 기본 배포본을 사용한다. 기본 실행은 차량 명령을 보내지 않는 미리보기다.

새 68입력 정책은 학습한 속도 명령 상한 3km/h와 조향·정렬 감속을 유지한다.
기존 정책을 유지한 칸의 실행 프로필은 바꾸지 않았다. 모델은 주차 전에 하나를 선택해 고정하며,
주행 중 시범 경로나 학습 중인 체크포인트를 조회하지 않는다.

모델 선택에 쓰지 않은 210개 조건에서는 49개 성공(23.3%)이었다. 전체 평행주차 완료와
새 배포본의 실제 MORAI 구동 성공은 미검증이다. 2026-11-15 작업에서 학습 33,251,746스텝을
정상 저장하고 종료했으며, 배포 갱신 과정에서 학습을 다시 시작하거나 차량을 출발시키지 않았다.

```bash
./rear_parking/scripts/run_morai_parking.sh --list-targets
./rear_parking/scripts/run_morai_parking.sh --target bay_15
./rear_parking/scripts/start_morai_parking_rviz.sh
```

실제 구동은 사용자가 `--active`를 명시했을 때만 시도한다.
현재 모델·실행·검증 결과: [MORAI_POLICY_UPDATE.md](MORAI_POLICY_UPDATE.md).

# 이전 개발 기록

아래는 이전 제어 구성과 시험의 이력이다. 현재 실행 기본값과 결과는 위 문서를 기준으로 한다.

## MORAI 연결 검증

기본 제어를 **알고리즘은 칸 밖 자세 잡기만 → 칸 밖6m부터 PPO가 주차**로 변경했다.
파란색은 자세 잡기,보라색은 PPO의2D 예상 궤적이다. 직접 PPO 시작 구역에 있으면
자세 잡기 주행을 생략한다. 현재0.25m/s 명령 상한으로7개 칸378개2D 사례를
통과했고,실제 MORAI `angled_04`도 새 분담으로 완료했다(위치5.94cm,방향2.93°,P 확인). [PPO_POSITIONING.md](PPO_POSITIONING.md).

아래 늦은 PPO 전환 성공은 이전 제어 구성의 기록이다.

최신 실제 시험에서 **RViz 칸 클릭→검증→실제 MORAI 주차 완료**까지 중간 재실행 없이
확인했다(`angled_01`,105.02초,위치 오차3.78cm/방향1.36°,P 응답true).
원본과 범위는 [RVIZ_PARKING.md](RVIZ_PARKING.md)의 실제 검증 항목을 참조한다.
아래 중간 정지 사례는 이전 실행의 기록이며,다른 칸/카메라 일반화는 여전히 미검증이다.

RViz에서 직접 주차칸을 선택할 수 있다. `start_morai_parking_rviz.sh`로 연 전용 화면의
`2D Goal Pose`를 사용한다. `--active`로 시작하면 클릭한 칸의 검증 후 실제 구동한다.
기본은 미리보기다. 사용법: [RVIZ_PARKING.md](RVIZ_PARKING.md).

지도에 저장된 여러 칸의 직접 지정/자동 후보 선택을 추가했다.
`run_morai_parking.sh --target angled_03 --active` 또는 `--target auto --active`로
실행한다. 현재 후면 정책 유한2D 검사를 통과한7개 칸만 허용하고,실제 구동 전 현재
출발 자세의 전체2D 주차와 관측 장애물을 검사한다. 다른 칸의 실제 MORAI 성공은
아직 미검증이다. 목록·실행·검증 결과: [MORAI_MULTIBAY.md](MORAI_MULTIBAY.md).

**2026-11-09 실제 MORAI에서 지도 `angled_01` 주차 완료를 확인했다.**
접근 경로 제어 후 고정 후면 PPO 정책으로 전환했고,최종 위치 오차3.69cm/방향1.16°,
차체 전체 포함·정지·P 응답을 확인했다. 첫 시도의 감시 오판으로 중간 정지 후
현 자세에서 재검증하여 완료한1개 사례이며,중간 정지 없는 전체 출발·다른 칸·
카메라 인식 주차 성공은 아직 검증하지 않았다.
구현·실행·실제 증거는 [MORAI_PARKING_V2.md](MORAI_PARKING_V2.md)에 있다.

아래는2026-11-08 단계의 이전 결과다.

실시간 구동·독립 제동 감시 어댑터는 [MORAI_LIVE.md](MORAI_LIVE.md)에 있다.
복귀한 실제 차량에서 저속 방향 전환·제동 시험을 수행했다. 짧은 검사를 통과한 뒤
감시 지연으로 정지했고 P 응답을 확인했다. 전체 MORAI 주차 성공은 아직 미검증이다.
최대 우측 조향의 실측 방향 변화가 기본 모델 예측의 약90%여서 추가 보정이 필요하다.

실제 ROS 상태와 RViz 주차선135개를 읽고, 저장 좌표 변환과 지도 일치를 확인했다.
시험용 보정 후면 모델을 별도로 고정하고 무구동 연결 어댑터를 추가했다.
기존 명령의 이전 실패를 확인한 뒤, 현재 차량 자세에서 새 방향 전환 경로를 만들고
관측 기반 경로 보정으로2D 주차 성공을 확인했다(121.69초,선 침범0).
실제 MORAI 접근 구동은 수행했으며 후면 정책 전환과 주차 완료는 아직 검증하지 못했다.
실행 명령·수신 결과·남은 조건은 [MORAI_COMMISSIONING.md](MORAI_COMMISSIONING.md)에 있다.

## 전면 출발 현재 실행

`runs/parking_front_tracking_fixed_ongoing`에서 검증된 접근 경로의 제한된 보정을
학습하고, 정지·자세 조건을 만족하면 기존 후면주차 모델로 연결한다.
저속 명령 문턱으로 정체되던 문제를 수정해 동일 가중치로 고정8회 모두 성공했다.
한 칸과 좁은 출발 범위의 결합 제어 결과다. 이전 실패 분기는 보존하고 종료했다.
실제 검증 수치·시작 범위·실행 명령은 [FRONT_TRACKING.md](FRONT_TRACKING.md)에 있다.

## 평행주차 현재 실행: 경로 단계 제어 + 학습 보정

`runs/parking_parallel_tracking_ongoing`에서 새63입력 잔차 정책을 학습한다.
이전 정체 분기는 round_544/final을 저장하고 종료했다. 원본·시범·로그는 보존했다.
같은5.5×2.2m 칸의 좁은 출발 범위에서 기준 제어기와 첫4096step 후 결합 시스템이
모두12/12회 선 침범 없이 성공했다. **경로 제어기가 포함된 결과이며 신경망 단독
성공이나 학습으로 기준 제어기를 개선했다는 증거는 아니다.** 범위·명령·측정은
[PARALLEL_TRACKING.md](PARALLEL_TRACKING.md)에 정리했다.


## 현재 추가 실험: 반응 모델에 맞춘 후면주차 적응

`runs/parking_dynamics_adaptation_ongoing`에서 기존 후면주차 모델을 이어 학습한다.
MORAI 기록으로 만든2차 반응 후보의2D 실험이며 실제 MORAI/ROS에는 적용하지 않는다.
보상·차체·입력45개·PPO 설정은 유지하고 원본 정규화 통계도 고정했다.
전면 접근·평행주차와 별도 분기다. 명령과 검증 범위는
[DYNAMICS_ADAPTATION.md](DYNAMICS_ADAPTATION.md)를 참조한다.


## 추가 반응 모델과 위치 기준점 진단

저장한 MORAI 기록으로 지연·초과 반응을 표현하는 선택적2차 속도 모델을 추가했다.
연속 검증 속도 오차는 기존0.090→0.063m/s다. 보고 방향과 이동 방향의 약1.4°
차이도 별도 기록에서 확인했으나 센서/물리 원점 오차로 확정하지 않았다.
**현재 학습/ROS에는 후보를 적용하지 않았다.** 자세한 수치·명령·한계는
[MORAI_CALIBRATION_V2.md](MORAI_CALIBRATION_V2.md)를 참조한다.


## 실제 MORAI 저속 반응 측정 (2026-11-08)

실제 MORAI에서 식별용·별도 검증용 저속 시험을 완료했다. 차체 제원은 기존2D와
일치하지만 속도 초과 반응과 조향 응답 차이가 확인됐다. 구간별 반응 파라미터 후보는
별도 검증에서 속도 RMSE0.092→0.066m/s,조향2.45→1.31°로 줄었다.
그러나 감속 추정이 상한에 걸리고 위치 기준점도 미확정이라 **후보는 미채택**이다.
현재 학습 설정은 유지한다. 실제 기록·명령·테스트·남은 작업은
[MORAI_CALIBRATION.md](MORAI_CALIBRATION.md)를 참조한다.


## 현재 실행: 자세 잡기 정책과 기존 후면주차 모델 연결

현재는 **자세 잡기 전용 PPO**를 별도로 학습한다. 기존 후면주차 모델은 고정하며
위치·방향·연속 정지·유효성 조건을 통과할 때 제어를 넘긴다. 이전 혼합 학습은
저장·종료했다. 아래 과거 실행 설명과 구분한다.

실제 시범 접근→기존 후면 신경망 연결은48.90초·선 침범0으로 성공했고 전환 주변
54/54개가 성공했다. 새 접근 신경망의 초기 평가는0/5이며 아직 자율 성공 모델이 아니다.
현재는 한 주차칸의 제한된 전환 영역만 검증했다.

구현·설정·학습/재개/평가/재생 명령과 한계는 [HIERARCHY.md](HIERARCHY.md),
실측은 `reports/hierarchy_v1/`에 있다. 실행 폴더는
`runs/parking_hierarchy_approach_v2_ongoing`, TensorBoard는6007의
`hierarchy_approach_v2` train/eval이다. 기존 평행주차 학습과 모든 체크포인트는 보존한다.


## 전면 출발을 지금부터 포함하는 혼합 학습

현재 실행은 `runs/parking_front_mixed_ongoing`, 설정은
`configs/front_mixed_v1/config.yaml`이다. 앞부분이 목표를 향하는 전면 출발과
15~30° 각도 출발을 에피소드마다 각각50% 확률로 선택한다. 아래의 순차 단계
설명과 달리 전면 출발을 지금부터 실제 PPO 학습에 포함한다. 모드 선택은 유효
위치를 찾는 반복 전에 한 번만 수행하여 위치 재시도 때문에 바뀌지 않게 했다.
80개 고정 난수 출발 검사에서는 전면40/기존40개였으며 모두 칸 밖9.5~11.5m,
정지·D기어다. 유한 학습 구간에서 실제 비율이 정확히50%라는 뜻은 아니다.

직전 실행의 `round_007/final`을 저장하고 새 실행에서 가중치·누적 step·정규화
통계를 이어받았다. 관측61개, 보상, 제어, PPO 하이퍼파라미터는 유지한다.
고정 평가도 전면6개·기존6개를 포함하며 전면6개 비교 평가를 별도로 유지한다.
주차 성공 능력이 확보됐다는 의미는 아니다. 이전 실행 기록과 평행주차는 보존한다.

```bash
cd /home/a/morai_ws
.venv-parking/bin/parking-rl auto-status --output rear_parking/runs/parking_front_mixed_ongoing
.venv-parking/bin/python -m parking_rl.live_view --run rear_parking/runs/parking_front_mixed_ongoing
.venv-parking/bin/python -m parking_rl.dashboard --source rear_parking/runs/parking_front_mixed_ongoing --logdir logs/parking_dashboard/front_mixed --verify
```

TensorBoard6007에서 `front_mixed`의 train/eval을 선택한다. 실제 출발 자세는
각 회차 `start_states.jsonl`의 state와 goal로 확인할 수 있다. 새 학습 시작·재개는
아래 명령에 새 출력 폴더를 쓰고 resume을 최신 final로 지정한다. 현재 실행과
중복 시작하지 않는다.

```bash
.venv-parking/bin/parking-rl --config rear_parking/configs/front_mixed_v1/config.yaml auto-train --resume rear_parking/runs/parking_full_maneuver_observed_ongoing/round_007/final --output rear_parking/runs/front_mixed_NEW
```



## 통로 접근부터 후진 입차까지 학습하는 새 분기 (2026-11-08)

현재 후면주차 학습은 `runs/parking_full_maneuver_observed_ongoing`, 설정은
`configs/full_maneuver_v1/observed_config.yaml`이다. 기존 평행주차 학습도 별도로
계속 실행하며 아래 평행주차 결과와 구분한다. 모든 출발은 차체 전체가 칸 밖 통로에
있고, 목표 뒤 차축 자세까지 9.5~11.5m, 정지한 D기어다. 후진하기 좋은 자세만
사용하던 기존 학습에서 다음 여섯 단계로 확장했다.

1. 목표 주차 방향에서 ±15~30° 차이
2. ±30~60° 차이
3. ±75~105° 차이
4. 지도에 명시된 통로 방향
5. 통로 반대 방향
6. 차량 앞부분이 목표를 향하는 출발(이번 고정 사례는 약174~180°)

단계별 고정 평가 6개, 기존 정렬 출발 12개 유지 평가와 전면 출발 6개 비교 평가를
별도로 기록한다. 성공률80% 이상을 3회 연속 만족하고, 선 침범률10% 이하와
유지 평가75% 이상을 통과해야 다음 단계로 간다. 정체는 보고하고 계속 학습하지만,
오류 발생까지 무시하거나 성공을 보장하지 않는다. 현재 시작 단계의 성공을 전면
출발 전체의 성공으로 해석하면 안 된다. 모든 무작위 출발의 경로 가능성을 증명한
상태도 아니다.

차량 제원·실제 제어 계층·보상·PPO 설정을 유지했다. 회전 시간이 필요해 제한은
180초다. 허용 구역은 **RViz 통로 다각형과 현재 목표 칸의 합집합**이고 차체와
이동 중 여유를 검사한다. 다른 칸이나 지도 밖을 회전 공간으로 사용하면 종료한다.
실제 주변 차량·벽의 점유 여부는 이 지도만으로 확정하지 않는다.

정책이 허용 경계를 볼 수 있도록 거리16개(미터/12, 최대12m)를 기존45입력 뒤에
붙여61입력으로 만들었다. 정답 공급자·합성 오차 공급자·실제 추적 공급자는 같은
인코더를 사용한다. 실제 추적 연결에는 타임스탬프와 유효성을 검사하는 명시적
`drivable_reader`가 필요하며 없으면 실행을 거부한다. 경계 입력도 합성 지연·오차를
거친다. 카메라 인식 모델을 함께 학습하는 구조가 아니다.

`migration.upgrade_drivable`은 기존45열의 가중치와 정규화 통계를 복사하고 새
16열의 가중치를0으로 초기화한다. 따라서 변환 직후 같은 기존 입력의 결정적 행동은
동일하다. 새 정규화 채널은 평균0/분산1에서 시작하고 학습에서만 갱신한다. 평가와
추론은 동결한다. 옵티마이저는 새로 만들며 기존573014 누적 step을 계승한다.
입력 차원이 다른 체크포인트를 직접 로드하는 것은 거부한다. 원본 모델·로그는 보존했다.

실제 물리 모델에서 전면 출발179.897°의 경로를 재생해 전진23/후진41개 행동,
기어 전환3회,51.96초에 성공·선 침범0을 확인했다. **경로 제어기 검증이며 학습
정책의 성공이 아니다.** MORAI 동역학 보정과 실제 카메라/MORAI 실행은 미검증이다.
정확한 기존 정책 평가와 새 학습 측정은 `reports/full_maneuver_v1/`와 `RESULTS.md`를 참조한다.

Python3.12에서 검증했다. 이 선택 기능의 Shapely2.2는 Python3.11 이상이 필요하다.

```bash
cd /home/a/morai_ws
.venv-parking/bin/pip install -e './rear_parking[maneuver]'
# Gymnasium/전체 테스트
.venv-parking/bin/parking-rl --config rear_parking/configs/full_maneuver_v1/observed_config.yaml check
.venv-parking/bin/python -m pytest rear_parking/tests -q
# 직접 전면 출발/통로 방향 출발 운전: 화살표, SPACE 정지, R 재시도, N 새 출발
.venv-parking/bin/parking-rl --config rear_parking/configs/full_maneuver_v1/manual_front_facing.yaml manual --stage 3 --start-mode aisle --bay angled_10
.venv-parking/bin/parking-rl --config rear_parking/configs/full_maneuver_v1/manual_aisle_forward.yaml manual --stage 3 --start-mode aisle --bay angled_10
# 현재 상태와 실제 학습 명령 화면(보기 창 종료는 학습을 멈추지 않음)
.venv-parking/bin/parking-rl auto-status --output rear_parking/runs/parking_full_maneuver_observed_ongoing
.venv-parking/bin/python -m parking_rl.live_view --run rear_parking/runs/parking_full_maneuver_observed_ongoing
# 검증된 전면 출발 경로 재생. 화면 없이 검증하려면 --headless 추가
.venv-parking/bin/parking-rl replay rear_parking/reports/full_maneuver_v1/probe_front_v3/trajectory.json
# 모델 평가: MODEL에는 해당 회차 final 폴더. 출력은 새 경로를 사용한다.
.venv-parking/bin/python -m parking_rl.full_maneuver baseline --config rear_parking/configs/full_maneuver_v1/observed_config.yaml --model rear_parking/runs/full_maneuver_observed_initial_v1 --output rear_parking/reports/full_baseline_NEW
# 전면 출발 물리 경로 새 탐색: 실패/시간 초과도 report.json에 기록
.venv-parking/bin/python -m parking_rl.full_maneuver probe --config rear_parking/configs/full_maneuver_v1/observed_config.yaml --profile front_facing --bay angled_10 --seed 42001000 --timeout 60 --output rear_parking/reports/full_probe_NEW
```

새 분기를 시작하거나 중단된 학습을 재개할 때만 다음 명령을 실행한다.
현재 실행 중인 학습을 중복 시작하지 않는다. 재개 시 `--resume`을 보존된 회차의
`final` 폴더로 바꾼다. 대시보드 exporter도 같은 source/logdir의 기존 프로세스와
중복 실행하지 않는다.

```bash
.venv-parking/bin/parking-rl --config rear_parking/configs/full_maneuver_v1/observed_config.yaml auto-train --resume rear_parking/runs/full_maneuver_observed_initial_v1 --output rear_parking/runs/full_maneuver_NEW
.venv-parking/bin/python -m parking_rl.dashboard --source rear_parking/runs/full_maneuver_NEW --logdir logs/parking_dashboard/full_maneuver_NEW
# 이미6007에서 실행 중. TensorBoard가 꺼진 경우에만 실행
.venv-parking/bin/tensorboard --logdir logs/parking_dashboard --port 6007 --reload_interval 2
# 현재 exporter와 안전하게 병행하는 읽기 전용 기록 검증
.venv-parking/bin/python -m parking_rl.dashboard --source rear_parking/runs/parking_full_maneuver_observed_ongoing --logdir logs/parking_dashboard/full_maneuver_observed --verify
```

`http://127.0.0.1:6007/#scalars`에서 `full_maneuver_observed`의 train/eval만
선택하고 `reward_avg` 카드를 확장한다. Smoothing은0.6 정도로 설정한다.
train은 실제 완료 에피소드마다 최근50개 평균, eval은 실제 평가 묶음마다 한 점이다.
평가 중에는 학습 업데이트가 잠시 없으며 상태 화면에 VALIDATING으로 표시된다.
새 점이 없으면 auto-status의 생존 여부/단계, Monitor 완료 에피소드 수,
exporter 로그와 --verify 결과를 확인한다. 임의 보상이나 보간 점은 만들지 않는다.

수정 위치: `aisle_starts.py`의 방향 샘플링, `drivable.py`/`env.py`의 허용 영역,
`providers.py`/`geometry.py`의 경계 관측, `migration.py`의 입력 확장,
`parallel_planner.py`/`full_maneuver.py`의 경로 검증과 시나리오 생성이다.
설정의 `auto_training.profiles`로 각 출발 범위를 바꾸고 `layout.aisle_polygons`는
실제 지도 근거가 있을 때 수정한다. 차량 치수나 칸을 성공시키기 위해 늘리지 않는다.


## 평행주차 개선 실험: 실제 성공 시범과 교정 데이터

현재 자동 실행은 `runs/parking_parallel_clean_ongoing`, 설정은
`configs/parallel_clean_v1/auto_history_config.yaml`이다. **48입력 평행주차 전용 모델의
실험 학습이며 고정 평가 성공률은 아직0%다.** 교정/52입력 후보는 실제 주행이 더
나빠 채택하지 않았다(`reports/parallel_improve_v1/selection.json`).
5.5m ×2.2m 칸과
차량 제원·충돌·성공 조건을 유지하면서 평행주차 전용 모델을 별도 학습한다.
기존 후면주차 모델·로그는 보존한다. 아래의 이전 실행 설명과 구분한다.

```bash
cd /home/a/morai_ws
.venv-parking/bin/parking-rl auto-status --output rear_parking/runs/parking_parallel_clean_ongoing
.venv-parking/bin/python -m parking_rl.live_view --run rear_parking/runs/parking_parallel_clean_ongoing
.venv-parking/bin/parking-rl --config rear_parking/configs/parallel_clean_v1/auto_history_config.yaml \
  manual --stage 3 --start-mode aisle --bay parallel_right_01
# 재개할 때는 실행 중인 프로세스를 중복 시작하지 않고 새 출력 폴더 사용.
.venv-parking/bin/parking-rl --config rear_parking/configs/parallel_clean_v1/auto_history_config.yaml \
  auto-train --resume rear_parking/runs/parallel_clean_history_fit_v1/model \
  --output rear_parking/runs/parallel_clean_NEW
.venv-parking/bin/parking-rl --config rear_parking/configs/parallel_clean_v1/auto_history_config.yaml \
  evaluate --model rear_parking/runs/parallel_clean_history_fit_v1/model \
  --cases rear_parking/configs/parallel_clean_v1/validation_0.json --source truth \
  --output rear_parking/reports/clean_eval_NEW.json --record rear_parking/reports/clean_replay_NEW
```

TensorBoard `http://127.0.0.1:6007/#scalars`에서
`parallel_clean/parking_parallel_clean_ongoing/train`, `eval`을 선택한다. 실제 완료
에피소드의 최근50평균만 기록하고 알고리즘 원본 로그는 회차 폴더에 유지한다.
첫 단계는 한쪽·도로 방향 정렬·횡방향 변동±0.5mm로 제한한 개발 난도이며 출발
거리9.5~11.5m는 유지한다. 첫 단계의 결과를 넓은 출발의 성능으로 보고하지 않는다.

`parallel_planner.py`는 주차선과 장애물을 검사하며 경로를 찾는 **학습용 도구**다.
목표 자세에서 역방향으로 경로를 탐색하는 계산과 달리, 실제 시범 수집·PPO·평가의
시작은 모두 칸 밖 통로다. 계획 경로는 실제 조향 지연·가감속·기어 전환 모델로
끝까지 재생하고 성공·선 침범0인 기록만 채택한다. 기존 두 원호 제어기의 조정36개는
이 좁은 칸에서 깨끗한 시범을 만들지 못해 채택하지 않았다.

기본 시범 train24/dev6개를 새로 수집했다. 그 후 신경망의 실제 명령을 실행한
뒤 교정하는 train6/dev3개, 여러 진입/정렬 시점에서 신경망 명령을 한 스텝 실행한
뒤 복구하는 train12/dev3개를 추가했다. 합계 **train42/dev12개의 실제 성공 주행**,
지도학습 표본11944/3643개다. 입력을 확장해 재생한 데이터는 같은 에피소드이며
새 주행 수로 중복 계산하지 않는다. 시범 제어기의 성공은 신경망 성공률이 아니다.

선택한 관측은 기존45개에 이전 실제 제어 명령2개와 관측된 정지 시간1개를 더한
48개다. 추가 실험에서는 기존 관측으로 계산한 목표 기준 차량 x/y/방향3개와 처음
관측한 접근 측면1개를 더한52개도 시험했으나 현재 선택 모델은 아니다.
목표 기준 좌표는 미터/12, 방향은 라디안/pi, 정지 시간은
초/5로 정규화하고 범위를 제한한다. 이전 명령은 안전 정지 필터를 적용해 실제
보낸 값이다. 접근 측면은 첫 유효 관측으로 정하며 보이지 않는 정답이나 시범 단계
번호를 정책에 주지 않는다. 추론도 같은 환경/인코더를 사용한다. 차원이 다른
체크포인트의 직접 로드는 거부하며 새 모델과 train 데이터로만 만든 정규화 통계를 쓴다.

256×256 ReLU MLP를 모방학습한 뒤 SB3 PPO로 개선한다. 모방학습에서는 명시한
목표/차량/제어 이력 입력을 사용하고 PPO에서는 전체 입력을 학습할 수 있다.
최대 조향 명령에는 실제 동작의 포화 범위를 반영한 손실을 쓸 수 있다. 이 변경은
모방학습 손실이며 실제 행동의 단위·차량 동역학·주행 보상을 바꾸지 않는다.

깨끗한 시범은 약160초가 걸리므로 초기 학습 제한은180초다. **기존80초 성능과
직접 같은 결과로 비교하지 않는다.** 한쪽의 작은 출발 변동→회전된 장소→양쪽→
횡방향 변화 확대 순으로 진행한 뒤 제한 시간을150→120→80초로 줄인다. 모든
단계에서 목표까지9.5~11.5m의 칸 밖 시작을 유지한다. 원래 넓은 출발12개와80초
제한의 비교도 별도로 남기며 JSON과 상태 출력에 평가 시간 제한을 표시한다.
아직 실제 카메라 입력·MORAI 주행 성능은 미검증이다.

```bash
cd /home/a/morai_ws
# 기존 파일을 보존하므로 새 출력 경로를 사용한다.
.venv-parking/bin/python -m parking_rl.parallel_planner \
  --config rear_parking/configs/parallel_clean_v1/config.yaml --output rear_parking/reports/plan_NEW.json
.venv-parking/bin/python -m parking_rl.bootstrap \
  --config rear_parking/configs/parallel_clean_v1/config.yaml collect --output rear_parking/runs/clean_demos_NEW
# 실제 기록을 재생해 제어 이력을 추가하고, 동일 관측에서 목표 기준 좌표를 계산한다.
.venv-parking/bin/python -m parking_rl.replay_demonstrations \
  --source rear_parking/runs/parallel_clean_demos_v1 --output rear_parking/runs/history_NEW
.venv-parking/bin/python -m parking_rl.replay_demonstrations \
  --source rear_parking/runs/parallel_clean_history_merged_v1 --output rear_parking/runs/goalframe_NEW --goal-frame
.venv-parking/bin/python -m parking_rl.verify_demonstrations \
  --dataset rear_parking/runs/parallel_clean_goalframe_demos_v1 \
  --output rear_parking/reports/audit_NEW.json
.venv-parking/bin/python -m parking_rl.bootstrap \
  --config rear_parking/configs/parallel_clean_v1/goalframe_config.yaml fit \
  --dataset rear_parking/runs/parallel_clean_goalframe_demos_v1 \
  --source rear_parking/runs/parallel_clean_corrected_fit_v1/model --output rear_parking/runs/fit_NEW
.venv-parking/bin/parking-rl --config rear_parking/configs/parallel_clean_v1/goalframe_config.yaml check
.venv-parking/bin/python -m pytest rear_parking/tests -q
```

실험 결과와 실패한 후보도 `reports/parallel_improve_v1/`, `runs/parallel_clean_*`에
보존한다. 학습 loss 감소만으로 채택하지 않고 실제 주행 결과로 판단한다.

## 이전 칸 밖 출발 실행

이전 실행에서도 **평행주차를 항상 칸 밖 통로에서 시작**했다. 실행은
`runs/parking_parallel_outside_ongoing`, 설정은 `configs/parallel_compact_outside.yaml`이다.
길이5.5m ×폭2.2m는 유지한다. 기존 칸 안 정렬·진입 중간 지점의 curriculum bank를
제거했고 전체 출발 프로필 하나만 사용한다. `simulation.parallel_start_outside: true`가
차량 **외곽 전체**의 통로 포함·모든 주차칸과 분리 여부를 검사한다. 내부 bank를
다시 지정하거나 명시적인 칸 안 pose를 넣으면 reset에서 거부한다.

목표까지9.5~11.5m, 도로 쪽 횡방향2.6~3.0m 범위에서 유효한 위치를 뽑는다.
도로와 평행한 방향으로 D/R 초기 기어를 섞으며 우측·좌측·회전된 세 장소를 유지한다.
기존 RViz 후면주차의 먼 거리 출발도 유지한다. 보상·차량·PPO 설정은 바꾸지 않았다.
평가도 전체 통로 출발24개(기존12개+평행12개)이며 내부 정렬 점수와 혼동하지 않는다.
어려운 전체 동작을 처음부터 학습하므로 성공률이 낮을 수 있다. 기존 데이터는 보존한다.

```bash
cd /home/a/morai_ws
.venv-parking/bin/parking-rl auto-status --output rear_parking/runs/parking_parallel_outside_ongoing
.venv-parking/bin/python -m parking_rl.live_view --run rear_parking/runs/parking_parallel_outside_ongoing
.venv-parking/bin/parking-rl --config rear_parking/configs/parallel_compact_outside.yaml \
  manual --stage 3 --start-mode aisle --bay parallel_right_01
.venv-parking/bin/parking-rl --config rear_parking/configs/parallel_compact_outside.yaml check
.venv-parking/bin/python -m pytest rear_parking/tests/test_parallel_outside.py rear_parking/tests/test_parallel_parking.py rear_parking/tests/test_aisle_starts.py -q
# 현재 실행은 이미 시작됨. 재개할 때는 최신 round_XXX/final과 새 출력 폴더 사용.
.venv-parking/bin/parking-rl --config rear_parking/configs/parallel_compact_outside.yaml \
  auto-train --resume rear_parking/runs/parking_parallel_compact_ongoing/round_001/final \
  --output rear_parking/runs/parallel_outside_NEW
```

TensorBoard `http://127.0.0.1:6007/#scalars`에서
`parallel_outside/parking_parallel_outside_ongoing/train`, `eval`을 선택한다.
시작 위치 검사·그림·실제 로그 감사는 `reports/parallel_outside_v1/`에 있다.

## 이전 좁은 칸의 단계별 학습

이전에는 사용자가 선택한 **길이5.5m × 폭2.2m 평행주차 칸**으로 단계별 학습했다.
실행은 `runs/parking_parallel_compact_ongoing`, 설정은
`configs/parallel_compact_v1/config.yaml`이다. 이전6.2m ×2.45m 설정과 모델·로그는
보존했다. 앞뒤 차량·연석·도로 경계·주차선·칸 배제 영역을 새 크기에 맞춰 함께
재생성했고, 기존 RViz 칸·차량·보상 가중치·PPO 설정은 유지했다.

차량4.47m ×1.82m 기준 중앙 정렬 시 앞뒤 각각0.515m·좌우 각각0.19m가 남는다.
선 반폭0.045m와 안전 여유0.04m까지 제외하면 각각0.43m·0.105m다.
이 값은 축과 평행하게 정확히 중앙에 정지했을 때이며 회전하면 여유가 줄어든다.
MORAI 실측 치수라고 주장하지 않는다.

큰 칸의 마지막 정렬 시작 상태를 그대로 사용하지 않았다. 새 칸에서 검증한 합성
미완료 정렬 시작60개와 재검증한 기존 TRAIN 진입 상태120개를 사용한다. 이는
초기 조건이며 새 크기에서 성공한 전체 시범180개라는 뜻이 아니다. 평가 시작은
별도로 생성/재검증했고 전체 통로 출발 평가도 매 회차 구분한다.
기존 먼 거리 후면주차 출발9.5~11.5m는 유지한다. 좁은 칸의 실제 완전 주차 능력은
아직 학습·평가 중이며 이전 큰 칸의 성공률을 이전하지 않는다.

```bash
cd /home/a/morai_ws
.venv-parking/bin/parking-rl auto-status --output rear_parking/runs/parking_parallel_compact_ongoing
.venv-parking/bin/python -m parking_rl.live_view --run rear_parking/runs/parking_parallel_compact_ongoing
.venv-parking/bin/parking-rl --config rear_parking/configs/parallel_compact_v1/full_start.yaml \
  manual --stage 3 --start-mode aisle --bay parallel_right_01
.venv-parking/bin/parking-rl --config rear_parking/configs/parallel_compact_v1/config.yaml check
.venv-parking/bin/python -m pytest rear_parking/tests/test_parallel_resize.py rear_parking/tests/test_parallel_parking.py -q
# 새 크기로 재생성할 때에는 새 출력 폴더를 사용
.venv-parking/bin/python -m parking_rl.parallel_resize \
  --source rear_parking/configs/auto_mixed_parallel_curriculum_v2.yaml \
  --output rear_parking/configs/compact_NEW --depth 5.5 --width 2.2
```

TensorBoard `http://127.0.0.1:6007/#scalars`에서
`parallel_compact/parking_parallel_compact_ongoing/train`, `eval`을 선택한다.
작업 전18093 실제 PPO step 체크포인트를 저장하고 새 실행에서 이어간다.
설정만 바꿔 실행 중인 프로세스가 자동으로 갱신된다고 가정하지 않고 새 프로세스로
전환했다. 마지막 정렬→진입→전체 통로 출발 순의 자동 승급·유지 평가는 유지한다.

## 이전 큰 평행주차 칸 실험

이전 실행은 **기존 후면주차 + 도로와 나란한 평행주차**를 섞은
`runs/parking_parallel_curriculum_v2_ongoing`이다. 설정은
`configs/auto_mixed_parallel_curriculum_v2.yaml`이다. 아래의 예전 실행 설명과 구분한다.

평행주차 칸은 길이6.2m × 폭2.45m, 도로 폭6m인 **합성 예시**다. 앞뒤 주차 차량과
연석 장애물이 있고, 우측·90° 회전된 장소·좌측의 세 배치를 사용한다. 실제 RViz의
기존 주차칸은 유지했다. 합성 장소는 MORAI 실측 지도가 아니며 MORAI에 연결할 수 있는
통합 좌표로 취급하지 않는다(`morai_connectable: false`). 기존 차량4.47m ×1.82m를
늘리거나 줄이지 않았고, 충돌·차체 전체 포함·정지·R기어 성공 조건도 유지했다.
평행주차 중앙 보너스는 `centering_edges: [0, 2]`로 좌우 간격을 측정한다.

에피소드의 기대 비율은 기존 후면주차50%, 평행주차50%다. 기존 후면주차는 목표까지
9.5~11.5m의 통로 출발을 유지한다. 새 평행주차 기술은 실제 시범에서 얻은 미완료
상태를 사용해 `finish`(목표까지0.30~0.75m), `entry_late`(0.75~3m),
`entry_early`(3~7m), `full`(실제 통로9.5~11.5m) 순으로 학습한다.
**현재 쉬운 단계의 성공률은 먼 통로 출발 성공률이 아니다.** 매 회차 전체 통로
출발24개도 `comparison_validation.json`에서 별도로 검사한다. 단계 승급은 유형별
성공80%·각 장소75%·이전 단계 유지75% 등의 기준을3회 연속 충족해야 한다.
회차는4096 실제 스텝이며 상한 없이 계속한다. 검증 시간 동안 학습 화면이 멈출 수 있다.

새 정책은 실제 성공 시범으로 초기화한128×128 ReLU MLP + SB3 PPO다. 기존64×64
Tanh 모델과 별도 분기이며, 새 네트워크 초기화의 누적 step은0부터 시작했다.
현재 분기는 그 뒤 실제 PPO8192 step 체크포인트에서 재개한다. 입력45개와 행동의
의미는 동일하다. 정규화 통계는 train 시범에서만 추정하고 PPO 재개·평가에서 동결했다.
평가에서는 시범 제어기 없이 신경망과 차량 제어 계층만 실행한다. 보상 가중치와 PPO
하이퍼파라미터는 기존 값을 유지했다. 체크포인트·로그는 삭제하지 않았다.

고정 평가에서 이전 후면주차는12/12 무접촉 성공이었지만, 새 전체 평행주차는
0/12 성공이었다. 마지막 정렬 단계도 초기 두 회차의 deterministic 평가에서는
0/12였다. 실제 학습 에피소드의 성공을 평가 성능으로 대신 보고하지 않는다.
수정 후의 최신 결과는 아래 상태 명령 및 `RESULTS.md`의 기록을 확인한다.

```bash
cd /home/a/morai_ws
# 실제 프로세스, 단계, 유형별 고정 평가와 전체 통로 출발 비교
.venv-parking/bin/parking-rl auto-status --output rear_parking/runs/parking_parallel_curriculum_v2_ongoing
# 실제 학습 로그 화면. R: 평행주차 기록 재생, V: 최신 상태, ESC: 화면만 닫기
.venv-parking/bin/python -m parking_rl.live_view --run rear_parking/runs/parking_parallel_curriculum_v2_ongoing
# 수동 평행주차는 처음부터 먼 통로 출발. 방향키/SPACE, N 새 위치, TAB 다음 칸
.venv-parking/bin/parking-rl --config rear_parking/configs/parallel_full_start_v2.yaml \
  manual --stage 3 --start-mode aisle --bay parallel_right_01
# 환경 및 회귀 검사
.venv-parking/bin/parking-rl --config rear_parking/configs/auto_mixed_parallel_curriculum_v2.yaml check
.venv-parking/bin/python -m pytest rear_parking/tests -q
# 별도의 전체 출발 평가. MODEL은 평가할 .../round_XXX/final 경로로 변경
.venv-parking/bin/parking-rl --config rear_parking/configs/auto_mixed_parallel_curriculum_v2.yaml \
  evaluate --model rear_parking/runs/parking_parallel_curriculum_ongoing/round_002/final \
  --cases rear_parking/configs/validation_mixed_parallel.json --source truth \
  --output rear_parking/reports/parallel_full_NEW.json --record rear_parking/reports/parallel_replay_NEW
# 저장된 실제 주행 재생(평가 --record가 만든 개별 JSON을 지정)
.venv-parking/bin/parking-rl replay rear_parking/reports/mixed_parallel_v1/trajectories_corrected/parallel/far_p0_parallel_right_01_g-1_r0.json --headless
```

재시작할 때는 중복 프로세스를 띄우지 않는다. 종료된 실행의 마지막 `round_XXX/final`
모델을 `--resume`에 넣고 **새 출력 폴더**를 사용한다. 아래는 현재 분기의 시작 명령이다.

```bash
.venv-parking/bin/parking-rl --config rear_parking/configs/auto_mixed_parallel_curriculum_v2.yaml \
  auto-train --resume rear_parking/runs/parking_parallel_curriculum_ongoing/round_002/final \
  --output rear_parking/runs/parallel_NEW
# 새 보상 대시보드(이미 실행 중이면 중복 실행하지 않음)
.venv-parking/bin/python -m parking_rl.dashboard \
  --source rear_parking/runs/parking_parallel_curriculum_v2_ongoing \
  --logdir logs/parking_dashboard/parallel_v2 --poll-seconds 1
.venv-parking/bin/tensorboard --logdir logs/parking_dashboard --port 6007 --bind_all
```

TensorBoard `http://127.0.0.1:6007/#scalars`에서
`parallel_v2/parking_parallel_curriculum_v2_ongoing/train`, `eval`만 선택하고
`reward_avg`를 확대한다. Smoothing을0.6 정도로 조절한다. Train은 완료 에피소드마다
최근50개의 실제 평균, eval은 실제 평가 묶음당 한 점이다. 단계별 출발 거리가 바뀌면
보상도 달라지므로 같은 고정 전체 평가와 함께 본다. 알고리즘 세부 로그는 원래 회차
폴더에 남는다. 자료 감사와 초기 실험은 `reports/mixed_parallel_v1/`에 있다.

평행칸 크기를 바꿀 때는 기존 YAML의 polygon 좌표도 일관되게 바뀌어야 하므로 새
설정을 생성한다. `--slot-depth`는 도로 방향 길이, `--slot-width`는 폭이다.
새 크기는 충돌·유효 시작·시범·학습·독립 평가를 다시 검사해야 한다.

```bash
.venv-parking/bin/python -m parking_rl.parallel_parking \
  --source rear_parking/configs/auto_parking_longer_distance.yaml \
  --output rear_parking/configs/parallel_NEW.yaml --slot-depth 6.2 --slot-width 2.45
```

아직 실제 카메라 오차를 반영한 평행주차와 MORAI 적용은 미검증이다. 세 합성 장소를
학습했다고 모든 도로·다른 크기·장애물 배치에 일반화했다고 볼 수 없다.

## 이전 거리 확대 실행

이전 실행은 **거리만 늘린** `runs/parking_longer_distance_ongoing`이다.
설정 `configs/auto_parking_longer_distance.yaml`에서 목표까지 최소 거리를
7.5→9.5m로 늘렸고 최대11.5m, 좌우±1m·방향±5°·목표6개 칸을 유지한다.
무작위 시작180개의 실제 거리는9.50~11.32m(평균9.79m), 차체와 입구 간격은
최소4.74m였다. 칸별 통로 제약 때문에 모든 칸에서11.5m까지 가능하다는 뜻은 아니다.
이전 최고 정책을 새 평가12개에 실행해12/12 무접촉 성공을 확인하고 이어 학습한다.
이는 고정 개발 평가 결과이며 더 먼 모든 위치나 MORAI 성공을 보장하지 않는다.
기존 현재 단계12개와 가까운8개를 유지 평가하고, 넓은 출발22개도 별도 비교한다.
차량·보상·성공 판정·관측 차원/정규화·PPO 설정은 바꾸지 않았다.

```bash
cd /home/a/morai_ws
.venv-parking/bin/parking-rl auto-status --output rear_parking/runs/parking_longer_distance_ongoing
.venv-parking/bin/python -m parking_rl.live_view --run rear_parking/runs/parking_longer_distance_ongoing
.venv-parking/bin/parking-rl --config rear_parking/configs/auto_parking_longer_distance.yaml \
  manual --stage 3 --start-mode aisle
# 새 자동 실행은 새로운 출력 폴더 사용
.venv-parking/bin/parking-rl --config rear_parking/configs/auto_parking_longer_distance.yaml \
  auto-train --resume rear_parking/runs/parking_far_curriculum_ongoing/round_003/final \
  --output rear_parking/runs/parking_longer_NEW
```

보상 그래프는 `http://127.0.0.1:6007/#scalars`에서
`longer/parking_longer_distance_ongoing/train`, `eval`을 선택한다.
새 exporter는 `--source rear_parking/runs/parking_longer_distance_ongoing
--logdir logs/parking_dashboard/longer`를 사용하며 기존 모델·로그는 보존했다.
시작/평가 검사 결과는 `reports/longer_distance_v1/`에 있다.

이전 단계별 자동 학습은 `runs/parking_far_curriculum_ongoing`을 사용했다.
먼 거리7.5~11.5m와 차체·입구 간격2.5m를 유지하고 첫 단계는 좌우±0.5m,
방향±3°로 제한한다. 지도에서 이 조건이 가능한 `angled_06`~`angled_11`부터
시작하고 뒤 단계에서11개 칸·큰 방향 차이로 확장한다. 학습 출발은100% 통로다.
새 정렬 평가12개, 종전 넓은 출발 평가22개, 가까운 유지 평가8개를 구분한다.
쉬워진 평가의 높은 점수를 종전 넓은 출발 성능으로 해석하지 않는다.

```bash
cd /home/a/morai_ws
.venv-parking/bin/parking-rl auto-status --output rear_parking/runs/parking_far_curriculum_ongoing
.venv-parking/bin/python -m parking_rl.live_view --run rear_parking/runs/parking_far_curriculum_ongoing
# 수동 운전도 먼 거리 시작 사용
.venv-parking/bin/parking-rl --config rear_parking/configs/auto_parking_far_curriculum.yaml \
  manual --stage 3 --start-mode aisle
```

설정은 `configs/auto_parking_far_curriculum.yaml`이다. `goal_distance_m`는 목표까지의 거리,
`min_entrance_body_gap_m`는 입구까지의 차체 간격 하한이다. `stand_off_m`와
`lateral_offset_m`는 후보 생성 범위이며 최종 거리와 다르다. 지도 통로·칸
배제·차량 전체의 영역 포함과 거리 조건을 동시에 검사한다.500회 동안 유효한
시작을 찾지 못하면 오류를 내고 가까운 위치로 대체하지 않는다. 명시적 평가·재생
시작은 자기 manifest의 분포를 유지한다. 화면 `start goal`은 실제 초기 목표 거리다.

새 자동 실행 명령(동일 출력 폴더에 중복 실행하지 않음):

```bash
.venv-parking/bin/parking-rl --config rear_parking/configs/auto_parking_far_curriculum.yaml \
  auto-train --resume rear_parking/runs/far_curriculum_fit_v1/model \
  --output rear_parking/runs/parking_far_curriculum_NEW
```

보상 전용 TensorBoard는 `http://127.0.0.1:6007/#scalars`의
`curriculum/parking_far_curriculum_ongoing/train`, `eval`을 선택한다. 새 exporter는
`--source rear_parking/runs/parking_far_curriculum_ongoing --logdir logs/parking_dashboard/curriculum`을
사용한다. 기존 곡선·모델·원본 설정은 보존했다. 차량·보상·성공 판정·PPO 설정과
관측 차원을 바꾸지 않았으며 기존 최고 정책을 이어받는다.

새 시범은 `runs/far_curriculum_demos_v2`의 train200/dev50개다. 모든 채택 주행은
성공·선 접촉0이며 목표 칸별 수를 균형화했다.20%는 실제 작은 조향 편차 주행 후
복구하는 사례다. prefix의 명령·상태·보상을 따로 저장하고 그 뒤의 실제 교정
명령만 모방학습 표본으로 쓴다. 시범 제어기는 감속을 보정했고 추론에는 포함하지
않는다. 관측45개를 유지하되 모방 단계의 actor는 교사의 입력인 목표·차량9개만
학습한다(나머지 입력 열의 가중치0). PPO에서는45개 입력 모두 학습 가능하다.
보상·성공 조건·차량 동역학과 PPO 하이퍼파라미터는 유지했다.

```bash
# 새 시범/모델을 만들 때 출력 폴더는 반드시 NEW 이름 사용
.venv-parking/bin/python -m parking_rl.bootstrap \
  --config rear_parking/configs/auto_parking_far_curriculum.yaml \
  collect --output rear_parking/runs/far_demos_NEW
.venv-parking/bin/python -m parking_rl.bootstrap \
  --config rear_parking/configs/auto_parking_far_curriculum.yaml fit \
  --dataset rear_parking/runs/far_demos_NEW \
  --source rear_parking/runs/parking_far_ongoing/round_002/final \
  --output rear_parking/runs/far_fit_NEW
.venv-parking/bin/python -m parking_rl.verify_demonstrations \
  --dataset rear_parking/runs/far_curriculum_demos_v2 \
  --output rear_parking/reports/my_demo_audit.json
.venv-parking/bin/parking-rl --config rear_parking/configs/auto_parking_far_curriculum.yaml \
  evaluate --model rear_parking/runs/far_curriculum_fit_v1/model \
  --cases rear_parking/configs/validation_far_profile_0.json --source truth \
  --output rear_parking/reports/my_broad_evaluation.json
```

최신 정책으로 회차를 이어가며 최고 정책은 별도로 보존한다. `clean_success_rate`
(성공하고 선을 한 번도 밟지 않은 비율)로 우선 선택하고 가까운 유지 성능이
최고 정책보다0.125를 넘게 떨어지면 최고 정책을 교체하지 않는다.
선택 지표0.2 초과 또는 유지 성공률0.25 초과 하락이3회 연속이면 최고 정책으로
복구한다. 복구해도 누적 실제 step은 되감지 않는다. 승급 예시 기준은 성공80%,
선 침범10% 이하, 유지 성공75%를3회 연속 충족하는 것이다. 회차 제한은 없다.
기존 넓은22개는 매 회차 `comparison_validation.json`에 따로 평가한다. 아직
학습하지 않은 넓은 상황이 첫 단계 승급을 영구 차단하지 않도록 비교와 유지
기준을 분리했다. 기준 통과는 모든 상황이나 MORAI 성공을 보장하지 않는다.

독립 실행 가능한 Gymnasium/Pygame 환경, SB3 PPO 학습·재개·평가, 주차칸 추적,
합성 인식 오차 실험, 읽기 전용 ROS 연결 진단을 구현했다.
**제공 모델은 실행 검증용이며 주차 성공 기준을 통과하지 못했다. MORAI 자율주차 성공은 미검증이다.**
인식 모델 학습은 이 패키지의 기능이 아니다. 기존 검출 결과를 사용하는 행동 정책만 학습한다.

## 정체 원인 비교 실험

`control_probe.py`는 실행 중인 학습을 변경하지 않고, 저장된11회차 모델과 동결한
정규화 통계를 사용해 사전에 고른8개 validation 상황을 비교한다. 학습 알고리즘·보상·
성공 조건은 바꾸지 않으며 프로브 결과를 실제 학습용 TensorBoard에 섞지 않는다.

- 원래 정책:1/8 성공, 통로0/4. 작은 속도를0으로 만드는0.05/0.10/0.15m/s 대역과
  작은 반대 기어 요청을 억제하는0.20m/s 대역도1/8 성공이었다.
- 0.15m/s 대역에서는 평균 기어 전환이47.875→37회로 줄었지만 성공률은 오르지 않았다.
- 목표 상대 좌표만 사용하는 진단용 피드백 제어기는 같은8개에서8/8 성공했다.
  통로4개는4/4 성공, 선 접촉0, 평균 위치 오차0.059m였다. 나머지 기본 출발 일부는
  선을 밟았으므로 모든 궤적을 깨끗한 시범으로 사용할 수는 없다.

**피드백 제어기 결과는 학습한 PPO의 성과가 아니다.** 넓은 통로·큰 방향 차이·장애물·
인식 오차·MORAI에 일반화된다는 증거도 아니다. 이 작은 첫 난도 표본이 물리적으로
해결 가능함과 모방 초기화의 가능성을 확인한 진단이다. 이 validation 궤적은 학습에
사용하지 않는다. 모방 초기화에는 별도의 학습 시드·출발 조건에서 시범을 새로 수집해야 한다.
이 진단 이후 독립 시범으로 모방 초기화를 구현했으며, 현재 실행은 맨 위의 먼 거리 학습이다.

```bash
# 출력은 반드시 새 폴더를 지정한다.
.venv-parking/bin/python -m parking_rl.control_probe \
  --model rear_parking/runs/parking_paint_v2_ongoing/round_011/final \
  --output rear_parking/reports/my_control_comparison
.venv-parking/bin/python -m parking_rl.control_probe \
  --model rear_parking/runs/parking_paint_v2_ongoing/round_011/final \
  --output rear_parking/reports/my_reference_comparison --reference-only
.venv-parking/bin/python -m pytest -q -c rear_parking/pyproject.toml rear_parking/tests/test_control_probe.py
```

현재 실행 결과는 `reports/control_probe_r11/comparison.json`,
`reports/reference_probe_r11/comparison.json`과 각 trajectories 폴더에 있다.
이는 반복 조정에 사용할 validation 표본이며 최종 held-out 성능으로 보고하지 않는다.
작은 반대 속도0.03m/s가 후진 정지 유지 중 기어를 바꾸는 사례도 단위 테스트로 재현했다.

## 보상 그래프 하나로 보기: reward_avg

현재 보상 전용 TensorBoard는 **http://127.0.0.1:6007/#scalars** 이다.
기존6006번 서버와 원본 알고리즘 로그는 유지했다. 새 로그 폴더는
`/home/a/morai_ws/logs/parking_dashboard`이며 Scalar 태그는 **`reward_avg` 하나**다.
`parking_paint_v2_ongoing/train`과 `.../eval`을 같은 카드에서 서로 다른 선으로 비교한다.

기존 점이 적던 원인은 에피소드 데이터 유실이 아니었다. SB3는 평균 보상을 PPO rollout
주기에 기록하고, 자동 검증은 각 `round_NNN/auto_validation_tb`에 회차당 한 점씩 기록했다.
실제로 확인한 회차에는 완료 에피소드 약120개와 rollout 로그31개가 있었고,
검증 run마다 점이 하나라 회차 사이의 선이 연결되지 않았다.
새 `parking_rl.dashboard`는 SB3 Monitor가 에피소드마다 flush한 `r,l,t`를 읽는다.
학습·환경·PPO·보상함수·하이퍼파라미터·기존 이벤트 파일과 체크포인트는 변경하지 않는다.
이미 실행 중인 학습은 재시작 없이 읽기 전용 exporter로 연결했다.

학습 곡선은 **실제 완료 보상 최근50개 평균**을 매 에피소드마다 기록한다.50개 미만이면
현재까지의 완료 개수로 평균을 낸다. 원본 r은 SB3 Monitor의 소수점6자리 기록을 사용한다.
미완료 에피소드를 성공/실패로 임의 종료하거나, 보간·가짜 보상·가짜 점을 추가하지 않는다.
평가는 사용자 선택대로 실제 묶음의 개별 보상을 별도50개 창에 순서대로 반영한 후,
**평가 묶음당 한 점을 해당 모델의 실제 학습 step**에 표시한다. 초기 baseline 평가도 실제
데이터가 있을 때만 포함한다. 평가 기록이 없으면 eval 이벤트를 만들지 않는다.
따라서 평가 선은 학습 선보다 점이 적은 것이 정상이다.

가로축은 초기 체크포인트의 timesteps와 실제 Monitor 에피소드 길이, benchmark의
`environment_steps`로 연결한다. 현재 연속 학습에서는 원래 `model.num_timesteps`와 같다.
회차 마지막 미완료 에피소드의 실제 실행 step도 benchmark로 반영하므로 다음 회차 사이에
작은 간격이 있을 수 있다. 모델 counter가 뒤로 돌아가는 과거 체크포인트를 재개할 경우에는
이미 실행한 실제 step을 포함한 누적 실행 축을 유지하고, 원래 모델 step도 ledger에 따로 보존한다.
더 앞으로 진행된 counter를 재개하면 그 실제 간격을 유지한다. 임의의 step 보간은 하지 않는다.
시작이0이 아닌 것은298,582스텝 모델에서 현재 v2 실험을 시작했기 때문이다.
다른 보상·입력 계약의 과거 실험은 하나의 추세로 섞지 않으며 원본6006 서버에서 볼 수 있다.

```bash
cd /home/a/morai_ws
# 터미널1: 에피소드 기록 실시간 반영(현재 백그라운드 실행 중이면 중복 실행하지 않는다)
.venv-parking/bin/python -m parking_rl.dashboard \
  --source rear_parking/runs/parking_paint_v2_ongoing \
  --logdir logs/parking_dashboard --poll-seconds 1

# 터미널2: 전용 TensorBoard(현재6007 서버가 꺼진 경우 실행)
.venv-parking/bin/tensorboard --logdir logs/parking_dashboard \
  --host 127.0.0.1 --port 6007 --reload_interval 1 \
  --samples_per_plugin scalars=1000000 --load_fast false --window_title 'Parking Reward'

# 서버 없이 한 번만 가져오기(exporter가 중지돼 있을 때)
.venv-parking/bin/python -m parking_rl.dashboard \
  --source rear_parking/runs/parking_paint_v2_ongoing --logdir logs/parking_dashboard --once

# 상태 확인: 실제 에피소드/점 개수와 마지막 step
cat logs/parking_dashboard/dashboard_state.json

# 실행 중에도 원본 보상·50개 평균·누적 step·이벤트 중복을 읽기 전용으로 검증
.venv-parking/bin/python -m parking_rl.dashboard --logdir logs/parking_dashboard --verify
```

Scalars에서 `reward_avg` 카드 우측 상단의 확대 버튼을 사용한다.
가로축은 **Step**, **Smoothing은0.6**으로 설정하고 train/eval run을 선택한다.
이 Smoothing은 화면 표시만 바꾸며 실제50개 평균 데이터는 바꾸지 않는다.
전체 구간이 안 보이면 확대/이동을 초기화해 전체 범위로 맞춘다.
자동 새로고침을 켜거나 Reload data/F5로 갱신한다. 파일·HTTP 데이터 반영은 검증했으며,
브라우저 자동화가 제공되지 않아 GUI의 실제 확대/Smoothing 조작은 미검증이다.

`reward_ledger.sqlite3`에는 원본 보상,50개 평균, 원래 모델 step, 표시 step을 보존한다.
exporter는 전용 폴더를 파일 잠금으로 단독 사용하고, 재시작 시 기존 이벤트와 ledger를
대조해 중복을 방지한다. 다른 실험을 같은 전용 폴더에 실수로 섞으면 거부한다.
TensorBoard 표본 제한 때문에 점이 줄어들지 않도록 서버에 `scalars=1000000`을 지정했다.

보이지 않을 때는 다음을 확인한다.

- **주소/폴더:** 보상 전용은6007이며6006은 기존 전체 지표다. logdir가 `logs/parking_dashboard`인지 확인한다.
- **Run/태그:** train/eval 선택과 `reward_avg` 검색 필터를 확인한다.
- **정지처럼 보임:** 완료 에피소드가 있어야 학습 점이 생긴다. 검증 중이면 새 학습 점은 잠시 생기지 않는다.
- **exporter 상태:** `dashboard_state.json`의 phase/pid/updated_at, `exporter.log`를 확인한다.
- **서버 오류:** `tensorboard.log`에서 포트 충돌을 확인한다. 중복 exporter는 `.writer.lock`으로 거부된다.
- **이전 구간만 보임:** 그래프 줌을 초기화하고 새로고침한다. 이벤트/원본 로그를 삭제하지 않는다.

검증 명령은 `.venv-parking/bin/python -m pytest -q -c rear_parking/pyproject.toml rear_parking/tests/test_dashboard.py`다.
실제 데이터 검증 결과는 `reports/dashboard_verification.json`에 있다. 보상 곡선 상승은 주차 성공률 통과와 별도다.

## 현재 실행: 회차 제한 없는 45입력 주차 학습

사용자의 지속 학습 요청에 따라 `runs/parking_paint_v2_ongoing`을 실행한다.
`auto_parking_paint_v2.yaml`은 `max_rounds: null`, `stop_on_target: false`이며
회차 예산 소진·검증 목표 충족을 이유로 종료하지 않는다. 정체 시 진단을 남기고
필요하면 이전 출발 난도로 돌아가며 최신 모델에서 계속 최적화한다. 최고 검증 모델은 별도 보관한다.
이것은 완벽한 주차나 무한한 실행 가능 시간을 보장하는 기능이 아니다.
PC가 켜져 있고 프로세스가 정상 작동하는 동안 CPU1 thread로 실행하며, STOP 요청은 모델을 저장하고 종료한다.

```bash
cd /home/a/morai_ws
.venv-parking/bin/parking-rl auto-status --output rear_parking/runs/parking_paint_v2_ongoing
.venv-parking/bin/parking-rl auto-stop --output rear_parking/runs/parking_paint_v2_ongoing
.venv-parking/bin/python -m parking_rl.live_view --run rear_parking/runs/parking_paint_v2_ongoing --wait-seconds 1800
```

이번 변경은 단순히 이전 실패 학습의 스텝 제한을 없앤 것이 아니다.
기존29개 입력에 **주차선 거리16개**를 붙인45개 입력을 사용한다. 차량 주변12m 이내의
유한한 선폭 스트립까지 거리/12를16방향으로 계산한다. 선은 별도 채널이며 고체 장애물이 아니다.
입력 지도에는 목표 칸 입구도 포함한 원래 선을 사용하며, 보상용 정답 목표로 입구를 잘라
인식 입력에 몰래 넣지 않는다. noisy 공급자는 선 정보도 관측 시점의 오차·편향·지연을 거쳐 전달한다.
실제 tracked 공급자가45개 입력을 사용하려면 명시적인 타임스탬프 기반 paint reader가 필요하다.

결정 간격은0.1초에서0.5초로 바꿨다. 목표 조향각·부호 있는 목표 속도 의미는 유지하고
명령을 더 오래 유지해 가감속과 정지 후 기어 전환이 실제로 진행되도록 한다.
물리 적분·이동 중 충돌/선 검사는 작은 substep으로 유지한다. PPO는512 rollout steps,
batch128, gamma.99, entropy.001로 설정했다. 이것은 MORAI 반응 보정 결과가 아니며
실제 MORAI 제어 주기·정지 감시와 별도 검증해야 한다.

입력 버전은 `rear_axle_paint_v2_45`이며 결정 간격도 preprocessing fingerprint에 기록한다.
옛29입력 모델을 그대로 연결하면 거부한다. `upgrade-paint`로 actor/critic 첫 층만 확장해
기존29개 가중치를 복사하고 새16개 열은0으로 초기화한다. 나머지 가중치는 보존하며
크기가 달라진 Adam optimizer는 새로 시작한다. 정규화의 기존29개 mean/variance/count를 복사하고
추가16개는 mean0/variance1 prior와 공통 count로 초기화한다. migration.json에 변환 내역이 있다.
이 보존은 같은 순간의 기존 입력에 대한 초기 정책 출력 보존이며, 변경된 제어 주기의 궤적 동일성은 아니다.
이번 warm start는 이전 검증에서 보존한 `auto_aisle_centered_v1/round_003/final`을 사용했다.

```bash
# 같은 변환을 재현할 때는 새 출력 폴더를 지정한다.
.venv-parking/bin/parking-rl --config rear_parking/configs/auto_parking_paint_v2.yaml upgrade-paint \
  --model rear_parking/runs/auto_aisle_centered_v1/round_003/final --output rear_parking/runs/my_paint_warm_start
.venv-parking/bin/parking-rl --config rear_parking/configs/auto_parking_paint_v2.yaml auto-train \
  --resume rear_parking/runs/my_paint_warm_start --output rear_parking/runs/my_ongoing_training
```

출발 난도는 직선에 가까운 통로 → 얕은 회전 → 기존 칸 앞 회전 → 가까운 통로 →
양방향 전체 통로 순이다. 첫 난도는 단순한 직선 접근 후보가 생성되지 않는 `angled_06`을
통로 목표에서 명시적으로 제외한10칸이고 이후11칸을 사용한다. 첫 단계의 기본 주차 검증에는11칸을 유지한다.
매16,384 결정 스텝마다 deterministic 정책으로 현재 난도42~44개를 평가한다.
성공률100%, 통로 선 침범0, 이전 기본 단계 성공률100%를3회 연속 충족하면 승급한다.
이전 통로 난도당 고정4개도 재검사한다. 해당 표본 외의 모든 이전 상황을 검증한 것은 아니다.
기존 중앙 정렬 보상·선 접촉 감점·차체 전체 포함·정지 성공 기준은 유지했다.
검증 목표에 도달해도 해당 고정 시나리오에서의 결과로만 기록하고 계속 학습한다.
주변 차량·벽과 실제 인식·MORAI 성공을 학습하거나 입증한 실행은 아니다.

새 CSV는 실제 x/y/yaw까지 기록한다. 최신 화면은 이 기록 상태를 직접 표시해 무거운
물리 재계산 때문에 화면이 늦어지는 것을 줄인다. `R` 재생과 `--check-only`는 실제 행동을
다시 적분하여 위치·방향·속도·조향·기어와 대조한다. 화면 제목/하단에서 TRAINING,
VALIDATING, LEARNING STOPPED를 구분하며 검증 중에는 정책과 정규화 통계를 갱신하지 않는다.
미사용 평가 시나리오는 자동 학습의 반복 판단에 넣지 않는다. 별도 held-out 평가가 필요하다.

```bash
.venv-parking/bin/parking-rl --config rear_parking/configs/auto_parking_paint_v2.yaml check
.venv-parking/bin/python rear_parking/tools/check_v2_exploration.py
.venv-parking/bin/python -m parking_rl.live_view --run rear_parking/runs/parking_paint_v2_ongoing --check-only
```

## 설치

이 작업에서는 별도 `.venv-parking`을 만들었다. 기존 `.venv-traffic`은 수정하지 않았다.
현재 작업 폴더는 Git 저장소가 아니므로 커밋 대신 체크포인트에 소스 SHA256을 저장한다.

```bash
cd /home/a/morai_ws
python3 -m venv --system-site-packages .venv-parking
.venv-parking/bin/python -m pip install 'torch==2.7.1+cpu' --index-url https://download.pytorch.org/whl/cpu
.venv-parking/bin/python -m pip install -e ./rear_parking
```

Python 3.12.3에서 설치·실행했다. ROS 없이 2D 기능을 사용할 수 있다.
`--system-site-packages`는 현재 PC의 NumPy·pytest 등을 재사용한다.
새 PC에서는 pytest도 설치한다. 실제 설치 버전은 `reports/environment-lock.txt`에 있다.

## 바로 실행

모든 명령은 `/home/a/morai_ws`에서 실행한다. `--config`는 **하위 명령 앞**에 둔다.

```bash
# 환경 API와 물리·학습·추적 테스트
.venv-parking/bin/parking-rl check
.venv-parking/bin/python -m pytest -q -c rear_parking/pyproject.toml rear_parking/tests

# 수동 운전: ↑ 전진, ↓ 후진, ←/→ 조향, Space 정지, R 재시작, P 일시정지, Esc 저장·종료
.venv-parking/bin/parking-rl manual --stage 1 --record rear_parking/reports/manual.json
.venv-parking/bin/parking-rl manual --stage 4 --record rear_parking/reports/manual_stage4.json
# RViz의 좁은 칸 선택: Tab 다음 칸, M 전체/근접 지도
.venv-parking/bin/parking-rl manual --stage 1 --bay angled_09

# 저장된 수동 운전 재생 / 표시 없는 동일성 검사
.venv-parking/bin/parking-rl replay rear_parking/reports/manual.json
.venv-parking/bin/parking-rl replay rear_parking/reports/manual.json --headless

# 미학습 행동 분포와 실제 2.5초 명령 응답 확인 / 환경 속도 측정
.venv-parking/bin/parking-rl exploration
.venv-parking/bin/parking-rl benchmark --steps 2000

# 새 학습: 출력 폴더는 비어 있어야 한다. 스텝 수는 성공 보장이 아니다.
.venv-parking/bin/parking-rl train --steps 100000 --output rear_parking/runs/truth_01

# 기존 체크포인트에서 추가 스텝 학습, 새 출력 폴더 사용
.venv-parking/bin/parking-rl train --steps 10000 --resume rear_parking/runs/truth_01/final --output rear_parking/runs/truth_02

# 실제 생성한 시험 모델 평가·기록·재생
.venv-parking/bin/parking-rl evaluate --model rear_parking/reports/verified_4096/final --source both --output rear_parking/reports/my_evaluation.json --record rear_parking/reports/my_trajectories
.venv-parking/bin/parking-rl replay rear_parking/reports/verified_trajectories/truth/held_out_s1_0.json --headless
.venv-parking/bin/parking-rl acceptance rear_parking/reports/verified_evaluation.json

# TensorBoard: PPO 손실과 보상 항목
.venv-parking/bin/tensorboard --logdir rear_parking/reports/verified_4096
```

수동 모드는 성공·충돌·시간초과 후 결과 화면을 유지한다. `R`로 같은 시작 조건에서
다시 시작하고 `P`로 일시정지한다. 학습의 시간 제한은 유지된다. 이전 기록은 새 기록을
저장할 때 `manual_history/`에 보존하며 `manual.json`은 가장 최근 주행이다.

PPO는 rollout 단위로 업데이트하므로 요청한 스텝 수가 `n_steps` 배수로 올림될 수 있다.
재개는 가중치·옵티마이저·누적 스텝·정규화 통계를 복원한다. 시뮬레이터/난수 상태까지
동일한 중간 프레임에서 이어지는 bitwise 재개는 제공하지 않으며 새 에피소드로 시작한다.

## 파일과 설정

| 경로 | 역할 |
|---|---|
| `configs/default.yaml` | 차량 근처 지도 정합 개별 칸 배치, 차량·보상·PPO 설정 |
| `configs/example.yaml` | 기존 2.8×5.5m 예시 배치 보존본 |
| `configs/validation.json` | 단계별 독립 검증 시작 조건; curriculum 전용 |
| `configs/held_out.json` | 학습과 단계 전환에 쓰지 않는 고정 20시나리오 |
| `configs/acceptance.yaml` | 단계·입력원별 최소 시행 수와 성공/충돌/시간초과 기준 |
| `configs/morai.yaml` | 확인된 토픽·단위 및 연결 전 미검증 계약 |
| `src/parking_rl/geometry.py`, `model.py`, `env.py` | 미터·초·라디안 물리, 충돌, Gym API, 표시 |
| `tracking.py` | 보정 카메라 지면 투영, 공분산·ID·저장·연결·상태 |
| `providers.py` | 정답·합성 오차·실제 추적 공급자와 공통 전처리 |
| `learning.py`, `cli.py`, `acceptance.py` | PPO, 평가·재생, 합격 판정 |
| `morai.py` | 기존 검출 변환, 상태/기어 안전 검사, ROS 읽기 전용 preview |
| `calibration.py` | 명시적 명령·측정 기록 비교 및 모델 파라미터 후보 적합 |
| `tools/inspect_ros.py`, `ros_env.sh` | 기존 ROS 환경에서 상태만 조사 |
| `tools/diagnose_policy.py` | 학습 전후 validation 궤적과 직선 후진 기구 검증 |
| `reports/` | 실제 결과, 모델, CSV, TensorBoard, 궤적, 환경 버전, 그림 |

기존 파일 변경은 `src/morai_vehicle_interface/morai_vehicle_interface/vehicle_state_publisher.py`의
245바이트 상태 패킷 조향 필드 추출뿐이다. 명령 송신 코드는 변경하지 않았다.
변경한 파서는 실행 중인 노드에 배포·재시작하지 않았다.

## 차량·좌표·종료 조건

2D 기준점은 뒤 차축 중심이며 x 전방, y 좌측, yaw 반시계 양수다.
`front=3.58`은 앞 오버행이 아니라 **뒤 차축에서 앞 범퍼까지 거리**다.
앞 오버행 = `front-wheelbase=0.88`, 차체 길이 = `front+rear=4.47`이다.
이 치수들은 실제 telemetry와 일치하지만 조향 지연·변화율·가감속·마찰은 예시다.
축간거리 2.7m에서 일정 실제 조향각 δ의 회전 반경은 `2.7/tan(δ)`다.
전진 좌조향은 yaw 증가, 후진 좌조향은 yaw 감소한다.

정규화 행동 `[a0,a1]∈[-1,1]²`는 앞바퀴 목표 조향각 `a0*max_steer`(rad),
부호 있는 목표 속도 `a1*max_speed`(m/s)로 바뀐다. 별도 `Actuator`가 실제 조향각·속도를
제한된 변화율과 가감속으로 갱신한다. 방향 변경은 감속 후 정지 문턱과 dwell을 통과해야 한다.
MORAI 속도를 목표 속도로 덮어쓰는 방식으로 연결하면 안 된다.

회전 차체 SAT 충돌과 이동 구간의 보수적 팽창 검사를 사용한다. 차체 모서리 이동량을
기본 3cm 이하로 나누고 각 구간 전체를 감싸서 얇은 장애물 통과를 막는다.
최대 약 3cm 이내의 보수적인 조기 접촉 판정이 가능하다. 이 값은 `sweep_resolution`로 조절한다.
전체 차체가 칸 안에 여유 4cm로 포함되고, 뒤 차축 목표 오차 25cm 이하·방향 오차 5도 이하·
속도 0.05m/s 이하·후진 기어인 상태가 0.6초 유지돼야 성공이다.
칸 중심은 차체 중심, 정책 목표는 뒤 차축 목표이므로 두 위치를 구분한다.

성공·충돌·영역 이탈은 `terminated`, 시간 제한은 `truncated`다.
종료 후 `step`은 오류이며 `reset`이 필요하다. 학습 VecEnv의 자동 reset과 일반 Gym API를 혼동하지 않는다.
현재 기본 주차선은 RViz의 실제 `/parking/paint_map` 토픽에서 읽은 135개 선분이다.
원본 `topdown_parking_lines.json`의 116개 흰 선과 live RViz 끝점 좌표 오차0.0m를 확인했다.
원시 선 좌표를 같은 미터 단위로 유지하고, 19개 사선 표시와 실제 선 두께9cm도 반영했다.
기존 개별 칸 polygon을 RViz가 실제 게시한 경계선의 교점으로 보정했다.
기본 목표 `angled_01`의 선 중심 외접 치수는 약 폭2.58×깊이5.11m이며 인접 `angled_03`, `angled_05`의
상대 위치·방향도 유지한다. `polygon` 네 모서리를 표시·성공 판정에 사용하므로
외접 직사각형 안에만 들어간 차체를 성공 처리하지 않는다.
폭·깊이는 약간 비직사각형인 선 중심 경계의 외접 치수이며, 성공 판정은 선 두께 절반과
기존 clearance4cm를 추가해서 차체가 선 안쪽에 들어가는지 검사한다.
RViz의 차량 ARROW는4×1.2m 표시이고 실제 차체 외곽이 아니다. 2D는 수신 제원4.47×1.82m를 유지한다.
수동 모드에서는 원본의 일반 주차칸11개를 선택할 수 있다. `--bay angled_09` 또는 Tab으로 선택한다.
이 좁은 칸의 선 중심 외접 치수는 약2.31×4.95m이고, 중앙 정렬 차체의 선 안쪽 최소 여유는
측면 약18cm, 앞뒤 약11cm다. 화면에도 이 중앙 정렬 시의 여유를 표시한다.
`M`은 같은 미터 비율을 유지한 채 전체 RViz 배치와 근접 보기를 전환하며 물리는 바꾸지 않는다.
MGeo 영역 전체를 개별 칸으로 나누거나, 그 외곽 변 길이를 한 칸의 폭으로 사용하지 않았다.
**현재 MORAI 화면과의 절대 정합·실측 정확도는 미검증**이며 실제 빈 칸 여부는 UNKNOWN이다.
4단계부터 생성하는 인접 차량은 합성 장애물이다. 확인되지 않은 실제 벽·기둥은 기본 지도 배치에
추가하지 않았다. 기존 벽·기둥 예시는 `configs/example.yaml`에서 실행할 수 있다.

```bash
# 기본: 지도 정합 주차칸. 창을 다시 열어야 수정값이 적용된다.
.venv-parking/bin/parking-rl manual --stage 1
# 이전 예시 배치
.venv-parking/bin/parking-rl --config rear_parking/configs/example.yaml manual --stage 4
# 차량 위치를 다시 읽고 주변 주차칸을 재생성 (실제 차량 명령 송신 없음)
source rear_parking/ros_env.sh
python3 rear_parking/tools/inspect_ros.py --seconds 4 --output rear_parking/reports/parking_layout_live_pose.json
.venv-parking/bin/python -m parking_rl.layout_import --pose-report rear_parking/reports/parking_layout_live_pose.json --output rear_parking/configs/default.yaml --validation-output rear_parking/configs/validation.json --held-out-output rear_parking/configs/held_out.json
# RViz 게시 선과 대조하여 실제 선 경계·두께·전체 표시 적용
python3 rear_parking/tools/capture_rviz_parking.py
.venv-parking/bin/python -m parking_rl.rviz_layout
```

입력 데이터·선택 기준·좌표 변환·제외한 지도 영역은 `reports/parking_layout_import.json`에 남긴다.
RViz 선분 일치·교점 보정·칸별 중앙 여유·차량 ARROW와 실제 차체 구분은
`reports/rviz_geometry_comparison.json`에 남긴다. 원본 게시 선이 바뀌어 정합이 달라지면 자동 가져오기를 거부한다.
기존 2.8×5.5m 평가 시나리오는 `validation_example.json`, `held_out_example.json`으로 보존했다.
새 validation/held_out은 새 칸의 좌표계에 맞춰 독립적인 시작 조건으로 다시 생성했다.
관측 스키마는 동일하지만 배치와 치수가 바뀌었으므로 과거 모델의 평가 결과를 재사용하면 안 된다.
현재 새 배치에서 PPO 성공률은 아직 평가·학습하지 않았다.

## 관측·인식 연결

스키마 `rear_axle_v1_29`는 다음 순서로 항상 29차원이다.

1. 차량 기준 뒤 차축 목표 x/12, y/12, 방향 차이 sin/cos, 칸 폭/6, 깊이/10
2. 실제 속도/max_speed, 실제 조향각/max_steer, 기어(-1/+1)
3. 차량 주위 16방향 거리/12 (최대 12m, 영역 경계 포함)
4. 목표 유효성, 최근 관측 경과시간/5, 위치 표준편차/1m, 방향 표준편차/0.5rad

모두 `[-1,1]`로 clip한다. `providers.encode`를 학습과 추론에 공통 적용한다.
실제 추적 목표는 `TrackedProvider`로 받아 별도 장애물 공급자와 빈 공간 판단을 요구한다.
정답 모드에서도 마지막 네 필드를 확보해서 noisy 추가 학습 시 차원이 바뀌지 않는다.
메타데이터의 스키마·이름·scale이 다르면 체크포인트 로드를 거부한다.
차원·의미를 변경하면 새 모델로 재학습해야 한다. 동일 차원 오차 모드 전환은 fine-tuning 가능하나
기존 성공률을 반드시 다시 측정한다. 16방향 ray는 작은 기둥을 놓칠 수 있어 좁은 환경에서는
더 조밀한 거리/로컬 occupancy 입력으로 확장하고 재학습하는 것이 다음 과제다.

`pixels_to_world`는 **보정된 rectified 픽셀**과 K, optical→vehicle extrinsic, 관측 시각 자세,
지면 평면을 받아 실제 좌표로 변환한다. 기존 `morai_camera.parking_pose_fusion.PoseTimeline.at`
출력을 그대로 사용할 수 있다. 최신 자세로 대체하지 않으며 자세의 frame/generation 변경 시
`SlotMemory.set_context`를 호출해 이전 맵 추정을 무효화해야 한다.

`SlotMemory`는 full geometry의 평균·공분산과 별도 full observation 시각을 저장한다.
Mahalanobis/위치/방향/크기 gate와 양방향 연결 모호성으로 이상치·인접 칸 혼동을 억제한다.
관측 반복으로 공분산을 1/N로 줄이지 않고 systematic floor와 잔차를 유지한다.
상태는 CANDIDATE → TRACKING → USABLE 또는 REOBSERVE다. 충분한 관측 위치 변화와
불확실성 한계가 필요하며 횟수나 차량과의 거리만으로 USABLE로 올리지 않는다.
USABLE도 정답이 아니며 항상 공분산을 함께 반환한다. 저장/로드 후 재관측 전에는 유효하지 않다.
화면 밖에서도 저장한 월드 위치에서 현재 차량 기준 상대 위치를 계산한다.

부분 관측은 기존 paint evidence에 남기되 보이지 않는 중심·끝점·깊이를 full Detection으로
만들지 않는다. 기존 `MARKING_CONFIRMED`만으로 새 tracker의 USABLE이나 빈 공간을 선언하지 않는다.
현재 검출에는 검증된 절대 공분산이 없어 `existing_slot_detection` 연결에는 측정한 공분산이 필수다.
선 방향의 π 모호성 때문에 목표의 출차 방향도 명시해야 한다.

## 인식 오차 실험과 추가 학습

`NoisyProvider`는 센서 모의 측정에 위치/방향 잡음, 에피소드별 고정 편향, 전달 지연,
dropout, 저장 목표의 age/불확실성 증가, 지연된 차량 추정을 적용한다.
장애물·칸 크기도 센서 측정 복사본으로 만들며 보상용 정답 객체를 공유하지 않는다.
현재 화면의 `visible=False`와 저장 목표 `valid=False`를 구분한다. 목표 무효 시 감속 정지한다.
**기본 분포는 예시이며 실제 측정 분포가 아니다.** 기존 기록의 중심 jitter를 절대 위치 오차로
해석하지 않았으며 이 오차 모델이 실제 모든 인식 실패를 다룬다고 주장하지 않는다.

```bash
cp rear_parking/configs/default.yaml rear_parking/configs/noisy_local.yaml
# noisy_local.yaml에서 perception.source를 noisy로 바꾸고 실제 측정 범위를 입력
.venv-parking/bin/parking-rl --config rear_parking/configs/noisy_local.yaml train --resume rear_parking/runs/truth_01/final --steps 10000 --output rear_parking/runs/noisy_01
```

현재 truth 정책 자체가 기준 미달이므로 noisy 추가 학습은 실제로 수행하지 않았다.
truth와 noisy 입력에 같은 가중치를 연결한 평가만 수행했다. `NoisyProvider`의 상태 입력과
`ParkingEnv`의 보상 계산 경로는 분리돼 있다.

## 학습·평가 기록과 curriculum

`initial/`, `checkpoint_N/`, `final/` 각각에 모델, 설정, 스키마, 버전, 소스 hash,
선택적인 VecNormalize 통계가 함께 저장된다. `training.vec_normalize=true`이면 통계를 저장·복원하고,
평가에서 `training=false`, `norm_reward=false`로 고정한다. 기본은 결정적 SI scale만 사용한다.
평가·추론은 eval mode로 학습·통계 갱신을 하지 않는다. 기본은 `predict(deterministic=True)`이며,
`evaluate --stochastic`은 고정된 시나리오별 난수 시드로 학습한 PPO 확률정책을 샘플링한다.
이때도 가중치·정규화 통계는 고정하며 호출 전 난수 상태를 복원한다.
`training.eval_deterministic`은 curriculum 검증 방식이다. 실제 사용할 추론 방식에 맞춰 명시해야 한다.

`progress.csv`, `episodes.csv.monitor.csv`, TensorBoard, `reward_terms.csv`에 PPO 지표,
성공/충돌/시간/조향/기어/진행 보상과 실제 상태·행동을 기록한다.
위치·방향 진행은 부호 있는 차분이므로 왕복·완전 회전으로 순진행 보상을 계속 쌓을 수 없다.
시간 비용과 조향/기어 비용은 작게 두었으나 보상 최적성이나 모든 악용 방지는 입증하지 않았다.

단계 1 짧은 직선 후진 → 2 시작 자세 변화 → 3 좌우/다수 목표 → 4 주변 차량·벽 →
5 좁은 통로/횡방향 접근 순이다. 5단계가 반드시 여러 기어 변경을 요구하는지는 아직
최적 경로로 검증하지 않았으며 설정·경로 난도 검증이 남아 있다.
현재 단계 success≥0.8, 이전 모든 단계≥0.7을 두 번 연속 충족해야 다음 reset부터 올라간다.
기본 validation은 단계별 4개로 개발용 표본이며 충분한 통계적 검증은 아니다.
최종 acceptance는 단계별·입력원별 최소 100회, 성공≥0.9, 충돌≤0.01, 시간초과≤0.05다.
조건을 통과해도 MORAI 성공을 뜻하지 않는다.

held_out은 별도 초기 자세/목표 배치의 에피소드이며 연속 영상 프레임 분할이 아니다.
배치의 차량/칸 치수는 일부 공유하므로 **새 주차장 일반화는 미검증**이다.
최종 test 결과로 반복 튜닝하지 않고 validation으로 조정한 후 새 test 집합으로 재평가해야 한다.

## MORAI 확인과 연결 상태

현재 실행 프로세스의 환경을 조사하여 도메인 13, LOCALHOST discovery와 Fast DDS 설정을 확인했다.
사용자 터미널은 도메인 0이어서 차량 토픽을 찾지 못했다. 중복 status 수신기를 띄울 필요가 없다.

```bash
source rear_parking/ros_env.sh
ros2 topic list -t --no-daemon
python3 rear_parking/tools/inspect_ros.py --seconds 8
ros2 topic echo /vehicle/parking_telemetry --once
.venv-parking/bin/parking-rl morai-preview --model rear_parking/reports/verified_4096/final
# 별도 터미널에서도 동일한 ros_env.sh를 source
ros2 topic echo /parking/rl_control_preview --once
```

preview는 ROS 상태 JSON만 게시하고 UDP 소켓이나 차량 명령 토픽을 만들지 않는다.
모델 파일 로드와 연결 진단은 실행했지만 **실제 정책 주행 어댑터는 아직 연결하지 않았다**.
2D gate 미달, 조향 부호/지연 미교정, 인식 공분산·공간 검증 부재 때문에 정지 상태를 유지한다.
기어 요청·측정 ACK timeout, 오래된 상태, 통신 실패, 잘못된 목표는 `RuntimeGuard`에서 검사한다.
이 guard의 모의 테스트는 실제 MORAI 통신 안전성 검증을 대체하지 않는다.

245바이트 상태 패킷은 공식 26.R1 문서상 offset 137/141에 전/후륜 조향각(deg)을 제공한다.
기존 source parser에 `front_steer_angle_deg_raw`, `rear_steer_angle_deg_raw` 추출을 추가했다.
현재 실행 프로세스는 변경 전 모듈이므로 이 필드가 아직 live 토픽에 없을 수 있다.
기존 주행을 멈추고 의도적으로 재빌드/재시작하는 다음 작업에서 배포해야 한다.
181바이트 패킷에는 같은 오프셋을 임의 적용하지 않는다. 원시 부호는 보존하고 검증 전에는
좌측 양수인 정책 조향각으로 간주하지 않는다.

문서상 차량 좌표 원점은 뒤 차축 중심이지만 현재 버전의 장착/오프셋과 조향 응답은
저속 일정 조향 기록으로 교차 검증해야 한다. 공식 문서와 로컬 코드 근거는 `INVESTIGATION.md`에 있다.
충돌 데이터와 Ghost 명령은 제품 문서에 있으나 로컬 충돌 포트/시나리오 reset 연결은 미확인이다.
`/parking/reset`은 기존 미션 초기화이며 시뮬레이터 차량 reset으로 사용하면 안 된다.

## 모델 응답 비교·보정

현재 기록에는 인식 재생과 도로 주행 기록이 있지만 확인된 rear axle 기준, 실제 앞바퀴 조향,
동기화된 저속 일정 조향/속도 명령을 모두 갖춘 보정 자료는 확인하지 못했다.
따라서 MORAI 동특성 적합은 미수행이다. 아래 포맷으로 수집한 기록을 비교할 수 있다.

```json
{"reference":"rear_axle","signed_speed_verified":true,"rows":[
  {"time":0.0,"x":0.0,"y":0.0,"yaw":0.0,"speed":0.0,"steer":0.0,"gear":1,"target_steer":0.2,"target_speed":1.0},
  {"time":0.1,"x":0.0,"y":0.0,"yaw":0.0,"speed":0.0,"steer":0.0,"gear":1,"target_steer":0.2,"target_speed":1.0}
]}
```

위 숫자는 **포맷 설명용이며 측정값이 아니다**. 실제 입력은 3샘플 이상, 간격 0.5초 이하,
SI 단위여야 한다. row i의 목표 명령은 i+1까지 적용된다. gear는 이 패키지의 -1/+1이다.

```bash
.venv-parking/bin/parking-rl calibrate my_measured_record.json --output rear_parking/reports/model_comparison.json
.venv-parking/bin/parking-rl calibrate my_measured_record.json --fit --output rear_parking/reports/model_fit_candidate.json
```

`--fit`은 scipy가 필요하며 실측 제원을 고정한 조향 지연/변화율·가감속·속도 이득의 후보를 구한다.
충분한 조향/속도 excitation이 없으면 거부한다. 후보는 식별 가능성이나 물리적 정확도를
보장하지 않으므로 다른 기록으로 검증하기 전 기본 설정에 자동 반영하지 않는다.

## 검증 결과와 남은 작업

실제 수행 결과는 `RESULTS.md`를 읽는다. Pygame RGB 렌더는 그림으로 확인했고 human 모드는
dummy video로 실행했다. **물리 키보드 조작, 실제 MORAI 후진 주차, 2D 기준 통과 모델,
측정 오차 기반 추가 학습, 실차량 응답 보정은 미검증/미완료**다.

다음 순서는 validation에서 정렬·정지 행동 진단 → 보상·입력·탐험 조정 → 충분한 독립
시나리오의 2D gate 통과 → 측정 오차 기반 추가 학습 → 정답 상태 MORAI 시험 → 실제 인식 시험이다.
시험 모델의 성공률이 0%인 상태에서 실제 MORAI 제어를 활성화하지 않았다.

## 2026-11-07 실제 RViz 배치 학습

`runs/rviz_train_20261107_01`: CPU1 thread, VecNormalize, 초기 후진 기어, 정답 입력으로
100,352스텝을476.33초에 학습했다. 마지막100개 학습 에피소드 성공률은78%였으나
이는 고정 정책의 독립 평가 성공률이 아니다.
**1단계 직선 후진만 학습했다.** 일반 칸11개의 catalog가 있지만 단계3에 도달하지 않아
전체11칸·좁은 칸 주차를 모두 학습했다고 보고할 수 없다.

마지막 모델의 확률정책으로 학습에 쓰지 않은 쉬운 후진11개 시나리오를 평가한 결과,
정답 입력11/11 성공, 충돌0, 평균 성공 시간10.43초였다. 동일한 합성 인식 오차 입력은
0/11 성공(전부timeout)이었다. 평균 행동을 쓰는 deterministic 최종 정책도 validation0/11이었다.
따라서 현재 모델은 **정답 입력·후진 기어·쉬운 상황·확률정책**에 한정한 개발 결과다.
11회는 acceptance의 최소100회에 못 미치며 MORAI 주행 기준은 통과하지 않았다.

```bash
# 실제 학습된 성공 에피소드 재생
.venv-parking/bin/parking-rl replay rear_parking/runs/rviz_train_20261107_01/stage1_demonstrations/truth/held_out_rviz_s1_0.json
# 같은 최종 확률정책으로 쉬운 held-out 시나리오 평가
.venv-parking/bin/parking-rl --config rear_parking/runs/rviz_train_20261107_01/final/config.yaml evaluate --model rear_parking/runs/rviz_train_20261107_01/final --cases rear_parking/configs/held_out_rviz_20261107_01.json --stage-limit 1 --source both --stochastic --output rear_parking/runs/my_stage1_evaluation.json
# 학습 곡선과 상태 확인
.venv-parking/bin/tensorboard --logdir rear_parking/runs
cat rear_parking/runs/rviz_train_20261107_02.status.json
```

첫 run의 `selected/`는 deterministic 검증으로 선택한 비교용 체크포인트다.
위 확률정책 결과와 재개 학습은 **`final/`** 모델을 사용한다.
`runs/rviz_train_20261107_02`는 이 final을 이어받아 시작 위치·방향을 바꾸는2단계부터
추가100,000스텝을 요청했다. curriculum도 확률정책으로 검사하며 CPU1 thread로 실행한다.
각 run의 `.job.json`에 PID·실행 명령·출력 경로가 있고, `.status.json`에 진행 상태가 기록된다.
학습 종료 후 validation으로 모델을 선택하고 별도55개 시나리오를 정답·합성 오차 입력으로 평가한다.
첫 run의 deterministic 비교 평가와 final 확률정책의 전체 난도 평가도 별도로 저장된다.
현재2단계 이후 결과는 진행 상태 파일을 확인해야 하며 미리 성공을 가정하지 않는다.

## 통로의 다양한 위치에서 시작하는 학습

사용자 요청으로 기본적인 칸 앞 시작을 넘어서는 `aisle`/`mixed_aisle` 시작 모드를 추가했다.
`src/morai_camera/morai_camera/parking_corridor.py`의 기존 통로 polygon과 주차 제외 구역을
동일한 로컬 좌표계로 옮겼다. 통로 구역 자체는 기존 사용자 지도 정합 자료이며
현재 MORAI의 실시간 빈 공간을 측정한 결과는 아니다.

시작은 차량 전체가 하나의 설정된 통로 polygon 안에 있고 모든 등록 칸·제외 구역과
겹치지 않는지 검사한다. 목표 칸 입구에서 거리1.2~4.5m, 좌우 오프셋±6m 후보를 만들고,
통로 진행 방향 양쪽과±20도 각도 변화, 정지 상태의 전진/후진 기어를 무작위화한다.
실패한 후보는 제외하며 통로 시작 생성에 실패했다고 쉬운 상황으로 몰래 대체하지 않는다.
이는 **시작 자세의 유효성 검사**이며 주행 중 실제 통로의 모든 경계·점유가 검증됐다는 뜻은 아니다.

`runs/rviz_train_20261107_02`는149,504스텝 체크포인트를 남기고 새 요청으로 전환했다.
`runs/rviz_train_20261107_03_aisle`은 해당 모델을 이어받아 추가100,000스텝을 요청했다.
시작 분포는 통로70%와 기존 짧은 후진30%이고, 바로 여러 칸·다양한 통로 자세를 학습한다.
시간 제한은80초다. 검증/평가는 통로22개(11칸×두 방향)와 기존 성능 유지22개로 구성한다.
curriculum 자동 승급을 기다리지 않고 이 시작 분포를 사용하며 모델 선택도 통로 단계 성능을 우선한다.
각 에피소드의 실제 시작 자세·목표·시작 종류는 `start_states.jsonl`에 기록한다.
이 새 조건의 주차 성공률은 학습과 독립 평가 결과가 나온 뒤 판단해야 한다.

```bash
# 통로에서 시작하는 상황 직접 확인
.venv-parking/bin/parking-rl manual --stage 3 --start-mode aisle --bay angled_09
# R: 같은 시작 재시도 / N: 새 위치·각도 / Tab: 다른 칸
# 실제 학습 분포·80초 제한과 동일한 수동 실행
.venv-parking/bin/parking-rl --config rear_parking/configs/training_rviz_20261107_03_aisle.yaml manual --stage 3 --start-mode aisle --bay angled_09
# 진행 상태 / 실제 생성된 에피소드 시작 조건
cat rear_parking/runs/rviz_train_20261107_03_aisle.status.json
tail rear_parking/runs/rviz_train_20261107_03_aisle/start_states.jsonl
```

통로 샘플165개(각 칸15개)·혼합 샘플200개를 확인했고, 관련 전체 테스트58개가 통과했다.
예시 화면은 `reports/aisle_start_preview.png`, 테스트 결과는 `reports/aisle_training_tests.xml`이다.

## 학습 과정을 화면으로 보기

TensorBoard 서버가 실행 중이면 `http://127.0.0.1:6006`에서 학습 곡선을 볼 수 있다.
`rollout/success_rate`는 통로/기존 후진이 섞인 학습 에피소드 결과다.
`rviz_train_20261107_03_aisle/validation_detail`에는 기록된 검증 JSON에서 추출한
단계별 성공률·위치 오차가 있어 통로 성능과 기존 후진 성능을 구분할 수 있다.

```bash
# 서버가 꺼져 있으면
.venv-parking/bin/tensorboard --logdir rear_parking/runs --host 127.0.0.1 --port 6006
# 실제 학습 명령 로그를 이용한 차량 화면
.venv-parking/bin/python -m parking_rl.live_view --run rear_parking/runs/rviz_train_20261107_03_aisle
```

차량 화면은 모델을 새로 실행하거나 원본 학습에 render를 켜는 방식이 아니다.
`start_states.jsonl`의 실제 시작 자세와 `reward_terms.csv`의 실제 행동을 같은2D 모델에 적용한다.
매 프레임의 속도·조향각·기어를 원본 로그와 대조하고, 불일치하면 표시를 중단한다.
현재 정답 입력 학습 로그만 지원하며 인식 오차 입력은 별도 기록이 필요하다.
최신 로그를 따라갈 때는 학습이 실제 시간보다 빨라 일부 화면을 건너뛴다.
`R`은 최근 완료된 통로 에피소드의 느린 재생, `V`는 최신 로그, `P`는 화면만 일시정지,
`M`은 전체/근접 지도, `Esc`는 화면만 종료한다. 창을 닫아도 학습 프로세스는 계속된다.
학습이 끝난 경우에는 로그 재생으로 시작하며 학습 종료를 화면에 표시한다.

## 자동으로 학습·검증·재개하기

`configs/auto_aisle.yaml`과 `auto-train`은 한 번의 고정 스텝 학습이 끝나면 다음 회차를
자동 실행한다. 각 회차는32,768스텝이며 최대8회다. 기존 체크포인트의 가중치와
VecNormalize 통계를 함께 이어받고 회차별 난수 시드를 바꾼다. CPU1 thread를 사용한다.

시작 분포는 통로70%, 기존1·2단계 유지30%다. 통로 안의 칸 입구 주변 회전 자세부터
가까운 통로 자세, 양쪽 진행 방향의 전체 통로 자세 순으로 시작 난도를 조절한다.
주차 성공 판정은 그대로 유지한다. 주행 중 통로 경계 제한·주변 장애물은 이번 설정의
학습 대상에 추가하지 않았다. RViz 지도 치수는 사용하지만 MORAI 반응이 보정된 모델은 아니다.

회차마다 별도 고정 validation44개를 확률정책으로 평가한다. 통로 성공률80% 이상과
기존 단계 각각60% 이상을2회 연속 만족하면 다음 난도로 이동한다. 성능이 나빠지면
더 강한 검증 모델로 돌아가 이어서 학습한다. 성공률 또는 같은 성공률에서 평균 위치 오차가
0.1m 넘게 개선된 경우만 진행으로 센다. 개선이3회 없으면 이전 난도로 돌아가거나
가장 쉬운 난도에서 `needs_review`로 종료하고 `diagnosis.json`을 남긴다.
이는 입력·제어·보상을 스스로 설계하는 기능이 아니며 성공을 보장하지 않는다.

장기 회전과 필요한 전후진을 시험하기 위한 설정으로 방향 개선 가중치2.0, 시간 비용
-0.02/초, 기어 변경 비용-0.05를 사용한다. 기존 설정과 다른 실험값이며 결과로 검증해야 한다.
`auto_training`의 회차 수·스텝 수·승급/정체 기준, `profiles`의 시작 범위를 수정할 수 있다.
관측 스키마와 행동 의미는 기존 모델과 동일하다. 재개할 때 PPO 학습률·배치·gamma·
entropy 설정은 새 config에서 적용하며 네트워크 구조는 저장 모델을 유지한다.

```bash
cd /home/a/morai_ws
# 새 자동 실행: 같은 출력 폴더를 재사용하지 않는다.
.venv-parking/bin/parking-rl --config rear_parking/configs/auto_aisle.yaml auto-train \
  --resume rear_parking/runs/rviz_train_20261107_03_aisle/selected \
  --output rear_parking/runs/my_auto_aisle
# 현재 실제로 시작한 백그라운드 작업의 상태
.venv-parking/bin/parking-rl auto-status --output rear_parking/runs/auto_aisle_v1
# 현재 회차의 로그 화면을 보고 회차가 바뀌면 자동으로 따라간다.
# 첫 initial/config.yaml이 만들어진 뒤 실행한다. 창 닫기는 학습 중지가 아니다.
.venv-parking/bin/python -m parking_rl.live_view --run rear_parking/runs/auto_aisle_v1
# 정상 중지 요청: 학습 callback에서 모델을 저장하고 종료한다.
.venv-parking/bin/parking-rl auto-stop --output rear_parking/runs/auto_aisle_v1
```

검증 중 중지 요청은 검증이 끝난 다음 확인하므로 즉시 종료되지 않을 수 있다.
중지·재부팅 후에는 상태 JSON의 `resume` 또는 `model`에 기록된 bundle을 `--resume`으로
넘기고 **새 출력 폴더**에서 실행한다. 감독 실행기의 회차·정체 카운터는 새로 시작한다.
일반 터미널에서 위 학습 명령을 직접 실행하면 터미널 종료 시 중단될 수 있다.
현재 `auto_aisle_v1`은 터미널과 분리해 실행했으며 컴퓨터 종료 후 자동 재시작은 설정하지 않았다.

`auto_status.json`의 phase가 `training`일 때 학습하고, `validating*`일 때 가중치와
정규화 통계 갱신을 멈추고 검증한다. `needs_review`, `stopped`, `failed`, `finished`,
`budget_complete`는 학습 중 상태가 아니다. PID와 실제 로그도 함께 확인한다.
`latest_run.json`은 현재 회차를 가리킨다. 각 회차에 모델·통계·CSV·TensorBoard·
`auto_validation.json`을 저장한다. `auto_validation_stage_3/success_rate`가 통로 검증 성공률이다.
최종 종료 시에만 새 시드로 분리한 `held_out_auto_aisle.json`44개를 평가하며 그 결과는
회차 선택에 사용하지 않는다. 정체 진단으로 종료하면 최종 평가는 생략한다.
MORAI 자동 제어와 acceptance 통과를 의미하지 않으며 MORAI 명령은 보내지 않는다.

## 주차선 접촉 감점

사용자 요청으로 `paint.py`에 실제 지도 선폭을 갖는 주차선 스트립과 회전된 차체 전체의
접촉 검사를 추가했다. **타이어만의 접촉이 아니라 범퍼·차체 모서리를 포함한 침범**을 센다.
`line_rules.enabled=true`일 때 `parking_paint`에 접촉을 시작하면 `reward.line_entry=-1`,
접촉 중에는 `reward.line_contact=-2`점/초다. 여러 선을 동시에 밟으면 하나의 연속 접촉으로
계산하고, 떨어졌다 다시 닿으면 새 진입 비용을 준다. 정지 상태의 접촉에도 시간 비용이 든다.
선 접촉은 감점이며 충돌 종료나 기존 성공 조건 변경은 아니다.

목표 칸의 **입구 구간만** 감점 대상에서 뺀다. 목표 칸 옆·뒤 경계선은 감점 대상이다.
입구가 긴 공용 선의 일부라면 해당 부분만 잘라 내고 나머지는 유지한다.
`entrance_edge`가 있으면 사용하고 일반 사각 칸에서는 차량 앞 방향의 변을 입구로 쓴다.
근접한 평행선 전체를 지우지 않도록 정합 허용 오차(`entrance_tolerance_m=.08`)를 적용한다.
기본 대상은 흰 주차선이며, 노란 빗금도 대상으로 삼으려면 `kinds`에 `access_hatching`을 추가한다.
이 규칙이 MORAI 주차장의 실제 통행 규칙과 동일한지는 미검증이다.

세부 적분에서 차체 점의 최대 이동량만큼 선 검사 범위를 보수적으로 확장하므로
한 스텝 사이에 얇은 선을 통과해도 검출한다. 작은 이동량만큼 근접 접촉을 일찍 잡을 수 있다.
접촉 구간은 화면에서 빨간색으로 표시하고 `Paint contact`, `entries`, `LINE PENALTY`를 표시한다.
CSV/TensorBoard에는 `line_contact`·`line_entry` 보상을 분리 기록한다. 평가에는
`line_violation_rate`, `mean_line_contact_seconds`, `mean_line_crossings`가 추가된다.
위반률은 한 번이라도 접촉한 에피소드 비율이며, 주차 성공률과 별도 지표다.

기존 `auto_aisle_v1`은 정상 중지하여 총233,046스텝의
`round_002/final`을 보존했다. 새 `configs/auto_aisle_lines.yaml`로
`runs/auto_aisle_lines_v1`을 시작했다. 가중치와 정규화 통계는 이어받으며,
관측29차원·행동2차원은 그대로다. 정책에 다른 주차선의 지도가 새 입력으로 추가된 것은 아니므로,
이 감점만으로 보지 못한 배치에서 선을 피할 수 있다고 가정하지 않는다.
기존 기록의 config는 수정하지 않았으므로 이전 로그 재생에는 이 감점이 소급 적용되지 않는다.

새 자동 실행은 검증 통로 위반률10% 이하도 난도 승급 조건에 포함한다.
성공률이 같을 때 선 접촉 시간이 늘어난 모델은 위치 오차만 줄었다는 이유로 채택하지 않는다.
접촉 시간이 줄어도 위치 오차가 악화되면 개선으로 세지 않아 정지만 하는 정책을 선호하지 않게 했다.
재개 모델을 새로운 보상으로 먼저 검증하고 각 회차32,768스텝, 최대8회 제한을 유지한다.

```bash
# 지금 실행 중인 새 학습 상태 / 중지
.venv-parking/bin/parking-rl auto-status --output rear_parking/runs/auto_aisle_lines_v1
.venv-parking/bin/parking-rl auto-stop --output rear_parking/runs/auto_aisle_lines_v1
# 첫 회차 초기 모델이 저장된 뒤 새 로그 화면
.venv-parking/bin/python -m parking_rl.live_view --run rear_parking/runs/auto_aisle_lines_v1
# 기본 수동 운전에도 감점 적용
.venv-parking/bin/parking-rl manual --stage 3 --start-mode aisle --bay angled_09
# 검사
.venv-parking/bin/python -m pytest -q -c rear_parking/pyproject.toml rear_parking/tests
.venv-parking/bin/parking-rl --config rear_parking/configs/auto_aisle_lines.yaml check
```

## 양쪽 주차선 사이 중앙 정렬 보상

`centering.py`는 목표 칸의 입구 양옆 두 경계선을 사용해 **회전한 차체 전체에서 각 선의
안쪽 가장자리까지 최소 거리**를 구한다. RViz의 기울어진 실제 quadrilateral 경계에
법선 거리를 적용하며, 뒤 차축의 단순 y값이나 화면 좌표로 계산하지 않는다.
`center_error_m = abs(left_clearance_m - right_clearance_m)/2`다.
차체가 칸 밖에 있거나 선 쪽 여유 공간이 기존 containment margin보다 작으면 정렬 품질은0이다.

차체 전체가 여유 공간을 두고 칸 안에 있을 때
`quality = exp(-0.5 * (center_error_m / lateral_scale_m)^2)`를 사용한다.
기본 `lateral_scale_m=.15`, `reward.center_progress=4`, `reward.centered_success=20`이다.
매 step의 추가 정렬 보상은 `4*(현재quality-이전quality)`다. 정렬이 좋아지면 가점,
나빠지면 감점이며, 움직이지 않으면0이다. 한 에피소드의 순 정렬 개선 보상은 최대4점이고
같은 상태로 돌아오는 왕복의 합은0이다(할인 전). 칸 밖 중앙선에 서 있으면 가점을 받지 않는다.

기존의 **차체 전체 포함·위치·방향·정지·후진 기어·유지 시간**을 모두 만족해
성공 종료할 때에만 기존100점 외에 `20*quality`를 한 번 지급한다.
좌우 여유 공간이 같으면20점, 중앙 오차15cm이면 약12.13점이다. 성공 조건은 완화하지 않았다.
주차선을 밟는 감점도 유지한다. 최종 성공 이전까지 잘못 정렬하거나 멈추기만 해서는
완료 보너스를 받을 수 없다. 중앙 보상으로 장기 주차 성능이 개선됐는지는 학습 후 검증한다.

설정은 `centering.enabled`, `centering.lateral_scale_m`, 위 두 reward 가중치로 수정한다.
CSV/TensorBoard에 `center_progress`, `centered_success`를 분리하고 CSV에 양쪽 여유 공간과
`center_error_m`를 기록한다. 평가에는 전체 및 성공 에피소드의 중앙 오차 평균을 따로 저장한다.
자동 모델 선택에서는 성공률·선 접촉 성능이 같은 수준일 때 성공 에피소드의 중앙 오차가
5mm 넘게 줄고 전체 위치 오차가 악화되지 않은 경우도 개선으로 본다.
정책 입력29차원과 행동2차원은 유지하며 이 측정값은 보상·평가에 사용한다.
새 정답 측정값을 인식 정책 입력에 추가하지 않는다. 과거 config·학습 로그에는 소급 적용하지 않는다.

`auto_aisle_centered.yaml`은 선 감점과 중앙 보상을 함께 사용한다.
기존 선 감점 실행을 정상 중지하고 검증에서 선택된 모델의 가중치·정규화 통계로
`runs/auto_aisle_centered_v1`을 이어서 실행한다. 회차32,768스텝·최대8회 제한은 유지한다.

```bash
# 새 보상으로 자동 실행 중인 작업의 상태 / 정상 중지
.venv-parking/bin/parking-rl auto-status --output rear_parking/runs/auto_aisle_centered_v1
.venv-parking/bin/parking-rl auto-stop --output rear_parking/runs/auto_aisle_centered_v1
# 화면: 기준 평가 중이면 첫 학습 회차 준비까지 기다린다.
.venv-parking/bin/python -m parking_rl.live_view --run rear_parking/runs/auto_aisle_centered_v1 --wait-seconds 600
# 수동 주행·검사
.venv-parking/bin/parking-rl --config rear_parking/configs/auto_aisle_centered.yaml manual --stage 3 --start-mode aisle --bay angled_09
.venv-parking/bin/parking-rl --config rear_parking/configs/auto_aisle_centered.yaml check
```

로그 화면은 감독 실행기 상태도1초마다 확인해 제목과 하단에 표시한다.
`TRAINING`은 실제 학습 프로세스가 살아 있는 학습 회차, `VALIDATING`은 모델 갱신을
멈춘 검증이다. `LEARNING STOPPED - no validation improvement`는 개선 정체에 따른
자동 중단이다. 이때 `V`는 마지막 로그 화면을 보여줄 뿐 학습을 재시작하지 않으며,
`R`로 움직이는 화면을 봐도 기록 재생이다. 감독 프로세스가 비정상 종료된 경우에도
기존 status의 `training` 문자열만 믿고 학습 중으로 표시하지 않는다.

## 정체 시 중단과 연속 학습을 구분하기

이전 `auto_aisle_centered_v1`은 `best` 재개 방식이라3회 모두265,814스텝의 동일한
baseline에서 각32,768스텝을 별도로 학습했다. 총98,304스텝을 처리했으나
최신 정책에3회 연속 누적한 학습이 아니었다.3회 정체 시 중단한 것은 **학습 완료 판정이 아니다.**

사용자 요청으로 `auto_aisle_continuous.yaml`은 `resume_strategy: latest`,
`plateau_action: report`로 바꿨다. 매 회차 마지막 모델·optimizer·VecNormalize를
그대로 다음 회차에서 이어받는다. 가장 좋은 검증 모델은 `best_by_profile.json`으로
별도 보관하며 최적화 경로를 되돌리지 않는다. 이전 best 방식과 stop 방식은
해당 옵션을 생략한 옛 설정에서 재현 가능하게 유지한다.

정체 시 회차의 `diagnosis.json`을 기록하고 계속 진행한다. 성공률·선 접촉·중앙 오차에
대한 평가와 난도 승급 조건은 유지한다. 무한 반복은 아니며 원래8회 중 이미 진행한3회를
빼고 **남은5회×32,768스텝**을 진행한다. 예산 종료는 학습 완료나 성공을 의미하지 않는다.
`benchmark.json`의 `initial_timesteps`, `final_timesteps`로 누적 재개를 확인할 수 있다.

새 작업은 `runs/auto_aisle_continuous_v1`이며, 바로 직전3회차의
`auto_aisle_centered_v1/round_003/final`(298,582스텝)에서 재개한다.
기존 최고 검증 모델도 이전 폴더에 보존했다. 성공 보장 없이 평가 결과를 계속 기록한다.

로그 진단은 `reports/plateau_review.json`에 있다.3회차에서 속도 명령의 부호가9,380회
바뀌었고 선 접촉 보상 합은-5,926.64로, 성공 보상 합500보다 크다. 이는 혼합 학습 에피소드
로그의 수치로 통로 주차에 성공했다는 뜻은 아니다. 실제 정책 입력29개에는 다른 주차선
위치가 직접 포함되지 않는 한계도 있다. 이 사실은 하나의 원인을 입증하지 않으며,
제어 지속성·보상 균형·선 관측은 별도 개선 후보다. 단순히 더 오래 학습하면 해결된다고 가정하지 않는다.

```bash
.venv-parking/bin/parking-rl auto-status --output rear_parking/runs/auto_aisle_continuous_v1
.venv-parking/bin/parking-rl auto-stop --output rear_parking/runs/auto_aisle_continuous_v1
.venv-parking/bin/python -m parking_rl.live_view --run rear_parking/runs/auto_aisle_continuous_v1 --wait-seconds 600
```
# 성공 시범으로 초기화한 뒤 PPO 이어 학습

`parking_rl.bootstrap`은 **새로 수집한 실제 2D 성공 궤적**으로 SB3 MLP의 행동을
지도학습하고, 그 모델을 기존 PPO 학습에 넘긴다. 평가 파일의 seed와 시작 자세를
수집에서 제외하며 train/dev 시범도 에피소드 단위로 분리한다. 시작 또는 주행 중
주차선 접촉, 충돌, 시간 초과가 있는 시범은 사용하지 않는다. `dev` 행동 오차로
지도학습 epoch를 선택하고, 기존 고정 validation으로 별도 주차 성공률을 확인한다.
추론 때는 일반 PPO 신경망만 실행하며 시범 제어기를 호출하지 않는다.

```bash
cd /home/a/morai_ws
.venv-parking/bin/python -m parking_rl.bootstrap \
  --config rear_parking/configs/auto_parking_bootstrap.yaml collect \
  --output rear_parking/runs/bootstrap_demos_NEW
.venv-parking/bin/python -m parking_rl.bootstrap \
  --config rear_parking/configs/auto_parking_bootstrap.yaml fit \
  --dataset rear_parking/runs/bootstrap_demos_NEW \
  --source rear_parking/runs/parking_paint_v2_ongoing/round_015/final \
  --output rear_parking/runs/bootstrap_fit_NEW
.venv-parking/bin/parking-rl \
  --config rear_parking/runs/bootstrap_fit_NEW/model/config.yaml evaluate \
  --model rear_parking/runs/bootstrap_fit_NEW/model \
  --cases rear_parking/configs/validation_paint_v2_profile_0.json \
  --source truth --output rear_parking/reports/bootstrap_validation_NEW.json
```

이 실험은 기존 보상·성공 판정·차량 형상을 유지한다. 새 설정에만 목표 속도
0.05 m/s 미만의 정지 영역을 추가했고, 이 제어 차이는 체크포인트 fingerprint로
구분한다. 종전 모델을 새 설정으로 바로 로드할 수 없으며 위의 명시적인 초기화가
필요하다. 가속·감속 제한과 정지 후 기어 전환은 그대로 적용한다.
PPO 미세조정은 학습률 `3e-5`, `n_epochs: 4`, `ent_coef: 0.0001`,
`target_kl: 0.01`, 초기 정규화 행동 표준편차 `[0.04, 0.02]`를 사용한다.
지도학습 손실은 `supervised_loss.csv`에 별도 기록한다. 지도학습 epoch를 환경
step이나 episode reward로 표시하지 않는다. 전체 자동 학습의 난도별 평가와
이전 단계 평가를 계속 사용하며, 2D 결과는 카메라·MORAI 검증을 대신하지 않는다.

2026-11-08 실제 비교와 선택 결과: `reports/bootstrap_v1/comparison.json`.
현재 실행은 `runs/parking_bc_ongoing`이며 `bootstrap_fit_v1/model`에서 시작했다.
통로 고정 validation20개 성공은 원래 PPO1개 → BC15개였다. 추가 PPO4096스텝은
14개, 정지 가중치 변경은12개, 정지 영역0.1 m/s는7개로 더 좋아지지 않아 초기
정책으로 선택하지 않았다. 주차선 침범과 어려운 기존2단계의 성능 저하는 남아 있다.
자동 학습은 검증 결과가 더 좋은 모델을 다음 회차의 출발점으로 유지한다.
가중치를 복원해도 실제 누적 step은 되감지 않는다. 회차당4096스텝이며 회차 제한은
없고 기존1·2단계와 통로 시작을 함께 학습·평가한다.

```bash
# 실제 현재 자동 학습 상태
.venv-parking/bin/parking-rl auto-status --output rear_parking/runs/parking_bc_ongoing
# 현재 학습 로그 화면; 화면 닫기는 학습을 중지하지 않는다.
.venv-parking/bin/python -m parking_rl.live_view --run rear_parking/runs/parking_bc_ongoing
# 새로 실행할 때는 반드시 새로운 출력 폴더를 사용한다.
.venv-parking/bin/parking-rl --config rear_parking/configs/auto_parking_bootstrap.yaml \
  auto-train --resume rear_parking/runs/bootstrap_fit_v1/model \
  --output rear_parking/runs/parking_bc_NEW
# 재부팅 후 실제 마지막 저장 정책에서 재개하려면 auto_status.json의 resume/model
# 또는 best_by_profile.json의 bundle을 --resume으로 지정한다.
```

보상 전용 TensorBoard는 기존 서버 `http://127.0.0.1:6007/#scalars`를 유지한다.
새 run은 `seeded/parking_bc_ongoing/train`과 `eval`이며 기존 곡선도 보존한다.
`reward_avg` 이외의 태그는 추가하지 않는다. 새 exporter를 독립 실행하려면:

```bash
.venv-parking/bin/python -m parking_rl.dashboard \
  --source rear_parking/runs/parking_bc_ongoing \
  --logdir logs/parking_dashboard/seeded --poll-seconds 1
# 이미 exporter가 실행 중이면 다시 실행하지 않는다. 아래 검증은 읽기 전용이다.
.venv-parking/bin/python -m parking_rl.dashboard \
  --source rear_parking/runs/parking_bc_ongoing \
  --logdir logs/parking_dashboard/seeded --verify
```

