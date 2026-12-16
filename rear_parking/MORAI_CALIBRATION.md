# MORAI 저속 주행 측정과 2D 보정 후보

## 추가 반응 모델과 위치 기준점 진단

저장한 MORAI 기록으로 지연·초과 반응을 표현하는 선택적2차 속도 모델을 추가했다.
연속 검증 속도 오차는 기존0.090→0.063m/s다. 보고 방향과 이동 방향의 약1.4°
차이도 별도 기록에서 확인했으나 센서/물리 원점 오차로 확정하지 않았다.
**현재 학습/ROS에는 후보를 적용하지 않았다.** 자세한 수치·명령·한계는
[MORAI_CALIBRATION_V2.md](MORAI_CALIBRATION_V2.md)를 참조한다.


2026-11-08 실제 MORAI에서 측정했다. **측정·후보 적합까지 수행했으며, 현재 학습
환경에는 적용하지 않았다.** 기존 학습·모델·로그는 유지한다.

## 실제 수행

- 실행 중 노드에서 ROS_DOMAIN_ID=13을 확인했다. 기존 UDP9094 상태 수신을 공유하는
  ROS 구독 방식으로30초 수동 관측했다. 제어 명령을 보내지 않은 기록이다.
- 사용자가 빈 공간 정차와 도로주행 중지를 확인한 뒤 저속 시험을 수행했다.
- 첫 시험은 ROS 노드 종료로 상태가 끊겨 자동 중단됐다. 이동 단계 전에 정지 명령만
  송신했다. 실패 기록도 `active_001`에 보존한다.
- `active_002`: 정지 조향,0.3/0.7m/s 직진,±0.2rad 회전,후진을 실제 수행했다.
  상태1749개·실측 조향1528개·송신 명령930개를 기록했다. 기존 송신 브리지는 시험
  동안만 SIGSTOP으로 분리하고 완료 후 복원했다.
- 검증 준비에서 P기어가 확인돼 기존 D/R 전용 준비 검사가 중단됐다. P/N에서도 정지
  후 실제 기어 응답을 확인하고 시작하도록 보완했다. 실패 기록은 `validation_001`.
- `validation_002`: 다른 속도·조향값으로 별도 시험했다. 상태1472개·실측 조향1230개·
  명령677개. 이때 도로 노드가 종료된 상태여서 임시 **수신 전용 노드**만 사용했다.
  이 검증 기록은 파라미터 적합에 사용하지 않았다.
- 검증 종료 시 실측 속도 약−0.0000002m/s·P기어를 확인했다. 시험 송신은 종료했고,
  우리가 띄운 임시 수신 노드도 종료해 UDP9094를 반환했다. 자동 주행은 시작하지 않았다.

명령 모드/패킷은 기존 `morai_camera.parking_transport.parking_packet`을 재사용했다.
모드별 속도/가속도/브레이크 의미는 [MORAI26.R1 공식 UDP 문서](https://help-morai-sim.scrollhelp.site/ko/morai-sim-drive/26.R1/udp-1)를 확인했다.
주차 속도 제어와 기존 도로 가속도/PID 제어를 같은 데이터로 취급하지 않았다.

## 확인된 결과

실측 제원은 길이4.4699998m·폭1.8200001m·축간거리2.7000000m,
앞/뒤 오버행0.88/0.89m다. 기존2D 제원과 일치한다.

정지 조향 +0.15/−0.15rad 명령에 실측도 약+0.15/−0.15rad였고 별도 검증의
±0.12rad도 일치했다. 저속 회전에서 실측 조향과 yaw 반응의 부호가 일치했다.
전진/후진 속도의 부호도 실제 이동 방향과 일치했다. 최대 조향각 전체 범위 검증은 아니다.

속도는0.7m/s 목표에서 약0.843m/s까지 초과했고, 별도 검증의0.5m/s 목표에서는
약0.861m/s까지 초과했다. 후진에서도 초과 반응이 있다. 현재2D의 단순1차 속도
추종기는 이 초과 반응을 표현할 수 없다.

고정 제원으로 조향 지연·변화율,가감속 한계·속도 이득의 후보를 구했다.
각 구간 초기 속도/조향은 실측값으로 초기화했으며 위치·방향 전체 궤적의 적합은 아니다.

|별도 검증 RMSE|기존2D|후보|
|---|---:|---:|
|속도|0.0920m/s|0.0655m/s|
|앞바퀴 조향각|0.04277rad(2.45°)|0.02285rad(1.31°)|

**후보를 채택하지 않았다.** 감속 파라미터가 탐색 상한6m/s²에 걸렸다. 이는 MORAI의
실제 감속 한계가6이라는 뜻이 아니다. 초과 반응을 지원하지 않는 모델이 반응을
억지로 맞추려는 결과일 수 있다. 조향의 약0.017초 후보도 샘플 시간 규모에 가까워
실제 지연을 그 정밀도로 확정할 수 없다.

MORAI position 기준점도 아직 확정하지 않았다. 저속 운동으로 추정한 뒤 차축 대비
오프셋은 시험별로 일관되지 않아 채택하지 않았다. `base_link`라는 이름만으로 뒤 차축
좌표라고 간주하지 않는다. 따라서 후면주차/MORAI 연결 검증 완료로 보고하지 않는다.

![실제 별도 검증 기록과 구간별 오차](reports/morai_calibration_v1/validation_comparison.png)

## 구현 파일

`src/parking_rl/morai_capture.py`: ROS 수신 전용 기록/진단. 상태·실측 조향·실제 송신
진단·안전 명령·source odometry를 원본 타임스탬프와 함께 저장한다.
`morai_drive_probe.py`: 저속 시험과 단독 송신 제어. 신선한 상태·정지·기어 응답을 확인하고,
상태/지도 변화·속도1.2m/s 초과·원점에서7m 이탈·경쟁 송신 프로세스 발견 시 중단한다.
마지막에는 정지 명령을 보내고 가능한 정상 완료 시 원래 기어를 복원한다.
충돌 센서 기반 중단은 아직 연결되지 않았으며 빈 공간 전제가 필요하다.

`morai_probe_analysis.py`: 상태와 실측 조향을 맞추고 **상태 시점 이전에 실제 송신된
명령**만 연결한다. invalid·중복/역행 상태 타임스탬프를 제외한다.
`morai_component_fit.py`: 별도 시험 기록으로 속도/조향 채널 후보를 검증한다.
`morai_probe_plot.py`: 실제 데이터와 오차 비교 그림을 재생성한다.
`calibration.py`: 기존 적합에서도 실측 제원을 고정하고 실측 조향 잔차를 사용하도록 수정했다.
`configs/morai.yaml`은 실제 확인한 피드백 배포 여부만true로 변경했다. 조향 전체 매핑,
geometry calibration,2D acceptance 등 미검증 플래그는 유지한다.

## 재현 명령

`/home/a/morai_ws` 기준이다. 기록/시험은 ROS Jazzy 환경의 **system python3**,
분석/학습은 기존 `.venv-parking`을 사용한다. SciPy1.11.4에서 실행했다.

```bash
.venv-parking/bin/pip install -e './rear_parking[calibration]'
# 수신 전용: 기존 수신 노드를 중복 실행하지 않는다. 새 출력 경로 사용.
rear_parking/scripts/record_morai_calibration.sh rear_parking/reports/capture_NEW 30
# 실제 기록 분석
.venv-parking/bin/python -m parking_rl.morai_probe_analysis \
  rear_parking/reports/morai_calibration_v1/active_002/events.jsonl \
  --output rear_parking/reports/morai_analysis_NEW.json
# 기존 후보 재현. 출력 폴더는 새로 지정한다.
.venv-parking/bin/python -m parking_rl.morai_component_fit \
  --config rear_parking/configs/hierarchy_v1/config.yaml \
  --train rear_parking/reports/morai_calibration_v1/active_002/events.jsonl \
  --validation rear_parking/reports/morai_calibration_v1/validation_002/events.jsonl \
  --output rear_parking/reports/fit_NEW
.venv-parking/bin/python -m pytest rear_parking/tests/test_morai_capture.py rear_parking/tests/test_calibration_acceptance.py -q
```

아래 시험 명령은 **MORAI 차량을 움직인다.** 사용자 확인과 동일하게 빈 공간·정지,
중지된 도로 미션,신선한 상태 수신이 필요하다. 기존 송신 브리지가 없을 때만
`--no-road-bridge`를 사용한다. 있으면 실제 PID를 확인해 `--bridge-pid PID`로
분리한다. 다른 주행을 실행하면서 시험하지 않는다.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=13
python3 rear_parking/src/parking_rl/morai_drive_probe.py \
  --no-road-bridge --validation --output rear_parking/reports/probe_NEW
```

다음은 위치 기준점의 확인과,실제 초과 반응·기어 전환을 표현하는 속도 모델 개선이다.
그 뒤 별도 기록의 연속 궤적에서도 검증하고,검증한 후보 설정으로 기존 정책을 다시
평가해야 한다. 현재 실행 중인 학습에 후보 값을 자동 적용하지 않는다.
