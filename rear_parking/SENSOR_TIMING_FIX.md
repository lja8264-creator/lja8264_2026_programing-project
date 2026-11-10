# 주차 입력의 DESKEW_POSE_GAP 조치 — 2026-11-10

MORAI 재시작 후 기존 센서 스레드 CPU 제한의 대상 PID가 종료된 상태였다.
현재 시뮬레이터의 확인된 대기 루프5개가 CPU를 소모하고 있어 기존 검증 도구
`tools/morai_sensor_cpu.py --apply`로 다시 제한했다. 이 도구는 지원하는 MORAI 버전,
프로세스/스레드 생성 시각, 정확한5개 이름/연속 CPU 소비/근접 스레드 ID를 확인한다.
확실하지 않으면 적용하지 않는다. 차량/렌더링/작업 스레드와 학습 프로세스는 변경하지 않는다.

`start_morai_parking_rviz.sh`와 `start_morai_parking_inputs.sh`가 시작할 때 적용 여부를 확인한다.
이미 현재 프로세스에 적용되어 있으면 다시 바꾸지 않는다. 원래 affinity는
`~/.ros/morai_navigation/morai_sensor_affinity.json`에 저장한다.

```bash
# MORAI를 켜 둔 채 수동 재적용
python3 tools/morai_sensor_cpu.py --apply
# 필요 시 원래 affinity 복원(같은 프로세스/스레드가 남아 있는 경우만)
python3 tools/morai_sensor_cpu.py --restore
```

보정은 계속 활성화한다. `deskew_max_pose_gap_s=0.25`, 스캔/차량 상태의 기존
신선도 기준, 미관측 구간 거부는 그대로다. 누락된 자세나 타임스탬프를 생성하지 않는다.
학습/체크포인트/정책 설정은 이 조치에서 바꾸지 않았다.

## 확인 결과

- CPU 스레드 선택/되돌리기 및 보정 관련 테스트29개 통과:
  `reports/deskew_sensor_budget_tests.xml`.
- 적용 후20초 관찰: 자세 간격 최대0.210초,250ms 초과0회,
  raw OK102개/STALE4개. 원본: `reports/deskew_pose_gap_after_cpu.json`.
- 추가30초 관찰: 자세 간격 최대0.140초,250ms 초과0회,
  raw OK206개/STALE4개. 원본: `reports/deskew_pose_gap_final.json`.
- 실제 주차 입력 캡처: 정상 입력을0.303초에 확보,
  `reports/deskew_fix_capture.json`의 ready=true 및 obstacle valid=true.

관찰 구간에서 DESKEW_POSE_GAP은0회였지만 모든 부하·주행에서 없어졌다는 보장은 아니다.
간헐적 STALE_LIDAR는 여전히 관측됐다. 관찰 시작 시 쌓여 있던 자세 메시지가 전달될 수
있어 원본 최대 age에는 초기 메시지 지연도 포함된다. 여기의 간격은 실제 소스 시각 차이다.
실제 차량 명령 없는 측정이며, 주차 성공이나 주행 중 입력 품질을 보증하지 않는다.

재측정:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ROS_DOMAIN_ID=13 python3 rear_parking/tools/measure_parking_pose_gaps.py \
  --seconds 30 --output rear_parking/reports/pose_gaps_NEXT.json
```

추가 실제 입력 검사: `reports/deskew_fix_live_shadow/summary.json`의5초 구동 없는
실행은116 ticks, PPO10회, 재관측0회, fault=null, 차량 명령 전송 없음이었다.
현재 운영 중인 MORAI에도 CPU 제한이 적용돼 있으므로 RViz 재시작 없이 새 목표를
선택할 수 있다. MORAI를 다시 시작하면 위 실행 스크립트/수동 재적용 명령을 사용한다.
