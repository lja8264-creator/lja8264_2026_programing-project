# 마지막 장애물 합류와 입력 중단 복구 수정

## 기록으로 재현한 문제

`verification/final_obstacle_recorded_snapshot_20261101.json`은 이전 631m 경로의 마지막 정지 장면이다. 차량은 글로벌 station 약371.35m, 횡오차 약3.81m에 있고 글로벌 중심선은 앞차와 겹친다. 기존 scalar pass gate는 약374.36m다. 기존 선택기는 중심선이 막혔거나 그 gate를 넘지 않았으면 합류 후보를 제외했다. 남은 고정 offset 곡선은 연장되지 못해 제동 여유가 소진됐다.

같은 객체·차체·지도·여유 조건으로 16m와20m 대각선 합류 곡선의 검증 성공을 확인했다. 이는 글로벌 중심선의 점유 여부와 현재 옆 위치에서 합류하는 곡선의 점유 여부를 구분해야 함을 보여준다.

## 구현

`swept_rejoin_enabled`는 2단계 설정에만 활성화한다. 현재 위치에서 합류하거나, 짧게 평행 주행한 뒤 합류하는 전체 월드 곡선을 먼저 검증한다. 옆 구간의 유한 경로 끝에 도달하기 전에 준비할 수 있도록 hold와 return을 함께 생성한다. 기억 중인 장애물의 과거 점유와 모든 현재 관측을 함께 검사한다.

기존 입력 신선도·현재 차체·전체 trajectory 충돌·동적 예측·지도 도로·조향 제한을 유지한다. 새 합류 곡선에는 추가0.5m 추종 오차 여유로 충돌 검사를 하고, 0.3초/서로 다른3개 스캔의 확인 후 채택한다. 이 추가 여유를 넣기 전 격리 bicycle 시험에서 너무 이른 복귀에 따른 충돌이 발견되어 수정했다. 일단 채택한 곡선은 월드 좌표로 유지하며 새 관측으로 재검증한다. scalar pass gate를 삭제하거나 모든 조기 복귀를 허용하는 변경은 아니다.

`resume_started_mission`은 명시적으로 출발한 주행에 기존 입력 중단 대기를 적용한다. auto_start=false로 waypoint를 준비한 시험도 입력이 정상화되면 신선한 안전 경로 확인 후 재개할 수 있다. 초기 preview, 수동 정지, 경로 변경은 started=false로 이 권한을 해제한다. 안전 latch를 자동 reset하는 새 동작은 없다. 원본 시각과0.5초 장애물 timeout은 그대로다.

LiDAR support grid의 unique(axis=0) 그룹화를 stable lexsort로 바꿔 동일한 첫 관측점 인덱스를 더 적은 계산으로 얻는다. 관측점·폴리곤·ROI·객체 제외 규칙은 바꾸지 않는다. 무작위 중복/음수 grid와3D support 결과의 정확한 일치를 검사한다. `final_obstacle_grid_benchmark_20261101.json`의 시간은 이 그룹화 연산만의 측정이며 전체 실시간 지연 개선 수치가 아니다.

실제 글로벌 차선 변경 연결선도 기존20m 고정 대신 목표 속도와 최대 허용 차로 간격6m에 맞춰 길게 만든다. 1단계/legacy 기본값은20m다. 빈 직선 차선 변경이50km/h에서 횡가속 정책을 만족하는 회귀 검사를 추가했다. 이전 실제 첫 감속에는 미래 제동 preview도 관여했으므로 이것만으로 그 감속까지 해결했다고 주장하지 않는다.

## 참고한 공개 자료

- [Autoware 차선 변경 설계](https://autowarefoundation.github.io/autoware_universe/main/planning/behavior_path_planner/autoware_behavior_path_lane_change_module/): 준비 거리·속도·횡가속/jerk를 함께 고려한다.
- [Autoware 정적 장애물 회피 설계](https://autowarefoundation.github.io/autoware_universe/main/planning/behavior_path_planner/autoware_behavior_path_static_obstacle_avoidance_module/): 장애물 외곽 기반 회피·복귀 지점과 전체 경로를 검사한다.
- [Tesla AI 공식 개요](https://www.tesla.com/AI): 환경 표현·계획과 처리 지연 최적화의 개괄적 방향을 확인했다. 이 페이지의 내용으로 Tesla의 구체적인 합류 판정식을 재현했다고 표현하지 않는다.

## 검증 범위

`test_swept_rejoin.py`: 합성 taper에서 조기 합류의 전체 검증·서로 다른 스캔·곡선 유지·새 차단체, 그리고 로컬 실제 기록 장면을 검사한다. `test_started_mission_resume.py`: 수동 출발한 주행의 일시 입력 중단 후 확인 절차와 수동 정지 유지. `test_grid_support_indices.py`: 관측 보존. `test_smooth_avoidance_transition.py`: 속도 유지가 가능한 충분한 차선 변경 길이.

실제 주행 검증 결과는 별도 `verification/final_obstacle_*20261101*` 기록으로 남긴다. 단위 검사·기록 재생·모의 bicycle의 통과를 실제 MORAI 완주나 충돌 부재로 표현하지 않는다.

## 추가로 재현한 저속 고착

첫 실제 재시험에서 새 합류 곡선은 선택됐지만 코너 유지기의 과거 제한0.03895m/s가 남아 있었다. 당시 planner는약2.83m/s, 독립 제동 감시는약3.08m/s를 허용했다. 제한을 회복하려면 실제 속도0.5m/s를 넘어야 하는 조건 때문에 아주 느린 이동에 고착됐다. `final_obstacle_low_speed_deadlock_20261101.json`에 근거를 저장했다.

`corner_low_speed_ramp_enabled`는 이미 실행 중인 주행에서 fresh 안전 정보, 활성 코너 제한, 정렬된 충분한 검증 경로, 최근 실제 송신 조향과 현재 명령의 일치, 독립 제동 여유를 요구한다. 이때만3개 advancing scan/0.3초 확인과 기존1m/s² 상승률로 우선최대0.75m/s까지 제한을 회복한다. 움직임이 관측되는 속도에 도달하면 기존 코너 회복 조건을 사용한다. 대체된 측정 곡률0을 직선 종료 증거로 해석하지 않으며, 처음부터 preview 상태인 차량을 출발시키거나 latch reset을 하지 않는다.

`test_corner_low_speed_ramp.py`는 해당0.039m/s 고착의 탈출, 상승률, stale 송신 조향·불일치·latch·제동 여유 부족·기능 비활성 사례를 검사한다. 이 수정 전 실제 시험은 한 번 명시적으로 /mgeo/start를 요청해 코너 제한을 초기화한 뒤 마지막 장애물 통과와 글로벌 복귀를 확인했다. 이 개입이 있던 시험은 개입 없는 성공으로 표현하지 않는다. 그 실행은240초 제한으로 종료됐으며 저속 수정까지 포함한 최종 실제 재시험은 별도 이름으로 기록한다.
