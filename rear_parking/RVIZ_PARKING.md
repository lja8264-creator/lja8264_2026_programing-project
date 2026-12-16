# RViz에서 칸을 클릭해 주차 목표 지정

최신 기본 구성은 [PPO_POSITIONING.md](PPO_POSITIONING.md)의 칸 밖 자세 잡기→조기 PPO 전환이다.
파란 경로는 알고리즘,보라색은 PPO 예상 궤적이며,기존 아래 늦은 전환 성공은 이전 기록이다.

기존 RViz의 `/goal_pose`는 도로 경로 목표였다. 강화학습 주차는 별도의
`/parking/rl_goal`을 받아 지도에 저장된 개별 칸으로 변환한다. 도로 목표 토픽으로
주차 클릭을 전달하지 않는다.

```bash
cd /home/a/morai_ws
# RViz 선택과 경로 검증·미리보기. 차량 명령 없음.
./rear_parking/scripts/start_morai_parking_rviz.sh
# 클릭한 칸을 검증한 뒤 실제 MORAI 주차
./rear_parking/scripts/start_morai_parking_rviz.sh --active
```

1. 열린 **주차 전용 RViz**의 상단 **2D Goal Pose**를 선택한다.
2. 원하는 **청록색 칸 안에서 마우스를 누르고 짧게 끌었다 놓는다**.
3. 선택된 칸이 **초록색**으로 바뀌고 번호 옆에 `SELECTED`가 표시된다.
4. 기본 모드는 검증된 분홍 경로를 표시하고 정지한다. `--active`로 시작한 경우만
   최신 입력·전체2D 검증·무구동 점검을 통과한 뒤 실제 구동한다.

빨간 칸은 기존 후면 정책 검증 미통과라 선택하지 않는다. 칸 밖이나 경계선의 모호한
클릭은 가까운 다른 칸으로 바꾸지 않고 거부한다. 마우스 화살표 방향 대신 지도 칸의
방향을 쓴다. 현재 다른 주차 작업이 실행 중이면 목표를 변경하거나 다음 목표를
예약하지 않으며,완료/정지 후 새로 클릭해야 한다. 도로 주행 제어와의 소유권 검사는
실제 주차 어댑터에서 계속 수행한다.

화면 상단 지도 텍스트와 `reports/rviz_parking_XXXXXX/selector/status.json`에
`WAIT_CLICK`, `SELECTED`, `CAPTURE`, `VALIDATION`, `SHADOW`, `ACTIVE`, `BLOCKED`,
`PREVIEW_READY` 상태가 표시된다. 각 클릭의 입력·검증·구동 로그는 해당 폴더의
`click_...`에 보존된다. 실패 이유는 `selector.log`에도 기록된다.

기존 RViz 창을 그대로 쓰려면 Tool Properties에서 **2D Goal Pose의 Topic을
`/parking/rl_goal`로 변경**하고,Fixed Frame을 `mgeo_local`로 설정한다. 선택 노드는
실행 중이어야 한다. 새 전용 설정에는 이 연결이 저장돼 있다.

`Ctrl+C` 또는 RViz 창 닫기는 이 실행기가 연 RViz/선택 노드/직접 소유한 작업만
종료한다. 실제 주차 중에는 MORAI 부모 프로세스에 SIGINT를 보내 기존 제동 종료를
사용하고,독립 UDP 감시 송신기를 함께 죽이지 않는다. P 응답은 신선한 정지 피드백이
있는 경우에만 요청·확인한다. 다른 사용자의 주차 작업을 임의로 중단하지 않는다.

현재 지원 범위는 저장 지도와 검증된8개 칸이다. 카메라 빈 칸 인식,선택 즉시 모든
상황의 성공,가려진 공간의 안전을 인증하지 않는다. 기존 선 침범 감점·물리 충돌
차단·최종 차체 포함 기준은 그대로 사용한다.

구현: `morai_rviz.py`, `scripts/start_morai_parking_rviz.sh`, `config/rl_parking.rviz`.
별도 `--pick-only`는 칸 선택·표시·ROS 메시지만 검사하고 경로나 차량을 실행하지 않는다.
실제 ROS pick-only 시험에서 `angled_03` 클릭 메시지가 정확히 선택된 것을 확인했다
(`reports/morai_rviz_v1/ros_click_result.json`). 이는 실제 마우스 조작이나 해당 칸의
MORAI 주차 완료 검증을 뜻하지 않는다.


## 실제 클릭부터 주차 완료 검증 (2026-11-09)

사용자가 `--active`로 연 RViz에서 `angled_01`을 선택한 뒤,선택→입력 캡처→전체2D
검증→무구동 점검→실제 MORAI 구동→고정 후면 정책 전환→정차→P 응답까지 연결을
확인했다. 중간 재실행 없이 실제 구동이 성공으로 끝난1개 사례다.

- 전체 실제 구동 프로세스105.02초,측정 제어 tick 구간99.61초.
- 최종 위치 오차0.03777m,방향 오차1.3616°,차체 전체 포함true.
- 정지 성공 조건 연속0.945초,P 응답true,실측 샘플 선 접촉0.
- 장애물 감시 오류/독립 송신기 fallback/재관측 중단0.
- 실제 입력은 저장 지도와 측정 차량/장애물이며 카메라 주차칸 인식이 아니다.

원본: `reports/rviz_parking_mrPv8v/selector/click_3146315420118/active/summary.json`.
별도 측정 평가: 같은 click 폴더의 `actual_evaluation.json`.
다른 칸의 실제 주행 완료와 MORAI 엔진 충돌 이벤트는 별도 미검증이다.
