# 자세가 확보된 최신 라이다 스캔 전달

기존 worker는 매번 가장 최근 스캔만 선택했습니다. 해당 스캔 끝점의 차량 자세가
아직 수신되지 않으면 XYZ 해석과 좌표 변환을 반복했고, 다음 스캔이 들어오면
이미 자세가 확보된 이전 스캔도 처리할 기회를 잃을 수 있었습니다.

최대 3개 원본 메시지를 보관하고, 아직 처리하지 않은 것 중 자세가 확보된 최신
스캔을 선택합니다. 대기 중에는 time 필드 범위만 읽고 XYZ/감지를 수행하지
않습니다. 새 자세/스캔 수신이 worker를 깨웁니다. 외삽이나 timestamp 재작성은
하지 않으며 기존 0.5초 freshness, 자세 gap, invalid/cloud 검사를 유지합니다.
새 invalid scan을 숨기지 않으며 선택한 스캔의 실패도 그 원래 timestamp로 냅니다.

같은 경로를 복구한 stationary 구간의 25초 전후 실측:
- detector scan age 중앙값 202ms -> 196ms, p95 231ms -> 213ms
- tracked canonical p95 533ms -> 473ms, 0.5초 초과 19 -> 0개
- current safety occupancy 중앙값 229ms -> 223ms, p95 256ms -> 249ms
- DESKEW_POSE_COVERAGE invalid 관측 2 -> 0개

부하/장면이 완전히 통제된 비교는 아니며 큰 최악 지연을 없앴다고 주장할 수
없습니다. 이후 구간에도 POSE_GAP/INVALID_SCAN_DURATION이 관측되었고 current
점유의 최대 age는 증가했습니다. 이전 안전 latch는 재시작 전 증거를 보존하여
복구했으며 이 수정이 latch를 해제하거나 주행 성공을 의미하지 않습니다.

지면 연결 그래프의 추가 일괄 계산도 비교했지만 전체 감지 중앙값 개선이 없어
채택하지 않았습니다. 최종 변경은 detector의 스캔 대기/선택 경로에 한정합니다.
증거: verification/transmission_comparison.json 및 원본 jsonl.
