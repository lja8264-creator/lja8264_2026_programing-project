# 입력 지연 개선 및 검증 현황

## 현재 적용 상태와 검증 결과

카메라 프리셋, 완전한 75패킷 수신, kernel timestamp 기반 자세 이력 보존,
중복 wake의 처리 예산 수정 및 MORAI spin thread CPU 배치를 모두 적용했습니다.
마지막 CPU 조정 포함 120초 관측에서 제어용 점유 age 중앙값 103.7ms,
p95 135.7ms, 최대 186.0ms, 새 유효 입력 간격 최대 227.3ms였고 무효 센서 입력은
0회여서 성능 목표를 통과했습니다. 이 기록에는 실제 주행이 포함됩니다.

동일 최종 설정의 독립 반복 120초 관측도 중앙값 61.6ms, p95 87.9ms, 최대
112.6ms, 새 유효 입력 간격 최대 184.2ms, 무효 입력 0회로 통과했습니다. 이
반복 구간은 정지 상태였습니다. 두 최종 구간 모두 LiDAR/차량 UDP kernel drop과
metadata 오류는 0회였습니다. 결과는 `comprehensive_confirmed_repeat_acceptance.json`과
`comprehensive_final_delivery_audit.json`에 보존합니다. 이전 단계의 실패도 아래에 남겨 단일 통과 관측으로 재발 해결을
주장하지 않습니다. 제어용 `/safety/current_obstacles`의 성능 목표이며, 추적/표시용
canonical 출력이나 모든 경로의 충돌 회피를 검증했다는 뜻이 아닙니다.

최종 실시간 확인에서 controller는 FINISHED였고, 실제 차량 위치와 현재 지정한
목적지 사이 거리는 0.251m였습니다. 현재 정지는 목적지 도착 상태입니다. 안전
입력은 valid, emergency=false, safety latch=false였으며 live stale/제동 검사는
유지했습니다.

## MORAI의 센서 thread CPU 배치

이 실행 중인 MORAI 버전은 Sensor Load에서 생성된 unnamed thread 5개가 각각
CPU 약 100%를 계속 사용했습니다. 이 5개만 한 logical CPU로 모으자 합계가
약 500%에서 100%로 줄었고 다른 main/render/job thread는 그대로 두었습니다.
전방 카메라 약 19.8fps와 온전한 75패킷 scan이 유지되는 것을 확인했습니다.
이후 30초 관측에서 pose 간격은 p95 46.4ms, 최대 64.1ms였습니다.

`run_lattice_follow.sh`는 `tools/morai_sensor_cpu.py --apply`를 먼저 실행합니다.
검증한 R1.260701.H3 실행 파일/유일한 동일 사용자 process/16-CPU layout에서,
동시에 생성된 연속 ID의 unnamed thread 5개가 두 구간 연속 80% 이상 CPU를
쓰는 패턴만 선택합니다. 다른 버전/복수 process/모호한 thread 집합이면 조정을
건너뛰고 표시합니다. main/render/job thread, process priority, GPU 설정 및 센서
주기는 변경하지 않습니다. 새 Sensor Load 후에는 실행 스크립트를 다시 실행하여
새 thread 집합을 재검증할 수 있습니다.

원래 affinity와 process/thread 생성 시각을
`~/.ros/morai_navigation/morai_sensor_affinity.json`에 저장합니다. 동일 PID가
재사용돼도 다른 process/thread를 복원하지 않으며 일부 적용 실패는 되돌립니다.
수동 복원은 다음과 같습니다.

```bash
python3 tools/morai_sensor_cpu.py --restore
```

기본 배치로 돌아간 뒤 성능 수치를 그대로 보장하지 않습니다. 최종 수치는 이
스케줄링 조건을 포함합니다. 선택/모호성 거부/원상 복구에 대한 9개 검사는 실제
process affinity를 건드리지 않는 격리 단위 테스트로 통과했습니다.

## 목표와 스캔 경계 개선 결과

10Hz 라이다의 원본 스캔 host-receipt timestamp부터 `/safety/current_obstacles`의
제어용 점유정보 도착까지 중앙값 100~150ms, p95 200ms 이하를 목표로 합니다.
성능 판정은 최대 age 300ms, 새 유효 스캔 사이 간격 300ms 이하, 관측 중 무효
제어 입력 없음도 요구합니다. 이것은 성능 목표이며 기존 0.5초 센서 watchdog을
늘리거나 변경한 것이 아닙니다. 이동 속도와 제동 거리 검사는 별도입니다.

MORAI 프리셋 적용 후에도 남아 있던 큰 원인은 드라이버의 스캔 경계였습니다.
실제 패킷을 관측하니 MORAI VLP16은 0~359.6도의 75패킷을 한 번에 보냈지만,
Velodyne 2.5.1 드라이버의 기본 600rpm 계산은 76패킷을 요구했습니다. 매번 다음
회전까지 기다리며 두 프레임을 섞었고, 이 때문에 스캔 내부 host 시간 폭이
중앙값 약 132ms, 최대 약 266ms였습니다. 이것이 INVALID_SCAN_DURATION의 직접
원인이었습니다. 임계값이나 원본 timestamp를 변경하지 않았습니다.

`run_lattice_follow.sh`에서만 `lidar_cut_angle:=6.19591884457987`을 기본 전달합니다.
355도 절단은 첫 block이 355.2도인 마지막 패킷까지 포함하여 현재 burst 안에서
끝납니다. 범용 lidar/map launch의 기본값은 -1로 유지하고 인자로 전달 가능합니다.
공식 드라이버의 [각도 절단 구현](https://github.com/ros-drivers/velodyne/blob/2.5.1/velodyne_driver/src/driver/driver.cpp)
및 실제 사용 바이너리의 격리 실행으로 동작을 확인했습니다. 회전수나 점을 줄이는
변경이 아닙니다.

| 항목 | 변경 전 45초 | 카메라 적용 후 60초 | 스캔 경계 수정 후 60초 |
|---|---:|---:|---:|
| 제어용 점유 age 중앙값 | 226.8ms | 188.2ms | 98.2ms |
| 제어용 점유 age p95 | 249.5ms | 227.1ms | 147.4ms |
| 제어용 점유 age 최대 | 292.1ms | 400.2ms | 170.3ms |
| 새 유효 점유 간격 최대 | 307.9ms | 681.5ms | 216.6ms |
| 감지 단계 무효 메시지 | 6 | 22 | 0 |
| 제어용 무효 메시지(반복 포함) | 43 | 163 | 0 |
| 성능 판정 | 실패 | 실패 | 통과 |

원본 stamp별 첫 유효 메시지만 집계하고 최초 2초를 제외했습니다. 각 측정 시점의
부하와 위치는 완전히 통제되지 않았으므로 개선 비율을 통제 실험의 결과로 해석하지
않습니다. 앞의 두 관측은 정지 상태였으며, 수정 후 기록에는 실제 MORAI 주행
약 10.3초, 최고 21.4km/h, controller의 FINISHED가 포함됩니다. 기록 도구는 읽기만
했고 이 구간에서 start/reset 명령을 보내지 않았습니다. 이 결과가 모든 경로나
충돌 회피, GPU crash 해결을 검증하는 것은 아닙니다.

수정 후 별도 30초 관측에서는 245개 scan이 모두 75패킷이었고 cloud 시간 폭은
중앙값 1.68ms, 최대 4.99ms였습니다. pose 간격 p95 55.1ms, 최대 85.1ms,
전방 카메라 수신은 약 20.1fps였습니다. 원본/최종 timestamp basis는 host receipt로
동일하며 하드웨어 취득 시각과의 동기화를 주장하지 않습니다.

## 패킷 유실에 대한 추가 수신부 보강

높이 보정 후 60초 관측은 중앙값 112.8ms, p95 163.4ms, 최대 age 215.6ms,
센서 무효 메시지 0회였지만 새 유효 입력 사이 최대 공백이 447.4ms여서 종합
판정은 **실패**였습니다. 이 실패 기록도 보존합니다. 단일 통과 구간만으로
재발 해결을 선언하지 않습니다.

관측 중 기본 Velodyne UDP 소켓에서 누적 패킷 유실 57개와 실제 수신 버퍼
212,992bytes를 확인했습니다. 해당 카운터와 447ms 공백의 정확한 시간 상관은
확인하지 못했으므로 인과를 단정하지 않습니다. 기본 각도 절단만으로는 패킷이
빠진 스캔의 완전성을 보장하지 않는 문제를 별도로 보강했습니다.

MORAI 실행 스크립트의 `morai_lidar_bursts:=true`는 전용 입력 어댑터를 사용합니다.
범용 launch는 기존 native driver 기본값이며, `morai_lidar_bursts:=false`로 native
각도 절단 경로를 선택할 수 있습니다. 전용 어댑터의 적용 범위는 현재 프리셋의
VLP16/단일 return/0.2도/75패킷 프로토콜입니다. 다른 포맷을 유효하다고 처리하지
않습니다. 실제 캡처의 모든 75패킷도 assembler로 검증했습니다.

- 모든 block의 header/방위각, 패킷 순서, frame tick, return/model, 길이를 검사합니다.
  누락/중복/역순/서로 다른 frame/불완전한 묶음을 게시하지 않으며 다음 완전한
  회전에서 복구합니다. 모든 점의 원본 바이트를 보존합니다.
- UDP 전용 스레드는 ROS 변환/게시를 기다리지 않고 계속 수신합니다. 완전한 최신
  frame 하나만 게시 대기하며 오래된 frame을 무한 적재하지 않습니다.
- Linux SCM_TIMESTAMPNS로 커널이 실제 받은 host 시간을 사용합니다. 큐에서 늦게
  꺼낸 패킷을 현재 시각으로 바꾸지 않습니다. kernel timestamp가 없거나 잘리면
  해당 frame을 버리며 userspace-now 대체값을 만들지 않습니다.
- SO_RCVBUF 요청은 4MiB지만 실제 OS 허용값은 425,984bytes였습니다. 이 실측값을
  진단에 노출하며 전역 sysctl이나 권한 설정은 바꾸지 않았습니다. 최대 원본 age
  0.5초 검사는 유지합니다.
- `/lidar/transport_status`에 kernel drop, 불완전 frame, metadata 오류, 만료 frame,
  실제 수신 버퍼, 원본 timestamp 기준을 게시하고 latency recorder가 함께 기록합니다.

격리 domain 118/private UDP와 실제 native pointcloud decoder 검증에서 28,800점,
원본 byte/header 보존, 누락 frame 거부/복구, ROS 게시 120ms 지연 시 원래 kernel
stamp 유지, 만료 frame 거부, 최신 완전 frame만 게시하는 것을 확인했습니다.
실제 MORAI에 가상 packet이나 vehicle 명령을 보내지 않았습니다.

## 실제 자세 이력과 처리 주기 보강

수신부 적용 후 동시 관측 A/B 양쪽에 같은 DESKEW_POSE_GAP 1회가 기록됐습니다.
따라서 모든 무효 입력을 관측기 문제로 분류하지 않습니다. 이때 게시된 고유 자세
stamp 간격은 약 165ms였으며 기존 150ms 보간 제한은 유지했습니다.

차량 상태 수신부는 drain에 들어온 여러 실제 고유 packet 중 마지막 것만 odometry로
게시하던 구조였습니다. kernel receipt stamp를 사용하고, 읽은 실제 고유 자세를
모두 순서대로 odometry/TF에 게시하도록 바꿨습니다. 제어 state는 그중 최신 하나만
즉시 전달합니다. 중복 packet으로 watchdog을 갱신하지 않고, 큐에 오래 머문 packet은
원래 stamp/나이로 STALE 처리합니다. 읽은 현재 시각으로 과거 packet을 새것으로
만들지 않습니다. frame/map 변화 latch와 기존 timeout은 그대로 유지합니다.

별도로 LiDAR worker가 이미 처리한 scan의 중복 odometry wake에도 100ms 처리
예산을 소비하여 다음 새 scan을 늦추던 버그를 고쳤습니다. 무작업 wake는 다음
새 cloud를 지연시키지 않으며 실제 새 scan과 invalid heartbeat의 10Hz 상한은
그대로입니다. 가상 시계로 기존 [0,100,200]ms 지연을 재현한 경우가
[0,100,140]ms가 되는지와 실제 scan의 상한, pose 대기 및 invalid 출력 상한을
검증했습니다. 가상 시계는 격리 단위 테스트에서만 사용합니다.

private UDP 검사에서는 늦게 한 번 drain하더라도 중간 실제 pose와 kernel stamp가
모두 보존되고, 최신 제어만 전달되며, 오래된 대기 packet/중복 packet이 유효 입력으로
갱신되지 않는 것을 확인했습니다. `/vehicle/status`에 kernel drop, metadata 오류,
odometry 게시 수 및 timestamp basis를 노출합니다.

## 전달 경로의 나머지 개선

- 실제 새 UDP 상태를 `/vehicle/state`에도 즉시 게시합니다. 10Hz 진단 타이머를
  기다리지 않습니다. 진단 heartbeat의 원래 관측 stamp와 중복 패킷 watchdog은
  유지합니다. 로컬 UDP polling은 20ms에서 5ms로 줄였고 원본/중복/새 패킷 수를
  진단에 노출했습니다. 스캔 경계 수정 전에는 새 차량 상태가 약 12Hz였고,
  후속 30초 관측에서는 약 27Hz였습니다. simulator 부하 변화도 포함된 수치입니다.
- 반복 조회가 많은 planner에만 한 스캔의 완전한 collision-input 형상과 정확한
  scan-time TF를 키로 한 geometry cache를 사용합니다. 매 호출의 원래 freshness,
  frame, validity, pose gap 및 TF 검사는 생략하지 않습니다. 캐시 반환 배열은 서로
  독립적입니다. 한번씩 처리하는 fast safety bridge에는 이 캐시를 켜지 않습니다.
- 저장된 37객체 입력의 반복 decode는 약 12.8ms에서 0.95ms였고 모든 출력 형상과
  메타데이터가 같았습니다. 이는 반복 함수 호출 성능이며 end-to-end 결과가 아닙니다.
- 이미 모든 점이 필수 support sample에 포함된 경우에만 불필요한 3D Qhull을
  생략합니다. 점/순서/객체 형상을 동일하게 보존한 것을 검증했습니다.
- polygon 계산의 반복 np.roll을 동일 좌표의 한번 복사로 대체했습니다.
- bringup과 lidar launch 패키징에서 __pycache__/pyc/pyo를 제외하여 반복 빌드 실패도 수정했습니다.

자세 이력/처리 예산 보강까지 포함한 전체 1,977개 테스트와 별도 17개 전달/평가기
검사가 통과했습니다. CPU 배치 도구의 9개 격리 검사도 통과했습니다. 실제 vendor 드라이버의 경계 격리 검증은 변경
도구의 자동 환경 설정 경로로도 다시 통과했습니다. 실시간 성능 측정과 무거운
회귀 테스트는 구간을 분리했습니다. 반복 120초 관측 중에는 짧은 launch 패키지
빌드가 포함됐으며 해당 구간도 제외하지 않았습니다.

스캔 경계 수정 후 추가 120초 결과는 중앙값 103.8ms, p95 154.3ms, 최대 192.2ms,
새 유효 입력 간격 최대 242.2ms, 감지/제어 입력 오류 0회로 다시 통과했습니다.
이 반복 구간은 정지 상태였고 실제 주행 관측은 앞의 60초 구간에만 해당합니다.

## 불러온 프리셋과 센서 좌표 변환 일치

프리셋 Load는 카메라와 함께 lidar 설정도 불러옵니다. 프리셋의 lidar 위치는
base_link 기준 (1.066, -0.005, 1.535)m인데 기존 TF는 (1.07, -0.01, 1.38)m였습니다.
MORAI 전용 실행 스크립트의 lidar_sensor_x/y/z를 프리셋과 일치시켰으며 범용
launch 기본값은 유지했습니다. 회전은 프리셋과 TF 모두 0입니다. 프리셋과 런처의
좌표가 다르면 실패하는 독립 계약 검사를 추가했습니다.

완료한 기존 목적지 기록은 보존했고, 정지/FINISHED를 확인한 뒤 통합 노드를
재시작하여 새 TF를 적용했습니다. 목적지에 이미 도착한 상태여서 이전 목적지의
새 주행을 시작하지 않았습니다. 당시에는 새 목표 대기였습니다. 최종 원본 cloud/주변 pose를 `comprehensive_calibrated_sensor.json/.cdr`에 보존했습니다.
그 짧은 캡처에서 static TF는 수신되지 않았으므로 실제 런타임 TF 확인은 별도의
`comprehensive_calibrated_tf_echo.txt`에 보존했습니다.

## 카메라 프리셋 적용 결과

원본 설정은 카메라 5개를 모두 30fps로 생성합니다. 별도 주차 뷰어는 전방을
최대 20fps, 다른 4개를 최대 10fps로 디코딩합니다. 전방 headless 수신기는 모든
도착 프레임을 처리하므로 모든 소비자가 이 상한을 적용한다고 주장하지 않습니다.
`config/parking_sensor_low_latency.json`은 생성 주기를 전방 20fps, 나머지 10fps로
설정합니다. 해상도, 압축 품질, ID, 위치, 네트워크, 라이다 등
다른 모든 필드는 원본과 동일한 것을 확인했습니다. 원본 preset은 덮어쓰지 않았습니다.

사용자가 MORAI Sensor Edit → Load로 적용했다고 확인한 뒤 60초를 재측정했습니다.
스캔 경계를 고치기 전 이 구간의 제어용 점유 age 중앙값은 188.2ms, p95 227.1ms,
최대 400.2ms였습니다. 새 유효 점유 사이 최대 간격은 681.5ms였습니다. 감지 단계에서 INVALID_SCAN_DURATION
19회와 POSE_GAP 3회가 나왔으므로 목표 판정은 **실패**입니다. 중앙값 개선만으로
오류 해결이나 안정적 주행을 주장하지 않습니다. 정지 상태 관측입니다.

공식 Sensor Load API의 read-only RPC는 실행 서버에서 UNIMPLEMENTED여서
네이티브 UI 적용은 사용자가 수행했습니다. 파일 생성과 실제 적용을 구분하여
`verification/comprehensive_camera_preset.json`에 기록했습니다.

## 격리 경계 검증과 재현

ROS 환경을 source한 상태에서 다음 격리 검증은 private loopback UDP/domain 117만
사용합니다. 가상 75패킷 burst를 실제 vendor 드라이버에 입력해 기존 설정에서
76패킷/두 frame 혼합을 재현하고, 변경 설정에서 12회 모두 75패킷/완전한 방위각/
단일 frame을 검증했습니다. 실제 차량 명령이나 MORAI 센서 포트는 사용하지 않습니다.

```bash
python3 tools/verify_morai_lidar_scan_boundary.py
python3 tools/verify_morai_burst_receiver.py
```

실제 연결의 read-only 기록과 평가:

```bash
python3 tools/record_smooth_latency.py --seconds 60 --name input_latency_check
python3 tools/evaluate_input_latency.py verification/input_latency_check.jsonl \
  --output verification/input_latency_check_acceptance.json
```

평가기에는 원본 source stamp, 첫 유효 scan, 유효 입력의 긴 공백, 마지막 입력 후
침묵, 무효/미래 timestamp, 주행 관측 여부가 포함됩니다. invalid heartbeat, 중복
scan 또는 정지 측정으로 합격/실주행 검증을 꾸미지 않습니다. 목표 미달 시에도
JSON 보고서를 저장하고 CLI 종료 코드 1을 반환합니다.

증거: `verification/comprehensive_*_acceptance.json`, 원본 latency JSONL 및
`verification/comprehensive_decode_cache_benchmark.json`.
