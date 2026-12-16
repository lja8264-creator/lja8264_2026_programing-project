# 처리 부하 감소 (2026-10-25)

벽 선분의 RANSAC 후보 50개를 배치 계산하고, 객체 연결에서는 거리 조건을
통과한 쌍만 형상·공분산 검사를 합니다. 추적별 공분산 정밀도 행렬은 한 번만
계산합니다. 거리·형상·Mahalanobis 임계값, 박스 만료 시간, 원거리 최소 점 수는
변경하지 않습니다. 벽 후보의 난수 추출 순서는 달라져 같은 점군의 선분이
비트 단위로 같다고 보장하지는 않습니다.
저장된 동일 22객체 장면의 지도 처리 3회 cProfile에서 158ms→88ms를 관측했습니다.
서로 다른 오프라인 실행이며 실제 전체 파이프라인 속도/검출률 보장은 아닙니다.
147개 회귀 검사 및 벽/자차 이동 예측 통합 검증을 통과했습니다.
전체 삭제와 개별 추적 종료는 별도로 평가해야 하며, 처리 지연/가림/희소 점의
누락이 완전히 해결됐다고 주장하지 않습니다.

---

# 거리별 적은 점 후보 처리 (2026-10-25)

활성 설정은 근거리 20m 미만 최소 6점, 20~35m 최소 4점,
35m 이상 최소 3점입니다. 거리 판단은 최근접 관측점의 XY 거리이며,
점 수는 ROI·지면·voxel 처리 이후입니다. 가까운 구간 기준은 유지합니다.
적은 점의 먼 군집은 지면 대비 최고 높이 0.6m 이상이어야 하며, 수직 폭
0.25m 이상이거나 중앙 높이 0.6m 이상·XY 분포 폭 0.25m 이상인 한 줄
관측이어야 합니다. 한두 점 또는 거의 같은 위치의 점은 후보로 만들지 않습니다.
기존 2프레임 확인·부분 관측 박스 표시를 유지합니다. 3점은 장애물 후보이지
물체 종류/전체 크기를 확정한 것이 아니며, 먼 구간 오검출 위험은 남습니다.
설정 키는 sparse_far_distance=35.0, sparse_far_min_cluster_points=3입니다.

---

# 먼 물체의 부분 관측 표시 수정 (2026-10-25)

높이가 얇다는 이유만으로 모든 군집을 점으로 표시하지 않습니다. 낮은 표면
후보 또는 차량 기준 낮은 위치(ground_surface_max_z 이하)의 얇은 관측만
surface_only로 표시합니다. 그보다 높은 단일 링/얇은 관측은 장애물 박스로
표시하고 라벨에 partial을 붙입니다. 이미 학습된 박스 크기는 유지하며,
초기 얇은 관측 박스에는 화면 표시에서만 최소 높이 0.25m를 적용합니다.
원본 메시지/측정 크기를 키우거나 실제 전체 차체 크기라고 판단하지 않습니다.
바닥·인도의 지면 제거와 낮은 표면 표시, 건물의 정적 벽 표시는 유지합니다.

---

# 먼 장애물 검출 설정 변경 (2026-10-25)

활성 lidar.yaml의 전방 ROI를 35m에서 50m로 넓혔습니다. 후방 35m, 좌우
20m는 유지합니다. 20m 이내 군집 반경 0.6m/수직 간격 0.8m/최소 6점은
유지합니다. adaptive_clustering=true일 때 20~40m에서 반경을 최대 0.95m,
수직 간격을 최대 1.4m까지 점진적으로 늘립니다. 두 점 중 작은 반경·간격을
사용해 입력 순서 의존성을 줄입니다. 먼 물체가 서로 합쳐질 위험은 남습니다.
20m 이상에서 4~5점 군집은 지면 기준 최고 높이 0.6m 이상, 관측 수직 분포
0.25m 이상일 때만 허용합니다. 평평한 작은 바닥 조각의 최소 점 수를 전역으로
내리지는 않습니다. 기존 2프레임 확인과 지면/표시 필터는 유지합니다.

50m는 처리 ROI이며 검출 보장 거리가 아닙니다. 드라이버에 점이 없거나 가려진
부분은 복원하지 않습니다. 단일 링만 보이는 물체는 낮은/얇은 관측점으로
남을 수 있으며, 관측되지 않은 차체 전체 크기를 보장하지 않습니다.
합성 테스트는 45m 희소 수직 물체, 근거리 조건 유지, 바닥 조각 거부, 이웃
객체 분리, 순서 대칭성을 검사합니다. 실제 같은 점군에서는 20~35m 후보가
3개에서 5개로 늘었으나, 의미 기반 정확도나 검출률 향상 증명은 아닙니다.

---

# 현재 건물 표시 변경 (2026-10-25)

경로에 따른 숨김은 기본 해제했습니다 (`hide_offroute_structures=false`).
건물 후보는 지도 좌표에서 관측된 수직 벽 선분별로 표시합니다. 짧은 관측
이력의 방향·면 위치를 안정화하고, 방향 7도/수직 거리 22cm/끝점 간격 60cm
이내의 이어진 선분은 연결합니다. 별도 물체 ID로 검출된 같은 벽도 연결하며
직각 모서리와 떨어진 평행 벽은 분리합니다. 이는 의미 기반 건물 분류가
아니므로 가까운 평행 표면이나 긴 차량에서 오류가 있을 수 있습니다.
벽에는 차량의 속도 예측이나 박스 중심·크기 보간을 적용하지 않습니다.
알려진 벽과 맞는 짧은 부분 관측은 벽 표현을 유지합니다. 벽 선분 근거가
부족하면 실제 점만 표시하며, 파란 와이어 정육면체로 완성하지 않습니다.
실제 관측 시각부터 최대 0.8초만 유지하고, 미리보기로 관측 수명을 연장하지
않습니다. 지도/차량 오류 시 즉시 초기화합니다. 차량의 기존 추적과 원본
라이다 후보는 유지합니다. 시각·자차 자세 오차 자체를 해결하는 기능은 아닙니다.

검증: test_static_walls.py 및 tools/verify_static_wall_display.py. 합성 주행에서
이동·회전하는 자차, 분리/부분 벽 관측, 중복 제거·표시 ID·좌표 안정성을
검사합니다. 실제 모든 건물의 정확도와 시각 정합을 보장하지는 않습니다.

---

아래는 이전 작업 기록으로, 현재 설정은 config/lidar.yaml을 우선합니다.

# LiDAR 장애물 후보 검출

구현: `morai_lidar_perception/lidar_obstacle_detector.py`.
순수 점군 처리 함수: `morai_lidar_perception/detection_core.py`.
이 패키지는 차량 제어·경로 충돌 판단을 수행하지 않습니다.

## 실행

```bash
cd ~/morai_ws
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to morai_lidar_perception
source install/setup.bash
export ROS_DOMAIN_ID=13
./run_lidar.sh
# 종료: 다른 터미널에서 ./stop_lidar.sh
```

run_lidar.sh는 이미 사용하던 공식 Velodyne 패키지를 hash 검증 후 workspace의
`vendor/velodyne`에 복사한 prefix를 불러옵니다. 시스템 설치나 sudo는 필요하지 않습니다.
버전·원본 URL·SHA256은 vendor/velodyne/packages.lock.json에 기록했습니다.
vendor에는 COLCON_IGNORE가 있어 소스 패키지로 다시 빌드되지 않습니다.

기존 드라이버가 `/velodyne_points`를 게시하고 있다면 중복 수신기를 띄우지 말고:

```bash
moraiws
export ROS_DOMAIN_ID=13
ros2 launch morai_lidar_perception lidar.launch.py start_driver:=false
```

노드만 실행하면 기존 TF가 필요합니다:

```bash
ros2 run morai_lidar_perception lidar_obstacle_detector
```

MORAI LiDAR 설정: VLP16 UDP, Destination 수신PC:2368. 기존 저장 설정에서는
MORAI Host port=2369, Destination=127.0.0.1:2368, 600rpm(10Hz)입니다.
같은 UDP 포트의 기존 드라이버는 먼저 종료하세요.
카메라9092/차량상태9094 포트와는 별도로 동작합니다.

## 좌표계와 센서 장착 위치

- 입력 frame은 PointCloud2.header.frame_id에서 읽습니다.
- 처리/출력 기본 frame은 base_link: X 전방, Y 좌측, Z 위쪽입니다.
- tf2로 스캔 시각의 변환을 찾습니다. 변환이 없으면 TF_UNAVAILABLE로 보고하고
  장애물 목록을 유효하다고 내보내지 않습니다.
- launch는 기본 base_link→velodyne 정적 TF를 게시합니다.
- 저장된 Ioniq 장착 위치 (1.066,-0.005,1.535)m, 회전(0,0,0)을 기본으로 사용합니다.
  실제 활성 센서 위치·각도와 일치하는지 MORAI에서 확인해야 합니다.
- 다른 TF 노드가 같은 변환을 게시하면 `publish_sensor_tf:=false`로 실행하세요.
- 장착 위치 수정: `sensor_x:=... sensor_y:=... sensor_z:=...`, 회전은
  `sensor_roll/pitch/yaw` 라디안입니다.
- 전역 MGeo frame으로의 변환과 차량 자세 보간은 이 단계에 포함하지 않습니다.
  전용 RViz는 base_link 기준으로 보여주므로 지도 TF 없이도 사용할 수 있습니다.

## 처리

1. 입력 시각·PointCloud2 구조 확인, NaN/Inf 제외
2. 차량 좌표계 변환
3. ROI(기본 X -35~35m, Y -20~20m, Z -2~3.5m)와 자기 차체 제외
4. 15cm voxel 중심점으로 다운샘플링
5. 예상 지면 높이 ±0.6m 안에서 RANSAC, 위쪽 법선·기울기15도·지면 높이·지지면적 검사
6. 추정 지면에서 15cm~3m 위의 점을 장애물 후보로 선택
7. 기본 XY 평면에서 거리 0.6m로 클러스터링하고 점군 방향을 따르는 OBB 생성

VLP16은 먼 물체에서 수직 빔 간격이 커지므로 기본 클러스터링은 XY(BEV) 거리로
묶습니다. XYZ 클러스터링이 필요하면 `cluster_xy_only:=false`를 설정합니다.
한 빔에만 관측된 장애물도 버리지 않습니다. 박스는 관측 점의 범위이며 실제 물체의
전체 크기를 추정한 것이 아닙니다. 차체 제외 범위와 모든 임계값은 config/lidar.yaml에
있고 차종·센서·도로에 맞춰 조정해야 합니다. 파라미터는 시작 시 설정합니다.

지면 추정 실패, 과부하, 시각/좌표 오류, 수신 끊김은 valid=false로 표시하고 기존
박스를 지웁니다. 빈 목록이더라도 valid=false면 도로가 비었다는 뜻이 아닙니다.
정상 처리된 점군에서 후보가 없을 때만 valid=true, status=OK, objects=[]입니다.
자율주행에서 경로가 안전하다는 판정은 별도의 path_obstacle_checker가 해야 합니다.

## 토픽

| 토픽 | 타입·내용 |
|---|---|
| /velodyne_points | sensor_msgs/PointCloud2, 드라이버 입력 |
| /perception/lidar_obstacles | vehicle_state_interface_msgs/LidarObstacles, 후보 목록 |
| /lidar/obstacle_markers | visualization_msgs/MarkerArray, 상자와 거리 글자 |
| /lidar/filtered_points | sensor_msgs/PointCloud2, ROI·차체 제거·voxel 결과 |
| /lidar/ground_points | sensor_msgs/PointCloud2, 지면으로 분류한 점 |
| /lidar/obstacle_points | sensor_msgs/PointCloud2, 지면 위 후보점 |
| /lidar/status | diagnostic_msgs/DiagnosticArray, 처리 상태·스캔 나이·처리 시간 |

후보에는 프레임 내 번호, 중심 XYZ(m), 관측 크기XYZ(m), 최근접 점까지 XY 거리(m),
voxel 처리 후 점 수를 담습니다. 번호는 추적 ID가 아니며 스캔마다 바뀝니다.
거리는 차량 좌표계 원점 기준으로, 범퍼 여유거리나 제동거리가 아닙니다.
속도·객체 종류·충돌 위험도는 아직 계산하지 않습니다.
스캔의 원래 timestamp를 유지하며 0.5초 이상 오래된 입력은 사용하지 않습니다.
영상/주행 노드와 마찬가지로 ROS_DOMAIN_ID를 맞추세요.

```bash
moraiws
export ROS_DOMAIN_ID=13
ros2 topic echo /perception/lidar_obstacles
ros2 topic echo /lidar/status
```

RViz: Raw LiDAR=원본, 주황 점=지면 위 후보, 주황 상자=클러스터, 글자=프레임 번호·거리.
지금 단계는 기하학적 후보 추출입니다. 벽·차량·보행자를 의미적으로 분류하거나,
위험 물체만 골라내는 단계가 아닙니다. 낮은 물체·먼 거리의 성긴 점·경사 변화·
큰 평면 구조물에서는 오검출/누락이 가능하며 실제 센서 장면으로 검증해야 합니다.

## 검증

```bash
cd ~/morai_ws
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ROS_DOMAIN_ID=92 python3 -m pytest src/morai_lidar_perception/test/test_detection_core.py -q
python3 tools/verify_lidar.py
```

합성 지면/경사/장애물/차체/NaN/한 빔만 관측된 물체/과부하를 검사하고,
실제 설치된 노드를 domain92에서 실행해 객체 목록·RViz marker·수신 끊김·TF 누락과
복구·오래된 타임스탬프 처리를 확인합니다. 검증 결과는 verification/lidar_test.json입니다.
검증 중 차량 제어 명령을 보내지 않습니다.

## 건물/벽 박스 방향 보정

차량 축에 고정된 AABB 대신 XY 최소 면적 회전 상자를 사용합니다. orientation은
물체의 진행 방향이 아니라 관측 점을 감싸는 박스 축입니다. 긴 축을 X로 정규화해
폭/길이 교환으로 발생하는 불필요한 90도 전환을 줄입니다.

지도 화면에서는 차량 자세로 박스만 돌리지 않고 실제 관측 지지점(support_points)을
스캔 시각의 지도 좌표로 변환한 뒤 OBB를 다시 계산합니다. 따라서 차량의 yaw나
roll/pitch가 고정 건물 박스 방향에 그대로 섞이지 않으며 지도 Z축에 수직으로 표시합니다.
support_points는 원래 측정 점의 3차원 convex-hull 정점이며 임의로 만든 건물 꼭짓점이 아닙니다.

건물 전체나 ㄱ자 벽을 한 상자로 묶지 않도록 기본 8m보다 큰 군집은 구조물 축 기준
구간으로 나눕니다. split_large_clusters, max_box_extent로 조절할 수 있습니다. 이 때문에
한 건물이 여러 박스로 보일 수 있습니다. 작은 조각은 기존 최소 점 개수 조건을 적용합니다.

여전히 프레임별 기하학적 후보이며, 건물의 완전한 형상 복원이나 영구 객체 추적은
아닙니다. 가려진 면·성긴 점·거의 정사각형인 물체에서는 크기와 방향이 변할 수 있습니다.
건물/가드레일도 실제 고정 장애물 후보이므로 단순히 큰 물체라는 이유로 삭제하지 않습니다.


## 지도 화면의 박스 안정화·구조물 윤곽·낮은 노면 후보

map_obstacle_view는 지도 좌표에서 위치·크기·박스 축을 비교해 가까운 프레임의
후보를 연결합니다. 시각화 ID는 유지되지만 원본 /perception/lidar_obstacles의
id는 계속 스캔별 번호입니다. 스캔 timestamp가 같은 재전송으로는 확인 횟수를
늘리지 않습니다. 2개 관측에서 확인된 후보부터 표시하고 위치 예측·평활화,
크기의 느린 축소, 180도 대칭을 고려한 각도 평활화를 적용합니다. 거의 정사각형인
형상은 방향이 불확실하므로 각도를 매번 뒤집지 않습니다.
관측이 잠깐 누락되면 최대0.25초 동안 흐린 상자로 유지하고 제거합니다.
차량/LiDAR 오류나 맵 변경 시에는 바로 모두 지웁니다. 이 안정화는 표시용이며
제동 판단에 직접 쓰는 확정된 추적 결과가 아닙니다.

큰/길쭉한 군집은 실제 점에서 RANSAC으로 벽면 선분을 찾아 청록색 윤곽으로
표시합니다. ㄱ자 모서리를 하나의 채워진 직사각형으로 만들지 않습니다.
이는 기하학적 표현 선택이며 건물/차량 의미 분류가 아닙니다. 긴 차량도 윤곽으로
표시될 수 있습니다. 관측되지 않은 면을 완성하거나 정밀 건물 모델을 복원하지 않습니다.

낮은 면 필터는 지도 화면에서만 적용합니다. 지면 대비 최고 높이 0.35m 이하,
높이 변화 0.20m 이하, 길이 0.4m 이상인 low_surface_candidate 중 도로 밖의
후보를 숨깁니다. 도로와 겹치더라도 박스 두께 0.16m 이하이고 길이 3m 이상
또는 XY 면적 2m² 이상인 넓고 얇은 표면은 숨깁니다. 도로 여유폭에 걸친
노면/연석 조각이 박스로 남던 현상을 줄이기 위한 표시 규칙입니다.
작은 낮은 물체와 높은 차량/벽은 이 추가 조건으로 숨기지 않습니다.
원본 검출 토픽은 변경하지 않으며, 이 표시 필터를 충돌 회피 판정으로 사용하면
안 됩니다. 기하학 규칙이므로 실제 넓고 얇은 물체도 숨겨질 수 있으며,
의미 기반 노면/인도 분류를 보장하지 않습니다.
map_scene/status의 hidden_low_surface_candidates로 숨긴 수를 확인합니다.

설정은 config/lidar.yaml의 map_obstacle_view 섹션입니다. tracking_enabled,
confirmation_frames, track_max_age, association_distance, structure_outlines,
suppress_low_surfaces를 시작 파라미터로 조절합니다. 지도 파일 경로가 바뀌면
map_obstacle_view의 map_path도 같은 지도 폴더로 지정해야 합니다.

검증: tools/verify_stable_obstacles.py는 domain95에서 실제 설치된 노드를 실행해
ID 유지·위치/각도 안정화·벽면 표시·도로 밖 낮은 면 숨김·도로 위 낮은 물체 보존을
확인합니다. 합성 데이터의 감소 수치는 실제 환경 전체의 정확도를 뜻하지 않습니다.

### 2026-10-24: curb connectivity and box dimensions

Clustering now limits vertical neighbor gaps to 0.8 m. With ground available,
components above 0.35 m are grown first; nearby lower points are attached once
without propagating connectivity through the curb. Remaining lower components
are retained as raw detections. Low flat components as short as 0.4 m are marked
for the existing visualization-only off-road mask. Objects touching the road
remain visible; this is not semantic sidewalk classification.
Tracked box dimensions are reprojected into the filtered display yaw before
symmetric size smoothing, avoiding mismatched yaw/dimension axes and slow
shrinkage after a merged detection. Boxes still describe observed returns,
not guaranteed full vehicle dimensions. Point-level motion deskew is not added.
The combined RViz preset now displays raw /velodyne_points (including sidewalks)
and an optional /lidar/obstacle_points overlay. Raw returns are deliberately not
removed by the map visualization mask.

### Point timing, identity and multi-frame shape update

The subsequent motion/shape update supersedes the earlier note that deskew was
not present. The normal launch/config enables `deskew_enabled`. Velodyne `time`
is a signed offset in seconds from cloud.header.stamp (the default driver's
last-packet stamp); observed offsets were approximately -0.097 to +0.001 s.
The reference implementation is ros-drivers/velodyne, ros2 branch,
velodyne_pointcloud/src/lib/rawdata.cpp and velodyne_driver/src/driver/driver.cpp.
Each sensor point is transformed by the mount and interpolated vehicle SE(3)
pose at header.stamp + time, then expressed in the vehicle frame at header.stamp.
There is no extrapolation. Missing point time, spans over 0.2 s, offsets outside
+/-0.25 s, unavailable pose coverage or pose gaps over 0.15 s are rejected;
brief missing coverage waits for telemetry before rejecting. Clock/frame changes
clear pose history. /lidar/status reports deskew state, point-time span, pose lag,
compensated scan count and wait attempts. Vehicle and driver stamps still use
host receipt time: network/processing skew and simulator acquisition timing are
not calibrated. This is ego-motion compensation, not moving-object deskew.
The pose publisher and deskew subscriber retain 256 historical samples so a
catch-up burst does not lose intermediate poses behind cloud processing.
An exactly observed pose remains usable beside a large interval; queries inside
an interval over 0.15 s still fail. A transient pose-gap scan is never decoded
or published uncompensated. If the last valid observation is at most 0.3 s old,
the detector may wait up to 0.2 s for a covered scan, without republishing or
restamping the old observation. Consecutive bad scans cannot renew this deadline;
persistent gaps, invalid point times and stale data still invalidate the output.
Diagnostics include pose-history sample count, largest interval and gap waits.
Tests: `test/test_transient_pose_gap.py`.
For a standalone cloud-only diagnostic without odometry/time fields, explicitly
launch with deskew_enabled:=false; that is not the normal driving setup.

Map tracks retain a maximum of seven observations over 0.6 seconds. Axis-aware
heading medians reject sudden face swaps; dimensions are reprojected into that
heading and estimated by a temporal median. Shape history belongs to individual
Hungarian-associated map-frame tracks, not scan-local detector IDs. The deployed
track age is 0.6 s; missed objects are dimmed and expire, and IDs are shown.
Short pose-lookup interruptions clear rendered boxes while retaining bounded
track association history; stale/invalid sensing and map faults clear it.
Diagnostic counters expose created, expired and matched tracks. This does not
guarantee identity through merged clusters or identical crossing objects.

Thin upright geometry (<0.9 m footprint extents, >0.8 m height, majority vote)
uses a circular, yaw-free cylinder enclosing the footprint diagonal. This is
not a semantic traffic-light/pedestrian/vehicle classifier. Other boxes remain
estimates of observed support; missing object surfaces are not invented.
Tests cover synthetic translating/rotating ego motion, time coverage/gaps/units,
short occlusion, nearby identities, isolated shape outliers and cylinder output.
Live status verifies processing; actual moving-vehicle box accuracy still needs
measurement in a representative driving scene.

### Persistent dynamic-object tracking

Map association now uses a constant-velocity XY Kalman filter (position and
velocity covariance, acceleration process noise and Joseph covariance update).
It predicts positions during short missed detections rather than freezing the
box. Association uses a spatial gate, innovation Mahalanobis gate, shape ratios
and a global assignment; partial-face shape ratios are relaxed only for mature
tracks with support observations. No identity guarantee is made at an unresolved
merge or crossing of indistinguishable objects.

A mature track anchors an incomplete observed face to its predicted full box
instead of interpreting the visible face center as the vehicle center. Partial
observations have larger position noise. Body-axis heading combines geometric
history with a persistent >=0.6 s, >0.8 m trajectory only above 0.8 m/s and with
bounded velocity covariance. It uses an undirected axis (reverse does not flip
it), rejects >35-degree trajectory disagreement and limits angular updates to
35 degrees/s. Slow/ambiguous observations retain heading. Thus a wrong initial
axis or an abrupt turn is not always recoverable automatically.

Shape initialization uses the first observations. Mature dimensions update
slowly from consistent, complete observations; partial faces and sudden merged
shapes do not shrink/inflate the box. Recent accepted support sets are expressed
in their tracked object-local coordinates to compensate inter-frame target
translation/rotation before estimating robust fused dimensions. This is not
within-scan moving-target deskew, and it cannot reconstruct unseen surfaces or
correct an arbitrary bad initial shape. Thin pillars and structure outlines keep
their existing distinct display behavior. Raw detector messages remain per-scan
observations; persistent estimates are currently for /map_scene/obstacles.

Regression tests include a moving car changing to a single visible face,
constant-size/axis retention, velocity convergence, predicted occlusion recovery,
reverse travel, smooth real turns and positive filter covariance. These are
synthetic tests, not a measured live moving-car accuracy benchmark.

### Recovery from bad initialization

Sustained complete elongated footprints (five observations, <6 degree axis
spread, length >2.5 m and width >0.6 m) can now recover an initial axis outside
the usual 30 degree gate. Single faces and isolated 90 degree flips cannot
trigger this recovery. Five consistent aligned compact footprints can also
expand an initially undersized shape, rather than permanently rejecting larger
observations. These conditions are geometric heuristics, not semantic proof
that a larger group is the same vehicle. Two regression tests cover both locks.

A building outline still renders latest world-transformed support points.
Therefore camera-follow motion, changing visible support/cluster partitions,
incorrect mounting and timestamp/pose alignment must be distinguished from
tracker velocity. No building registration calibration has been claimed from
stationary data. The last six-second live audit had zero ego displacement and
cannot validate motion-dependent map drift.

Rear coverage now extends to -35 m (front +35 m), sides +/-20 m. A live
scan contained 4232 returns behind the previous -5 m cutoff; expanded processing
produced 4009 voxel points and remained within existing overload bounds. The
combined RViz view is centered on the vehicle to include the rear. The 0.9 m
sensor-origin minimum range and initial Ioniq self mask are unchanged: actual
mount/body calibration is required before reducing self exclusion. Nearby
surfaces can still be occluded or outside the LiDAR vertical field of view;
software cannot recover returns never measured by the sensor.

### Evidence-based stationary heading

`heading_confidence.py` now owns per-track stop/start hysteresis and trusted
heading evidence. Stop requires estimated speed below 0.3 m/s for 0.6 s;
restart requires speed above 0.9 m/s for 0.3 s. Intermediate speeds do not
repeatedly switch modes. A trusted undirected axis requires eight consecutive
observations spanning at least 0.55 s, bounded velocity covariance, consistent
size and <10 degree angular spread. Observed support must have >=8 samples,
a >=4-vertex XY convex hull covering >35% of the box footprint, and a sufficiently
large elongated footprint. Motion-course agreement is required when reliable
motion evidence is available. A single face cannot establish heading confidence.

On stop, the verified multi-frame axis is held; an unverified last fitted angle
is not promoted to trusted heading. A conflicting stopped observation can
correct a trusted axis only after 16 complete observations spanning >=1.3 s
and <6 degree agreement, with correction limited to 8 degrees/s. Loss of track
resets all evidence. Confidence is geometric and heuristic: it is not a proof
of semantic class or true orientation, and merged clusters can still mislead it.

Vehicle-sized tracks without trusted heading render as gray yaw-free circular
cylinders enclosing the modeled footprint, labelled `direction ?`. Verified
tracks return to oriented boxes. This intentionally avoids asserting an axis
when evidence is insufficient. Existing pillar/structure displays and the
hidden raw LiDAR display are retained. /map_scene/status reports policy name,
uncertain-heading track count and stopped-track count.
Regression tests cover partial-support rejection, holding multi-frame evidence
through a bad last frame, correction of a wrong trusted axis, restart hysteresis,
motion disagreement, missing support and uncertainty rendering.

### Bounded dropout display and continuity recovery

The map visualization now coasts only for recognized transient LiDAR/pose
alignment faults while vehicle/map/frame health remains valid. Coasting lasts
at most 0.8 s from the actual last observation; tracks retain IDs for 0.9 s.
It uses dimmed markers, caps additional position prediction to 0.25 s, and leaves
structure support at its observed map position. Preview is read-only: it never
advances the measurement clock, so a delayed valid scan does not reset tracking
as a backward-time event. Long outages and vehicle/map/frame faults clear the
scene. Invalid raw detector messages remain invalid; this is display continuity,
not permission for vehicle control to ignore stale sensing. Status exposes
COASTING, coasting_frames and clear_events. Repeated invalid ticks no longer
publish DELETEALL repeatedly.

Initial heading confidence now accepts at least 8 geometrically valid
observations among the latest 10 (>=80%); angular/size spread, timestamp span,
footprint and covariance constraints remain. Stationary correction retains its
stricter 16-observation requirement. A verified historical body axis agreeing
with a reliable motion course within 15 degrees can gradually recover a >35
degree axis error that the old continuity gate blocked. Course alone is not
sufficient. Tests cover temporary and sustained sensing gaps, ID recovery,
read-only preview, map faults, intermittent partial evidence and axis recovery.

verify_flicker_recovery.py uses isolated ROS_DOMAIN_ID=97 and synthetic messages;
it sends no vehicle commands. A live capture profile in the current scene took
28 ms for geometric detection (3827 voxel points), so it did not establish a
persistent geometric-processing bottleneck or the cause of every UDP delay.

### Active mounting correction (2026-10-25)

User-supplied MORAI sensor panel shows X=1.07, Y=-0.01, Z=1.38 m and
roll/pitch/yaw=0 degrees. Launch defaults now match these values rather than
the older saved mounting (1.066,-0.005,1.535 m). The Z correction is -0.155 m.
This corrects the configured mounting discrepancy; it does not prove the
simulator vehicle reference point matches base_link or resolve timestamp,
clustering and heading errors by itself.

### Observed box geometry replaces uncertainty cylinders

Vehicle-sized tracks with uncertain heading are no longer expanded to large
cylinders. They retain rotated boxes and a confidence label. Actual thin pillar
geometry keeps its existing small cylinder. Compact observed footprints use a
perpendicular-boundary (L-shaped surface) fit, with a minimum-area penalty and
bounded preference for the tracked angle. All retained support is enclosed by
the fitted rectangle. A complete footprint replaces stale displayed geometry
when heading is uncertain, axis disagreement exceeds 15 degrees, or dimensions
differ substantially; otherwise the stabilized model is retained. Single faces
cannot establish a full body axis and retain the learned model. These are
observed geometric fits, not guaranteed true full-car dimensions.

The update changes map observations/display; /perception/lidar_obstacles remains
raw detector observations. The current morai_navigation code has no LiDAR
obstacle subscription for avoidance. Display geometry must not be mistaken for
an implemented collision-avoidance interface.

### Live flicker/latency correction

A later dense-scene capture reproduced 6 DELETEALL frames in 10 s, with raw
clouds arriving but only ~3.2 Hz detector output, stale vehicle callbacks and
~194 ms reported geometric processing. Earlier short captures did not establish
that this was resolved. The map view now processes each scan once, subscribes
with latest-only depth 1, and caches observed fits/wall segments instead of
recomputing geometry for the same scan and again during rendering.

Detector ingress (odometry/clouds) has its own mutually exclusive callback group
and a two-thread executor, separate from serialized heavy processing. Pose
history snapshots are protected by a lock. Each result preserves the processed
cloud's stamp even if a newer cloud arrives during computation. Unsubscribed
debug point clouds are not constructed. Signal handling shuts down callbacks
before ROS context teardown. Map diagnostics expose processed_scans and
scene_processing_ms.

A brief missed detection now fades progressively, rather than jumping from
alpha .65 to .25. It reuses the previous displayed box geometry (with bounded
position prediction) instead of suddenly switching to different model geometry.
Existing fault/age limits remain. tools/audit_obstacle_flicker.py records real
input/output rates, statuses and marker deletions without sending controls.
A post-change 20 s driving capture recorded 7.5 Hz detector output and zero
DELETEALL frames. Scenes differed, so this is not a controlled speed benchmark
or proof of zero future per-object ID changes.

### Turning-target prediction and visible paths

Target motion now uses a conditional coordinated-turn transition of Cartesian
position/velocity, with a bounded turn-rate estimate from reliable velocity
course changes and compatible complete-footprint axis changes. It is not a full
five-state CTRV EKF; rate uncertainty is not a separately estimated covariance.
Three coherent turn samples are required before applying curved motion.
A turn cue shortens display extrapolation from the ordinary 0.25 s horizon by
a strictly positive factor (minimum 0.32); it does not set prediction to zero.
Current observations still update the filter normally. Short coasting is based
on the last observed state, rather than a repeatedly extrapolated ghost.

High innovation error and confident turns shorten visible ghost lifetime while
retaining bounded internal association memory. Near-identical missed boxes
(IoU >0.7, similar dimensions/axis, within 1m) overlapping a fresh confirmed
track are hidden, without merging current detections. This is a conservative
geometric duplicate heuristic, not guaranteed identity through collisions or
occlusion. Reacquisition resets suppression.

The map MarkerArray includes purple LINE_STRIP markers in namespace
obstacle_predictions, stable slot ID=track_id*10+3. Lines start at the displayed
box and predict up to 1.5 s in 0.15 s intervals; turn cues and prediction error
shorten that horizon. Low-speed (<0.5 m/s), unconfirmed, high-velocity-uncertainty,
pillar and structure tracks do not draw a motion line. Marker deletion follows
track expiry/health clearing. Settings: show_predictions, prediction_horizon,
prediction_step. These are motion estimates, not planned avoidance routes or
vehicle commands. Isolated domain99 verification is tools/verify_turn_prediction.py.

### Static surfaces must not generate motion paths

Prediction no longer uses Kalman speed alone as evidence of target motion.
Small building fragments may fall below the structural-size threshold, and
changing visibility can move their observed centroid without moving the wall.
Matched support is now checked in map coordinates: the fixed-map nearest-support
residual is compared with the velocity-translated-support residual. Prediction
requires coherent shape, sufficient support/covariance and a sustained majority
of observations where translation explains measured points substantially better
than the stationary hypothesis. Thin/ambiguous surfaces do not generate a path.
The structure geometry flag is independent of the outline-display toggle.

Boxes remain displayed for unverified objects; only the speculative path is
withheld. This is not semantic building recognition. Tangential motion on a
single face may remain ambiguous, and common coordinate/time drift that moves
all support points still requires separate registration diagnosis. Tests cover
an artificially moving wall-crop centroid and genuinely translating support.
/map_scene/status exposes motion_verified_tracks.

### Ego-compensated temporal motion evidence replaces per-scan veto

Map object centers and support already use map<-base_link at the input scan time;
world velocity must not have ego velocity added a second time. The previous
per-frame 7cm nearest-point veto was too strict for dense/slow vehicle returns.
Motion verification now fits a short map-frame position history, with covariance,
net displacement, trajectory consistency and visible-shape checks. Longer-baseline
support comparison is supplemented by finite-end/compact-object evidence when
dense side points make nearest-neighbor matching ambiguous. Immediate static
surface agreement still rejects an unbounded wall crop. Long/thin geometry is
not a semantic label: a large shape is no longer unconditionally excluded if
its motion is verified. Ambiguous single-face motion can still be withheld.

/map_scene/status.motion_gate_reasons explains why each current track is not
verified. Tests cover translating/turning ego with a fixed world object, ego and
target at the same speed (constant relative position), dense moving returns and
moving targets with turning ego. tools/verify_ego_motion_prediction.py runs an
installed node in domain100 with a static wall and moving car under moving ego.

Visible-shape consistency uses a robust majority of temporal sizes instead of
requiring the entire observation range to stay within 30%; a turning vehicle's
changing visible width must not permanently veto coherent map motion. Per-track
speed, world-trajectory speed, modeled dimensions and rejection reason are
reported in track_motion. motion_observation_frame states the map frame.

Additional live dense-scene latency was reproduced during ego driving. Cluster
neighbors are now queried in one bounded batch, with an allocation budget checked
before construction, rather than repeatedly querying each point and attachment.
The two perception launches limit BLAS/OMP/MKL worker counts to one to avoid
oversubscribing tiny matrix operations alongside MORAI. These are processing
changes; no sensing timeout or old-box display lifetime is increased.

### Render-category flicker reproduced independently of sensor timeout

A later 12 s visibility capture had no global scene clear, but the same track
#1192 changed render type/namespace seven times. Other tracks had large opacity
steps. This is distinct from earlier input latency and ID expiry. A render-only
category now requires at least six consecutive observations over 0.7 s and a
2 s minimum interval before switching box/pillar/structure representation.
Geometry/motion classification remains independent; the representation debounce
does not mark walls or vehicles semantically. Marker alpha changes are limited
to 0.1 per publish through the persistent render cache. Observation stamps,
maximum display age and fault clearing are unchanged. Real missed detection,
track splits and expiry can still remove boxes and require separate diagnosis.

### Stop/start global disappearance

A later capture reproduced global clearing while raw LiDAR kept arriving:
15 s contained 3 DELETEALL notifications, raw ~8.7 Hz and detection ~4.6 Hz.
This differs from representation/opacity switching. Map state/odometry/object
subscriptions now run in a separate mutually-exclusive ingress group with a
two-thread executor, so heavy scene computation does not serialize telemetry
reception. Object receipt/header snapshots remain paired. Historical valid TF
samples are retained across a telemetry gap; lookups inside a known gap are
rejected/coasted rather than interpolated, and clock/map resets still clear.

Prediction-error-based early ghost expiry now applies only to verified moving
targets. An uncertain or stationary object's box is not removed early just
because its motion model is unreliable. No ego-speed visibility gate is added.
Raw stale/error flags and true long-gap clearing remain. Detector diagnostics
now separately report decode_ms, deskew_ms, detection_ms and publish_ms.

verify_stop_start_visibility.py uses domain102, a stopping/creeping/restarting
ego and artificial 0.35 s scene work. It checks stable box ID and no global
deletion despite heavy rendering, permitting explicit short pose-gap coasting.
This does not prove every real scan has sufficient obstacle returns or that all
hardware/telemetry latency has been eliminated.

The map stop/start ingress layout uses independent mutually-exclusive groups
for vehicle state, odometry and object results (4 map executor threads), and
a single ROS ingress executor with an independent latest-only processing worker in the detector. A shared input group
still allowed starvation in overload testing. The regression producer runs in a
separate process, as the real vehicle interface does, and checks its own send
interval to distinguish producer starvation from renderer behavior.

Live road probes after applying the supplied 1.38m mount fitted the road around
base_link Z=-0.50..-0.52m, with near-road points reaching -0.626m. The old
zero-centered +/-0.6m seed band was near that boundary and also admitted an
unrelated horizontal surface around +0.59m. Active lidar.yaml ground_z is now
-0.5m while the pure algorithm default remains generic zero. Sensor mounting is
not altered by this calibration. Recheck ground_z for another vehicle/frame/map.
A regression road at -0.65m verifies continued ground/obstacle separation.

Detector computation runs outside ROS callbacks, with bounded latest-scan coalescing; input stamps remain paired with the processed cloud. Stale/invalid output rules are unchanged. Exact vectorized quaternion SLERP replaces per-point SciPy Slerp, verified against arbitrary rotations and quaternion sign changes. The interpolation microbenchmark does not represent full detector throughput.

파란 구조물 윤곽선 수정: 구조물 후보에 수직 높이 0.4m 이상을 요구합니다.
base_link 중앙 높이가 ground_surface_max_z(현재 0.1m) 이하인 길이 2m 이상의
평면 패치는 높이 95% 잔차 5.5cm 이하, 법선 수직 성분 0.95 이상일 때
표시에서 제외합니다. 기하학적 표시 필터이며 원본 검출은 유지합니다.
벽 선분은 XY 중복 제거 전 원본 점에서 높이를 복원하고 수직 폭 0.35m
이상의 관측이 있어야 생성합니다. 낮은 판 형태의 실제 물체도 표시에서
제외될 수 있으므로 이 화면 필터를 충돌 판정에 사용하지 않습니다.

작은 바닥 조각 보완: ground_surface_max_z 이하에서 전체 관측 높이 변화가
4cm 이하이고 XY 길이가 20cm 이상인 조각은 2m 길이 조건 없이 표시에서
제외합니다. 단일 스캔 링의 선형 점군은 평면 법선이 불안정하기 때문에
평면 추정 전 실제 높이 폭을 검사합니다. 15cm 수직 두께가 관측된 작은
물체와 높은 위치의 선형 관측은 유지하는 회귀 테스트를 포함합니다.
원본 검출은 변경하지 않으며 얇은 실제 물체도 이 표시 규칙에 걸릴 수 있습니다.

삼각형 인도 진입 시 낮은 직사각형 보완: RANSAC 확인 지면을 씨앗으로
1m XY 셀의 최저 관측 높이를 따라 완만하게 이어지는 노면을 추가 제거합니다.
셀당 2점 이상, 인접 높이차 0.035+0.06*셀거리(m) 이내이며 셀 최저점에서
10cm 이내인 점만 지면으로 확장합니다. 급격한 연석 단차와 높은 반환점은
남기며 단일 평면 밖의 완만한 노면을 제거합니다. 희소 관측/급경사에서는
미제거가 남을 수 있고, 천천히 이어지는 실제 표면도 지면으로 분류될 수 있습니다.
기존 확인 지면이 잘못된 경우를 해결하는 의미 분류기는 아닙니다.
낮은 표면 후보는 추적 후에도 low_surface_returns POINTS로 실제 지지점만
표시하여 삼각형/오목한 영역을 박스로 채우지 않습니다. 원본 후보는 유지하며
높은 차량/벽 표시와 분리합니다. 단일 링의 경사진 선형 바닥 조각도 법선이
불확실한 평면 대신 실제 주축 경사로 판정합니다.

low_surface_candidate 플래그 외에도 관측 수직 폭이 0.35m 미만인 군집은
박스 대신 실제 점으로 표시합니다. 이는 인도라는 의미 분류가 아니며,
부분 관측된 물체/높은 수평면도 실제 반환점으로 남겨 허구의 부피를 피합니다.

경로 밖 구조물 표시 필터: /planning/route (RoutePlan, transient-local)를
구독하고 같은 map_id/좌표계의 유효 경로가 있을 때만 적용합니다.
route_corridor_half_width=2.0m는 경로 중심선에서의 좌우 표시 여유폭이며,
구조물의 전체 회전 박스와 각 경로 선분의 교차를 보수적으로 검사합니다.
경로를 막는 벽과 경로 밖 일반 차량은 유지하고 경로 밖 구조물 후보만
숨깁니다. 없어진 마커는 DELETE로 정리합니다. 경로 삭제/잘못된 좌표/다른
지도에서는 모두 표시합니다. 원본 검출과 내부 추적은 유지하며 회피·정지
제어는 추가하지 않습니다. 기하학적 구조물 후보이므로 긴 버스/트럭이
포함될 수 있으며 의미 기반 건물 분류가 아닙니다. 숨김 수는
/map_scene/status의 hidden_offroute_structures를 확인합니다.
