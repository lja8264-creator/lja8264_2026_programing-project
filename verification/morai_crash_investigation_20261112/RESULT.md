# MORAI 종료 원인 조사 — 2026-11-12 KST

## 결론과 한계

기존 종료 로그에서 Simulator의 네이티브 그래픽 충돌은 확인했다. 02:51에는 Unity Vulkan 텍스처 이미지 풀 정리 중 SIGSEGV, 02:54에는 NVIDIA 그래픽 드라이버와 Unity Vulkan 명령 처리 중 SIGSEGV가 발생했다. 차선 인식 Python 예외를 Simulator 종료 원인으로 확정할 근거는 없다.

사용자가 Launcher로 다시 실행하고 터널을 준비한 Simulator PID 93489에서 수신·인지·창 표시·제어 대기·창 크기 변경을 분리해 비교했으나, 이번 관찰 구간에서는 충돌이 재현되지 않았다. 따라서 차선 프로그램의 특정 동작, 창 크기 변경, 드라이버 버전 중 하나를 단일 원인으로 확정하거나 해결 완료로 보고할 수 없다. 실제 주행 중 재현 검증은 이번 시험에 포함하지 않았다.

## 보존한 충돌 증거

- `0251_Player.log`: 02:51:07, PID 89465. `Caught fatal signal ... addr:0x10`, `vk::ImagePool::ProcessFrontImage`, `vk::Texture::FreeUnusedPoolImagesImmediate`, `GfxDeviceVK::FlushTexturePools_Internal`. GPU readback 대기 스택도 존재한다.
- `0254_Player.log`: 02:54:13, PID 91002. `Caught fatal signal ... addr:0x130`, `libnvidia-glcore.so.595.99.02`, Unity `vk::TaskExecutor`. 마지막 정상 로그에 1389×748부터 1336×727까지 연속적인 swapchain 재생성이 있다. 이는 시간상 연관이며 인과관계 확정이 아니다.
- 02:48:07에도 이미지 풀 SIGSEGV를 관찰했지만 원본은 로그 회전 전에 별도로 보존하지 못했다. 위 두 보존 파일을 우선 증거로 삼는다.
- `control_timeline.json`: 02:48 및 02:54 전후 차선 제어 기록에는 active 주행이 없다. 02:51 종료 전 시험은 02:50:35에 끝났고, 그 시험 최고 속도는 약 0.99 km/h였다. 고속 가속 때문에 종료됐다고 판단할 근거가 없다.

환경: MORAI Simulator R1.260701.H3, Unity 2020.3.6f1, Ubuntu 24.04.4, Wayland/XWayland, NVIDIA RTX 3070 Laptop 8GB, NVIDIA 595.99.02, Vulkan. 커널 모듈/사용자 공간 드라이버 버전은 일치했다. 조사한 기존 종료 시간대의 커널 로그에는 OOM kill 또는 NVIDIA Xid를 찾지 못했다. 이는 모든 GPU 오류를 배제한다는 뜻은 아니다.

## 분리 시험

모든 아래 시험은 Launcher로 시작한 같은 Simulator 프로세스에서 수행했다. 각 행의 JSON에는 프로세스 생존·창 크기·GPU 샘플이 있고, 같은 이름의 `_Player.log`는 시험 종료 시 로그 사본이다.

| 시험 | 관찰 시간 | 결과 | 증거 파일 |
|---|---:|---|---|
| 차선 프로그램 없음 | 25.1초 | 생존 | `baseline_no_lane.json` |
| UDP 수신만, GUI/인지/제어 없음 | 30.3초 | 생존 | `raw_udp_only.json`, `udp_receive_only.json` |
| 실제 차선 인지, 창 없음 | 35.3초 | 생존 | `lane_no_gui.json`, `lane_no_gui_validity.json` |
| 창 없는 인지에 진단용 OpenCV 창 추가 | 35.4초 | 생존 | `gui_added_to_headless.json` |
| 실제 차선 프로그램 GUI, PREVIEW | 35.3초 | 생존 | `real_lane_gui_preview.json` |
| 차선 프로그램 없이 과거 창 크기 변화 재현, 0.3초 간격 | 25.2초 | 생존 | `morai_resize_without_lane.json`, `resize_probe.json` |
| 실제 DRIVE 실행, 창 없음, 출발 대기 | 35.4초 | 생존 | `drive_no_gui_disarmed.json`, `drive_no_gui_validity.json` |
| 차선 프로그램 없이 창 크기 변화 재현, 0.025초 간격 | 20.5초 | 생존 | `fast_resize_without_lane.json`, `fast_resize_probe.json` |
| 실제 DRIVE 실행, 전체 GUI, 출발 대기 | 90.4초 | 생존 | `full_gui_drive_disarmed.json`, `full_gui_drive_validity.json` |

마지막 시험은 `./run_camera5_center_test.sh --drive --speed-kmh 60`을 사용했지만 출발 명령은 내리지 않았다. 제어 기록 1986개 중 active 0개, 차선 준비 1824개, 최종 상태 DISARMED, 이동 거리 0m였다. 실제 1920×1080 카메라 입력을 사용하는 창 없는 DRIVE 시험에서도 인지 정상 동작을 확인했다. 설정 속도 60 km/h와 실제 주행 속도를 혼동하지 않는다.

현재 시험 중 전체 GPU 메모리 사용량 최고는 약 3498 MiB였다. 이번 시험에서 메모리 고갈은 재현되지 않았으며, 과거 충돌 순간의 메모리 사용량을 의미하지 않는다. 짧은 관찰에서 생존한 결과는 간헐적 충돌이 없다는 보장이 아니다.

별도 `baseline_player.log`의 직접 실행 시험은 Launcher 확인에서 정상 종료됐다. 이 시험은 유효한 재현 시험이나 그래픽 충돌 횟수로 집계하지 않았다.

## 가능한 원인과 다음 비교

우선 조사 대상은 Unity Vulkan과 NVIDIA/창 시스템의 상호작용이다. Unity 공식 UUM-73447은 Linux에서 swapchain 재생성 직후 이미지 수명이 잘못 처리되어 일부 NVIDIA 드라이버에서 충돌하는 사례를 설명한다. 현재 로그와 유사한 영역이지만, 해당 이슈가 열거한 재현 버전에는 현재 MORAI의 Unity 2020.3.6f1이 없으므로 동일 결함으로 단정하지 않는다.

출처: https://issuetracker.unity.com/issues/2473

다음에는 동일 시나리오에서 창 크기를 고정한 반복 시험과 원래 종료 상황의 재현을 비교하는 것이 우선이다. 계속 발생하면 Xorg 세션 비교 또는 MORAI가 지원하는 그래픽 백엔드·드라이버 조합 확인으로 범위를 좁힐 수 있다. 이번 조사에서는 로그아웃, 드라이버 교체, 그래픽 API 강제 변경을 하지 않았다. OpenGL 전환은 카메라 GPU readback 기능 호환성을 별도로 확인해야 한다.

## 작업 종료 상태

진단용 차선 프로그램은 `./stop_camera5_center_test.sh`로 종료했고 Simulator PID 93489는 유지했다. 창 크기는 1390×749로 복원했다. 기존 lattice·제어·신호 인식 코드, 센서 설정, MORAI boot.config 및 드라이버는 이번 조사에서 변경하지 않았다. 조사 스크립트와 기록만 이 폴더에 추가했다.
