# MORAI 차선 주행 실행 후 종료 분석 — 2026-11-12 KST

## 확인한 직접 종료 지점

이번 Simulator PID 93489의 종료 로그는 네이티브 **SIGSEGV**, 주소 **0x10**이다. 보존한 `Player.log`의 마지막 충돌 스택:

```text
vk::ImagePool::PopFront(vk::Image**)
vk::Texture::Create(...)
GfxDeviceVK::UploadTexture2D(...)
GfxDeviceWorker::RunCommand(...)
GfxDeviceWorker::RunExt(...)
```

충돌 스레드는 `UnityGfxDeviceW`다. 메인 스레드는 `GfxDeviceClient::UpdateAsyncReadbackData`, `AsyncGPUReadbackBuffer::Update`, `AsyncGPUReadbackManager::WaitAllRequests`에서 그래픽 작업을 기다리고 있었다. Unity/Vulkan 그래픽 이미지 풀에서 텍스처를 생성·업로드하는 도중 잘못된 메모리 접근이 발생한 것은 확정할 수 있다. 카메라 GPU readback 대기도 같은 덤프에 있지만 이것만으로 해당 카메라 요청이 충돌을 유발했다고 단정하지 않는다.

이전 02:51 충돌은 같은 Vulkan 이미지 풀 계열의 `ProcessFrontImage`/`FreeUnusedPoolImagesImmediate`/`FlushTexturePools_Internal`이었다. 이번에는 생성/업로드 경로여서 동일한 최종 스택은 아니지만 그래픽 자원 관리 영역이 반복해서 등장한다. 같은 구체적 버그인지 여부는 아직 확인되지 않았다.

환경: Unity 2020.3.6f1, Vulkan, NVIDIA RTX 3070 Laptop, NVIDIA 드라이버 595.99.02, Ubuntu 24.04/Wayland 환경. 이번 시각의 커널 로그에서 OOM kill, NVIDIA Xid, 커널 segfault 기록은 찾지 못했다. 종료 후 측정한 여유 메모리는 충돌 순간 메모리 부족을 배제하는 증거로 사용하지 않았다.

## 종료 직전 시간 순서

`timeline.json` 및 차선 프로그램 `logs/20261112_034328/` 기준:

| KST | 기록 |
|---|---|
| 03:43:31.457 | 차선 제어 기록 시작 |
| 03:43:35.343 | 첫 `CAMERA_ATTITUDE_STALE` 경고 |
| 03:43:37.411 | 실제 차선 주행 `TRACK` 진입 |
| 03:43:49.807 | 약 40.68 km/h에서 `CAMERA_STALE`로 주행 해제. 주행 거리 약 118.81m |
| 03:43:51.407 | `VEHICLE_STALE`: 차량 상태 원본 시각 만료 |
| 03:43:51.457 | `WAIT_VEHICLE_STATE` |
| 03:43:52.749 | 보존한 Player.log의 마지막 수정 시각, 충돌 덤프 종료. 충돌 발생 자체의 정확한 시각으로 단정하지 않는다 |
| 03:44:00.807 | Python 제어 기록 마지막 행 |

따라서 차선 제어가 먼저 영상 만료로 정지한 일과, MORAI가 이후 네이티브 그래픽 오류로 종료한 일을 구분해야 한다. Python 로그에는 실행 중 예외 종료가 없고, 수신/인지 프로세스의 마지막 종료는 SIGINT를 받은 뒤 정상 종료로 기록됐다.

이전 주행 `20261112_034149`에서도 `CAMERA_ATTITUDE_STALE` 경고 105건, `CAMERA_STALE` 및 `ACCEPTED_CAMERA_STALE` 정지가 있었다. 최신 실행의 해당 경고는 31건이다.

## 최근 코드에서 확인한 별도 문제

새 기울기 보정은 영상 촬영 시각의 자세를 찾는다. `AttitudeHistory.at()`은 가장 최근 수용한 자세보다 영상 시각이 0.1초 넘게 앞서면 `CAMERA_ATTITUDE_STALE`을 발생시킨다. Camera-5 노드는 이 경우 그 영상을 처리하지 않는다. 이 경고가 반복되면 유효 차선의 원본 시각이 0.5초를 넘어 주행이 정지한다.

이것은 최근 추가 코드에 남은 실제 주행 정지 문제다. 정지 상태의 이전 인지 검증이 동적 주행까지 검증한 것은 아니었다. 현재 기록에는 각 경고 당시 원본 quaternion과 자세 버퍼 끝 시각이 없어, 수신 지연인지 자세 수용 조건 때문에 샘플이 누락된 것인지까지 확정할 수 없다. 이 시각 차이와 샘플 수용 사유를 기록해 개선할 필요가 있다.

다만 이 Python 경고는 Simulator의 Vulkan 이미지 풀 SIGSEGV와 다른 오류다. 경고가 나왔다고 Simulator에 종료 명령을 보내는 구조는 아니다. 두 현상의 시간상 인접성만으로 인과관계를 확정할 수 없다.

## 원인 범위와 다음 검증

현재 직접 증거가 가장 강한 조사 대상은 **MORAI/Unity의 Vulkan 그래픽 자원 처리와 NVIDIA/창 시스템의 상호작용**이다. 차선 프로그램 실행 시 UI와 CPU/GPU 작업 시점이 바뀌는 것이 충돌을 촉발했을 가능성은 있으나 아직 분리 재현되지 않았다. 카메라 텍스처, 센서 미리보기, 창 표시, 그래픽 드라이버 중 어떤 조건이 최초 원인인지 확정할 수 없다.

Unity 공식 UUM-73447에는 Linux/NVIDIA/Vulkan 조합에서 swapchain 재생성 후 이미지 수명 오류로 충돌하는 유사 사례가 있다. 다만 해당 이슈의 재현 버전에는 현재 MORAI의 Unity 2020.3.6f1이 열거되지 않으므로 동일 결함으로 판정하지 않는다.

출처: https://issuetracker.unity.com/issues/2473

앞선 조사에서는 같은 Simulator PID 93489에서 수신만·창 없는 인지·GUI 인지·GUI 제어 대기·창 크기 변경을 각각 짧게 비교했으나 충돌이 재현되지 않았다. 이번 로그의 resize 행들은 그 이전 조사 때 직접 만든 행들도 포함하므로, 이번 충돌 직전 사용자가 창을 바꿨다는 증거로 사용하면 안 된다. 실제 주행을 포함한 동일 시나리오의 GUI 유무 비교가 남아 있다.

Simulator는 조사 도중 사용자가 재실행한 것으로 보이는 새 PID 112262로 확인됐다. 새 프로세스의 시작 로그는 이번 충돌 로그와 구분했다. 이번 분석에서는 코드·드라이버·MORAI 그래픽 설정을 변경하거나 새 주행을 시작하지 않았다.

## 보존 파일

- `Player.log`: 이번 PID 93489 충돌 원본 사본. 마지막 fatal은 약 16030행.
- `Player-prev.log`: 이전 02:54 충돌 사본. 이번 새 실행으로 원본 로그가 회전하기 전에 보존했다.
- `timeline.json`: 최근 두 실행의 출발·정지·경고 시각.
- 앞선 분리 조사: `../morai_crash_investigation_20261112/RESULT.md`.
