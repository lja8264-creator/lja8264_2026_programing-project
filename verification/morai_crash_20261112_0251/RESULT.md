# MORAI 반복 종료 분석 — 2026-11-12, 한국 시간

확인된 직접 종료 원인은 Simulator의 네이티브 SIGSEGV(signo 11, address 0x10).
02:48:07 종료 로그(PID 87238), 02:51:07 종료 로그(PID 89465)를 최초 조사에서 관측했고,
둘 다 다음 함수 순서로 동일한 오류가 기록됨.

- vk::ImagePool::ProcessFrontImage
- vk::Texture::FreeUnusedPoolImagesImmediate
- GfxDeviceVK::FlushTexturePools_Internal
- vk::TaskExecutor::HandleTaskStream

Vulkan Submission 스레드에서 충돌. 메인 스레드는 같은 덤프에서
GfxDeviceClient::UpdateAsyncReadbackData → AsyncGPUReadbackManager::WaitAllRequests 대기.
카메라 GPU 읽기/텍스처 관리 경로와 관련될 가능성은 있으나 촉발 센서/조작은 미확정.
특정 Unity 공개 이슈와 동일한 결함이라고 확정하지 않음.

엔진 Unity 2020.3.6f1, 드라이버 NVIDIA 595.99.02, RTX 3070 Laptop 8GB.
02:35~02:52 커널 기록에 OOM kill/NVIDIA Xid 흔적은 확인되지 않음.
종료 후 여유 RAM 약 22GB, 여유 디스크 약 292GB였으며 종료 순간의 메모리 사용량과는 구별.

사용자가 02:51:58에 Simulator를 재시작하여 로그가 회전함. 복사한 Player-prev.log에는
PID 89465의 02:51 충돌이 보존됐고, 복사한 Player.log는 새 실행의 초기 기록임.
PID 87238의 이전 로그는 최초 도구 출력에서 확인했으나 이후 회전돼 이 폴더의 원본에 없음.
그래픽 API/드라이버/센서 설정 및 실행 스크립트는 변경하지 않음.

다음 원인 분리: 센서 구성과 해상도/FPS를 고정한 재현에서 종료 시점의 조작·GPU 메모리·
현재 로그를 함께 기록. 카메라별 활성화 조건을 한 개씩 비교해야 하며 해결됐다고 볼 수 없음.
