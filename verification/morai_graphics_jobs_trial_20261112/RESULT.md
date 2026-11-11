# MORAI Graphics Jobs 진단 비교 설정

2026-11-12 04:09:41 KST에 Simulator의 `boot.config` 중 다음 두 줄만 1에서 0으로 변경했다.

```text
gfx-enable-gfx-jobs=0
gfx-enable-native-gfx-jobs=0
```

원본은 `boot.config.original`, 경로·시각·변경 전후 해시는 `trial.json`에 보존했다. 변경 당시 실행 중인 Simulator PID는 122571이었다. **이 프로세스에는 적용되지 않으며 다음 Simulator 시작부터 비교한다.** 차선 주행 코드, 카메라 해상도/FOV, 센서 장착값, 기존 제어 설정은 이 진단 변경에서 건드리지 않았다.

## 이유와 검증 한계

최종 차선 주행을 재검증하려던 중 Simulator가 여러 번 재시작됐다. 04:05:57 및 이후 보존 로그에는 Vulkan 이미지 풀 정리의 SIGSEGV가, 창 없는 차선 실행 중의 이후 로그에는 NVIDIA/Vulkan command stream SIGSEGV가 있다. 주행 출발 명령을 보내기 전에도 종료됐다. 따라서 차선 알고리즘 수정 후 무정지 시험을 아직 완료하지 못했다.

Graphics Jobs를 끄는 것은 병렬 그래픽 처리의 영향을 구분하기 위한 **가역적인 진단 시도**다. 실제 충돌 완화가 확인된 수정이나 동일한 알려진 Unity 버그의 확정 해결책이 아니다. 적용 후 Simulator 생존뿐 아니라 실제 카메라·차량 상태 수신도 확인해야 한다. 기존 Vulkan 그래픽 API는 유지한다.

Unity 기술 담당자의 설명은 이 옵션이 Graphics Jobs 설정에 해당하며 엔진 시작 전에 읽히는 내부 설정임을 뒷받침한다. boot.config는 버전별 내부 파일이므로 이 설정을 일반적인 호환성 보장으로 해석하지 않는다.

출처: https://discussions.unity.com/t/info-or-docs-on-boot-config/808947

## 원복

```bash
python3 /home/a/morai_ws/verification/morai_graphics_jobs_trial_20261112/restore.py
```

복원 도구는 현재 파일이 이번 진단 설정과 일치하는 경우에만 원본을 쓴다. 이후 다른 변경이 있으면 덮어쓰지 않고 중단한다. 원복 역시 다음 Simulator 실행부터 적용된다.

현재는 사용자의 Launcher 재실행 및 터널 준비 답변을 기다리는 단계이며 적용 후 주행 검증 결과는 아직 없다.
