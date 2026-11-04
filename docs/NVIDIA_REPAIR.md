# NVIDIA 모듈 복구 (2026-11-04)

관측 상태: 현재 커널 `7.0.0-38-generic`에 NVIDIA 모듈이 없고,
설치된 NVIDIA 595 open 모듈은 `7.0.0-31-generic`용뿐입니다.
Secure Boot는 꺼져 있으며 RTX 4060이 PCI 장치로 확인됩니다.
MORAI Simulator의 Player.log는 AMD Radeon 780M Vulkan 렌더러 사용을 기록합니다.

관리자 암호 입력이 가능한 터미널에서 실행:

```bash
cd /home/a/morai_ws
./scripts/repair_nvidia.sh
```

Ubuntu 패키지 관리자가 현재 커널 및 HWE 메타패키지의 NVIDIA 모듈과
관련 595 드라이버 의존성을 설치합니다. 커널이 변경되면 스크립트는 중단합니다.
스크립트는 재부팅하거나 실행 중인 MORAI를 종료하지 않습니다.
관리자 암호는 터미널의 sudo 프롬프트에만 입력합니다.

완료 후 `nvidia-smi`에서 RTX 4060이 보이는지 확인합니다.
기존 MORAI는 처음 선택한 GPU를 계속 사용하므로 장면을 저장하고 종료한 뒤,
기존 런처 실행 명령 앞에 다음 환경 변수를 붙여 다시 실행합니다.

```bash
__NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia __VK_LAYER_NV_optimus=NVIDIA_only <기존 런처 실행 명령>
```

위 `<기존 런처 실행 명령>`은 실제 실행 명령으로 바꾸는 자리표시자입니다.
재실행 후 Simulator Player.log의 Vulkan renderer와 `nvidia-smi`의 프로세스로
실제 RTX 사용을 확인해야 합니다. 모듈 로드가 실패하면 오류를 확인하고,
필요한 경우 작업을 저장한 뒤 사용자가 재부팅합니다.
