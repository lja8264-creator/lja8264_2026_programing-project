# 자율 후진주차 RL v1.8 — Pure SAC [512,512,256] 3.0M (2026-12-15)

- 모델: `checkpoints/pure_sac_model_C_net512_3.00M_seed_105.zip`
- 계보: 2.0M(seed_103, `saved_releases/v18_pure_sac_net512_2000k_20261214`) → 2.5M(lr 1e-4) → 3.0M(lr 5e-5). 환경·관측·보상·샘플러는 2.0M과 동일, BC/전문가 행동/평가셋 누수 없음.
- MORAI 실행기(`tools/run_morai_v18_sac.py`)의 기본 모델. 2.0M으로 되돌리려면 `--checkpoint saved_releases/v18_pure_sac_net512_2000k_20261214/checkpoints/pure_sac_model_C_net512_2.00M_seed_103.zip`.

| 지표 | 2.0M | 3.0M |
|---|---|---|
| VT_L34_68 Raw | 58/68 | 63/68 |
| VT_159 SafetyON (충돌) | 146/159 (0%) | 152/159 (0%) |
| OOD_158 SafetyON | 148/158 | 148/158 |
| 약한 칸 세트 240 (평가 전용) | 168/240 | 220/240 |
| 성공 시 위치 오차 | 6.1 cm | 8.1 cm |

주의: 위치 오차가 2.0M보다 2 cm 커짐. 실제 MORAI 주차는 아직 미검증.
