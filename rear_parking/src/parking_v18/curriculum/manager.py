"""v1.8 Section 16 Curriculum Manager & Section 16.1 5-Bucket Mixed Sampler."""
from __future__ import annotations

from collections import deque
from typing import Any

import numpy as np

from parking_v18.config import load_v18_config
from parking_v18.datasets.pullout_expert import InitialPoseRecord


BUCKET_KEYS = (
    "easy_learned",       # 20%: 이미 학습한 쉬운 자세
    "current_focus",      # 35%: 현재 집중 난이도
    "next_harder",        # 20%: 다음 단계 고난도
    "verified_recovery",  # 15%: 검증된 회복 자세
    "handover_region",    # 10%: 상위 모듈 인계 자세
)


class CurriculumSampler:
    """Manages Stage 1..6 progression, 20/35/20/15/10% mixed sampling, empty-bucket redistribution, and 5%p regression boost."""

    def __init__(
        self,
        records: list[InitialPoseRecord],
        cfg: dict[str, Any] | None = None,
        initial_stage: int = 1,
        window_size: int = 100,
    ) -> None:
        if not (1 <= initial_stage <= 6):
            raise ValueError(f"Invalid initial_stage={initial_stage}")
        self.cfg = load_v18_config(cfg)
        cur_cfg = self.cfg["curriculum"]

        self.base_weights: dict[str, float] = {
            k: float(cur_cfg["mixed_sampling_weights"][k]) for k in BUCKET_KEYS
        }
        self.basic_promo = float(cur_cfg["promotion_thresholds"]["basic_reverse_success_rate"])
        self.advanced_promo = float(cur_cfg["promotion_thresholds"]["multipoint_and_recovery_success_rate"])
        self.regression_drop_threshold = float(cur_cfg["regression_drop_threshold"])
        self.regression_boost_factor = float(cur_cfg["regression_boost_factor"])

        self.current_stage: int = int(initial_stage)
        self.records = [r for r in records if r.feasibility_class == "verified_feasible"]
        if not self.records:
            raise ValueError("CurriculumSampler requires at least 1 verified_feasible record")

        self.stage_history: dict[int, deque[bool]] = {
            s: deque(maxlen=window_size) for s in range(1, 7)
        }
        self.peak_stage_success_rate: dict[int, float] = {s: 0.0 for s in range(1, 7)}

    def _partition_buckets(self) -> dict[str, list[InitialPoseRecord]]:
        s = self.current_stage
        buckets: dict[str, list[InitialPoseRecord]] = {k: [] for k in BUCKET_KEYS}

        for r in self.records:
            if r.bucket_tag == "recovery" or r.curriculum_stage == 4:
                buckets["verified_recovery"].append(r)
            if r.bucket_tag == "handover":
                buckets["handover_region"].append(r)

            if s == 1:
                if r.curriculum_stage == 1:
                    buckets["current_focus"].append(r)
                elif r.curriculum_stage == 2:
                    buckets["next_harder"].append(r)
            elif s >= 5:
                # Stage 5/6 full-lot integration: all stages active!
                if r.curriculum_stage in (1, 2):
                    buckets["easy_learned"].append(r)
                elif r.curriculum_stage == 3:
                    buckets["current_focus"].append(r)
                else:
                    buckets["next_harder"].append(r)
            else:
                if r.curriculum_stage < s:
                    buckets["easy_learned"].append(r)
                elif r.curriculum_stage == s:
                    buckets["current_focus"].append(r)
                elif r.curriculum_stage == s + 1:
                    buckets["next_harder"].append(r)

        return buckets

    def effective_bucket_probabilities(self) -> dict[str, float]:
        """Compute active sampling probabilities with empty-bucket redistribution & 5%p regression boost."""
        buckets = self._partition_buckets()
        weights = {}
        for k in BUCKET_KEYS:
            weights[k] = self.base_weights[k] if len(buckets[k]) > 0 else 0.0

        # Section 16.2: boost easy_learned weight when a previously learned stage drops >= 5%p from peak
        if weights["easy_learned"] > 0.0:
            for prev_stage in range(1, self.current_stage):
                hist = self.stage_history[prev_stage]
                if len(hist) >= 20:
                    cur_rate = float(sum(hist)) / len(hist)
                    if self.peak_stage_success_rate[prev_stage] - cur_rate >= self.regression_drop_threshold - 1e-9:
                        weights["easy_learned"] *= self.regression_boost_factor
                        break

        total_w = sum(weights.values())
        if total_w <= 0.0:
            # Fallback if only one stage exists in records
            return {k: (1.0 / len(BUCKET_KEYS)) for k in BUCKET_KEYS}
        return {k: weights[k] / total_w for k in BUCKET_KEYS}

    def sample_record(self, rng: np.random.Generator, stage_only: bool = False) -> InitialPoseRecord:
        if stage_only:
            pool = [r for r in self.records if r.curriculum_stage <= self.current_stage]
            if not pool:
                pool = self.records
            return pool[int(rng.integers(len(pool)))]

        buckets = self._partition_buckets()
        probs = self.effective_bucket_probabilities()
        non_empty_keys = [k for k in BUCKET_KEYS if len(buckets[k]) > 0 and probs[k] > 0.0]
        if not non_empty_keys:
            return self.records[int(rng.integers(len(self.records)))]

        p_vec = np.array([probs[k] for k in non_empty_keys], dtype=np.float64)
        p_vec /= p_vec.sum()
        chosen_bucket = non_empty_keys[int(rng.choice(len(non_empty_keys), p=p_vec))]
        pool = buckets[chosen_bucket]
        return pool[int(rng.integers(len(pool)))]

    def record_outcome(self, stage: int, is_success: bool) -> None:
        if stage not in self.stage_history:
            return
        hist = self.stage_history[stage]
        hist.append(bool(is_success))
        if len(hist) >= 20:
            rate = float(sum(hist)) / len(hist)
            self.peak_stage_success_rate[stage] = max(self.peak_stage_success_rate[stage], rate)

    def maybe_promote_stage(self, min_samples: int = 50) -> bool:
        """Promote stage when rolling success rate meets configured threshold (95% Stage 1-2, 90% Stage 3-4)."""
        if self.current_stage >= 5:
            return False
        hist = self.stage_history[self.current_stage]
        if len(hist) < min_samples:
            return False
        rate = float(sum(hist)) / len(hist)
        threshold = self.basic_promo if self.current_stage <= 2 else self.advanced_promo
        if rate >= threshold - 1e-9:
            self.current_stage += 1
            return True
        return False
