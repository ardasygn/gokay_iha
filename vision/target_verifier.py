"""
GÖKAY İHA TAKIMI - Çok Kareli Kamera Hedef Doğrulayıcı (TargetVerifier)

Kameradan gelen tek karelik sahte parlamalara veya ani sıçramalara görev kararı
bağlanmasını önler. En az şu 5 kapıyı uygular:
  1. Piksel sınırları ve sonluluk kontrolü (`GECERSIZ_PIKSEL`)
  2. Güven skoru eşiği (`DUSUK_GUVEN_SKORU`)
  3. Yüksek seyir irtifasında sahte dalış engeli (`YUKSEK_SEYIR_IRTIFASI`)
  4. Ardışık N kare (`TARGET_VERIFY_MIN_CONSECUTIVE_FRAMES = 3`) ve mekansal tutarlılık (`max_jump_m`)
  5. Kısa hedef kaybında sıfır-alçalma ile güvenli bekleme (coasting) ve zaman aşımında geri dönüş
"""

from dataclasses import dataclass
import math
import threading
from typing import Optional, Tuple

from config.settings import (
    CAMERA_MIN_TARGET_CONFIDENCE,
    PRECISION_LANDING_MAX_ALT_M,
    TARGET_LOST_TIMEOUT_MS,
    TARGET_VERIFY_MAX_JUMP_M,
    TARGET_VERIFY_MIN_CONSECUTIVE_FRAMES,
    Topics,
)
from core.messages import SafetyEventMsg, SyncedSensorBundle
from core.pubsub import PubSubBus


@dataclass(frozen=True)
class TargetVerificationResult:
    """Tek bir senkronize kamera karesi için hedef doğrulama sonucu."""

    has_raw_target: bool
    is_verified: bool
    coasting: bool = False
    rejected_false_positive: bool = False
    reject_reason_key: str = ""
    reject_description: str = ""
    consecutive_hits: int = 0
    last_verified_xy_m: Optional[Tuple[float, float]] = None
    target_lost_timed_out: bool = False


class TargetVerifier:
    """Ardışık kare + güven eşiği + mekansal tutarlılık tabanlı kamera hedef doğrulayıcı."""

    def __init__(
        self,
        bus: Optional[PubSubBus] = None,
        *,
        min_confidence: float = CAMERA_MIN_TARGET_CONFIDENCE,
        max_engagement_alt_m: float = PRECISION_LANDING_MAX_ALT_M,
        min_consecutive_frames: int = TARGET_VERIFY_MIN_CONSECUTIVE_FRAMES,
        max_jump_m: float = TARGET_VERIFY_MAX_JUMP_M,
        target_lost_timeout_ms: float = TARGET_LOST_TIMEOUT_MS,
        max_coast_frames: int = 2,
    ) -> None:
        self.bus = bus
        self.min_confidence = float(min_confidence)
        self.max_engagement_alt_m = float(max_engagement_alt_m)
        self.min_consecutive_frames = max(1, int(min_consecutive_frames))
        self.max_jump_m = max(0.2, float(max_jump_m))
        self.target_lost_timeout_ms = max(100.0, float(target_lost_timeout_ms))
        self.max_coast_frames = max(0, int(max_coast_frames))

        self._lock = threading.RLock()
        self._consecutive_hits: int = 0
        self._is_verified: bool = False
        self._coast_count: int = 0
        self._last_candidate_xy: Optional[Tuple[float, float]] = None
        self._last_candidate_ts_ms: float = -1.0
        self._last_verified_xy: Optional[Tuple[float, float]] = None
        self._last_verified_ts_ms: float = -1.0
        self._outlier_anchor_xy: Optional[Tuple[float, float]] = None
        self._outlier_repeat_hits: int = 0

        self._last_reject_reason: str = ""
        self._rejected_false_positive_count: int = 0
        self._total_evaluated_frames: int = 0
        self._last_eval_key: Optional[Tuple[int, float]] = None
        self._last_result: TargetVerificationResult = TargetVerificationResult(
            has_raw_target=False, is_verified=False
        )

    def _publish_event(
        self, ts_ms: float, severity: str, event_code: str, description: str
    ) -> None:
        if self.bus is not None:
            self.bus.publish(
                Topics.SAFETY_EVENTS,
                SafetyEventMsg(
                    timestamp_ms=ts_ms,
                    severity=severity,
                    event_code=event_code,
                    description=description,
                ),
            )

    def _record_false_positive(
        self, ts_ms: float, reason_key: str, description: str
    ) -> Optional[SafetyEventMsg]:
        self._rejected_false_positive_count += 1
        if reason_key != self._last_reject_reason:
            self._last_reject_reason = reason_key
            return SafetyEventMsg(
                timestamp_ms=ts_ms,
                severity="WARNING",
                event_code="CAMERA_FALSE_POSITIVE_REJECTED",
                description=description,
            )
        return None

    def reset(self) -> None:
        """Doğrulama izini sıfırlar (yeni görev veya hedef değişiminde)."""
        with self._lock:
            self._consecutive_hits = 0
            self._is_verified = False
            self._coast_count = 0
            self._last_candidate_xy = None
            self._last_candidate_ts_ms = -1.0
            self._last_verified_xy = None
            self._last_verified_ts_ms = -1.0
            self._outlier_anchor_xy = None
            self._outlier_repeat_hits = 0
            self._last_reject_reason = ""
            self._last_result = TargetVerificationResult(
                has_raw_target=False, is_verified=False
            )

    def evaluate(self, bundle: SyncedSensorBundle) -> TargetVerificationResult:
        """
        Senkronize sensör paketini değerlendirir; tek karelik sıçramaları eler ve
        doğrulama durumunu günceller.
        """
        ts = bundle.sync_timestamp_ms
        eval_key = (int(bundle.bundle_id), float(ts))
        event_to_emit: Optional[SafetyEventMsg] = None

        with self._lock:
            if self._last_eval_key == eval_key:
                return self._last_result
            self._last_eval_key = eval_key
            self._total_evaluated_frames += 1

            if not bundle.camera.target_detected:
                self._outlier_anchor_xy = None
                self._outlier_repeat_hits = 0
                if self._is_verified:
                    elapsed = ts - self._last_verified_ts_ms
                    if elapsed <= self.target_lost_timeout_ms and self._coast_count < self.max_coast_frames:
                        self._coast_count += 1
                        res = TargetVerificationResult(
                            has_raw_target=False,
                            is_verified=True,
                            coasting=True,
                            consecutive_hits=self._consecutive_hits,
                            last_verified_xy_m=self._last_verified_xy,
                        )
                        self._last_result = res
                        return res

                    self._is_verified = False
                    self._consecutive_hits = 0
                    self._coast_count = 0
                    self._last_candidate_xy = None
                    event_to_emit = SafetyEventMsg(
                        timestamp_ms=ts,
                        severity="WARNING",
                        event_code="CAMERA_TARGET_LOST_FALLBACK",
                        description=(
                            f"Dogrulanmis kamera hedefi kayboldu ({elapsed:.0f} ms)! "
                            f"Alcalma durduruldu, guvenli seyir/donus moduna geciliyor."
                        ),
                    )
                    res = TargetVerificationResult(
                        has_raw_target=False,
                        is_verified=False,
                        consecutive_hits=0,
                        last_verified_xy_m=self._last_verified_xy,
                        target_lost_timed_out=True,
                    )
                else:
                    self._consecutive_hits = 0
                    self._last_candidate_xy = None
                    self._last_reject_reason = ""
                    res = TargetVerificationResult(
                        has_raw_target=False,
                        is_verified=False,
                        last_verified_xy_m=self._last_verified_xy,
                    )
                self._last_result = res

            else:
                u, v = bundle.camera.target_pixel_u, bundle.camera.target_pixel_v
                if (
                    not (math.isfinite(u) and math.isfinite(v))
                    or u < 0.0
                    or u > bundle.camera.width
                    or v < 0.0
                    or v > bundle.camera.height
                ):
                    desc = f"Gecersiz kamera piksel koordinati reddedildi: (u={u}, v={v})"
                    event_to_emit = self._record_false_positive(ts, "GECERSIZ_PIKSEL", desc)
                    res = TargetVerificationResult(
                        has_raw_target=True,
                        is_verified=self._is_verified and self._coast_count < self.max_coast_frames,
                        coasting=self._is_verified,
                        rejected_false_positive=True,
                        reject_reason_key="GECERSIZ_PIKSEL",
                        reject_description=desc,
                        consecutive_hits=self._consecutive_hits,
                        last_verified_xy_m=self._last_verified_xy,
                    )
                    self._last_result = res
                elif bundle.camera.target_confidence < self.min_confidence:
                    desc = (
                        f"Dusuk guven skorlu sahte kamera hedefi reddedildi "
                        f"(conf={bundle.camera.target_confidence:.2f} < {self.min_confidence:.2f})"
                    )
                    event_to_emit = self._record_false_positive(ts, "DUSUK_GUVEN_SKORU", desc)
                    if not self._is_verified:
                        self._consecutive_hits = 0
                    else:
                        self._coast_count += 1
                    still_coasting = self._is_verified and self._coast_count <= self.max_coast_frames
                    if self._is_verified and not still_coasting:
                        self._is_verified = False
                        self._consecutive_hits = 0
                    res = TargetVerificationResult(
                        has_raw_target=True,
                        is_verified=self._is_verified,
                        coasting=self._is_verified,
                        rejected_false_positive=True,
                        reject_reason_key="DUSUK_GUVEN_SKORU",
                        reject_description=desc,
                        consecutive_hits=self._consecutive_hits,
                        last_verified_xy_m=self._last_verified_xy,
                    )
                    self._last_result = res
                elif bundle.centroid_altitude_agl_m > self.max_engagement_alt_m:
                    desc = (
                        f"Seyir irtifasinda ({bundle.centroid_altitude_agl_m:.2f}m > "
                        f"{self.max_engagement_alt_m:.1f}m) sahte kamera hedefi reddedildi"
                    )
                    event_to_emit = self._record_false_positive(ts, "YUKSEK_SEYIR_IRTIFASI", desc)
                    self._consecutive_hits = 0
                    self._is_verified = False
                    res = TargetVerificationResult(
                        has_raw_target=True,
                        is_verified=False,
                        rejected_false_positive=True,
                        reject_reason_key="YUKSEK_SEYIR_IRTIFASI",
                        reject_description=desc,
                        consecutive_hits=0,
                        last_verified_xy_m=self._last_verified_xy,
                    )
                    self._last_result = res
                elif bundle.target_offset_from_centroid_m is None:
                    self._consecutive_hits = 0
                    res = TargetVerificationResult(
                        has_raw_target=True,
                        is_verified=False,
                        consecutive_hits=0,
                        last_verified_xy_m=self._last_verified_xy,
                    )
                    self._last_result = res
                else:
                    tx, ty, _ = bundle.target_offset_from_centroid_m
                    curr_xy = (float(tx), float(ty))
                    within_recent = (
                        self._last_candidate_xy is not None
                        and (ts - self._last_candidate_ts_ms) <= self.target_lost_timeout_ms
                    )
                    jump_m = (
                        math.hypot(curr_xy[0] - self._last_candidate_xy[0], curr_xy[1] - self._last_candidate_xy[1])
                        if within_recent and self._last_candidate_xy is not None
                        else 0.0
                    )

                    if within_recent and jump_m > self.max_jump_m:
                        # Tutarlı ikinci bir konuma yerleşme olup olmadığını izle; tekil sıçramaları reddet
                        if (
                            self._outlier_anchor_xy is not None
                            and math.hypot(curr_xy[0] - self._outlier_anchor_xy[0], curr_xy[1] - self._outlier_anchor_xy[1]) <= self.max_jump_m
                        ):
                            self._outlier_repeat_hits += 1
                        else:
                            self._outlier_anchor_xy = curr_xy
                            self._outlier_repeat_hits = 1

                        if self._outlier_repeat_hits >= 2:
                            # Gerçek yeniden konumlanan hedef teyit edildi -> yeni adaya hizalan
                            self._last_candidate_xy = curr_xy
                            self._last_candidate_ts_ms = ts
                            self._consecutive_hits = self._outlier_repeat_hits
                            self._outlier_anchor_xy = None
                            self._outlier_repeat_hits = 0
                            self._coast_count = 0
                            self._last_reject_reason = ""
                            if self._consecutive_hits >= self.min_consecutive_frames:
                                self._is_verified = True
                                self._last_verified_xy = curr_xy
                                self._last_verified_ts_ms = ts
                            res = TargetVerificationResult(
                                has_raw_target=True,
                                is_verified=self._is_verified,
                                consecutive_hits=self._consecutive_hits,
                                last_verified_xy_m=self._last_verified_xy,
                            )
                        else:
                            desc = (
                                f"Tutarsiz hedef konum sicramasi reddedildi "
                                f"(fark={jump_m:.2f}m > {self.max_jump_m:.2f}m)"
                            )
                            event_to_emit = self._record_false_positive(ts, "MEKAN_TUTARSIZLIGI", desc)
                            self._coast_count += 1
                            if self._is_verified and self._coast_count > self.max_coast_frames:
                                self._is_verified = False
                                self._consecutive_hits = 0
                            res = TargetVerificationResult(
                                has_raw_target=True,
                                is_verified=self._is_verified,
                                coasting=self._is_verified,
                                rejected_false_positive=True,
                                reject_reason_key="MEKAN_TUTARSIZLIGI",
                                reject_description=desc,
                                consecutive_hits=self._consecutive_hits,
                                last_verified_xy_m=self._last_verified_xy,
                            )
                    else:
                        self._outlier_anchor_xy = None
                        self._outlier_repeat_hits = 0
                        self._coast_count = 0
                        self._last_reject_reason = ""
                        self._last_candidate_xy = curr_xy
                        self._last_candidate_ts_ms = ts
                        self._consecutive_hits += 1

                        was_verified = self._is_verified
                        if self._consecutive_hits >= self.min_consecutive_frames:
                            self._is_verified = True
                            self._last_verified_xy = curr_xy
                            self._last_verified_ts_ms = ts
                            if not was_verified:
                                event_to_emit = SafetyEventMsg(
                                    timestamp_ms=ts,
                                    severity="INFO",
                                    event_code="TARGET_VERIFIED",
                                    description=(
                                        f"Kamera hedefi {self._consecutive_hits} ardisik tutarli karede "
                                        f"dogrulandi (xy=({tx:+.2f}, {ty:+.2f})m, conf={bundle.camera.target_confidence:.2f})."
                                    ),
                                )

                        res = TargetVerificationResult(
                            has_raw_target=True,
                            is_verified=self._is_verified,
                            consecutive_hits=self._consecutive_hits,
                            last_verified_xy_m=self._last_verified_xy,
                        )
                    self._last_result = res

        if event_to_emit is not None and self.bus is not None:
            self.bus.publish(Topics.SAFETY_EVENTS, event_to_emit)

        return res

    @property
    def is_verified(self) -> bool:
        with self._lock:
            return self._is_verified

    @property
    def consecutive_hits(self) -> int:
        with self._lock:
            return self._consecutive_hits

    @property
    def rejected_false_positive_count(self) -> int:
        with self._lock:
            return self._rejected_false_positive_count

    @property
    def last_result(self) -> TargetVerificationResult:
        with self._lock:
            return self._last_result


__all__ = [
    "TargetVerificationResult",
    "TargetVerifier",
]
