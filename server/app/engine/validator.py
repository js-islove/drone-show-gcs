from __future__ import annotations

import hashlib
import hmac
import json
import math
import time
from dataclasses import dataclass
from typing import Any

import numpy as np
from scipy.spatial import cKDTree

from app.domain.models import (
    CompiledShow,
    SafetyLimits,
    SafetyViolation,
    SealedShow,
    ValidationReport,
    ViolationType,
)
from app.engine.compiler import sample_trajectory

# 1-micrometer numerical epsilon prevents floating-point dust at pad/boundary edges
_NUMERIC_EPS = 1e-6


class SafetyValidationError(Exception):
    """Raised when attempting to seal a CompiledShow that failed safety checks."""

    def __init__(self, report: ValidationReport) -> None:
        self.report = report
        super().__init__(
            f"Safety validation failed with {len(report.violations)} violation(s)."
        )


# ---------------------------------------------------------------------------
# 1. Canonical SHA-256 Hashing & Constant-Time Verification
# ---------------------------------------------------------------------------

def _normalize_for_hash(obj: Any) -> Any:
    """Recursively normalize -0.0 to 0.0 so hashes match across languages/CPUs."""
    if isinstance(obj, float):
        return 0.0 if obj == 0.0 else obj
    if isinstance(obj, dict):
        return {k: _normalize_for_hash(v) for k, v in obj.items()}
    if isinstance(obj, list):
        return [_normalize_for_hash(v) for v in obj]
    return obj


def compute_show_sha256(compiled_show: CompiledShow) -> str:
    """Compute a deterministic, canonical SHA-256 hex digest for a CompiledShow."""
    canonical_payload = _normalize_for_hash(compiled_show.model_dump(mode="json"))
    encoded = json.dumps(
        canonical_payload,
        sort_keys=True,
        separators=(",", ":"),
        allow_nan=False,
    ).encode("utf-8")
    return hashlib.sha256(encoded).hexdigest()


def verify_seal(sealed_show: SealedShow) -> bool:
    """Verify that a SealedShow passed validation and has not been altered."""
    if not sealed_show.validation_report.passed:
        return False
    expected = compute_show_sha256(sealed_show.compiled_show)
    return hmac.compare_digest(expected, sealed_show.sha256_digest)


# ---------------------------------------------------------------------------
# 2. Deterministic Safety Validator & Sealer
# ---------------------------------------------------------------------------

@dataclass
class _CollisionIncident:
    """Tracks the closest-approach frame within a contiguous collision window."""

    last_frame_idx: int
    worst_time_s: float
    worst_ratio: float
    worst_norm_dist: float
    horiz_dist_m: float
    vert_dist_m: float


class SafetyValidator:
    """
    Stateless deterministic safety engine enforcing duration, kinematics,
    3D geofence, and cylindrical downwash separation before SHA-256 sealing.
    """

    def validate(self, compiled_show: CompiledShow) -> ValidationReport:
        t_start_perf = time.perf_counter()
        limits = compiled_show.safety_limits
        trajectories = compiled_show.trajectories
        sys_ids = [tr.mav_sys_id for tr in trajectories]

        total_duration_s = max(tr.total_duration_s for tr in trajectories)

        # Build an exact-endpoint time grid with actual_dt <= limits.validation_dt_s
        n_steps = max(1, int(math.ceil(total_duration_s / limits.validation_dt_s)))
        times_s = np.linspace(0.0, total_duration_s, n_steps + 1, dtype=np.float64)
        actual_dt_s = total_duration_s / n_steps if total_duration_s > 0.0 else limits.validation_dt_s

        n_frames = times_s.shape[0]
        n_drones = len(trajectories)

        # Sample all drones into contiguous (T, N, 3) NED tensors
        positions = np.empty((n_frames, n_drones, 3), dtype=np.float64)
        velocities = np.empty((n_frames, n_drones, 3), dtype=np.float64)
        accelerations = np.empty((n_frames, n_drones, 3), dtype=np.float64)

        for drone_idx, traj in enumerate(trajectories):
            p, v, a = sample_trajectory(traj, times_s)
            positions[:, drone_idx, :] = p
            velocities[:, drone_idx, :] = v
            accelerations[:, drone_idx, :] = a

        violations: list[SafetyViolation] = []

        # 1. Flight duration guardrail
        violations.extend(
            self._check_duration(trajectories, limits)
        )

        # 2. Kinematic envelope guardrails (speed, ascent, descent, acceleration)
        violations.extend(
            self._check_kinematics(times_s, sys_ids, velocities, accelerations, limits)
        )

        # 3. 3D Geofence guardrail
        violations.extend(
            self._check_geofence(times_s, sys_ids, positions, limits)
        )

        # 4. Pairwise cylindrical downwash separation guardrail
        if n_drones >= 2:
            violations.extend(
                self._check_cylindrical_collisions(
                    times_s, sys_ids, positions, limits, actual_dt_s
                )
            )

        # Sort chronologically for clean UI timeline navigation
        violations.sort(
            key=lambda v: (v.time_s, v.drone_a_sys_id, v.drone_b_sys_id or 0)
        )

        compute_time_ms = (time.perf_counter() - t_start_perf) * 1000.0
        return ValidationReport(
            passed=(len(violations) == 0),
            checked_frames=n_frames,
            compute_time_ms=round(compute_time_ms, 3),
            violations=tuple(violations),
        )

    def seal(self, compiled_show: CompiledShow) -> SealedShow:
        """Validate a CompiledShow and mint an immutable SealedShow, or raise."""
        report = self.validate(compiled_show)
        if not report.passed:
            raise SafetyValidationError(report)

        digest = compute_show_sha256(compiled_show)
        return SealedShow(
            compiled_show=compiled_show,
            validation_report=report,
            sha256_digest=digest,
        )

    # -----------------------------------------------------------------------
    # Guardrail Implementations
    # -----------------------------------------------------------------------

    def _check_duration(
        self, trajectories: tuple, limits: SafetyLimits
    ) -> list[SafetyViolation]:
        violations: list[SafetyViolation] = []
        for traj in trajectories:
            dur = traj.total_duration_s
            if dur > limits.max_flight_duration_s + _NUMERIC_EPS:
                violations.append(
                    SafetyViolation(
                        violation_type=ViolationType.DURATION_EXCEEDED,
                        time_s=dur,
                        drone_a_sys_id=traj.mav_sys_id,
                        measured_value=round(dur, 4),
                        limit_value=limits.max_flight_duration_s,
                        detail=(
                            f"Drone {traj.mav_sys_id} duration {dur:.2f}s exceeds "
                            f"limit {limits.max_flight_duration_s:.2f}s"
                        ),
                    )
                )
        return violations

    def _check_kinematics(
        self,
        times_s: np.ndarray,
        sys_ids: list[int],
        velocities: np.ndarray,
        accelerations: np.ndarray,
        limits: SafetyLimits,
    ) -> list[SafetyViolation]:
        violations: list[SafetyViolation] = []

        # NED: horizontal = (N, E); ascent = -v_d; descent = +v_d
        horiz_speed = np.hypot(velocities[:, :, 0], velocities[:, :, 1])
        ascent_rate = -velocities[:, :, 2]
        descent_rate = velocities[:, :, 2]
        accel_mag = np.linalg.norm(accelerations, axis=2)

        checks = (
            (
                horiz_speed,
                limits.max_horizontal_speed_mps,
                ViolationType.SPEED_EXCEEDED,
                "Horizontal speed",
                "m/s",
            ),
            (
                ascent_rate,
                limits.max_ascent_speed_mps,
                ViolationType.ASCENT_EXCEEDED,
                "Ascent speed",
                "m/s",
            ),
            (
                descent_rate,
                limits.max_descent_speed_mps,
                ViolationType.DESCENT_EXCEEDED,
                "Descent speed",
                "m/s",
            ),
            (
                accel_mag,
                limits.max_acceleration_mps2,
                ViolationType.ACCEL_EXCEEDED,
                "3D acceleration",
                "m/s^2",
            ),
        )

        for metric_grid, limit_val, v_type, label, unit in checks:
            # Peak per drone: shape (N,)
            peak_frame_indices = np.argmax(metric_grid, axis=0)
            peak_values = metric_grid[peak_frame_indices, np.arange(len(sys_ids))]
            breached_drones = np.flatnonzero(peak_values > limit_val + _NUMERIC_EPS)

            for d_idx in breached_drones:
                t_idx = int(peak_frame_indices[d_idx])
                measured = float(peak_values[d_idx])
                sys_id = sys_ids[d_idx]
                violations.append(
                    SafetyViolation(
                        violation_type=v_type,
                        time_s=float(times_s[t_idx]),
                        drone_a_sys_id=sys_id,
                        measured_value=round(measured, 4),
                        limit_value=limit_val,
                        detail=(
                            f"Drone {sys_id} {label} {measured:.2f} {unit} exceeds "
                            f"limit {limit_val:.2f} {unit} at t={times_s[t_idx]:.2f}s"
                        ),
                    )
                )

        return violations

    def _check_geofence(
        self,
        times_s: np.ndarray,
        sys_ids: list[int],
        positions: np.ndarray,
        limits: SafetyLimits,
    ) -> list[SafetyViolation]:
        violations: list[SafetyViolation] = []
        gf = limits.geofence

        pos_n = positions[:, :, 0]
        pos_e = positions[:, :, 1]
        alt_agl = -positions[:, :, 2]  # NED Down-positive -> AGL Up-positive

        # Positive values indicate how many meters outside each boundary wall
        breach_depths = (
            ("North min", gf.min_n_m - pos_n, gf.min_n_m, pos_n),
            ("North max", pos_n - gf.max_n_m, gf.max_n_m, pos_n),
            ("East min", gf.min_e_m - pos_e, gf.min_e_m, pos_e),
            ("East max", pos_e - gf.max_e_m, gf.max_e_m, pos_e),
            ("Altitude min", gf.min_altitude_agl_m - alt_agl, gf.min_altitude_agl_m, alt_agl),
            ("Altitude max", alt_agl - gf.max_altitude_agl_m, gf.max_altitude_agl_m, alt_agl),
        )

        # Compute worst single-axis breach depth per (frame, drone)
        for wall_name, excess_grid, limit_val, actual_grid in breach_depths:
            peak_frames = np.argmax(excess_grid, axis=0)
            peak_excess = excess_grid[peak_frames, np.arange(len(sys_ids))]
            breached_drones = np.flatnonzero(peak_excess > _NUMERIC_EPS)

            for d_idx in breached_drones:
                t_idx = int(peak_frames[d_idx])
                measured = float(actual_grid[t_idx, d_idx])
                sys_id = sys_ids[d_idx]
                violations.append(
                    SafetyViolation(
                        violation_type=ViolationType.GEOFENCE_BREACH,
                        time_s=float(times_s[t_idx]),
                        drone_a_sys_id=sys_id,
                        measured_value=round(measured, 4),
                        limit_value=limit_val,
                        detail=(
                            f"Drone {sys_id} breached {wall_name} geofence "
                            f"({measured:.2f}m vs limit {limit_val:.2f}m) "
                            f"at t={times_s[t_idx]:.2f}s"
                        ),
                    )
                )

        return violations

    def _check_cylindrical_collisions(
        self,
        times_s: np.ndarray,
        sys_ids: list[int],
        positions: np.ndarray,
        limits: SafetyLimits,
        actual_dt_s: float,
    ) -> list[SafetyViolation]:
        # Worst-case inter-frame tunneling pads over half-timestep (dt / 2):
        # Horizontal closing: 2 * v_h * (dt / 2) = v_h * dt
        # Vertical closing:   (v_asc + v_desc) * (dt / 2)
        r_eff = limits.min_horizontal_sep_m + limits.max_horizontal_speed_mps * actual_dt_s
        h_eff = limits.min_vertical_sep_m + 0.5 * (
            limits.max_ascent_speed_mps + limits.max_descent_speed_mps
        ) * actual_dt_s

        r_eff_sq = r_eff * r_eff
        z_scale = r_eff / h_eff
        search_radius = math.sqrt(2.0) * r_eff

        # Track contiguous collision windows per (drone_i, drone_j) pair
        active_incidents: dict[tuple[int, int], _CollisionIncident] = {}
        violations: list[SafetyViolation] = []

        def _flush_incident(pair: tuple[int, int], inc: _CollisionIncident) -> None:
            sys_a, sys_b = sys_ids[pair[0]], sys_ids[pair[1]]
            violations.append(
                SafetyViolation(
                    violation_type=ViolationType.CYLINDRICAL_COLLISION,
                    time_s=inc.worst_time_s,
                    drone_a_sys_id=sys_a,
                    drone_b_sys_id=sys_b,
                    # Normalized cylindrical clearance ratio (< 1.0 = inside cylinder)
                    measured_value=round(inc.worst_ratio, 4),
                    limit_value=1.0,
                    detail=(
                        f"Drones {sys_a} & {sys_b} violated downwash cylinder at "
                        f"t={inc.worst_time_s:.2f}s (horiz={inc.horiz_dist_m:.2f}m < "
                        f"{r_eff:.2f}m, vert={inc.vert_dist_m:.2f}m < {h_eff:.2f}m)"
                    ),
                )
            )

        for t_idx in range(positions.shape[0]):
            pts = positions[t_idx]  # (N, 3)
            scaled = pts.copy()
            scaled[:, 2] *= z_scale

            candidates = cKDTree(scaled).query_pairs(
                r=search_radius, output_type="ndarray"
            )

            colliding_this_frame: set[tuple[int, int]] = set()
            if candidates.size > 0:
                diffs = pts[candidates[:, 0]] - pts[candidates[:, 1]]
                horiz_sq = diffs[:, 0] ** 2 + diffs[:, 1] ** 2
                vert_abs = np.abs(diffs[:, 2])

                mask = (horiz_sq < r_eff_sq) & (vert_abs < h_eff)
                if np.any(mask):
                    hit_pairs = candidates[mask]
                    hit_horiz = np.sqrt(horiz_sq[mask])
                    hit_vert = vert_abs[mask]
                    t_now = float(times_s[t_idx])

                    for idx in range(hit_pairs.shape[0]):
                        i, j = int(hit_pairs[idx, 0]), int(hit_pairs[idx, 1])
                        pair = (i, j) if i < j else (j, i)
                        colliding_this_frame.add(pair)

                        h_dist = float(hit_horiz[idx])
                        v_dist = float(hit_vert[idx])
                        # Cylindrical Chebyshev ratio: 0.0 = exact overlap, <1.0 = breach.
                        # Tie-break with normalized Euclidean distance so constant-altitude
                        # or constant-horizontal crossings still pinpoint true closest approach.
                        h_ratio = h_dist / r_eff
                        v_ratio = v_dist / h_eff
                        ratio = max(h_ratio, v_ratio)
                        norm_dist = math.hypot(h_ratio, v_ratio)

                        prev = active_incidents.get(pair)
                        if prev is None:
                            active_incidents[pair] = _CollisionIncident(
                                last_frame_idx=t_idx,
                                worst_time_s=t_now,
                                worst_ratio=ratio,
                                worst_norm_dist=norm_dist,
                                horiz_dist_m=h_dist,
                                vert_dist_m=v_dist,
                            )
                        else:
                            prev.last_frame_idx = t_idx
                            is_strictly_closer = ratio < prev.worst_ratio - _NUMERIC_EPS or (
                                abs(ratio - prev.worst_ratio) <= _NUMERIC_EPS
                                and norm_dist < prev.worst_norm_dist
                            )
                            if is_strictly_closer:
                                prev.worst_time_s = t_now
                                prev.worst_ratio = ratio
                                prev.worst_norm_dist = norm_dist
                                prev.horiz_dist_m = h_dist
                                prev.vert_dist_m = v_dist

            # Finalize any incident that ended on the previous frame
            ended_pairs = [
                pair for pair in active_incidents if pair not in colliding_this_frame
            ]
            for pair in ended_pairs:
                _flush_incident(pair, active_incidents.pop(pair))

        # Flush any incidents still active at the final frame
        for pair, inc in active_incidents.items():
            _flush_incident(pair, inc)

        return violations