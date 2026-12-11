from __future__ import annotations

import math

import numpy as np
import pytest
from pydantic import ValidationError

from app.domain.models import (
    DroneTrackInput,
    GeofenceBox,
    GeoOrigin,
    Keyframe,
    RGBColor,
    SafetyLimits,
    SealedShow,
    ShowSpec,
    TakeoffPad,
    ValidationReport,
    Vec3NED,
    ViolationType,
)
from app.engine.compiler import (
    CompilerConfig,
    TrajectoryCompiler,
    assign_pads_to_tracks,
    evaluate_quintic_1d,
    sample_trajectory,
    solve_quintic_1d,
)
from app.engine.validator import (
    SafetyValidationError,
    SafetyValidator,
    compute_show_sha256,
    verify_seal,
)


# ---------------------------------------------------------------------------
# Test Data Factories
# ---------------------------------------------------------------------------

def make_origin() -> GeoOrigin:
    return GeoOrigin(
        latitude_deg=12.9250,
        longitude_deg=77.5938,
        altitude_amsl_m=920.0,
        heading_deg=0.0,
    )


def make_limits(**overrides) -> SafetyLimits:
    geofence = overrides.pop(
        "geofence",
        GeofenceBox(
            min_n_m=-50.0,
            max_n_m=100.0,
            min_e_m=-50.0,
            max_e_m=100.0,
            min_altitude_agl_m=0.0,
            max_altitude_agl_m=120.0,
        ),
    )
    return SafetyLimits(geofence=geofence, **overrides)


def make_pad(pad_id: int, n: float, e: float, d: float = 0.0, sys_id: int | None = None) -> TakeoffPad:
    return TakeoffPad(
        pad_id=pad_id,
        mav_sys_id=sys_id if sys_id is not None else pad_id,
        position_ned=Vec3NED(n=n, e=e, d=d),
    )


def make_track(slot_id: int, points: list[tuple[float, float, float, float]]) -> DroneTrackInput:
    """Create a track from a list of (time_s, n, e, d) tuples."""
    return DroneTrackInput(
        slot_id=slot_id,
        keyframes=tuple(
            Keyframe(time_s=t, position_ned=Vec3NED(n=n, e=e, d=d))
            for t, n, e, d in points
        ),
    )


# ---------------------------------------------------------------------------
# 1. Domain Contract & Fail-Fast Perimeter Tests (models.py)
# ---------------------------------------------------------------------------

class TestDomainContracts:
    def test_blocks_nan_and_inf_coordinates(self) -> None:
        with pytest.raises(ValidationError):
            Vec3NED(n=float("nan"), e=0.0, d=-10.0)
        with pytest.raises(ValidationError):
            Vec3NED(n=0.0, e=float("inf"), d=-10.0)

    def test_rejects_unknown_config_keys(self) -> None:
        # Catches silent config typos like "max_speed" instead of "max_horizontal_speed_mps"
        with pytest.raises(ValidationError):
            SafetyLimits(
                geofence=make_limits().geofence,
                max_speed=99.0,  # type: ignore[call-arg]
            )

    def test_models_are_immutable(self) -> None:
        vec = Vec3NED(n=1.0, e=2.0, d=-5.0)
        with pytest.raises(ValidationError):
            vec.d = -10.0  # type: ignore[misc]

    def test_sealed_show_type_barrier_rejects_failed_or_forged_digest(self) -> None:
        spec = ShowSpec(
            show_id="barrier-test",
            origin=make_origin(),
            safety_limits=make_limits(),
            pads=(make_pad(1, 0.0, 0.0),),
            tracks=(make_track(1, [(0.0, 0.0, 0.0, 0.0), (10.0, 0.0, 0.0, -5.0)]),),
        )
        compiled = TrajectoryCompiler().compile(spec)
        passed_report = ValidationReport(passed=True, checked_frames=10, compute_time_ms=1.0)

        # Bad SHA-256 format must fail
        with pytest.raises(ValidationError):
            SealedShow(
                compiled_show=compiled,
                validation_report=passed_report,
                sha256_digest="not-a-valid-sha256",
            )


# ---------------------------------------------------------------------------
# 2. Trajectory Compiler Tests (compiler.py)
# ---------------------------------------------------------------------------

class TestTrajectoryCompiler:
    def test_quintic_exact_boundary_conditions(self) -> None:
        coeffs = solve_quintic_1d(
            p0=2.0, v0=0.5, a0=-0.2,
            p1=14.0, v1=-0.3, a1=0.4,
            duration_s=8.0,
        )
        p0, v0, a0 = evaluate_quintic_1d(coeffs, 0.0)
        p1, v1, a1 = evaluate_quintic_1d(coeffs, 8.0)

        assert (p0, v0, a0) == pytest.approx((2.0, 0.5, -0.2), abs=1e-9)
        assert (p1, v1, a1) == pytest.approx((14.0, -0.3, 0.4), abs=1e-9)

    def test_c2_continuity_in_fly_through_mode(self) -> None:
        spec = ShowSpec(
            show_id="c2-check",
            origin=make_origin(),
            safety_limits=make_limits(),
            pads=(make_pad(1, 0.0, 0.0),),
            tracks=(
                make_track(
                    1,
                    [
                        (0.0, 0.0, 0.0, 0.0),
                        (10.0, 10.0, 0.0, -10.0),
                        (20.0, 20.0, 10.0, -15.0),
                    ],
                ),
            ),
        )
        compiler = TrajectoryCompiler(CompilerConfig(stop_at_keyframes=False))
        compiled = compiler.compile(spec)
        seg0, seg1 = compiled.trajectories[0].segments

        # End of segment 0 must match start of segment 1 in position, velocity, and acceleration
        for axis in ("coeffs_n", "coeffs_e", "coeffs_d"):
            end_state = evaluate_quintic_1d(getattr(seg0, axis), seg0.duration_s)
            start_state = evaluate_quintic_1d(getattr(seg1, axis), 0.0)
            assert end_state == pytest.approx(start_state, abs=1e-9)

        # Interior waypoint velocity should be non-zero in fly-through mode
        _, v_mid_n, _ = evaluate_quintic_1d(seg0.coeffs_n, seg0.duration_s)
        assert v_mid_n > 0.5

    def test_hungarian_assignment_prevents_crisscrossing_and_handles_spares(self) -> None:
        # Three pads (one spare at n=50); tracks intentionally given in reverse order
        pads = [make_pad(1, 0.0, 0.0), make_pad(2, 10.0, 0.0), make_pad(3, 50.0, 0.0)]
        tracks = [
            make_track(1, [(0.0, 10.0, 0.0, -10.0), (10.0, 10.0, 0.0, -15.0)]),
            make_track(2, [(0.0, 0.0, 0.0, -10.0), (10.0, 0.0, 0.0, -15.0)]),
        ]

        matches = dict((pad.pad_id, track.slot_id) for pad, track in assign_pads_to_tracks(pads, tracks))
        assert matches == {1: 2, 2: 1}  # Pad 3 stays unused as spare

    def test_teleport_proof_uniform_takeoff_shift(self) -> None:
        # Track starts mid-air (d=-10m) at t=0 -> compiler must insert a 10s ground climb
        spec = ShowSpec(
            show_id="midair-start",
            origin=make_origin(),
            safety_limits=make_limits(),
            pads=(make_pad(1, 0.0, 0.0),),
            tracks=(make_track(1, [(0.0, 0.0, 0.0, -10.0), (10.0, 5.0, 0.0, -10.0)]),),
        )
        compiled = TrajectoryCompiler(CompilerConfig(default_takeoff_duration_s=10.0)).compile(spec)
        traj = compiled.trajectories[0]

        assert traj.total_duration_s == pytest.approx(20.0)
        pos, _, _ = sample_trajectory(traj, np.array([0.0, 10.0, 20.0]))
        assert pos[0] == pytest.approx([0.0, 0.0, 0.0], abs=1e-6)    # Starts on ground pad
        assert pos[1] == pytest.approx([0.0, 0.0, -10.0], abs=1e-6)  # Reaches t=0 keyframe at t=10
        assert pos[2] == pytest.approx([5.0, 0.0, -10.0], abs=1e-6)  # Finishes at t=20

    def test_compilation_and_hash_are_order_independent(self) -> None:
        p1, p2 = make_pad(1, 0.0, 0.0), make_pad(2, 6.0, 0.0)
        t1 = make_track(1, [(0.0, 0.0, 0.0, 0.0), (10.0, 0.0, 0.0, -10.0)])
        t2 = make_track(2, [(0.0, 6.0, 0.0, 0.0), (10.0, 6.0, 0.0, -10.0)])

        spec_a = ShowSpec(show_id="det", origin=make_origin(), safety_limits=make_limits(), pads=(p1, p2), tracks=(t1, t2))
        spec_b = ShowSpec(show_id="det", origin=make_origin(), safety_limits=make_limits(), pads=(p2, p1), tracks=(t2, t1))

        compiler = TrajectoryCompiler()
        hash_a = compute_show_sha256(compiler.compile(spec_a))
        hash_b = compute_show_sha256(compiler.compile(spec_b))
        assert hash_a == hash_b


# ---------------------------------------------------------------------------
# 3. Safety Validator & Cryptographic Seal Tests (validator.py)
# ---------------------------------------------------------------------------

class TestSafetyValidator:
    def test_valid_show_seals_and_detects_tampering(self) -> None:
        spec = ShowSpec(
            show_id="clean-show",
            origin=make_origin(),
            safety_limits=make_limits(),
            pads=(make_pad(1, 0.0, 0.0), make_pad(2, 4.0, 0.0)),
            tracks=(
                make_track(1, [(0.0, 0.0, 0.0, 0.0), (10.0, 0.0, 0.0, -10.0), (20.0, 0.0, 0.0, 0.0)]),
                make_track(2, [(0.0, 4.0, 0.0, 0.0), (10.0, 4.0, 0.0, -10.0), (20.0, 4.0, 0.0, 0.0)]),
            ),
        )
        compiled = TrajectoryCompiler().compile(spec)
        sealed = SafetyValidator().seal(compiled)

        assert sealed.validation_report.passed is True
        assert verify_seal(sealed) is True

        # Tamper with a single polynomial coefficient by 1 mm -> seal must fail verification
        orig_traj = sealed.compiled_show.trajectories[0]
        orig_seg = orig_traj.segments[0]
        bad_coeffs_n = (orig_seg.coeffs_n[0] + 0.001, *orig_seg.coeffs_n[1:])
        tampered_seg = orig_seg.model_copy(update={"coeffs_n": bad_coeffs_n})
        tampered_traj = orig_traj.model_copy(update={"segments": (tampered_seg, *orig_traj.segments[1:])})
        tampered_compiled = sealed.compiled_show.model_copy(
            update={"trajectories": (tampered_traj, *sealed.compiled_show.trajectories[1:])}
        )
        tampered_sealed = sealed.model_copy(update={"compiled_show": tampered_compiled})

        assert verify_seal(tampered_sealed) is False

    def test_cylindrical_downwash_catches_vertical_stack_and_coalesces(self) -> None:
        """
        Drone 2 slides over Drone 1 at horiz=0.5m, vert=2.8m (Euclidean=2.84m > 2.0m).
        A naive 2.0m sphere check would MISS this; our 2.0m x 3.5m downwash cylinder must CATCH it
        and coalesce the entire crossing window into a single peak-severity violation.
        """
        spec = ShowSpec(
            show_id="downwash-trap",
            origin=make_origin(),
            safety_limits=make_limits(),
            pads=(make_pad(1, 0.0, 0.0), make_pad(2, 0.0, 4.0)),
            tracks=(
                make_track(
                    1,
                    [
                        (0.0, 0.0, 0.0, 0.0),
                        (10.0, 0.0, 0.0, -10.0),
                        (20.0, 0.0, 0.0, -10.0),
                    ],
                ),
                make_track(
                    2,
                    [
                        (0.0, 0.0, 4.0, 0.0),
                        (10.0, 0.0, 4.0, -12.8),
                        (15.0, 0.0, 0.5, -12.8),  # Closest approach: 0.5m horiz, 2.8m vert
                        (20.0, 0.0, 4.0, -12.8),
                    ],
                ),
            ),
        )
        compiled = TrajectoryCompiler().compile(spec)
        validator = SafetyValidator()
        report = validator.validate(compiled)

        assert report.passed is False
        assert len(report.violations) == 1  # Coalesced into 1 incident, not dozens of frames

        v = report.violations[0]
        assert v.violation_type == ViolationType.CYLINDRICAL_COLLISION
        assert {v.drone_a_sys_id, v.drone_b_sys_id} == {1, 2}
        assert v.time_s == pytest.approx(15.0, abs=0.1)

        with pytest.raises(SafetyValidationError):
            validator.seal(compiled)

    def test_safe_vertical_stack_passes_above_downwash_height(self) -> None:
        # Drone 2 flies directly over Drone 1 with 5.0m vertical separation (> 3.625m effective limit)
        spec = ShowSpec(
            show_id="safe-stack",
            origin=make_origin(),
            safety_limits=make_limits(),
            pads=(make_pad(1, 0.0, 0.0), make_pad(2, 0.0, 4.0)),
            tracks=(
                make_track(1, [(0.0, 0.0, 0.0, 0.0), (10.0, 0.0, 0.0, -10.0), (20.0, 0.0, 0.0, -10.0)]),
                make_track(2, [(0.0, 0.0, 4.0, 0.0), (10.0, 0.0, 4.0, -15.0), (20.0, 0.0, 0.0, -15.0)]),
            ),
        )
        compiled = TrajectoryCompiler().compile(spec)
        report = SafetyValidator().validate(compiled)
        assert report.passed is True

    @pytest.mark.parametrize(
        "points,expected_violation",
        [
            # 20m horizontal in 6s -> peak speed = 6.25 m/s (> 5.0), peak accel = 3.21 (< 4.0)
            ([(0.0, 0.0, 0.0, 0.0), (6.0, 20.0, 0.0, 0.0)], ViolationType.SPEED_EXCEEDED),
            # 10m climb in 5s -> peak ascent = 3.75 m/s (> 3.0), peak accel = 2.31 (< 4.0)
            ([(0.0, 0.0, 0.0, 0.0), (5.0, 0.0, 0.0, -10.0)], ViolationType.ASCENT_EXCEEDED),
            # 10m descent in 6s -> peak descent = 3.125 m/s (> 2.0), peak accel = 1.60 (< 4.0)
            ([(0.0, 0.0, 0.0, 0.0), (10.0, 0.0, 0.0, -10.0), (16.0, 0.0, 0.0, 0.0)], ViolationType.DESCENT_EXCEEDED),
            # 5m hop in 2.5s -> peak speed = 3.75 (< 5.0), peak accel = 4.62 m/s^2 (> 4.0)
            ([(0.0, 0.0, 0.0, 0.0), (2.5, 5.0, 0.0, 0.0)], ViolationType.ACCEL_EXCEEDED),
        ],
    )
    def test_kinematic_envelope_guardrails(
        self,
        points: list[tuple[float, float, float, float]],
        expected_violation: ViolationType,
    ) -> None:
        spec = ShowSpec(
            show_id="kinematic-check",
            origin=make_origin(),
            safety_limits=make_limits(),
            pads=(make_pad(1, 0.0, 0.0),),
            tracks=(make_track(1, points),),
        )
        compiled = TrajectoryCompiler().compile(spec)
        report = SafetyValidator().validate(compiled)

        assert report.passed is False
        types = {v.violation_type for v in report.violations}
        assert expected_violation in types

    def test_geofence_and_duration_guardrails(self) -> None:
        tight_limits = make_limits(
            max_flight_duration_s=30.0,
            geofence=GeofenceBox(
                min_n_m=-10.0,
                max_n_m=10.0,
                min_e_m=-10.0,
                max_e_m=10.0,
                min_altitude_agl_m=0.0,
                max_altitude_agl_m=20.0,
            ),
        )
        # Exceeds both max_altitude_agl_m (25m > 20m) and max_flight_duration_s (40s > 30s)
        spec = ShowSpec(
            show_id="fence-and-duration",
            origin=make_origin(),
            safety_limits=tight_limits,
            pads=(make_pad(1, 0.0, 0.0),),
            tracks=(
                make_track(
                    1,
                    [
                        (0.0, 0.0, 0.0, 0.0),
                        (20.0, 0.0, 0.0, -25.0),
                        (40.0, 0.0, 0.0, 0.0),
                    ],
                ),
            ),
        )
        compiled = TrajectoryCompiler().compile(spec)
        report = SafetyValidator().validate(compiled)

        types = {v.violation_type for v in report.violations}
        assert ViolationType.GEOFENCE_BREACH in types
        assert ViolationType.DURATION_EXCEEDED in types


# ---------------------------------------------------------------------------
# 4. NFR-01 Scale & Latency Benchmark (50 Drones x 5 Minutes < 5s)
# ---------------------------------------------------------------------------

class TestPerformanceNFR:
    def test_50_drones_5_minutes_validates_under_5_seconds(self) -> None:
        pads = []
        tracks = []

        # 10 x 5 grid spaced 4.0m apart (> 2.25m padded horizontal cylinder)
        idx = 1
        for row in range(10):
            for col in range(5):
                n = row * 4.0
                e = col * 4.0
                pads.append(make_pad(idx, n, e))
                tracks.append(
                    make_track(
                        idx,
                        [
                            (0.0, n, e, 0.0),
                            (15.0, n, e, -15.0),
                            (150.0, n + 10.0, e + 10.0, -25.0),
                            (280.0, n, e, -15.0),
                            (300.0, n, e, 0.0),
                        ],
                    )
                )
                idx += 1

        spec = ShowSpec(
            show_id="nfr01-50-drones",
            origin=make_origin(),
            safety_limits=make_limits(),
            pads=tuple(pads),
            tracks=tuple(tracks),
        )

        compiled = TrajectoryCompiler().compile(spec)
        sealed = SafetyValidator().seal(compiled)

        assert sealed.validation_report.passed is True
        assert sealed.validation_report.checked_frames == 6001
        assert sealed.validation_report.compute_time_ms < 5000.0
        assert verify_seal(sealed) is True