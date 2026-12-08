from __future__ import annotations

import math
from typing import Sequence

import numpy as np
from pydantic import Field
from scipy.optimize import linear_sum_assignment

from app.domain.models import (
    CompiledShow,
    DroneTrackInput,
    DroneTrajectory,
    Keyframe,
    QuinticCoeffs,
    QuinticSegment,
    RGBColor,
    ShowSpec,
    StrictDomainModel,
    TakeoffPad,
    Vec3NED,
)


class CompilerConfig(StrictDomainModel):
    """Deterministic tuning knobs for trajectory generation."""

    # Inserted uniformly across the fleet if any track begins mid-air at t=0
    default_takeoff_duration_s: float = Field(10.0, gt=1.0, le=120.0)
    # Distance threshold below which a t=0 keyframe is considered already on its pad
    pad_match_tolerance_m: float = Field(0.05, ge=0.0, le=1.0)
    # True: crisp zero-velocity stops at every formation keyframe
    # False: smooth continuous fly-through tangents at non-hover interior keyframes
    stop_at_keyframes: bool = True
    # Movement threshold below which a segment is treated as a stationary hover
    hover_epsilon_m: float = Field(1e-3, gt=0.0)


# ---------------------------------------------------------------------------
# 1. Pure Polynomial Math Kernel (Shared by Compiler & Safety Validator)
# ---------------------------------------------------------------------------

def solve_quintic_1d(
    p0: float,
    v0: float,
    a0: float,
    p1: float,
    v1: float,
    a1: float,
    duration_s: float,
) -> QuinticCoeffs:
    """
    Closed-form minimum-jerk 5th-degree polynomial solver on tau in [0, T]:
        p(tau) = c0 + c1*tau + c2*tau^2 + c3*tau^3 + c4*tau^4 + c5*tau^5
    Satisfies exact start/end Position, Velocity, and Acceleration boundaries.
    """
    if duration_s <= 0.0:
        raise ValueError(f"Segment duration must be strictly positive, got {duration_s}")

    t = float(duration_s)
    t2 = t * t
    t3 = t2 * t
    t4 = t3 * t
    t5 = t4 * t

    c0 = float(p0)
    c1 = float(v0)
    c2 = 0.5 * float(a0)

    dp = float(p1) - (c0 + c1 * t + c2 * t2)
    dv = float(v1) - (c1 + 2.0 * c2 * t)
    da = float(a1) - 2.0 * c2

    c3 = (10.0 * dp) / t3 - (4.0 * dv) / t2 + (0.5 * da) / t
    c4 = (-15.0 * dp) / t4 + (7.0 * dv) / t3 - da / t2
    c5 = (6.0 * dp) / t5 - (3.0 * dv) / t4 + (0.5 * da) / t3

    return (c0, c1, c2, c3, c4, c5)


def evaluate_quintic_1d(
    coeffs: QuinticCoeffs, tau: float
) -> tuple[float, float, float]:
    """Evaluate scalar (position, velocity, acceleration) using Horner's method."""
    c0, c1, c2, c3, c4, c5 = coeffs
    p = ((((c5 * tau + c4) * tau + c3) * tau + c2) * tau + c1) * tau + c0
    v = (((5.0 * c5 * tau + 4.0 * c4) * tau + 3.0 * c3) * tau + 2.0 * c2) * tau + c1
    a = ((20.0 * c5 * tau + 12.0 * c4) * tau + 6.0 * c3) * tau + 2.0 * c2
    return p, v, a


def _eval_axis_vec(
    coeffs: QuinticCoeffs, tau: np.ndarray
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Vectorized Horner evaluation of (p, v, a) over an array of local times."""
    c0, c1, c2, c3, c4, c5 = coeffs
    p = ((((c5 * tau + c4) * tau + c3) * tau + c2) * tau + c1) * tau + c0
    v = (((5.0 * c5 * tau + 4.0 * c4) * tau + 3.0 * c3) * tau + 2.0 * c2) * tau + c1
    a = ((20.0 * c5 * tau + 12.0 * c4) * tau + 6.0 * c3) * tau + 2.0 * c2
    return p, v, a


def sample_trajectory(
    trajectory: DroneTrajectory, times_s: np.ndarray
) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """
    Sample a compiled trajectory at arbitrary global timestamps `times_s` shape (T,).
    Returns (positions, velocities, accelerations), each shape (T, 3) in NED meters.
    Timestamps past the final segment hold the final hovering position with zero vel/acc.
    """
    times = np.asarray(times_s, dtype=np.float64)
    n_frames = times.shape[0]

    pos = np.zeros((n_frames, 3), dtype=np.float64)
    vel = np.zeros((n_frames, 3), dtype=np.float64)
    acc = np.zeros((n_frames, 3), dtype=np.float64)

    segments = trajectory.segments
    last_idx = len(segments) - 1

    for idx, seg in enumerate(segments):
        t_end = seg.t_start_s + seg.duration_s
        if idx < last_idx:
            mask = (times >= seg.t_start_s) & (times < t_end)
        else:
            mask = (times >= seg.t_start_s) & (times <= t_end)

        if not np.any(mask):
            continue

        tau = times[mask] - seg.t_start_s
        pos[mask, 0], vel[mask, 0], acc[mask, 0] = _eval_axis_vec(seg.coeffs_n, tau)
        pos[mask, 1], vel[mask, 1], acc[mask, 1] = _eval_axis_vec(seg.coeffs_e, tau)
        pos[mask, 2], vel[mask, 2], acc[mask, 2] = _eval_axis_vec(seg.coeffs_d, tau)

    # Hold initial state before t_start (defensive guard)
    first_seg = segments[0]
    before_mask = times < first_seg.t_start_s
    if np.any(before_mask):
        pos[before_mask, 0] = first_seg.coeffs_n[0]
        pos[before_mask, 1] = first_seg.coeffs_e[0]
        pos[before_mask, 2] = first_seg.coeffs_d[0]

    # Hold final resting position after trajectory completion (for shorter tracks)
    last_seg = segments[-1]
    after_mask = times > (last_seg.t_start_s + last_seg.duration_s)
    if np.any(after_mask):
        end_n, _, _ = evaluate_quintic_1d(last_seg.coeffs_n, last_seg.duration_s)
        end_e, _, _ = evaluate_quintic_1d(last_seg.coeffs_e, last_seg.duration_s)
        end_d, _, _ = evaluate_quintic_1d(last_seg.coeffs_d, last_seg.duration_s)
        pos[after_mask, 0] = end_n
        pos[after_mask, 1] = end_e
        pos[after_mask, 2] = end_d

    return pos, vel, acc


# ---------------------------------------------------------------------------
# 2. Optimal Assignment (Hungarian Algorithm) & Trajectory Compiler
# ---------------------------------------------------------------------------

def _vec_dist(a: Vec3NED, b: Vec3NED) -> float:
    return math.sqrt((a.n - b.n) ** 2 + (a.e - b.e) ** 2 + (a.d - b.d) ** 2)


def assign_pads_to_tracks(
    pads: Sequence[TakeoffPad], tracks: Sequence[DroneTrackInput]
) -> list[tuple[TakeoffPad, DroneTrackInput]]:
    """
    Optimally match physical takeoff pads to logical sky tracks using the Hungarian
    algorithm minimizing squared Euclidean distance (anti-crisscrossing).
    Deterministically sorts inputs before matching so JSON order never affects output.
    """
    sorted_pads = sorted(pads, key=lambda p: p.pad_id)
    sorted_tracks = sorted(tracks, key=lambda t: t.slot_id)

    pad_coords = np.array(
        [[p.position_ned.n, p.position_ned.e, p.position_ned.d] for p in sorted_pads],
        dtype=np.float64,
    )
    track_starts = np.array(
        [
            [
                t.keyframes[0].position_ned.n,
                t.keyframes[0].position_ned.e,
                t.keyframes[0].position_ned.d,
            ]
            for t in sorted_tracks
        ],
        dtype=np.float64,
    )

    # Squared Euclidean distance matrix: shape (M_pads, N_tracks)
    diff = pad_coords[:, np.newaxis, :] - track_starts[np.newaxis, :, :]
    cost_matrix = np.sum(diff * diff, axis=2)

    row_ind, col_ind = linear_sum_assignment(cost_matrix)
    return [(sorted_pads[r], sorted_tracks[c]) for r, c in zip(row_ind, col_ind)]


def _compute_waypoint_velocities(
    waypoints: Sequence[Keyframe],
    stop_at_keyframes: bool,
    hover_epsilon_m: float,
) -> list[tuple[float, float, float]]:
    """
    Compute 3D velocity boundary conditions at each keyframe.
    Start, end, and hover-adjacent waypoints always clamp cleanly to zero velocity.
    """
    count = len(waypoints)
    zeros = [(0.0, 0.0, 0.0)] * count
    if stop_at_keyframes or count <= 2:
        return zeros

    velocities = list(zeros)
    for i in range(1, count - 1):
        prev_kf = waypoints[i - 1]
        curr_kf = waypoints[i]
        next_kf = waypoints[i + 1]

        # Clamp to zero if entering or leaving a stationary hover to prevent overshoot
        if (
            _vec_dist(prev_kf.position_ned, curr_kf.position_ned) < hover_epsilon_m
            or _vec_dist(curr_kf.position_ned, next_kf.position_ned) < hover_epsilon_m
        ):
            continue

        dt_span = next_kf.time_s - prev_kf.time_s
        velocities[i] = (
            (next_kf.position_ned.n - prev_kf.position_ned.n) / dt_span,
            (next_kf.position_ned.e - prev_kf.position_ned.e) / dt_span,
            (next_kf.position_ned.d - prev_kf.position_ned.d) / dt_span,
        )
    return velocities


class TrajectoryCompiler:
    """Stateless compiler transforming an unverified ShowSpec into a CompiledShow."""

    def __init__(self, config: CompilerConfig | None = None) -> None:
        self._config = config or CompilerConfig()

    def compile(self, show_spec: ShowSpec) -> CompiledShow:
        assignments = assign_pads_to_tracks(show_spec.pads, show_spec.tracks)

        # If any track starts at t=0 away from its pad, shift the entire show uniformly
        # so no drone teleports and fleet-wide synchronization is preserved.
        needs_takeoff_shift = any(
            track.keyframes[0].time_s == 0.0
            and _vec_dist(pad.position_ned, track.keyframes[0].position_ned)
            > self._config.pad_match_tolerance_m
            for pad, track in assignments
        )
        time_offset_s = (
            self._config.default_takeoff_duration_s if needs_takeoff_shift else 0.0
        )

        trajectories = [
            self._compile_single_drone(pad, track, time_offset_s)
            for pad, track in assignments
        ]

        # Canonical ordering by physical MAVLink System ID for reproducible hashing
        trajectories.sort(key=lambda tr: tr.mav_sys_id)

        return CompiledShow(
            show_id=show_spec.show_id,
            origin=show_spec.origin,
            safety_limits=show_spec.safety_limits,
            trajectories=tuple(trajectories),
        )

    def _compile_single_drone(
        self,
        pad: TakeoffPad,
        track: DroneTrackInput,
        time_offset_s: float,
    ) -> DroneTrajectory:
        # Apply uniform fleet time offset
        waypoints: list[Keyframe] = [
            Keyframe(
                time_s=kf.time_s + time_offset_s,
                position_ned=kf.position_ned,
                color=kf.color,
            )
            for kf in track.keyframes
        ]

        # Anchor drone onto its physical ground pad at t = 0.0 if show starts later
        if waypoints[0].time_s > 0.0:
            ground_anchor = Keyframe(
                time_s=0.0,
                position_ned=pad.position_ned,
                color=RGBColor(r=0, g=0, b=0),  # LEDs dark on ground before launch
            )
            waypoints.insert(0, ground_anchor)

        velocities = _compute_waypoint_velocities(
            waypoints=waypoints,
            stop_at_keyframes=self._config.stop_at_keyframes,
            hover_epsilon_m=self._config.hover_epsilon_m,
        )

        segments: list[QuinticSegment] = []
        for idx in range(len(waypoints) - 1):
            kf0, kf1 = waypoints[idx], waypoints[idx + 1]
            v0, v1 = velocities[idx], velocities[idx + 1]
            duration = kf1.time_s - kf0.time_s

            coeffs_n = solve_quintic_1d(
                kf0.position_ned.n, v0[0], 0.0, kf1.position_ned.n, v1[0], 0.0, duration
            )
            coeffs_e = solve_quintic_1d(
                kf0.position_ned.e, v0[1], 0.0, kf1.position_ned.e, v1[1], 0.0, duration
            )
            coeffs_d = solve_quintic_1d(
                kf0.position_ned.d, v0[2], 0.0, kf1.position_ned.d, v1[2], 0.0, duration
            )

            segments.append(
                QuinticSegment(
                    t_start_s=kf0.time_s,
                    duration_s=duration,
                    coeffs_n=coeffs_n,
                    coeffs_e=coeffs_e,
                    coeffs_d=coeffs_d,
                    start_color=kf0.color,
                    end_color=kf1.color,
                )
            )

        return DroneTrajectory(
            mav_sys_id=pad.mav_sys_id,
            pad_id=pad.pad_id,
            slot_id=track.slot_id,
            segments=tuple(segments),
        )