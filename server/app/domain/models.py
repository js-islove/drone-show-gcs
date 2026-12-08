from __future__ import annotations

import re
from enum import Enum
from typing import Literal

from pydantic import BaseModel, ConfigDict, Field, field_validator, model_validator

SHA256_RE = re.compile(r"^[a-f0-9]{64}$")


class StrictDomainModel(BaseModel):
    """Base contract for all flight-critical data structures."""

    model_config = ConfigDict(
        frozen=True,          # Immutable: prevents mid-flight/async state mutation
        extra="forbid",       # Rejects unknown fields (catches config typos immediately)
        allow_inf_nan=False,  # Blocks NaN/Inf from ever entering trajectory math
    )


# ---------------------------------------------------------------------------
# 1. Coordinate Frames (WGS84 Global vs. Local NED)
# ---------------------------------------------------------------------------

class GeoOrigin(StrictDomainModel):
    """Real-world anchor point and rotation for the local show frame."""

    latitude_deg: float = Field(..., ge=-90.0, le=90.0)
    longitude_deg: float = Field(..., ge=-180.0, le=180.0)
    altitude_amsl_m: float = Field(..., ge=-500.0, le=10000.0)
    heading_deg: float = Field(0.0, ge=0.0, lt=360.0)


class Vec3NED(StrictDomainModel):
    """3D vector in Local North-East-Down frame (meters). Note: negative d = higher altitude."""

    n: float
    e: float
    d: float


class RGBColor(StrictDomainModel):
    r: int = Field(..., ge=0, le=255)
    g: int = Field(..., ge=0, le=255)
    b: int = Field(..., ge=0, le=255)


# ---------------------------------------------------------------------------
# 2. Safety Envelope & 3D Geofence
# ---------------------------------------------------------------------------

class GeofenceBox(StrictDomainModel):
    """Axis-aligned 3D flyable boundary in local NED meters."""

    min_n_m: float
    max_n_m: float
    min_e_m: float
    max_e_m: float
    # Altitude expressed positively (AGL) for human clarity; converted to -d in math
    min_altitude_agl_m: float = Field(0.0, ge=0.0)
    max_altitude_agl_m: float = Field(120.0, gt=0.0, le=400.0)

    @model_validator(mode="after")
    def _validate_bounds(self) -> GeofenceBox:
        if self.min_n_m >= self.max_n_m:
            raise ValueError("min_n_m must be strictly less than max_n_m")
        if self.min_e_m >= self.max_e_m:
            raise ValueError("min_e_m must be strictly less than max_e_m")
        if self.min_altitude_agl_m >= self.max_altitude_agl_m:
            raise ValueError("min_altitude_agl_m must be less than max_altitude_agl_m")
        return self


class SafetyLimits(StrictDomainModel):
    """Deterministic physical guardrails enforced prior to SHA-256 sealing."""

    # Cylindrical downwash exclusion zone
    min_horizontal_sep_m: float = Field(2.0, gt=0.5)
    min_vertical_sep_m: float = Field(3.5, gt=1.0)

    # Kinematic limits
    max_horizontal_speed_mps: float = Field(5.0, gt=0.1, le=25.0)
    max_ascent_speed_mps: float = Field(3.0, gt=0.1, le=15.0)
    max_descent_speed_mps: float = Field(2.0, gt=0.1, le=10.0)
    max_acceleration_mps2: float = Field(4.0, gt=0.1, le=20.0)

    # Validation sampling & energy reserve
    validation_dt_s: float = Field(0.05, gt=0.005, le=0.2)  # 20 Hz default
    max_flight_duration_s: float = Field(900.0, gt=10.0)
    min_battery_reserve_pct: float = Field(25.0, ge=15.0, le=80.0)

    geofence: GeofenceBox


# ---------------------------------------------------------------------------
# 3. Authoring Input (From Web Studio or Importer)
# ---------------------------------------------------------------------------

class Keyframe(StrictDomainModel):
    """Target waypoint and LED color at a specific show timestamp."""

    time_s: float = Field(..., ge=0.0)
    position_ned: Vec3NED
    color: RGBColor = Field(default_factory=lambda: RGBColor(r=255, g=255, b=255))


class DroneTrackInput(StrictDomainModel):
    """Unassigned logical show track authored for a single sky slot."""

    slot_id: int = Field(..., ge=1)
    keyframes: tuple[Keyframe, ...] = Field(..., min_length=2)

    @field_validator("keyframes")
    @classmethod
    def _strictly_increasing_time(cls, kfs: tuple[Keyframe, ...]) -> tuple[Keyframe, ...]:
        for prev, curr in zip(kfs, kfs[1:]):
            if curr.time_s <= prev.time_s:
                raise ValueError(
                    f"Keyframe timestamps must strictly increase ({prev.time_s} -> {curr.time_s})"
                )
        return kfs

  
class TakeoffPad(StrictDomainModel):
    """Physical ground position of a drone prior to launch."""

    pad_id: int = Field(..., ge=1)
    mav_sys_id: int = Field(..., ge=1, le=254)
    position_ned: Vec3NED


class ShowSpec(StrictDomainModel):
    """Complete uncompiled show definition ready for the Trajectory Compiler."""

    show_id: str = Field(..., min_length=1, max_length=64)
    origin: GeoOrigin
    safety_limits: SafetyLimits
    pads: tuple[TakeoffPad, ...] = Field(..., min_length=1)
    tracks: tuple[DroneTrackInput, ...] = Field(..., min_length=1)

    @model_validator(mode="after")
    def _validate_fleet_consistency(self) -> ShowSpec:
        if len(self.pads) < len(self.tracks):
            raise ValueError(
                f"Not enough takeoff pads ({len(self.pads)}) for show tracks ({len(self.tracks)})"
            )
        if len({p.mav_sys_id for p in self.pads}) != len(self.pads):
            raise ValueError("Duplicate mav_sys_id detected in takeoff pads")
        if len({t.slot_id for t in self.tracks}) != len(self.tracks):
            raise ValueError("Duplicate slot_id detected in show tracks")
        return self


# ---------------------------------------------------------------------------
# 4. Compiled Quintic Polynomial Trajectories
# ---------------------------------------------------------------------------

QuinticCoeffs = tuple[float, float, float, float, float, float]


class QuinticSegment(StrictDomainModel):
    """
    Single 5th-degree polynomial segment: p(tau) = c0 + c1*tau + ... + c5*tau^5
    where tau = t - t_start in [0, duration_s].
    Provides exact C2-continuous Position, Velocity, and Acceleration feedforward.
    """

    t_start_s: float = Field(..., ge=0.0)
    duration_s: float = Field(..., gt=0.0)
    coeffs_n: QuinticCoeffs
    coeffs_e: QuinticCoeffs
    coeffs_d: QuinticCoeffs
    start_color: RGBColor
    end_color: RGBColor


class DroneTrajectory(StrictDomainModel):
    """Compiled trajectory bound to a specific physical drone (mav_sys_id) and pad."""

    mav_sys_id: int = Field(..., ge=1, le=254)
    pad_id: int = Field(..., ge=1)
    slot_id: int = Field(..., ge=1)
    segments: tuple[QuinticSegment, ...] = Field(..., min_length=1)

    @property
    def total_duration_s(self) -> float:
        last = self.segments[-1]
        return last.t_start_s + last.duration_s


class CompiledShow(StrictDomainModel):
    """Compiled but NOT yet safety-verified show. Never allowed to upload directly."""

    show_id: str
    origin: GeoOrigin
    safety_limits: SafetyLimits
    trajectories: tuple[DroneTrajectory, ...] = Field(..., min_length=1)


# ---------------------------------------------------------------------------
# 5. Safety Validation Report & Unforgeable Sealed Show
# ---------------------------------------------------------------------------

class ViolationType(str, Enum):
    CYLINDRICAL_COLLISION = "cylindrical_collision"
    SPEED_EXCEEDED = "speed_exceeded"
    ASCENT_EXCEEDED = "ascent_exceeded"
    DESCENT_EXCEEDED = "descent_exceeded"
    ACCEL_EXCEEDED = "accel_exceeded"
    GEOFENCE_BREACH = "geofence_breach"
    DURATION_EXCEEDED = "duration_exceeded"


class SafetyViolation(StrictDomainModel):
    """Pinpoints the exact time, drone(s), and physical metric that failed."""

    violation_type: ViolationType
    time_s: float = Field(..., ge=0.0)
    drone_a_sys_id: int
    drone_b_sys_id: int | None = None  # Populated for pairwise collisions
    measured_value: float
    limit_value: float
    detail: str


class ValidationReport(StrictDomainModel):
    passed: bool
    checked_frames: int = Field(..., ge=1)
    compute_time_ms: float = Field(..., ge=0.0)
    violations: tuple[SafetyViolation, ...] = ()

    @model_validator(mode="after")
    def _enforce_pass_integrity(self) -> ValidationReport:
        if self.passed and len(self.violations) > 0:
            raise ValueError("ValidationReport cannot be marked passed with active violations")
        if not self.passed and len(self.violations) == 0:
            raise ValueError("Failed ValidationReport must include at least one violation")
        return self


class SealedShow(StrictDomainModel):
    """
    Type-state barrier: only a show that passed deterministic validation
    and carries a canonical SHA-256 digest can be instantiated as SealedShow.
    """

    compiled_show: CompiledShow
    validation_report: ValidationReport
    sha256_digest: str
    seal_version: Literal["v1"] = "v1"

    @model_validator(mode="after")
    def _enforce_seal_integrity(self) -> SealedShow:
        if not self.validation_report.passed:
            raise ValueError("Cannot seal a show that failed safety validation")
        if not SHA256_RE.match(self.sha256_digest):
            raise ValueError("sha256_digest must be a lowercase 64-char hex string")
        return self