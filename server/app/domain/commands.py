from __future__ import annotations

from enum import Enum

from pydantic import Field, model_validator

from app.domain.models import StrictDomainModel, Vec3NED

class FleetAction(str, Enum):
    LAUNCH_SYNC = "launch_sync"
    HOLD_ALL = "hold_all"
    MANAGED_RETURN = "managed_return"
    EMERGENCY_LAND = "emergency_land"
    EMERGENCY_KILL = "emergency_kill"
    
class SingleDroneAction(str, Enum):
    ISOLATE_HOLD = "isolate_hold"
    REPOSITION = "reposition"
    LAND = "land"
    RTL = "rtl"
    KILL = "kill"
    
    
class FleetCommand(StrictDomainModel):
    command_id: str
    action: FleetAction
    show_id: str | None = None
    confirm_kill: bool = False

    @model_validator(mode="after")
    def _check_fields(self) -> FleetCommand:
        if self.action == FleetAction.LAUNCH_SYNC and not self.show_id:
            raise ValueError("show_id is required for launch_sync")
        if self.action == FleetAction.EMERGENCY_KILL and not self.confirm_kill:
            raise ValueError("confirm_kill=True is required for emergency_kill")
        return self


class SingleDroneCommand(StrictDomainModel):
    command_id: str
    mav_sys_id: int = Field(..., ge=1, le=254)
    action: SingleDroneAction
    target_ned: Vec3NED | None = None
    confirm_kill: bool = False

    @model_validator(mode="after")
    def _check_fields(self) -> SingleDroneCommand:
        if self.action == SingleDroneAction.REPOSITION and self.target_ned is None:
            raise ValueError("target_ned is required for reposition")
        if self.action == SingleDroneAction.KILL and not self.confirm_kill:
            raise ValueError("confirm_kill=True is required for kill")
        return self
    
    
class DronePreflight(StrictDomainModel):
    mav_sys_id: int = Field(..., ge=1, le=254)
    ekf_ok: bool
    gps_ok: bool
    battery_ok: bool
    pad_ok: bool
    sha256_ok: bool

    @property
    def passed(self) -> bool:
        return all([self.ekf_ok, self.gps_ok, self.battery_ok, self.pad_ok, self.sha256_ok])
    

class PreflightReport(StrictDomainModel):
    show_id: str
    sha256_digest: str
    drones: tuple[DronePreflight, ...]

    @property
    def all_passed(self) -> bool:
        return len(self.drones) > 0 and all(d.passed for d in self.drones)


class CommandAck(StrictDomainModel):
    command_id: str
    ok: bool
    detail: str
