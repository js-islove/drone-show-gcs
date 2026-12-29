from __future__ import annotations

import asyncio
import math
import time
from typing import Any

from app.ardupilot import ArduPilotLink
from app.domain.commands import (
    CommandAck,
    DronePreflight,
    FleetAction,
    FleetCommand,
    PreflightReport,
    SingleDroneAction,
    SingleDroneCommand,
)
from app.domain.models import DroneTrajectory, SealedShow, Vec3NED
from app.engine.compiler import evaluate_quintic_1d
from app.engine.validator import verify_seal

_ZERO_VEC = Vec3NED(n=0.0, e=0.0, d=0.0)


def _eval_at(traj: DroneTrajectory, t: float) -> tuple[Vec3NED, Vec3NED, Vec3NED]:
    """Evaluate exact (pos, vel, acc) at show time t using compiler's quintic math."""
    for seg in traj.segments:
        if t <= seg.t_start_s + seg.duration_s:
            tau = max(0.0, t - seg.t_start_s)
            pn, vn, an = evaluate_quintic_1d(seg.coeffs_n, tau)
            pe, ve, ae = evaluate_quintic_1d(seg.coeffs_e, tau)
            pd, vd, ad = evaluate_quintic_1d(seg.coeffs_d, tau)
            return (
                Vec3NED(n=pn, e=pe, d=pd),
                Vec3NED(n=vn, e=ve, d=vd),
                Vec3NED(n=an, e=ae, d=ad),
            )
    # Past end of trajectory: hold final position with zero vel/acc
    last = traj.segments[-1]
    pn, _, _ = evaluate_quintic_1d(last.coeffs_n, last.duration_s)
    pe, _, _ = evaluate_quintic_1d(last.coeffs_e, last.duration_s)
    pd, _, _ = evaluate_quintic_1d(last.coeffs_d, last.duration_s)
    return Vec3NED(n=pn, e=pe, d=pd), _ZERO_VEC, _ZERO_VEC


class ShowOrchestrator:
    """Manages sealed shows, pre-flight checks, 20 Hz playback, and overrides."""

    def __init__(self, link: ArduPilotLink) -> None:
        self._link = link
        self._shows: dict[str, SealedShow] = {}
        self._active_show: SealedShow | None = None
        self._isolated: set[int] = set()
        self._state: str = "IDLE"
        self._show_start_s: float = 0.0
        self._fly_task: asyncio.Task[None] | None = None

    def register_show(self, sealed_show: SealedShow) -> None:
        """Store a SealedShow only if its SHA-256 seal is valid."""
        if not verify_seal(sealed_show):
            raise ValueError("Invalid SHA-256 seal; refusing to register show")
        self._shows[sealed_show.compiled_show.show_id] = sealed_show
        self._link.set_ekf_origin(sealed_show.compiled_show.origin, [])

    def get_show(self, show_id: str) -> SealedShow | None:
        return self._shows.get(show_id)

    def list_show_ids(self) -> list[str]:
        return list(self._shows.keys())

    # ------------------------------------------------------------------
    # Pre-Flight Gate
    # ------------------------------------------------------------------

    def run_preflight(self, show_id: str, pad_tolerance_m: float = 1.5) -> PreflightReport:
        sealed = self._shows.get(show_id)
        if not sealed:
            raise KeyError(f"Show '{show_id}' not found")

        live = self._link.get_drones()
        now_ms = int(time.time() * 1000)
        limits = sealed.compiled_show.safety_limits
        seal_ok = verify_seal(sealed)
        results: list[DronePreflight] = []

        for traj in sealed.compiled_show.trajectories:
            sid = traj.mav_sys_id
            drone = live.get(sid)
            if drone is None or drone.is_stale(now_ms):
                results.append(
                    DronePreflight(
                        mav_sys_id=sid, ekf_ok=False, gps_ok=False,
                        battery_ok=False, pad_ok=False, sha256_ok=seal_ok,
                    )
                )
                continue

            # Expected starting pad position is the trajectory at t = 0
            seg0 = traj.segments[0]
            pad_dist = math.dist(
                (drone.position_ned.n, drone.position_ned.e, drone.position_ned.d),
                (seg0.coeffs_n[0], seg0.coeffs_e[0], seg0.coeffs_d[0]),
            )
            results.append(
                DronePreflight(
                    mav_sys_id=sid,
                    ekf_ok=drone.ekf_ok,
                    gps_ok=drone.gps_fix_type >= 3,
                    battery_ok=drone.battery_pct >= limits.min_battery_reserve_pct,
                    pad_ok=pad_dist <= pad_tolerance_m,
                    sha256_ok=seal_ok,
                )
            )

        return PreflightReport(
            show_id=show_id,
            sha256_digest=sealed.sha256_digest,
            drones=tuple(results),
        )

    # ------------------------------------------------------------------
    # Fleet Commands & Synced Show Playback
    # ------------------------------------------------------------------

    async def handle_fleet_command(self, cmd: FleetCommand) -> CommandAck:
        if cmd.action == FleetAction.LAUNCH_SYNC:
            return await self._launch_show(cmd.command_id, cmd.show_id or "")

        await self._stop_flight_loop()
        active_ids = self._non_isolated_ids()

        if cmd.action == FleetAction.HOLD_ALL:
            self._state = "HOLDING"
            await self._link.emergency_stop("BRAKE", active_ids)
        elif cmd.action == FleetAction.MANAGED_RETURN:
            self._state = "RETURNING"
            await self._link.emergency_stop("RTL", active_ids)
        elif cmd.action == FleetAction.EMERGENCY_LAND:
            self._state = "LANDING"
            await self._link.emergency_stop("LAND", active_ids)
        elif cmd.action == FleetAction.EMERGENCY_KILL:
            # Global KILL overrides isolation and cuts every connected drone
            self._state = "KILLED"
            await self._link.emergency_stop("KILL", None)

        return CommandAck(command_id=cmd.command_id, ok=True, detail=self._state)

    async def handle_single_command(self, cmd: SingleDroneCommand) -> CommandAck:
        sid = cmd.mav_sys_id
        self._isolated.add(sid)

        if cmd.action == SingleDroneAction.ISOLATE_HOLD:
            await self._link.emergency_stop("BRAKE", [sid])
        elif cmd.action == SingleDroneAction.REPOSITION and cmd.target_ned:
            self._link.set_mode("GUIDED", [sid])
            self._link.send_setpoint(sid, cmd.target_ned, _ZERO_VEC, _ZERO_VEC)
        elif cmd.action == SingleDroneAction.LAND:
            await self._link.emergency_stop("LAND", [sid])
        elif cmd.action == SingleDroneAction.RTL:
            await self._link.emergency_stop("RTL", [sid])
        elif cmd.action == SingleDroneAction.KILL:
            await self._link.emergency_stop("KILL", [sid])

        return CommandAck(
            command_id=cmd.command_id, ok=True, detail=f"Drone {sid}: {cmd.action.value}"
        )

    async def _launch_show(self, command_id: str, show_id: str) -> CommandAck:
        if show_id not in self._shows:
            return CommandAck(command_id=command_id, ok=False, detail="Show not found")

        report = self.run_preflight(show_id)
        if not report.all_passed:
            return CommandAck(
                command_id=command_id, ok=False, detail="Pre-flight gate failed"
            )

        await self._stop_flight_loop()
        sealed = self._shows[show_id]
        sys_ids = [t.mav_sys_id for t in sealed.compiled_show.trajectories]

        self._active_show = sealed
        self._isolated.clear()
        self._link.set_ekf_origin(sealed.compiled_show.origin, sys_ids)
        self._link.set_mode("GUIDED", sys_ids)
        await asyncio.sleep(0.5)
        self._link.arm(sys_ids)
        await asyncio.sleep(1.0)
        self._link.takeoff(3.0, sys_ids)

        self._state = "FLYING"
        self._show_start_s = time.monotonic() + 3.0  # 3 s takeoff climb lead time
        self._fly_task = asyncio.create_task(self._fly_loop(sealed))
        return CommandAck(command_id=command_id, ok=True, detail="Launch started")

    async def _fly_loop(self, sealed: SealedShow) -> None:
        trajectories = sealed.compiled_show.trajectories
        total_dur = max(t.total_duration_s for t in trajectories)
        dt = 0.05  # 20 Hz feedforward setpoint rate

        while True:
            t_show = time.monotonic() - self._show_start_s
            if t_show >= 0.0:
                for traj in trajectories:
                    if traj.mav_sys_id in self._isolated:
                        continue
                    pos, vel, acc = _eval_at(traj, t_show)
                    self._link.send_setpoint(traj.mav_sys_id, pos, vel, acc)

            if t_show >= total_dur:
                self._state = "COMPLETED"
                await self._link.emergency_stop("LAND", self._non_isolated_ids())
                return

            await asyncio.sleep(dt)

    async def _stop_flight_loop(self) -> None:
        if self._fly_task and not self._fly_task.done():
            self._fly_task.cancel()
            try:
                await self._fly_task
            except asyncio.CancelledError:
                pass
        self._fly_task = None

    def _non_isolated_ids(self) -> list[int]:
        return [sid for sid in self._link.get_drones() if sid not in self._isolated]

    # ------------------------------------------------------------------
    # Live Snapshot for 10 Hz WebSocket Push
    # ------------------------------------------------------------------

    def get_snapshot(self) -> dict[str, Any]:
        now_ms = int(time.time() * 1000)
        elapsed_s = (
            max(0.0, time.monotonic() - self._show_start_s)
            if self._state == "FLYING"
            else 0.0
        )
        drones = [
            {
                "mav_sys_id": d.mav_sys_id,
                "position_ned": d.position_ned.model_dump(),
                "velocity_ned": d.velocity_ned.model_dump(),
                "battery_pct": d.battery_pct,
                "gps_fix_type": d.gps_fix_type,
                "satellites": d.satellites,
                "ekf_ok": d.ekf_ok,
                "armed": d.armed,
                "flight_mode": d.flight_mode,
                "isolated": d.mav_sys_id in self._isolated,
                "is_stale": d.is_stale(now_ms),
            }
            for d in self._link.get_drones().values()
        ]
        return {
            "timestamp_ms": now_ms,
            "state": self._state,
            "show_id": self._active_show.compiled_show.show_id if self._active_show else None,
            "elapsed_s": round(elapsed_s, 2),
            "drones": drones,
        }