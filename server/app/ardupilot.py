from __future__ import annotations

import asyncio
import math
import time
from dataclasses import dataclass, field

from pymavlink.dialects.v20 import ardupilotmega as mavlink2

from app.domain.models import GeoOrigin, Vec3NED

COPTER_MODES = {"GUIDED": 4, "RTL": 6, "LAND": 9, "BRAKE": 17}
MODE_NAMES = {v: k for k, v in COPTER_MODES.items()}

# Position + Velocity + Acceleration feedforward enabled; ignore Yaw & Yaw-rate
FEEDFORWARD_MASK = 0x0C00
# EKF healthy bits: attitude | vel_h | vel_v | pos_h_abs | pos_v_abs
EKF_HEALTHY_MASK = 0x37



@dataclass
class DroneState:
    """Latest live state reported by one ArduCopter drone."""

    mav_sys_id: int
    position_ned: Vec3NED = field(default_factory=lambda: Vec3NED(n=0.0, e=0.0, d=0.0))
    local_position_ned: Vec3NED = field(default_factory=lambda: Vec3NED(n=0.0, e=0.0, d=0.0))
    velocity_ned: Vec3NED = field(default_factory=lambda: Vec3NED(n=0.0, e=0.0, d=0.0))
    lat_deg: float | None = None
    lon_deg: float | None = None
    alt_amsl_m: float | None = None
    relative_alt_m: float = 0.0
    battery_pct: float = 0.0
    voltage_v: float = 0.0
    gps_fix_type: int = 0
    satellites: int = 0
    ekf_ok: bool = False
    armed: bool = False
    flight_mode: str = "UNKNOWN"
    last_heartbeat_ms: int = 0

    def is_stale(self, now_ms: int, timeout_ms: int = 2000) -> bool:
        return (now_ms - self.last_heartbeat_ms) > timeout_ms


def _gps_to_show_ned(
    lat_deg: float,
    lon_deg: float,
    relative_alt_m: float,
    origin: GeoOrigin,
) -> Vec3NED:
    """Convert WGS84 lat/lon + AGL altitude to local NED meters relative to GeoOrigin."""
    earth_r_m = 6_378_137.0
    d_lat = math.radians(lat_deg - origin.latitude_deg)
    d_lon = math.radians(lon_deg - origin.longitude_deg)
    cos_lat = math.cos(math.radians(origin.latitude_deg))
    dn = d_lat * earth_r_m
    de = d_lon * earth_r_m * cos_lat
    if origin.heading_deg != 0.0:
        hdg = math.radians(origin.heading_deg)
        c, s = math.cos(hdg), math.sin(hdg)
        dn, de = dn * c + de * s, -dn * s + de * c
    return Vec3NED(n=dn, e=de, d=-relative_alt_m)
    
class _MavUDPProtocol(asyncio.DatagramProtocol):
    def __init__(self, link: ArduPilotLink) -> None:
        self._link = link

    def datagram_received(self, data: bytes, addr: tuple[str, int]) -> None:
        self._link._handle_datagram(data, addr)


class ArduPilotLink:
    """Direct, single-socket async MAVLink link for an ArduCopter swarm."""

    def __init__(self, host: str = "0.0.0.0", port: int = 14550) -> None:
        self._host = host
        self._port = port
        self._mav = mavlink2.MAVLink(None, srcSystem=255, srcComponent=190)
        self._transport: asyncio.DatagramTransport | None = None
        self._peers: dict[int, tuple[str, int]] = {}
        self._drones: dict[int, DroneState] = {}
        self._show_origin: GeoOrigin | None = None
        self._ekf_offsets_ned: dict[int, Vec3NED] = {}

    async def start(self) -> None:
        loop = asyncio.get_running_loop()
        transport, _ = await loop.create_datagram_endpoint(
            lambda: _MavUDPProtocol(self),
            local_addr=(self._host, self._port),
        )
        self._transport = transport  # type: ignore[assignment]

    async def stop(self) -> None:
        if self._transport:
            self._transport.close()
            self._transport = None

    def get_drones(self) -> dict[int, DroneState]:
        """Return a shallow copy of the current live drone table."""
        return dict(self._drones)

    # ------------------------------------------------------------------
    # Receive callback & MAVLink message handling
    # ------------------------------------------------------------------

    def _handle_datagram(self, data: bytes, addr: tuple[str, int]) -> None:
        for msg in self._mav.parse_buffer(data) or ():
            sys_id = msg.get_srcSystem()
            if sys_id <= 0 or sys_id == 255:
                continue
            is_new = sys_id not in self._peers
            self._peers[sys_id] = addr
            self._update_state(sys_id, msg)
            if is_new:
                self._request_telemetry_streams(sys_id)

    def _request_telemetry_streams(self, sys_id: int) -> None:
        """Send a GCS heartbeat and request 10 Hz MAVLink telemetry streams from ArduPilot."""
        hb = self._mav.heartbeat_encode(
            mavlink2.MAV_TYPE_GCS,
            mavlink2.MAV_AUTOPILOT_INVALID,
            0,
            0,
            mavlink2.MAV_STATE_ACTIVE,
        )
        self._send(sys_id, hb)
        req = self._mav.request_data_stream_encode(
            sys_id,
            1,
            mavlink2.MAV_DATA_STREAM_ALL,
            10,
            1,
        )
        self._send(sys_id, req)

    def _update_state(self, sys_id: int, msg: object) -> None:
        drone = self._drones.setdefault(sys_id, DroneState(mav_sys_id=sys_id))
        msg_type = msg.get_type()  # type: ignore[attr-defined]

        if msg_type == "HEARTBEAT":
            drone.last_heartbeat_ms = int(time.time() * 1000)
            drone.armed = bool(msg.base_mode & mavlink2.MAV_MODE_FLAG_SAFETY_ARMED)  # type: ignore[attr-defined]
            drone.flight_mode = MODE_NAMES.get(msg.custom_mode, str(msg.custom_mode))  # type: ignore[attr-defined]

        elif msg_type == "LOCAL_POSITION_NED":
            local_pos = Vec3NED(n=msg.x, e=msg.y, d=msg.z)  # type: ignore[attr-defined]
            drone.local_position_ned = local_pos
            drone.velocity_ned = Vec3NED(n=msg.vx, e=msg.vy, d=msg.vz)  # type: ignore[attr-defined]
            self._refresh_show_position(drone)

        elif msg_type == "GLOBAL_POSITION_INT":
            drone.lat_deg = float(msg.lat) * 1e-7  # type: ignore[attr-defined]
            drone.lon_deg = float(msg.lon) * 1e-7  # type: ignore[attr-defined]
            drone.alt_amsl_m = float(msg.alt) * 1e-3  # type: ignore[attr-defined]
            drone.relative_alt_m = float(msg.relative_alt) * 1e-3  # type: ignore[attr-defined]
            self._refresh_show_position(drone)

        elif msg_type == "SYS_STATUS":
            drone.voltage_v = msg.voltage_battery / 1000.0  # type: ignore[attr-defined]
            if msg.battery_remaining >= 0:  # type: ignore[attr-defined]
                drone.battery_pct = float(msg.battery_remaining)  # type: ignore[attr-defined]

        elif msg_type == "GPS_RAW_INT":
            drone.gps_fix_type = int(msg.fix_type)  # type: ignore[attr-defined]
            drone.satellites = int(msg.satellites_visible)  # type: ignore[attr-defined]

        elif msg_type == "EKF_STATUS_REPORT":
            drone.ekf_ok = (int(msg.flags) & EKF_HEALTHY_MASK) == EKF_HEALTHY_MASK  # type: ignore[attr-defined]

    # ------------------------------------------------------------------
    # Outgoing ArduCopter commands
    # ------------------------------------------------------------------

    def _send(self, sys_id: int, msg: object) -> None:
        if not self._transport or sys_id not in self._peers:
            return
        packet = msg.pack(self._mav)  # type: ignore[attr-defined]
        self._transport.sendto(packet, self._peers[sys_id])

    def _target_ids(self, sys_ids: list[int] | None) -> list[int]:
        return list(self._peers.keys()) if sys_ids is None else sys_ids

    def _refresh_show_position(self, drone: DroneState) -> None:
        """Keep drone.position_ned in the active show's shared NED frame when GeoOrigin is known."""
        if (
            self._show_origin is not None
            and drone.lat_deg is not None
            and drone.lon_deg is not None
        ):
            gps_show_ned = _gps_to_show_ned(
                drone.lat_deg,
                drone.lon_deg,
                drone.relative_alt_m,
                self._show_origin,
            )
            # Offset between show NED frame and this drone's own EKF LOCAL_NED origin:
            # show_pos = local_pos + offset  =>  offset = gps_show_ned - local_pos
            offset = Vec3NED(
                n=gps_show_ned.n - drone.local_position_ned.n,
                e=gps_show_ned.e - drone.local_position_ned.e,
                d=0.0,
            )
            self._ekf_offsets_ned[drone.mav_sys_id] = offset
            drone.position_ned = Vec3NED(
                n=drone.local_position_ned.n + offset.n,
                e=drone.local_position_ned.e + offset.e,
                d=drone.local_position_ned.d,
            )
        else:
            drone.position_ned = drone.local_position_ned

    def set_ekf_origin(self, origin: GeoOrigin, sys_ids: list[int] | None = None) -> None:
        """Sync show origin frame for telemetry/setpoints and send SET_GPS_GLOBAL_ORIGIN."""
        self._show_origin = origin
        for drone in self._drones.values():
            self._refresh_show_position(drone)

        lat = int(origin.latitude_deg * 1e7)
        lon = int(origin.longitude_deg * 1e7)
        alt_mm = int(origin.altitude_amsl_m * 1000)
        for sid in self._target_ids(sys_ids):
            msg = self._mav.set_gps_global_origin_encode(sid, lat, lon, alt_mm)
            self._send(sid, msg)

    def set_mode(self, mode_name: str, sys_ids: list[int] | None = None) -> None:
        mode_id = COPTER_MODES[mode_name]
        for sid in self._target_ids(sys_ids):
            msg = self._mav.command_long_encode(
                sid, 1, mavlink2.MAV_CMD_DO_SET_MODE, 0,
                mavlink2.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, mode_id, 0, 0, 0, 0, 0,
            )
            self._send(sid, msg)

    def arm(self, sys_ids: list[int] | None = None) -> None:
        """Arm vehicles (after GUIDED mode is active and GCS pre-flight passed)."""
        for sid in self._target_ids(sys_ids):
            msg = self._mav.command_long_encode(
                sid, 1, mavlink2.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                1.0, 21196.0, 0, 0, 0, 0, 0,
            )
            self._send(sid, msg)

    def takeoff(self, alt_m: float = 2.0, sys_ids: list[int] | None = None) -> None:
        """Command ArduCopter GUIDED takeoff so subsequent LOCAL_NED setpoints take effect."""
        for sid in self._target_ids(sys_ids):
            msg = self._mav.command_long_encode(
                sid, 1, mavlink2.MAV_CMD_NAV_TAKEOFF, 0,
                0, 0, 0, 0, 0, 0, float(alt_m),
            )
            self._send(sid, msg)

    def send_setpoint(
        self, sys_id: int, pos: Vec3NED, vel: Vec3NED, acc: Vec3NED
    ) -> None:
        """Stream Pos + Vel + Accel feedforward setpoint, translated into the drone's local EKF frame."""
        offset = self._ekf_offsets_ned.get(sys_id)
        local_n = pos.n - offset.n if offset else pos.n
        local_e = pos.e - offset.e if offset else pos.e
        local_d = pos.d - offset.d if offset else pos.d
        msg = self._mav.set_position_target_local_ned_encode(
            0, sys_id, 1, mavlink2.MAV_FRAME_LOCAL_NED, FEEDFORWARD_MASK,
            local_n, local_e, local_d, vel.n, vel.e, vel.d, acc.n, acc.e, acc.d, 0.0, 0.0,
        )
        self._send(sys_id, msg)

    async def emergency_stop(
        self, action: str, sys_ids: list[int] | None = None
    ) -> None:
        """3x-redundant UDP fast lane (10 ms spacing) for BRAKE, LAND, RTL, or KILL."""
        targets = self._target_ids(sys_ids)
        for _ in range(3):
            if action == "KILL":
                for sid in targets:
                    msg = self._mav.command_long_encode(
                        sid, 1, mavlink2.MAV_CMD_DO_FLIGHTTERMINATION, 0,
                        1.0, 0, 0, 0, 0, 0, 0,
                    )
                    self._send(sid, msg)
            else:
                self.set_mode(action, targets)
            await asyncio.sleep(0.01)