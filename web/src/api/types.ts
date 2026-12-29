// 1-to-1 TypeScript mirror of:
// - server/app/domain/models.py
// - server/app/domain/commands.py
// - server/app/orhestrator.py (FleetSnapshot)
// - server/app/main.py (HealthResponse & WS messages)

// ---------------------------------------------------------------------------
// 1. Coordinate Frames & Primitives
// ---------------------------------------------------------------------------

export interface GeoOrigin {
  latitude_deg: number;
  longitude_deg: number;
  altitude_amsl_m: number;
  heading_deg?: number;
}

export interface Vec3NED {
  n: number;
  e: number;
  d: number;
}

export interface RGBColor {
  r: number;
  g: number;
  b: number;
}

// ---------------------------------------------------------------------------
// 2. Safety Envelope & 3D Geofence
// ---------------------------------------------------------------------------

export interface GeofenceBox {
  min_n_m: number;
  max_n_m: number;
  min_e_m: number;
  max_e_m: number;
  min_altitude_agl_m?: number;
  max_altitude_agl_m?: number;
}

export interface SafetyLimits {
  min_horizontal_sep_m?: number;
  min_vertical_sep_m?: number;
  max_horizontal_speed_mps?: number;
  max_ascent_speed_mps?: number;
  max_descent_speed_mps?: number;
  max_acceleration_mps2?: number;
  validation_dt_s?: number;
  max_flight_duration_s?: number;
  min_battery_reserve_pct?: number;
  geofence: GeofenceBox;
}

// ---------------------------------------------------------------------------
// 3. Authoring Input (ShowSpec)
// ---------------------------------------------------------------------------

export interface Keyframe {
  time_s: number;
  position_ned: Vec3NED;
  color?: RGBColor;
}

export interface DroneTrackInput {
  slot_id: number;
  keyframes: Keyframe[];
}

export interface TakeoffPad {
  pad_id: number;
  mav_sys_id: number;
  position_ned: Vec3NED;
}

export interface ShowSpec {
  show_id: string;
  origin: GeoOrigin;
  safety_limits: SafetyLimits;
  pads: TakeoffPad[];
  tracks: DroneTrackInput[];
}

// ---------------------------------------------------------------------------
// 4. Compiled Trajectories & Sealed Show
// ---------------------------------------------------------------------------

export type QuinticCoeffs = [number, number, number, number, number, number];

export interface QuinticSegment {
  t_start_s: number;
  duration_s: number;
  coeffs_n: QuinticCoeffs;
  coeffs_e: QuinticCoeffs;
  coeffs_d: QuinticCoeffs;
  start_color: RGBColor;
  end_color: RGBColor;
}

export interface DroneTrajectory {
  mav_sys_id: number;
  pad_id: number;
  slot_id: number;
  segments: QuinticSegment[];
}

export interface CompiledShow {
  show_id: string;
  origin: Required<GeoOrigin>;
  safety_limits: Required<Omit<SafetyLimits, "geofence">> & {
    geofence: Required<GeofenceBox>;
  };
  trajectories: DroneTrajectory[];
}

export type ViolationType =
  | "cylindrical_collision"
  | "speed_exceeded"
  | "ascent_exceeded"
  | "descent_exceeded"
  | "accel_exceeded"
  | "geofence_breach"
  | "duration_exceeded";

export interface SafetyViolation {
  violation_type: ViolationType;
  time_s: number;
  drone_a_sys_id: number;
  drone_b_sys_id: number | null;
  measured_value: number;
  limit_value: number;
  detail: string;
}

export interface ValidationReport {
  passed: boolean;
  checked_frames: number;
  compute_time_ms: number;
  violations: SafetyViolation[];
}

export interface SealedShow {
  compiled_show: CompiledShow;
  validation_report: ValidationReport;
  sha256_digest: string;
  seal_version: "v1";
}

// ---------------------------------------------------------------------------
// 5. Flight Commands & Pre-Flight Gate
// ---------------------------------------------------------------------------

export type FleetAction =
  | "launch_sync"
  | "hold_all"
  | "managed_return"
  | "emergency_land"
  | "emergency_kill";

export type SingleDroneAction =
  | "isolate_hold"
  | "reposition"
  | "land"
  | "rtl"
  | "kill";

export interface FleetCommand {
  command_id: string;
  action: FleetAction;
  show_id?: string | null;
  confirm_kill?: boolean;
}

export interface SingleDroneCommand {
  command_id: string;
  mav_sys_id: number;
  action: SingleDroneAction;
  target_ned?: Vec3NED | null;
  confirm_kill?: boolean;
}

export interface DronePreflight {
  mav_sys_id: number;
  ekf_ok: boolean;
  gps_ok: boolean;
  battery_ok: boolean;
  pad_ok: boolean;
  sha256_ok: boolean;
}

export interface PreflightReport {
  show_id: string;
  sha256_digest: string;
  drones: DronePreflight[];
}

export interface CommandAck {
  command_id: string;
  ok: boolean;
  detail: string;
}

// ---------------------------------------------------------------------------
// 6. Live Telemetry Snapshot, Health & WebSocket Frames
// ---------------------------------------------------------------------------

export type OrchestratorState =
  | "IDLE"
  | "FLYING"
  | "HOLDING"
  | "RETURNING"
  | "LANDING"
  | "COMPLETED"
  | "KILLED";

export interface LiveDrone {
  mav_sys_id: number;
  position_ned: Vec3NED;
  velocity_ned: Vec3NED;
  battery_pct: number;
  gps_fix_type: number;
  satellites: number;
  ekf_ok: boolean;
  armed: boolean;
  flight_mode: string;
  isolated: boolean;
  is_stale: boolean;
}

export interface FleetSnapshot {
  timestamp_ms: number;
  state: OrchestratorState | string;
  show_id: string | null;
  elapsed_s: number;
  drones: LiveDrone[];
}

export interface HealthResponse {
  status: string;
  connected_drones: number;
  registered_shows: string[];
}

export type WsServerMessage =
  | { type: "telemetry"; data: FleetSnapshot }
  | { type: "ack"; data: CommandAck };
