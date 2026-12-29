# Swarm GCS Suite

An open-source, full-stack **Drone Show Ground Control Station (GCS)** for compiling, safety-validating, cryptographically sealing, and flying synchronized multi-drone formations over **MAVLink2 UDP** with **ArduPilot**.

---

## Architecture

```mermaid
flowchart LR
    UI["Web 3D Console<br/>React · TypeScript · Three.js · Zustand"]
    API["FastAPI Gateway<br/>main.py (:8000)"]
    POOL["ProcessPoolExecutor (x2)<br/>compiler.py · validator.py"]
    ORCH["ShowOrchestrator<br/>orhestrator.py (20 Hz Loop)"]
    LINK["ArduPilotLink<br/>ardupilot.py (UDP :14550)"]
    SWARM["ArduCopter Swarm<br/>SITL / Hardware (MAVLink2)"]

    UI <-->|"REST + 10 Hz WS /ws/live"| API
    API -->|"Validate & Seal"| POOL
    API <-->|"Pre-Flight & Commands"| ORCH
    ORCH <-->|"NED Setpoints & Telemetry"| LINK
    LINK <-->|"UDP MAVLink2"| SWARM
```

---

## Core Capabilities

- **Strict Domain Contracts (`server/app/domain/`):** Immutable, fail-fast Pydantic v2 models (`frozen=True`, `extra="forbid"`, `allow_inf_nan=False`) enforcing a type-state pipeline: `ShowSpec` → `CompiledShow` → `SealedShow`.
- **Quintic Trajectory Compiler (`server/app/engine/compiler.py`):**
  - Optimal pad-to-track assignment using the Hungarian algorithm (`scipy.optimize.linear_sum_assignment`) on squared Euclidean distance to prevent takeoff crisscrossing.
  - Closed-form 5th-degree (minimum-jerk) polynomial segments providing exact $C^2$-continuous position, velocity, and acceleration feedforward.
  - Automatic fleet-wide takeoff time shifting if any track starts mid-air at `t = 0`.
- **Deterministic 20 Hz Safety Validator & SHA-256 Sealer (`server/app/engine/validator.py`):**
  - Enforces flight duration, horizontal speed, ascent/descent rates, 3D acceleration, and 3D geofence bounds.
  - Pairwise **cylindrical downwash** separation (`2.0m` horizontal × `3.5m` vertical, plus anti-tunneling padding) using `scipy.spatial.cKDTree` with contiguous incident coalescing.
  - Validates a **50-drone, 5-minute show in under 5 seconds** and seals passing shows with a canonical SHA-256 digest.
- **Async MAVLink2 Link & Flight Orchestrator (`server/app/ardupilot.py`, `server/app/orhestrator.py`):**
  - Single async UDP socket (`0.0.0.0:14550`) with automatic per-drone EKF-origin ↔ shared Show NED frame translation.
  - Pre-flight readiness gate verifying heartbeat freshness, EKF health, 3D GPS lock, battery reserve, ground pad alignment, and SHA-256 seal integrity.
  - 20 Hz `SET_POSITION_TARGET_LOCAL_NED` playback, single-drone isolation overrides, and a 3×-redundant emergency stop lane (`BRAKE`, `RTL`, `LAND`, `KILL`).
- **3D Flight Operations Console (`web/`):**
  - Built with React, TypeScript, Zustand, and Three.js.
  - Supports built-in presets (`demo-v-formation`, `demo-heart-pulse`, `demo-downwash-conflict`) and custom `ShowSpec` JSON upload.
  - Interactive 3D NED arena with camera presets, toggleable trajectory paths (`PATHS: ON/OFF`), offline **SIM PREVIEW** timeline scrubber, pre-flight readiness matrix, guarded two-step kill switch, and live telemetry roster.

---

## Repository Structure

```text
swarm_gcs_suite/
├── requirements.txt
├── server/
│   └── app/
│       ├── main.py              # FastAPI REST + 10 Hz WebSocket gateway
│       ├── orhestrator.py       # Pre-flight gate, 20 Hz flight loop & overrides
│       ├── ardupilot.py         # Async UDP MAVLink2 link & NED offset math
│       ├── domain/
│       │   ├── models.py        # ShowSpec, CompiledShow, ValidationReport, SealedShow
│       │   └── commands.py      # FleetCommand, SingleDroneCommand, PreflightReport, CommandAck
│       ├── engine/
│       │   ├── compiler.py      # Quintic trajectory compiler & Hungarian pad matcher
│       │   └── validator.py     # 20 Hz safety validator & SHA-256 sealer
│       └── tests/
│           └── test_engine.py   # 18 unit & performance tests
└── web/
    └── src/
        ├── api/                 # Typed REST client, WS client, presets & domain types
        ├── math/                # NED -> Three.js conversion & quintic evaluator
        ├── store/               # Zustand GCS state store
        └── components/          # TopBar, Viewport3D, ShowPanel, PreflightPanel, FlightDeck, DroneRoster, EventLog
```

---

## Quick Start

### 1. Backend (Python 3.10+)
```powershell
python -m venv .venv
.\.venv\Scripts\Activate.ps1
pip install -r requirements.txt

cd server
uvicorn app.main:app --reload
```
The API server starts on `http://localhost:8000` and listens for MAVLink2 telemetry on `UDP 0.0.0.0:14550`.

### 2. Frontend (Node.js 18+)
```powershell
cd web
npm install
npm run dev
```
Open `http://localhost:5173`. Even without live drones connected, you can compile and seal any preset (`demo-v-formation` or `demo-heart-pulse`) and watch it fly in 3D using the **SIM PREVIEW** timeline scrubber.

### 3. Run the Engine Test Suite
```powershell
cd server
python -m pytest app/tests/test_engine.py -v
```

---

## Live Multi-Drone Testing with ArduPilot SITL (WSL2 → Windows)

1. Allow inbound UDP `14550` from WSL2 (run once in an **Administrator PowerShell**):
   ```powershell
   New-NetFirewallRule -DisplayName "Swarm GCS MAVLink UDP 14550" -Direction Inbound -Protocol UDP -LocalPort 14550 -Action Allow
   ```
2. Launch 5 ArduCopter SITL instances in WSL2 targeting your Windows host IP:
   ```bash
   WIN_IP=$(ip route show default | awk '{print $3; exit}')
   BIN=/path/to/ardupilot/build/sitl/bin/arducopter
   DEF=/path/to/ardupilot/Tools/autotest/default_params/copter.parm

   PADS=(
     "12.9250000,77.5937263,920.0,0"
     "12.9250000,77.5937631,920.0,0"
     "12.9250000,77.5938000,920.0,0"
     "12.9250000,77.5938369,920.0,0"
     "12.9250000,77.5938737,920.0,0"
   )

   rm -rf /tmp/swarm_sitl && mkdir -p /tmp/swarm_sitl
   for i in 0 1 2 3 4; do
     sid=$((i + 1))
     dir="/tmp/swarm_sitl/drone_$sid"
     mkdir -p "$dir"
     printf "MAV_SYSID %d\nSR0_EXT_STAT 10\nSR0_EXTRA1 10\nSR0_EXTRA2 10\nSR0_EXTRA3 10\nSR0_POSITION 10\nDISARM_DELAY 0\nSERIAL0_PROTOCOL 2\n" "$sid" > "$dir/drone.parm"
     (cd "$dir" && "$BIN" --model quad --speedup 1 --slave 0 --instance "$i" --sysid "$sid" \
       --home "${PADS[$i]}" --defaults "$DEF,$dir/drone.parm" \
       --serial0 "udpclient:${WIN_IP}:14550" > "$dir/sitl.log" 2>&1) &
   done
   ```
3. In the GCS UI: select **`demo-v-formation (5 units)`** → **Compile, Validate & Seal** → wait ~12s for EKF + 3D GPS lock → **Poll Fleet Gate** → **Launch Synced Show**.

---

## API Reference

| Method | Endpoint | Description |
| :--- | :--- | :--- |
| `GET` | `/health` | Server health, connected drone count, and registered show IDs |
| `POST` | `/api/shows/validate` | Dry-run compile & 20 Hz safety validation (`ValidationReport`) |
| `POST` | `/api/shows/seal` | Compile, validate, SHA-256 seal (`SealedShow`), and register show (or `422` with violations) |
| `GET` | `/api/shows` | List registered sealed show IDs |
| `GET` | `/api/shows/{show_id}` | Fetch a registered `SealedShow` |
| `POST` | `/api/flight/preflight/{show_id}` | Run per-drone EKF, 3D GPS, battery, pad, and SHA-256 readiness gate |
| `POST` | `/api/flight/fleet` | Dispatch fleet command (`launch_sync`, `hold_all`, `managed_return`, `emergency_land`, `emergency_kill`) |
| `POST` | `/api/flight/single` | Dispatch single-drone override (`isolate_hold`, `reposition`, `land`, `rtl`, `kill`) |
| `WS` | `/ws/live` | 10 Hz `FleetSnapshot` telemetry push + real-time fleet/single command intake with `CommandAck` |
