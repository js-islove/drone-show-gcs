from __future__ import annotations

import asyncio
from concurrent.futures import ProcessPoolExecutor
from contextlib import asynccontextmanager
from typing import Any

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from pydantic import ValidationError

from app.ardupilot import ArduPilotLink
from app.domain.commands import (
    CommandAck,
    FleetCommand,
    PreflightReport,
    SingleDroneCommand,
)
from app.domain.models import SealedShow, ShowSpec, ValidationReport
from app.engine.compiler import TrajectoryCompiler
from app.engine.validator import SafetyValidationError, SafetyValidator
from app.orhestrator import ShowOrchestrator


# ---------------------------------------------------------------------------
# CPU-Bound Worker Functions (Run in ProcessPoolExecutor off the event loop)
# ---------------------------------------------------------------------------

def _validate_worker(spec: ShowSpec) -> ValidationReport:
    compiled = TrajectoryCompiler().compile(spec)
    return SafetyValidator().validate(compiled)


def _seal_worker(spec: ShowSpec) -> tuple[SealedShow | None, ValidationReport]:
    compiled = TrajectoryCompiler().compile(spec)
    try:
        sealed = SafetyValidator().seal(compiled)
        return sealed, sealed.validation_report
    except SafetyValidationError as exc:
        return None, exc.report


# ---------------------------------------------------------------------------
# App Wiring & Lifespan
# ---------------------------------------------------------------------------

link = ArduPilotLink(host="0.0.0.0", port=14550)
orchestrator = ShowOrchestrator(link)
math_pool: ProcessPoolExecutor | None = None


@asynccontextmanager
async def lifespan(_app: FastAPI):
    global math_pool
    math_pool = ProcessPoolExecutor(max_workers=2)
    await link.start()
    try:
        yield
    finally:
        await link.stop()
        if math_pool:
            math_pool.shutdown(wait=False)


app = FastAPI(title="Drone Show GCS", lifespan=lifespan)

# Allow local React/Vite frontend (localhost:5173) to call the server
app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_methods=["*"],
    allow_headers=["*"],
)


# ---------------------------------------------------------------------------
# REST Endpoints: Authoring, Validation, Sealing & Flight Controls
# ---------------------------------------------------------------------------

@app.get("/health")
def health() -> dict[str, Any]:
    return {
        "status": "ok",
        "connected_drones": len(link.get_drones()),
        "registered_shows": orchestrator.list_show_ids(),
    }


@app.post("/api/shows/validate", response_model=ValidationReport)
async def validate_show(spec: ShowSpec) -> ValidationReport:
    loop = asyncio.get_running_loop()
    return await loop.run_in_executor(math_pool, _validate_worker, spec)


@app.post("/api/shows/seal", response_model=SealedShow)
async def seal_show(spec: ShowSpec) -> SealedShow:
    loop = asyncio.get_running_loop()
    sealed, report = await loop.run_in_executor(math_pool, _seal_worker, spec)
    if sealed is None:
        raise HTTPException(status_code=422, detail=report.model_dump(mode="json"))

    orchestrator.register_show(sealed)
    return sealed


@app.get("/api/shows")
def list_shows() -> list[str]:
    return orchestrator.list_show_ids()


@app.get("/api/shows/{show_id}", response_model=SealedShow)
def get_show(show_id: str) -> SealedShow:
    sealed = orchestrator.get_show(show_id)
    if not sealed:
        raise HTTPException(status_code=404, detail=f"Show '{show_id}' not found")
    return sealed


@app.post("/api/flight/preflight/{show_id}", response_model=PreflightReport)
def preflight(show_id: str) -> PreflightReport:
    try:
        return orchestrator.run_preflight(show_id)
    except KeyError as exc:
        raise HTTPException(status_code=404, detail=str(exc)) from exc


@app.post("/api/flight/fleet", response_model=CommandAck)
async def fleet_command(cmd: FleetCommand) -> CommandAck:
    return await orchestrator.handle_fleet_command(cmd)


@app.post("/api/flight/single", response_model=CommandAck)
async def single_command(cmd: SingleDroneCommand) -> CommandAck:
    return await orchestrator.handle_single_command(cmd)


# ---------------------------------------------------------------------------
# WebSocket: 10 Hz Live Telemetry Push + High-Priority Command Intake
# ---------------------------------------------------------------------------

@app.websocket("/ws/live")
async def live_ws(ws: WebSocket) -> None:
    await ws.accept()

    async def _push_telemetry() -> None:
        while True:
            await ws.send_json({"type": "telemetry", "data": orchestrator.get_snapshot()})
            await asyncio.sleep(0.1)  # 10 Hz

    push_task = asyncio.create_task(_push_telemetry())
    try:
        while True:
            msg = await ws.receive_json()
            scope = msg.get("scope")
            payload = msg.get("payload", {})
            try:
                if scope == "fleet":
                    ack = await orchestrator.handle_fleet_command(
                        FleetCommand.model_validate(payload)
                    )
                elif scope == "single":
                    ack = await orchestrator.handle_single_command(
                        SingleDroneCommand.model_validate(payload)
                    )
                else:
                    ack = CommandAck(
                        command_id=str(payload.get("command_id", "unknown")),
                        ok=False,
                        detail=f"Unknown command scope: {scope!r}",
                    )
            except ValidationError as exc:
                ack = CommandAck(
                    command_id=str(payload.get("command_id", "unknown")),
                    ok=False,
                    detail=str(exc),
                )

            await ws.send_json({"type": "ack", "data": ack.model_dump(mode="json")})
    except WebSocketDisconnect:
        pass
    finally:
        push_task.cancel()
        try:
            await push_task
        except asyncio.CancelledError:
            pass