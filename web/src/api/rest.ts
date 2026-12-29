import type {
  CommandAck,
  FleetCommand,
  HealthResponse,
  PreflightReport,
  SealedShow,
  ShowSpec,
  SingleDroneCommand,
  ValidationReport,
} from "./types";

export const API_BASE =
  (import.meta.env.VITE_API_BASE as string | undefined) ?? "http://localhost:8000";

export class ApiError extends Error {
  status: number;
  detail: unknown;

  constructor(message: string, status: number, detail?: unknown) {
    super(message);
    this.name = "ApiError";
    this.status = status;
    this.detail = detail;
  }
}

async function requestJson<T>(path: string, init?: RequestInit): Promise<T> {
  let res: Response;
  try {
    res = await fetch(`${API_BASE}${path}`, {
      headers: { "Content-Type": "application/json", ...(init?.headers ?? {}) },
      ...init,
    });
  } catch {
    throw new ApiError(`Backend unreachable at ${API_BASE}`, 0);
  }

  const text = await res.text();
  const body = text ? (JSON.parse(text) as Record<string, unknown>) : null;

  if (!res.ok) {
    const detail = body && "detail" in body ? body.detail : body;
    const msg =
      typeof detail === "string"
        ? detail
        : Array.isArray(detail)
          ? detail
              .map((item: { msg?: string }) => item.msg ?? JSON.stringify(item))
              .join("; ")
          : `HTTP ${res.status} ${res.statusText}`;
    throw new ApiError(msg, res.status, detail);
  }

  return body as T;
}

/** GET /health */
export function getHealth(): Promise<HealthResponse> {
  return requestJson<HealthResponse>("/health");
}

/** POST /api/shows/validate (dry-run; does not register show) */
export function validateShow(spec: ShowSpec | unknown): Promise<ValidationReport> {
  return requestJson<ValidationReport>("/api/shows/validate", {
    method: "POST",
    body: JSON.stringify(spec),
  });
}

export type SealShowResult =
  | { ok: true; sealed: SealedShow }
  | { ok: false; report: ValidationReport };

/** POST /api/shows/seal — cleanly distinguishes 200 SealedShow vs 422 safety rejection */
export async function sealShow(spec: ShowSpec | unknown): Promise<SealShowResult> {
  try {
    const sealed = await requestJson<SealedShow>("/api/shows/seal", {
      method: "POST",
      body: JSON.stringify(spec),
    });
    return { ok: true, sealed };
  } catch (err) {
    if (
      err instanceof ApiError &&
      err.status === 422 &&
      typeof err.detail === "object" &&
      err.detail !== null &&
      "violations" in err.detail
    ) {
      return { ok: false, report: err.detail as ValidationReport };
    }
    throw err;
  }
}

/** GET /api/shows */
export function listShows(): Promise<string[]> {
  return requestJson<string[]>("/api/shows");
}

/** GET /api/shows/{show_id} */
export function getShow(showId: string): Promise<SealedShow> {
  return requestJson<SealedShow>(`/api/shows/${encodeURIComponent(showId)}`);
}

/** POST /api/flight/preflight/{show_id} */
export function runPreflight(showId: string): Promise<PreflightReport> {
  return requestJson<PreflightReport>(
    `/api/flight/preflight/${encodeURIComponent(showId)}`,
    { method: "POST" }
  );
}

/** POST /api/flight/fleet */
export function sendFleetCommandRest(cmd: FleetCommand): Promise<CommandAck> {
  return requestJson<CommandAck>("/api/flight/fleet", {
    method: "POST",
    body: JSON.stringify(cmd),
  });
}

/** POST /api/flight/single */
export function sendSingleCommandRest(cmd: SingleDroneCommand): Promise<CommandAck> {
  return requestJson<CommandAck>("/api/flight/single", {
    method: "POST",
    body: JSON.stringify(cmd),
  });
}
