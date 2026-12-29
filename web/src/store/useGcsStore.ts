import { create } from "zustand";
import {
  connectLiveSocket,
  runPreflight,
  sealShow,
  type CommandAck,
  type FleetAction,
  type FleetSnapshot,
  type LiveSocketClient,
  type PreflightReport,
  type SealedShow,
  type SingleDroneAction,
  type ValidationReport,
  type Vec3NED,
} from "../api";

export interface LogEntry {
  id: number;
  time: string;
  level: "info" | "ok" | "err";
  tag: string;
  message: string;
}

const EMPTY_SNAPSHOT: FleetSnapshot = {
  timestamp_ms: 0,
  state: "IDLE",
  show_id: null,
  elapsed_s: 0,
  drones: [],
};

let logSeq = 1;
let activeSocket: LiveSocketClient | null = null;
let prevConnected: boolean | null = null;

function nowClock(): string {
  return new Date().toTimeString().slice(0, 8);
}

interface GcsState {
  wsConnected: boolean;
  snapshot: FleetSnapshot;
  sealedShow: SealedShow | null;
  validationError: ValidationReport | null;
  preflight: PreflightReport | null;
  selectedSysId: number | null;
  killArmed: boolean;
  busy: boolean;
  logs: LogEntry[];

  connect: () => void;
  disconnect: () => void;
  addLog: (level: LogEntry["level"], tag: string, message: string) => void;
  clearLogs: () => void;
  selectDrone: (sysId: number | null) => void;
  setKillArmed: (armed: boolean) => void;

  sealSpec: (spec: unknown) => Promise<void>;
  pollPreflight: () => Promise<void>;
  sendFleet: (
    action: FleetAction,
    opts?: { show_id?: string; confirm_kill?: boolean }
  ) => void;
  sendSingle: (
    mav_sys_id: number,
    action: SingleDroneAction,
    opts?: { target_ned?: Vec3NED; confirm_kill?: boolean }
  ) => void;
}

export const useGcsStore = create<GcsState>((set, get) => ({
  wsConnected: false,
  snapshot: EMPTY_SNAPSHOT,
  sealedShow: null,
  validationError: null,
  preflight: null,
  selectedSysId: null,
  killArmed: false,
  busy: false,
  logs: [
    {
      id: 0,
      time: nowClock(),
      level: "info",
      tag: "SYS",
      message: "GCS console initialized. Waiting for backend WebSocket on :8000.",
    },
  ],

  addLog: (level, tag, message) =>
    set((s) => ({
      logs: [
        { id: logSeq++, time: nowClock(), level, tag, message },
        ...s.logs.slice(0, 99),
      ],
    })),

  clearLogs: () => set({ logs: [] }),

  selectDrone: (sysId) => set({ selectedSysId: sysId }),

  setKillArmed: (armed) => set({ killArmed: armed }),

  connect: () => {
    if (activeSocket) return;
    prevConnected = null;
    activeSocket = connectLiveSocket({
      onStatus: (isUp) => {
        set({ wsConnected: isUp });
        if (prevConnected !== isUp) {
          prevConnected = isUp;
          get().addLog(
            isUp ? "ok" : "info",
            "LINK",
            isUp
              ? "Telemetry WebSocket online (10 Hz)"
              : "Telemetry WebSocket offline"
          );
        }
      },
      onTelemetry: (snapshot) => set({ snapshot }),
      onAck: (ack: CommandAck) => {
        get().addLog(ack.ok ? "ok" : "err", ack.ok ? "ACK" : "NACK", ack.detail);
      },
    });
  },

  disconnect: () => {
    activeSocket?.close();
    activeSocket = null;
    prevConnected = null;
    set({ wsConnected: false });
  },

  sealSpec: async (spec) => {
    set({ busy: true, preflight: null });
    try {
      const res = await sealShow(spec);
      if (res.ok) {
        set({ sealedShow: res.sealed, validationError: null });
        get().addLog(
          "ok",
          "SEAL",
          `Sealed '${res.sealed.compiled_show.show_id}' [${res.sealed.sha256_digest.slice(0, 12)}]`
        );
      } else {
        set({ sealedShow: null, validationError: res.report });
        get().addLog(
          "err",
          "SAFE",
          `Blocked: ${res.report.violations.length} safety violation(s)`
        );
      }
    } catch (err) {
      get().addLog("err", "SEAL", err instanceof Error ? err.message : String(err));
    } finally {
      set({ busy: false });
    }
  },

  pollPreflight: async () => {
    const show = get().sealedShow;
    if (!show) return;
    set({ busy: true });
    try {
      const report = await runPreflight(show.compiled_show.show_id);
      set({ preflight: report });
      const ready = report.drones.filter(
        (d) => d.ekf_ok && d.gps_ok && d.battery_ok && d.pad_ok && d.sha256_ok
      ).length;
      get().addLog(
        ready === report.drones.length && report.drones.length > 0 ? "ok" : "err",
        "GATE",
        `Preflight ${ready}/${report.drones.length} units ready`
      );
    } catch (err) {
      get().addLog("err", "GATE", err instanceof Error ? err.message : String(err));
    } finally {
      set({ busy: false });
    }
  },

  sendFleet: (action, opts) => {
    if (!activeSocket) {
      get().addLog("err", "LINK", "Cannot send command: WebSocket not connected");
      return;
    }
    activeSocket.sendFleet(action, opts);
  },

  sendSingle: (mav_sys_id, action, opts) => {
    if (!activeSocket) {
      get().addLog("err", "LINK", "Cannot send command: WebSocket not connected");
      return;
    }
    activeSocket.sendSingle(mav_sys_id, action, opts);
  },
}));
