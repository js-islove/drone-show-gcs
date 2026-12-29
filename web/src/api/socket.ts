import type {
  CommandAck,
  FleetAction,
  FleetSnapshot,
  SingleDroneAction,
  Vec3NED,
  WsServerMessage,
} from "./types";

export const WS_URL =
  (import.meta.env.VITE_WS_URL as string | undefined) ?? "ws://localhost:8000/ws/live";

export interface LiveSocketCallbacks {
  onStatus: (connected: boolean) => void;
  onTelemetry: (snapshot: FleetSnapshot) => void;
  onAck: (ack: CommandAck) => void;
}

export interface LiveSocketClient {
  sendFleet: (
    action: FleetAction,
    opts?: { show_id?: string; confirm_kill?: boolean }
  ) => string;
  sendSingle: (
    mav_sys_id: number,
    action: SingleDroneAction,
    opts?: { target_ned?: Vec3NED; confirm_kill?: boolean }
  ) => string;
  close: () => void;
}

export function connectLiveSocket(callbacks: LiveSocketCallbacks): LiveSocketClient {
  let ws: WebSocket | null = null;
  let closed = false;
  let retryTimer: number | undefined;

  const scheduleReconnect = () => {
    if (closed) return;
    window.clearTimeout(retryTimer);
    retryTimer = window.setTimeout(connect, 2000);
  };

  const connect = () => {
    if (closed) return;
    try {
      ws = new WebSocket(WS_URL);
    } catch {
      callbacks.onStatus(false);
      scheduleReconnect();
      return;
    }

    ws.onopen = () => callbacks.onStatus(true);

    ws.onclose = () => {
      callbacks.onStatus(false);
      scheduleReconnect();
    };

    ws.onerror = () => {
      ws?.close();
    };

    ws.onmessage = (evt: MessageEvent<string>) => {
      try {
        const msg = JSON.parse(evt.data) as WsServerMessage;
        if (msg.type === "telemetry") callbacks.onTelemetry(msg.data);
        else if (msg.type === "ack") callbacks.onAck(msg.data);
      } catch {
        // Ignore malformed server frame
      }
    };
  };

  connect();

  const send = (scope: "fleet" | "single", payload: Record<string, unknown>) => {
    if (ws?.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify({ scope, payload }));
    }
  };

  return {
    sendFleet: (action, opts = {}) => {
      const command_id = crypto.randomUUID();
      send("fleet", { command_id, action, ...opts });
      return command_id;
    },
    sendSingle: (mav_sys_id, action, opts = {}) => {
      const command_id = crypto.randomUUID();
      send("single", { command_id, mav_sys_id, action, ...opts });
      return command_id;
    },
    close: () => {
      closed = true;
      window.clearTimeout(retryTimer);
      ws?.close();
    },
  };
}
