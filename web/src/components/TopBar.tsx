import { useGcsStore } from "../store/useGcsStore";

function formatClock(seconds: number): string {
  const s = Math.max(0, seconds);
  const mins = Math.floor(s / 60);
  const rem = s - mins * 60;
  return `${String(mins).padStart(2, "0")}:${rem.toFixed(1).padStart(4, "0")}`;
}

export function TopBar() {
  const wsConnected = useGcsStore((s) => s.wsConnected);
  const snapshot = useGcsStore((s) => s.snapshot);
  const sealedShow = useGcsStore((s) => s.sealedShow);

  const armedCount = snapshot.drones.filter((d) => d.armed).length;
  const minBatt =
    snapshot.drones.length > 0
      ? Math.min(...snapshot.drones.map((d) => d.battery_pct))
      : null;

  const stateClass =
    snapshot.state === "FLYING"
      ? "state-tag flying"
      : snapshot.state === "HOLDING" ||
          snapshot.state === "RETURNING" ||
          snapshot.state === "LANDING"
        ? "state-tag warn"
        : snapshot.state === "KILLED"
          ? "state-tag danger"
          : "state-tag";

  return (
    <header className="topbar">
      <div className="topbar-group">
        <div className="brand">
          <span>SWARM GCS</span>
          <span className="brand-sub">UDP :14550</span>
        </div>
        <div className="divider-v" />
        <div className="metric-inline">
          <span className={`status-dot ${wsConnected ? "online" : "offline"}`} />
          <span
            className="mono"
            style={{
              fontSize: 11,
              color: wsConnected ? "var(--text-primary)" : "var(--text-secondary)",
            }}
          >
            {wsConnected ? "LINK ONLINE" : "BACKEND OFFLINE"}
          </span>
        </div>
        {sealedShow && (
          <>
            <div className="divider-v" />
            <div className="metric-inline">
              <span className="metric-label">Show</span>
              <span className="metric-val">{sealedShow.compiled_show.show_id}</span>
            </div>
          </>
        )}
      </div>

      <div className="topbar-group">
        <span className={stateClass}>{snapshot.state}</span>
        <div className="metric-inline">
          <span className="metric-label">T+</span>
          <span className="metric-val">{formatClock(snapshot.elapsed_s)}</span>
        </div>
      </div>

      <div className="topbar-group">
        <div className="metric-inline">
          <span className="metric-label">Units</span>
          <span className="metric-val">{snapshot.drones.length}</span>
        </div>
        <div className="divider-v" />
        <div className="metric-inline">
          <span className="metric-label">Armed</span>
          <span className="metric-val">{armedCount}</span>
        </div>
        <div className="divider-v" />
        <div className="metric-inline">
          <span className="metric-label">Min Batt</span>
          <span className="metric-val">
            {minBatt !== null ? `${minBatt.toFixed(0)}%` : "--"}
          </span>
        </div>
      </div>
    </header>
  );
}
