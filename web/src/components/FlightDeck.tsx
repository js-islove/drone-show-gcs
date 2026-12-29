import { useGcsStore } from "../store/useGcsStore";

export function FlightDeck() {
  const wsConnected = useGcsStore((s) => s.wsConnected);
  const sealedShow = useGcsStore((s) => s.sealedShow);
  const killArmed = useGcsStore((s) => s.killArmed);
  const setKillArmed = useGcsStore((s) => s.setKillArmed);
  const sendFleet = useGcsStore((s) => s.sendFleet);
  const addLog = useGcsStore((s) => s.addLog);

  const handleTerminateAll = () => {
    if (!killArmed) return;
    sendFleet("emergency_kill", { confirm_kill: true });
    setKillArmed(false);
    addLog("err", "KILL", "Dispatched fleet-wide motor termination (confirm_kill=true)");
  };

  return (
    <section className="panel-section">
      <div className="section-header">
        <span className="section-title">Flight Execution</span>
        <span className="section-meta">20 Hz NED</span>
      </div>

      <button
        type="button"
        className="btn btn-launch"
        style={{ width: "100%", marginBottom: 6, height: 30 }}
        disabled={!sealedShow || !wsConnected}
        onClick={() =>
          sealedShow &&
          sendFleet("launch_sync", { show_id: sealedShow.compiled_show.show_id })
        }
      >
        Launch Synced Show
      </button>

      <div style={{ display: "grid", gridTemplateColumns: "1fr 1fr 1fr", gap: 6 }}>
        <button
          type="button"
          className="btn btn-caution"
          disabled={!wsConnected}
          onClick={() => sendFleet("hold_all")}
        >
          Hold / Brake
        </button>
        <button
          type="button"
          className="btn"
          disabled={!wsConnected}
          onClick={() => sendFleet("managed_return")}
        >
          Return (RTL)
        </button>
        <button
          type="button"
          className="btn"
          disabled={!wsConnected}
          onClick={() => sendFleet("emergency_land")}
        >
          Land All
        </button>
      </div>

      {/* Two-Step Guarded Motor Termination Latch */}
      <div className={`guard-row ${killArmed ? "armed" : ""}`}>
        <label className="guard-toggle">
          <input
            type="checkbox"
            checked={killArmed}
            onChange={(e) => setKillArmed(e.target.checked)}
          />
          <span>{killArmed ? "KILL GUARD ARMED" : "Arm Kill Guard"}</span>
        </label>
        <button
          type="button"
          className="btn btn-sm btn-kill"
          disabled={!wsConnected || !killArmed}
          onClick={handleTerminateAll}
        >
          Terminate All
        </button>
      </div>
    </section>
  );
}
