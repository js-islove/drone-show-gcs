import { useMemo } from "react";
import { useGcsStore } from "../store/useGcsStore";

export function DroneRoster() {
  const drones = useGcsStore((s) => s.snapshot.drones);
  const wsConnected = useGcsStore((s) => s.wsConnected);
  const selectedSysId = useGcsStore((s) => s.selectedSysId);
  const killArmed = useGcsStore((s) => s.killArmed);
  const selectDrone = useGcsStore((s) => s.selectDrone);
  const setKillArmed = useGcsStore((s) => s.setKillArmed);
  const sendSingle = useGcsStore((s) => s.sendSingle);
  const addLog = useGcsStore((s) => s.addLog);

  const sortedDrones = useMemo(
    () => [...drones].sort((a, b) => a.mav_sys_id - b.mav_sys_id),
    [drones]
  );

  const selectedDrone =
    sortedDrones.find((d) => d.mav_sys_id === selectedSysId) ?? null;

  const handleKillSingle = (sysId: number) => {
    if (!killArmed) return;
    sendSingle(sysId, "kill", { confirm_kill: true });
    setKillArmed(false);
    addLog("err", "KILL", `Dispatched motor termination to SYS #${String(sysId).padStart(2, "0")}`);
  };

  return (
    <section className="panel-section" style={{ borderBottom: "none" }}>
      <div className="section-header">
        <span className="section-title">Telemetry Roster</span>
        <span className="section-meta">{sortedDrones.length} ACTIVE</span>
      </div>

      {sortedDrones.length === 0 ? (
        <div style={{ color: "var(--text-muted)", fontSize: 11.5 }}>
          No MAVLink heartbeats on UDP 14550.
        </div>
      ) : (
        <table className="data-table">
          <thead>
            <tr>
              <th>SYS</th>
              <th>MODE</th>
              <th>ALT</th>
              <th>BATT</th>
              <th>SAT</th>
            </tr>
          </thead>
          <tbody>
            {sortedDrones.map((d) => {
              const isSel = d.mav_sys_id === selectedSysId;
              return (
                <tr
                  key={d.mav_sys_id}
                  className={`clickable ${isSel ? "selected" : ""}`}
                  style={d.is_stale ? { opacity: 0.5 } : undefined}
                  onClick={() => selectDrone(isSel ? null : d.mav_sys_id)}
                >
                  <td>#{String(d.mav_sys_id).padStart(2, "0")}</td>
                  <td className={d.isolated ? "cell-warn" : undefined}>
                    {d.flight_mode}
                    {d.isolated ? " [ISO]" : ""}
                  </td>
                  <td>{(-d.position_ned.d).toFixed(1)}m</td>
                  <td className={d.battery_pct < 25 ? "cell-err" : undefined}>
                    {d.battery_pct.toFixed(0)}%
                  </td>
                  <td>{d.satellites}</td>
                </tr>
              );
            })}
          </tbody>
        </table>
      )}

      {selectedDrone && (
        <div className="kv-box" style={{ marginTop: 10 }}>
          <div
            style={{
              display: "flex",
              justifyContent: "space-between",
              alignItems: "center",
              marginBottom: 6,
            }}
          >
            <span className="mono" style={{ fontSize: 11, fontWeight: 600 }}>
              UNIT OVERRIDE · SYS #{String(selectedDrone.mav_sys_id).padStart(2, "0")}
            </span>
            <span
              className="mono"
              style={{ fontSize: 10.5, color: "var(--text-muted)" }}
            >
              N {selectedDrone.position_ned.n.toFixed(1)} · E{" "}
              {selectedDrone.position_ned.e.toFixed(1)}
            </span>
          </div>

          <div
            style={{
              display: "grid",
              gridTemplateColumns: "1fr 1fr 1fr 1fr",
              gap: 5,
            }}
          >
            <button
              type="button"
              className="btn btn-sm btn-caution"
              disabled={!wsConnected}
              onClick={() => sendSingle(selectedDrone.mav_sys_id, "isolate_hold")}
            >
              Hold
            </button>
            <button
              type="button"
              className="btn btn-sm"
              disabled={!wsConnected}
              onClick={() => sendSingle(selectedDrone.mav_sys_id, "rtl")}
            >
              RTL
            </button>
            <button
              type="button"
              className="btn btn-sm"
              disabled={!wsConnected}
              onClick={() => sendSingle(selectedDrone.mav_sys_id, "land")}
            >
              Land
            </button>
            <button
              type="button"
              className="btn btn-sm btn-kill"
              disabled={!wsConnected || !killArmed}
              title={
                killArmed
                  ? "Cut motors on selected unit"
                  : "Arm Kill Guard above first"
              }
              onClick={() => handleKillSingle(selectedDrone.mav_sys_id)}
            >
              Kill
            </button>
          </div>
        </div>
      )}
    </section>
  );
}
