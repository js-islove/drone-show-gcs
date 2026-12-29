import { useGcsStore } from "../store/useGcsStore";

export function PreflightPanel() {
  const sealedShow = useGcsStore((s) => s.sealedShow);
  const preflight = useGcsStore((s) => s.preflight);
  const busy = useGcsStore((s) => s.busy);
  const pollPreflight = useGcsStore((s) => s.pollPreflight);

  const allPassed =
    preflight !== null &&
    preflight.drones.length > 0 &&
    preflight.drones.every(
      (d) => d.ekf_ok && d.gps_ok && d.battery_ok && d.pad_ok && d.sha256_ok
    );

  return (
    <section className="panel-section">
      <div className="section-header">
        <span className="section-title">Pre-Flight Readiness</span>
        <button
          type="button"
          className="btn btn-sm"
          disabled={!sealedShow || busy}
          onClick={() => void pollPreflight()}
        >
          Poll Fleet Gate
        </button>
      </div>

      {!preflight ? (
        <div style={{ color: "var(--text-muted)", fontSize: 11.5 }}>
          {sealedShow
            ? "Poll gate to verify EKF, 3D GPS fix, battery reserve, pad position, and SHA-256 seal."
            : "Seal a show manifest first to enable pre-flight verification."}
        </div>
      ) : (
        <>
          <div
            className="mono"
            style={{
              fontSize: 11,
              marginBottom: 6,
              color: allPassed ? "var(--accent-nominal)" : "var(--accent-danger)",
            }}
          >
            {allPassed
              ? "GATE CLEARED — ALL UNITS NOMINAL"
              : "GATE LOCKED — CHECK FAILED UNITS"}
          </div>

          <table className="data-table">
            <thead>
              <tr>
                <th>SYS</th>
                <th>EKF</th>
                <th>GPS</th>
                <th>BATT</th>
                <th>PAD</th>
                <th>SEAL</th>
              </tr>
            </thead>
            <tbody>
              {preflight.drones.map((d) => (
                <tr key={d.mav_sys_id}>
                  <td>#{String(d.mav_sys_id).padStart(2, "0")}</td>
                  <td className={d.ekf_ok ? "cell-ok" : "cell-err"}>
                    {d.ekf_ok ? "OK" : "ERR"}
                  </td>
                  <td className={d.gps_ok ? "cell-ok" : "cell-err"}>
                    {d.gps_ok ? "3D" : "NO"}
                  </td>
                  <td className={d.battery_ok ? "cell-ok" : "cell-err"}>
                    {d.battery_ok ? "OK" : "LOW"}
                  </td>
                  <td className={d.pad_ok ? "cell-ok" : "cell-err"}>
                    {d.pad_ok ? "OK" : "OFF"}
                  </td>
                  <td className={d.sha256_ok ? "cell-ok" : "cell-err"}>
                    {d.sha256_ok ? "OK" : "ERR"}
                  </td>
                </tr>
              ))}
            </tbody>
          </table>
        </>
      )}
    </section>
  );
}
