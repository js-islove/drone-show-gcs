import { useGcsStore } from "../store/useGcsStore";

export function EventLog() {
  const logs = useGcsStore((s) => s.logs);
  const clearLogs = useGcsStore((s) => s.clearLogs);

  return (
    <div className="event-log">
      <div className="event-log-header">
        <span>Event Log</span>
        <button
          type="button"
          className="text-btn"
          onClick={clearLogs}
          disabled={logs.length === 0}
        >
          Clear
        </button>
      </div>
      <div className="event-log-list">
        {logs.length === 0 ? (
          <div style={{ color: "var(--text-muted)", paddingTop: 4 }}>
            No events recorded.
          </div>
        ) : (
          logs.map((entry) => (
            <div key={entry.id} className="log-line">
              <span className="log-ts">{entry.time}</span>
              <span className={`log-tag ${entry.level}`}>{entry.tag}</span>
              <span className="log-msg">{entry.message}</span>
            </div>
          ))
        )}
      </div>
    </div>
  );
}
