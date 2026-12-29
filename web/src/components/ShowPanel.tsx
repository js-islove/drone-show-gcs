import { useMemo, useRef, useState } from "react";
import {
  HEART_SAMPLE_SHOW,
  SAFE_SAMPLE_SHOW,
  UNSAFE_SAMPLE_SHOW,
  type SealedShow,
} from "../api";
import { useGcsStore } from "../store/useGcsStore";

type PresetKey = "safe" | "heart" | "unsafe" | "custom";

function getShowDuration(sealed: SealedShow | null): number {
  if (!sealed) return 0;
  let maxEnd = 0;
  for (const tr of sealed.compiled_show.trajectories) {
    const last = tr.segments[tr.segments.length - 1];
    if (last) maxEnd = Math.max(maxEnd, last.t_start_s + last.duration_s);
  }
  return maxEnd;
}

export function ShowPanel() {
  const sealedShow = useGcsStore((s) => s.sealedShow);
  const validationError = useGcsStore((s) => s.validationError);
  const busy = useGcsStore((s) => s.busy);
  const sealSpec = useGcsStore((s) => s.sealSpec);
  const addLog = useGcsStore((s) => s.addLog);

  const [presetKey, setPresetKey] = useState<PresetKey>("safe");
  const [customSpec, setCustomSpec] = useState<unknown | null>(null);
  const [customFileName, setCustomFileName] = useState<string | null>(null);
  const [copied, setCopied] = useState(false);

  const fileInputRef = useRef<HTMLInputElement | null>(null);

  const activeSpec = useMemo(() => {
    if (presetKey === "safe") return SAFE_SAMPLE_SHOW;
    if (presetKey === "heart") return HEART_SAMPLE_SHOW;
    if (presetKey === "unsafe") return UNSAFE_SAMPLE_SHOW;
    return customSpec;
  }, [presetKey, customSpec]);

  const totalDuration = useMemo(() => getShowDuration(sealedShow), [sealedShow]);

  const handleLoadJson = async (evt: React.ChangeEvent<HTMLInputElement>) => {
    const file = evt.target.files?.[0];
    if (!file) return;
    try {
      const parsed = JSON.parse(await file.text()) as unknown;
      setCustomSpec(parsed);
      setCustomFileName(file.name);
      setPresetKey("custom");
      addLog("info", "FILE", `Loaded show spec '${file.name}'`);
    } catch (err) {
      addLog("err", "FILE", `Invalid JSON in ${file.name}: ${String(err)}`);
    } finally {
      evt.target.value = "";
    }
  };

  const handleCopyDigest = async () => {
    if (!sealedShow) return;
    try {
      await navigator.clipboard.writeText(sealedShow.sha256_digest);
      setCopied(true);
      window.setTimeout(() => setCopied(false), 1200);
    } catch {
      // Clipboard API unavailable
    }
  };

  return (
    <section className="panel-section">
      <div className="section-header">
        <span className="section-title">Show Manifest &amp; Seal</span>
        <span className="section-meta">SHA-256 v1</span>
      </div>

      <div style={{ display: "flex", gap: 6, marginBottom: 6 }}>
        <select
          className="select-input"
          style={{ flex: 1 }}
          value={presetKey}
          onChange={(e) => setPresetKey(e.target.value as PresetKey)}
        >
          <option value="safe">demo-v-formation (5 units)</option>
          <option value="heart">demo-heart-pulse (12 units)</option>
          <option value="unsafe">demo-downwash-conflict (2 units)</option>
          {customFileName && <option value="custom">{customFileName}</option>}
        </select>

        <button
          type="button"
          className="btn"
          title="Load ShowSpec JSON file from disk"
          onClick={() => fileInputRef.current?.click()}
        >
          Load JSON
        </button>
        <input
          ref={fileInputRef}
          type="file"
          accept="application/json,.json"
          style={{ display: "none" }}
          onChange={handleLoadJson}
        />
      </div>

      <button
        type="button"
        className="btn"
        style={{ width: "100%" }}
        disabled={busy || !activeSpec}
        onClick={() => void sealSpec(activeSpec)}
      >
        {busy ? "Validating Trajectory Envelope..." : "Compile, Validate & Seal"}
      </button>

      {sealedShow && (
        <div className="kv-box">
          <div className="kv-row">
            <span className="kv-key">Status</span>
            <span className="kv-val cell-ok">SEALED / VERIFIED</span>
          </div>
          <div className="kv-row">
            <span className="kv-key">Trajectories</span>
            <span className="kv-val">
              {sealedShow.compiled_show.trajectories.length} units ·{" "}
              {totalDuration.toFixed(1)}s
            </span>
          </div>
          <div className="kv-row">
            <span className="kv-key">Validation</span>
            <span className="kv-val">
              {sealedShow.validation_report.checked_frames} frames (
              {sealedShow.validation_report.compute_time_ms.toFixed(1)} ms)
            </span>
          </div>
          <div className="kv-row">
            <span className="kv-key">Digest</span>
            <span className="kv-val" style={{ display: "flex", alignItems: "center", gap: 6 }}>
              <span title={sealedShow.sha256_digest}>
                {sealedShow.sha256_digest.slice(0, 10)}…
                {sealedShow.sha256_digest.slice(-8)}
              </span>
              <button type="button" className="text-btn" onClick={() => void handleCopyDigest()}>
                {copied ? "Copied" : "Copy"}
              </button>
            </span>
          </div>
        </div>
      )}

      {validationError && (
        <div className="violation-box">
          <div className="violation-header">
            <span>SEAL REJECTED</span>
            <span>{validationError.violations.length} VIOLATION(S)</span>
          </div>
          {validationError.violations.map((v, idx) => (
            <div key={idx} className="violation-item">
              <div
                style={{
                  display: "flex",
                  justifyContent: "space-between",
                  marginBottom: 2,
                }}
              >
                <span className="violation-type">{v.violation_type}</span>
                <span className="mono" style={{ fontSize: 10.5 }}>
                  t = {v.time_s.toFixed(2)}s
                </span>
              </div>
              <div style={{ color: "#d5d9e0" }}>{v.detail}</div>
            </div>
          ))}
        </div>
      )}
    </section>
  );
}
