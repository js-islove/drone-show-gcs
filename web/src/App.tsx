import { useEffect } from "react";
import { DroneRoster } from "./components/DroneRoster";
import { EventLog } from "./components/EventLog";
import { FlightDeck } from "./components/FlightDeck";
import { PreflightPanel } from "./components/PreflightPanel";
import { ShowPanel } from "./components/ShowPanel";
import { TopBar } from "./components/TopBar";
import { Viewport3D } from "./components/Viewport3D";
import { useGcsStore } from "./store/useGcsStore";

export default function App() {
  const connect = useGcsStore((s) => s.connect);
  const disconnect = useGcsStore((s) => s.disconnect);

  useEffect(() => {
    connect();
    return () => disconnect();
  }, [connect, disconnect]);

  return (
    <div className="gcs-shell">
      <TopBar />

      <div className="workspace">
        <Viewport3D />

        <aside className="console-pane">
          <div className="console-scroll">
            <ShowPanel />
            <PreflightPanel />
            <FlightDeck />
            <DroneRoster />
          </div>

          <EventLog />
        </aside>
      </div>
    </div>
  );
}
