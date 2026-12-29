import { useEffect, useMemo, useRef, useState } from "react";
import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import {
  evalTrajectoryAt,
  getShowDuration,
  nedToThree,
  sampleSegmentColored,
} from "../math/trajectory";
import { useGcsStore } from "../store/useGcsStore";

type CameraPreset = "persp" | "top" | "north" | "east";

export function Viewport3D() {
  const drones = useGcsStore((s) => s.snapshot.drones);
  const sealedShow = useGcsStore((s) => s.sealedShow);
  const selectedSysId = useGcsStore((s) => s.selectedSysId);
  const selectDrone = useGcsStore((s) => s.selectDrone);

  const [cameraPreset, setCameraPreset] = useState<{ preset: CameraPreset; seq: number }>({
    preset: "persp",
    seq: 0,
  });
  const [showPaths, setShowPaths] = useState(true);
  const [previewTimeS, setPreviewTimeS] = useState(0);
  const [previewPlaying, setPreviewPlaying] = useState(false);

  const totalDuration = useMemo(() => getShowDuration(sealedShow), [sealedShow]);

  const mountRef = useRef<HTMLDivElement | null>(null);
  const droneMeshesRef = useRef<Map<number, THREE.Mesh>>(new Map());
  const previewMeshesRef = useRef<Map<number, THREE.Mesh>>(new Map());
  const droneGroupRef = useRef<THREE.Group | null>(null);
  const previewGroupRef = useRef<THREE.Group | null>(null);
  const pathGroupRef = useRef<THREE.Group | null>(null);
  const splineGroupRef = useRef<THREE.Group | null>(null);
  const selectionRingRef = useRef<THREE.Mesh | null>(null);
  const cameraRef = useRef<THREE.PerspectiveCamera | null>(null);
  const controlsRef = useRef<OrbitControls | null>(null);
  const selectDroneRef = useRef(selectDrone);

  useEffect(() => {
    selectDroneRef.current = selectDrone;
  }, [selectDrone]);

  // Reset preview playhead whenever a new show is sealed
  useEffect(() => {
    setPreviewTimeS(0);
    setPreviewPlaying(false);
  }, [sealedShow]);

  // Advance offline preview playhead while playing
  useEffect(() => {
    if (!previewPlaying || !sealedShow || totalDuration <= 0) return;
    let lastTs = performance.now();
    let raf = 0;

    const tick = (now: number) => {
      const dt = (now - lastTs) / 1000;
      lastTs = now;
      setPreviewTimeS((prev) => {
        const next = prev + dt;
        if (next >= totalDuration) {
          setPreviewPlaying(false);
          return totalDuration;
        }
        return next;
      });
      raf = requestAnimationFrame(tick);
    };

    raf = requestAnimationFrame(tick);
    return () => cancelAnimationFrame(raf);
  }, [previewPlaying, sealedShow, totalDuration]);

  // 1. Initialize Three.js scene, metric grid, controls, ResizeObserver, and raycaster
  useEffect(() => {
    const container = mountRef.current;
    if (!container) return;
    const droneMeshes = droneMeshesRef.current;
    const previewMeshes = previewMeshesRef.current;

    const width = Math.max(1, container.clientWidth);
    const height = Math.max(1, container.clientHeight);

    const scene = new THREE.Scene();
    scene.background = new THREE.Color("#111214");
    scene.fog = new THREE.Fog("#111214", 75, 190);

    const camera = new THREE.PerspectiveCamera(48, width / height, 0.1, 600);
    camera.position.set(22, 17, 26);
    cameraRef.current = camera;

    const renderer = new THREE.WebGLRenderer({
      antialias: true,
      powerPreference: "high-performance",
    });
    renderer.setSize(width, height);
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    container.appendChild(renderer.domElement);

    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.07;
    controls.maxPolarAngle = Math.PI * 0.495;
    controls.minDistance = 4;
    controls.maxDistance = 180;
    controls.target.set(0, 7, 0);
    controlsRef.current = controls;

    scene.add(new THREE.AmbientLight(0xffffff, 0.85));
    const dirLight = new THREE.DirectionalLight(0xffffff, 0.75);
    dirLight.position.set(20, 40, 24);
    scene.add(dirLight);

    // Dual-resolution ground grid (2m minor / 10m major)
    const minorGrid = new THREE.GridHelper(80, 40, 0x24272d, 0x1a1c20);
    minorGrid.position.y = -0.01;
    scene.add(minorGrid);

    const majorGrid = new THREE.GridHelper(80, 8, 0x363a42, 0x282b31);
    scene.add(majorGrid);

    // North (+N = -Z) and East (+E = +X) axis markers
    scene.add(
      new THREE.ArrowHelper(
        new THREE.Vector3(0, 0, -1),
        new THREE.Vector3(0, 0.02, 0),
        5,
        0xd97706,
        0.7,
        0.4
      )
    );
    scene.add(
      new THREE.ArrowHelper(
        new THREE.Vector3(1, 0, 0),
        new THREE.Vector3(0, 0.02, 0),
        3.5,
        0x525866,
        0.5,
        0.3
      )
    );

    // Selection reticle ring
    const ringGeom = new THREE.RingGeometry(0.68, 0.82, 32);
    ringGeom.rotateX(-Math.PI / 2);
    const selectionRing = new THREE.Mesh(
      ringGeom,
      new THREE.MeshBasicMaterial({ color: 0xe5a93b, side: THREE.DoubleSide })
    );
    selectionRing.visible = false;
    scene.add(selectionRing);
    selectionRingRef.current = selectionRing;

    const pathGroup = new THREE.Group();
    const splineGroup = new THREE.Group();
    const previewGroup = new THREE.Group();
    const droneGroup = new THREE.Group();
    scene.add(pathGroup, splineGroup, previewGroup, droneGroup);
    pathGroupRef.current = pathGroup;
    splineGroupRef.current = splineGroup;
    previewGroupRef.current = previewGroup;
    droneGroupRef.current = droneGroup;

    // Click-to-select a live or preview drone
    const raycaster = new THREE.Raycaster();
    const pointer = new THREE.Vector2();
    let downX = 0;
    let downY = 0;

    const handlePointerDown = (evt: PointerEvent) => {
      downX = evt.clientX;
      downY = evt.clientY;
    };

    const handlePointerUp = (evt: PointerEvent) => {
      if (Math.hypot(evt.clientX - downX, evt.clientY - downY) > 4) return;
      const rect = renderer.domElement.getBoundingClientRect();
      if (rect.width === 0 || rect.height === 0) return;
      pointer.x = ((evt.clientX - rect.left) / rect.width) * 2 - 1;
      pointer.y = -((evt.clientY - rect.top) / rect.height) * 2 + 1;
      raycaster.setFromCamera(pointer, camera);

      const targets =
        droneGroup.children.length > 0 ? droneGroup.children : previewGroup.children;
      const hits = raycaster.intersectObjects(targets, false);
      if (hits.length > 0) {
        const sysId = hits[0].object.userData.mav_sys_id as number | undefined;
        if (sysId !== undefined) selectDroneRef.current(sysId);
      }
    };

    renderer.domElement.addEventListener("pointerdown", handlePointerDown);
    renderer.domElement.addEventListener("pointerup", handlePointerUp);

    const resizeObserver = new ResizeObserver(() => {
      if (!container) return;
      const w = container.clientWidth;
      const h = container.clientHeight;
      if (w <= 0 || h <= 0) return;
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
      renderer.setSize(w, h);
    });
    resizeObserver.observe(container);

    let animId = 0;
    const animate = () => {
      animId = requestAnimationFrame(animate);
      controls.update();
      renderer.render(scene, camera);
    };
    animate();

    return () => {
      cancelAnimationFrame(animId);
      resizeObserver.disconnect();
      renderer.domElement.removeEventListener("pointerdown", handlePointerDown);
      renderer.domElement.removeEventListener("pointerup", handlePointerUp);
      controls.dispose();
      renderer.dispose();
      if (renderer.domElement.parentNode === container) {
        container.removeChild(renderer.domElement);
      }
      droneMeshes.clear();
      previewMeshes.clear();
    };
  }, []);

  // 2. Apply camera preset snaps
  useEffect(() => {
    const cam = cameraRef.current;
    const ctrl = controlsRef.current;
    if (!cam || !ctrl || cameraPreset.seq === 0) return;

    if (cameraPreset.preset === "persp") {
      cam.position.set(22, 17, 26);
      ctrl.target.set(0, 7, 0);
    } else if (cameraPreset.preset === "top") {
      cam.position.set(0, 46, 0.01);
      ctrl.target.set(0, 0, 0);
    } else if (cameraPreset.preset === "north") {
      cam.position.set(0, 10, 34);
      ctrl.target.set(0, 9, 0);
    } else if (cameraPreset.preset === "east") {
      cam.position.set(-34, 10, 0);
      ctrl.target.set(0, 9, 0);
    }
    ctrl.update();
  }, [cameraPreset]);

  // 3. Draw geofence wireframe, ground pad rings, and colored quintic splines
  useEffect(() => {
    const group = pathGroupRef.current;
    const splineGroup = splineGroupRef.current;
    const previewGroup = previewGroupRef.current;
    if (!group || !splineGroup || !previewGroup) return;

    group.clear();
    splineGroup.clear();
    previewGroup.clear();
    previewMeshesRef.current.clear();

    if (!sealedShow) return;

    const gf = sealedShow.compiled_show.safety_limits.geofence;
    if (gf) {
      const widthE = gf.max_e_m - gf.min_e_m;
      const heightAlt = gf.max_altitude_agl_m - gf.min_altitude_agl_m;
      const depthN = gf.max_n_m - gf.min_n_m;
      const boxGeom = new THREE.BoxGeometry(widthE, heightAlt, depthN);
      const boxLine = new THREE.LineSegments(
        new THREE.EdgesGeometry(boxGeom),
        new THREE.LineBasicMaterial({ color: 0x3b4252, transparent: true, opacity: 0.28 })
      );
      boxLine.position.set(
        (gf.min_e_m + gf.max_e_m) / 2,
        (gf.min_altitude_agl_m + gf.max_altitude_agl_m) / 2,
        -((gf.min_n_m + gf.max_n_m) / 2)
      );
      group.add(boxLine);
    }

    for (const traj of sealedShow.compiled_show.trajectories) {
      const allPts: THREE.Vector3[] = [];
      const allCols: number[] = [];

      for (const seg of traj.segments) {
        const sampled = sampleSegmentColored(seg);
        allPts.push(...sampled.points);
        allCols.push(...sampled.colors);
      }

      const isSelected = traj.mav_sys_id === selectedSysId;
      const geom = new THREE.BufferGeometry().setFromPoints(allPts);
      geom.setAttribute("color", new THREE.Float32BufferAttribute(allCols, 3));

      splineGroup.add(
        new THREE.Line(
          geom,
          new THREE.LineBasicMaterial({
            vertexColors: true,
            transparent: true,
            opacity: isSelected ? 0.92 : 0.42,
          })
        )
      );

      // Ground takeoff pad ring at t = 0
      const seg0 = traj.segments[0];
      if (seg0) {
        const padPos = nedToThree(seg0.coeffs_n[0], seg0.coeffs_e[0], seg0.coeffs_d[0]);
        const padRingGeom = new THREE.RingGeometry(0.42, 0.54, 24);
        padRingGeom.rotateX(-Math.PI / 2);
        const padRing = new THREE.Mesh(
          padRingGeom,
          new THREE.MeshBasicMaterial({
            color: isSelected ? 0xe5a93b : 0x525866,
            side: THREE.DoubleSide,
          })
        );
        padRing.position.set(padPos.x, 0.015, padPos.z);
        group.add(padRing);
      }
    }
  }, [sealedShow, selectedSysId]);

  // 3b. Toggle planned trajectory spline visibility without rebuilding geometry
  useEffect(() => {
    if (splineGroupRef.current) {
      splineGroupRef.current.visible = showPaths;
    }
  }, [showPaths]);

  // 4. Update offline preview markers along quintic polynomials (when no live drones)
  useEffect(() => {
    const previewGroup = previewGroupRef.current;
    if (!previewGroup) return;

    const showPreview = sealedShow !== null && drones.length === 0;
    previewGroup.visible = showPreview;
    if (!showPreview || !sealedShow) return;

    const meshes = previewMeshesRef.current;
    let selectedPos: THREE.Vector3 | null = null;

    for (const traj of sealedShow.compiled_show.trajectories) {
      let mesh = meshes.get(traj.mav_sys_id);
      if (!mesh) {
        mesh = new THREE.Mesh(
          new THREE.SphereGeometry(0.36, 20, 20),
          new THREE.MeshStandardMaterial({ roughness: 0.25, metalness: 0.1 })
        );
        mesh.userData.mav_sys_id = traj.mav_sys_id;
        previewGroup.add(mesh);
        meshes.set(traj.mav_sys_id, mesh);
      }

      const { pos, color } = evalTrajectoryAt(traj, previewTimeS);
      mesh.position.copy(pos);

      const mat = mesh.material as THREE.MeshStandardMaterial;
      mat.color.copy(color);
      mat.emissive.copy(color);
      const isSelected = traj.mav_sys_id === selectedSysId;
      mat.emissiveIntensity = isSelected ? 0.75 : 0.4;
      mesh.scale.setScalar(isSelected ? 1.35 : 1.0);
      if (isSelected) selectedPos = pos;
    }

    if (selectionRingRef.current) {
      selectionRingRef.current.visible = selectedPos !== null;
      if (selectedPos) {
        selectionRingRef.current.position.set(
          selectedPos.x,
          Math.max(0.03, selectedPos.y),
          selectedPos.z
        );
      }
    }
  }, [sealedShow, previewTimeS, drones.length, selectedSysId]);

  // 5. Update live 10 Hz drone meshes
  useEffect(() => {
    const group = droneGroupRef.current;
    if (!group) return;

    const meshes = droneMeshesRef.current;
    const activeIds = new Set<number>();
    let selectedPos: THREE.Vector3 | null = null;

    for (const d of drones) {
      activeIds.add(d.mav_sys_id);
      let mesh = meshes.get(d.mav_sys_id);
      if (!mesh) {
        mesh = new THREE.Mesh(
          new THREE.SphereGeometry(0.4, 20, 20),
          new THREE.MeshStandardMaterial({ roughness: 0.3, metalness: 0.2 })
        );
        mesh.userData.mav_sys_id = d.mav_sys_id;
        group.add(mesh);
        meshes.set(d.mav_sys_id, mesh);
      }

      const pos = nedToThree(d.position_ned.n, d.position_ned.e, d.position_ned.d);
      mesh.position.copy(pos);

      const mat = mesh.material as THREE.MeshStandardMaterial;
      if (d.is_stale) mat.color.set("#6e7681");
      else if (d.isolated) mat.color.set("#d29922");
      else if (d.armed) mat.color.set("#3fb950");
      else mat.color.set("#58a6ff");

      const isSelected = d.mav_sys_id === selectedSysId;
      mesh.scale.setScalar(isSelected ? 1.35 : 1.0);
      mat.emissive.set(isSelected ? "#e5a93b" : "#000000");
      mat.emissiveIntensity = isSelected ? 0.45 : 0;
      if (isSelected) selectedPos = pos;
    }

    for (const [id, mesh] of meshes.entries()) {
      if (!activeIds.has(id)) {
        group.remove(mesh);
        meshes.delete(id);
      }
    }

    if (drones.length > 0 && selectionRingRef.current) {
      selectionRingRef.current.visible = selectedPos !== null;
      if (selectedPos) {
        selectionRingRef.current.position.set(
          selectedPos.x,
          Math.max(0.03, selectedPos.y),
          selectedPos.z
        );
      }
    }
  }, [drones, selectedSysId]);

  return (
    <main className="viewport-pane">
      <div
        ref={mountRef}
        style={{ width: "100%", height: "100%", position: "relative", overflow: "hidden" }}
      />

      {/* Camera Preset Bar */}
      <div className="viewport-toolbar">
        {(
          [
            ["persp", "PERSP"],
            ["top", "TOP N-E"],
            ["north", "SOUTH->N"],
            ["east", "WEST->E"],
          ] as [CameraPreset, string][]
        ).map(([preset, label]) => (
          <button
            key={preset}
            type="button"
            className={`cam-btn ${cameraPreset.preset === preset ? "active" : ""}`}
            onClick={() => setCameraPreset((prev) => ({ preset, seq: prev.seq + 1 }))}
          >
            {label}
          </button>
        ))}
        <span
          style={{
            width: 1,
            height: 14,
            background: "var(--border-subtle)",
            margin: "0 3px",
          }}
        />
        <button
          type="button"
          className={`cam-btn ${showPaths ? "active" : ""}`}
          title="Toggle planned trajectory paths"
          onClick={() => setShowPaths((v) => !v)}
        >
          {showPaths ? "PATHS: ON" : "PATHS: OFF"}
        </button>
      </div>

      {/* Axis & Status Legend */}
      <div className="viewport-legend">
        <span className="legend-item">
          <span className="legend-swatch" style={{ background: "#d97706" }} />
          +N Axis
        </span>
        <span className="legend-item">
          <span className="legend-swatch" style={{ background: "#58a6ff" }} />
          Standby
        </span>
        <span className="legend-item">
          <span className="legend-swatch" style={{ background: "#3fb950" }} />
          Armed
        </span>
        <span className="legend-item">
          <span className="legend-swatch" style={{ background: "#d29922" }} />
          Isolated
        </span>
      </div>

      {/* Offline Trajectory Preview Scrubber */}
      {sealedShow && drones.length === 0 && (
        <div className="scrubber-bar">
          <span
            className="mono"
            style={{ fontSize: 10.5, color: "var(--text-secondary)", letterSpacing: "0.04em" }}
          >
            SIM PREVIEW
          </span>
          <button
            type="button"
            className="btn btn-sm"
            onClick={() => {
              if (previewTimeS >= totalDuration) setPreviewTimeS(0);
              setPreviewPlaying((p) => !p);
            }}
          >
            {previewPlaying ? "Pause" : "Play"}
          </button>
          <input
            type="range"
            className="scrubber-range"
            min={0}
            max={totalDuration || 1}
            step={0.05}
            value={previewTimeS}
            onChange={(e) => {
              setPreviewPlaying(false);
              setPreviewTimeS(Number(e.target.value));
            }}
          />
          <span className="mono" style={{ fontSize: 11, minWidth: 92, textAlign: "right" }}>
            {previewTimeS.toFixed(1)}s / {totalDuration.toFixed(1)}s
          </span>
        </div>
      )}
    </main>
  );
}
