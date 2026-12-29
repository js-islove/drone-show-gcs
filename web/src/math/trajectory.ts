import * as THREE from "three";
import type {
  DroneTrajectory,
  QuinticCoeffs,
  QuinticSegment,
  RGBColor,
  SealedShow,
} from "../api";

/** Convert Local NED (meters, Down-positive) -> Three.js Y-up (x=East, y=Up, z=South). */
export function nedToThree(n: number, e: number, d: number): THREE.Vector3 {
  return new THREE.Vector3(e, -d, -n);
}

/** Evaluate a 5th-degree polynomial at local time tau using Horner's method. */
export function evalQuintic(c: QuinticCoeffs, tau: number): number {
  return ((((c[5] * tau + c[4]) * tau + c[3]) * tau + c[2]) * tau + c[1]) * tau + c[0];
}

export function lerpRgb(a: RGBColor, b: RGBColor, alpha: number): THREE.Color {
  const t = Math.max(0, Math.min(1, alpha));
  return new THREE.Color(
    (a.r + (b.r - a.r) * t) / 255,
    (a.g + (b.g - a.g) * t) / 255,
    (a.b + (b.b - a.b) * t) / 255
  );
}

export function getShowDuration(sealed: SealedShow | null): number {
  if (!sealed) return 0;
  let maxEnd = 0;
  for (const tr of sealed.compiled_show.trajectories) {
    const last = tr.segments[tr.segments.length - 1];
    if (last) maxEnd = Math.max(maxEnd, last.t_start_s + last.duration_s);
  }
  return maxEnd;
}

/** Evaluate exact 3D position and LED color of a compiled trajectory at show time t. */
export function evalTrajectoryAt(
  traj: DroneTrajectory,
  t: number
): { pos: THREE.Vector3; color: THREE.Color } {
  for (const seg of traj.segments) {
    if (t <= seg.t_start_s + seg.duration_s) {
      const tau = Math.max(0, t - seg.t_start_s);
      const alpha = seg.duration_s > 0 ? tau / seg.duration_s : 1;
      return {
        pos: nedToThree(
          evalQuintic(seg.coeffs_n, tau),
          evalQuintic(seg.coeffs_e, tau),
          evalQuintic(seg.coeffs_d, tau)
        ),
        color: lerpRgb(seg.start_color, seg.end_color, alpha),
      };
    }
  }
  const last = traj.segments[traj.segments.length - 1];
  return {
    pos: nedToThree(
      evalQuintic(last.coeffs_n, last.duration_s),
      evalQuintic(last.coeffs_e, last.duration_s),
      evalQuintic(last.coeffs_d, last.duration_s)
    ),
    color: lerpRgb(last.start_color, last.end_color, 1),
  };
}

/** Sample vertex-colored polyline points along a single QuinticSegment. */
export function sampleSegmentColored(
  seg: QuinticSegment,
  steps = 20
): { points: THREE.Vector3[]; colors: number[] } {
  const points: THREE.Vector3[] = [];
  const colors: number[] = [];
  for (let i = 0; i <= steps; i++) {
    const alpha = i / steps;
    const tau = seg.duration_s * alpha;
    points.push(
      nedToThree(
        evalQuintic(seg.coeffs_n, tau),
        evalQuintic(seg.coeffs_e, tau),
        evalQuintic(seg.coeffs_d, tau)
      )
    );
    const col = lerpRgb(seg.start_color, seg.end_color, alpha);
    colors.push(col.r, col.g, col.b);
  }
  return { points, colors };
}
