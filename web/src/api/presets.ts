import type { ShowSpec } from "./types";

const BASE_ORIGIN = {
  latitude_deg: 12.925,
  longitude_deg: 77.5938,
  altitude_amsl_m: 920.0,
  heading_deg: 0.0,
};

const BASE_LIMITS = {
  geofence: {
    min_n_m: -50,
    max_n_m: 50,
    min_e_m: -50,
    max_e_m: 50,
    min_altitude_agl_m: 0,
    max_altitude_agl_m: 60,
  },
};

const FIVE_PADS = [1, 2, 3, 4, 5].map((id, i) => ({
  pad_id: id,
  mav_sys_id: id,
  position_ned: { n: 0, e: (i - 2) * 4, d: 0 },
}));

/** Safe 5-drone show: climb -> V-formation -> hover -> descend -> land */
export const SAFE_SAMPLE_SHOW: ShowSpec = {
  show_id: "demo-v-formation",
  origin: BASE_ORIGIN,
  safety_limits: BASE_LIMITS,
  pads: FIVE_PADS,
  tracks: [
    { slot_id: 1, nMid: -6, eMid: -8, alt: -10, color: { r: 220, g: 235, b: 255 } },
    { slot_id: 2, nMid: 0, eMid: -4, alt: -14, color: { r: 125, g: 211, b: 252 } },
    { slot_id: 3, nMid: 6, eMid: 0, alt: -18, color: { r: 251, g: 191, b: 36 } },
    { slot_id: 4, nMid: 0, eMid: 4, alt: -14, color: { r: 125, g: 211, b: 252 } },
    { slot_id: 5, nMid: -6, eMid: 8, alt: -10, color: { r: 220, g: 235, b: 255 } },
  ].map((t, i) => {
    const padE = (i - 2) * 4;
    return {
      slot_id: t.slot_id,
      keyframes: [
        { time_s: 0, position_ned: { n: 0, e: padE, d: 0 }, color: t.color },
        { time_s: 10, position_ned: { n: 0, e: padE, d: -10 }, color: t.color },
        { time_s: 22, position_ned: { n: t.nMid, e: t.eMid, d: t.alt }, color: t.color },
        { time_s: 34, position_ned: { n: t.nMid, e: t.eMid, d: t.alt }, color: t.color },
        { time_s: 46, position_ned: { n: 0, e: padE, d: -10 }, color: t.color },
        { time_s: 58, position_ned: { n: 0, e: padE, d: 0 }, color: t.color },
      ],
    };
  }),
};

/** Unsafe show: Drone 2 slides 2.5m directly above Drone 1 (downwash cylinder conflict) */
export const UNSAFE_SAMPLE_SHOW: ShowSpec = {
  show_id: "demo-downwash-conflict",
  origin: BASE_ORIGIN,
  safety_limits: BASE_LIMITS,
  pads: FIVE_PADS.slice(0, 2),
  tracks: [
    {
      slot_id: 1,
      keyframes: [
        { time_s: 0, position_ned: { n: 0, e: -8, d: 0 } },
        { time_s: 10, position_ned: { n: 0, e: -8, d: -10 } },
        { time_s: 20, position_ned: { n: 0, e: -8, d: -10 } },
      ],
    },
    {
      slot_id: 2,
      keyframes: [
        { time_s: 0, position_ned: { n: 0, e: -4, d: 0 } },
        { time_s: 10, position_ned: { n: 0, e: -4, d: -12.5 } },
        { time_s: 15, position_ned: { n: 0, e: -7.5, d: -12.5 } },
        { time_s: 20, position_ned: { n: 0, e: -4, d: -12.5 } },
      ],
    },
  ],
};

/** Safe 12-drone vertical 3D Heart show with two synchronized heartbeat pulses */
function buildHeartShow(): ShowSpec {
  const heartPts = Array.from({ length: 12 }, (_, i) => {
    const t = (2 * Math.PI * i) / 12;
    const e = Number((1.15 * (16 * Math.sin(t) ** 3)).toFixed(2));
    const alt = Number(
      (
        26.0 +
        0.95 *
          (13 * Math.cos(t) -
            5 * Math.cos(2 * t) -
            2 * Math.cos(3 * t) -
            Math.cos(4 * t))
      ).toFixed(2)
    );
    return { e, alt };
  }).sort((a, b) => a.e - b.e || a.alt - b.alt);

  const deepCrimson = { r: 225, g: 29, b: 72 };
  const brightRose = { r: 251, g: 113, b: 133 };
  const warmPink = { r: 253, g: 164, b: 175 };
  const padWarm = { r: 244, g: 63, b: 94 };

  const pads = heartPts.map((_, i) => ({
    pad_id: i + 1,
    mav_sys_id: i + 1,
    position_ned: {
      n: i % 2 === 0 ? -4.5 : 4.5,
      e: Number(((i - 5.5) * 3.4).toFixed(2)),
      d: 0.0,
    },
  }));

  const tracks = heartPts.map((pt, i) => {
    const pad = pads[i].position_ned;
    const ePulse = Number((pt.e * 1.12).toFixed(2));
    const altPulse = Number((26.0 + (pt.alt - 26.0) * 1.12).toFixed(2));

    return {
      slot_id: i + 1,
      keyframes: [
        { time_s: 0, position_ned: { n: pad.n, e: pad.e, d: 0.0 }, color: padWarm },
        { time_s: 12, position_ned: { n: pad.n, e: pad.e, d: -10.0 }, color: deepCrimson },
        { time_s: 32, position_ned: { n: 0.0, e: pt.e, d: -pt.alt }, color: deepCrimson },
        { time_s: 38, position_ned: { n: 0.0, e: ePulse, d: -altPulse }, color: warmPink },
        { time_s: 44, position_ned: { n: 0.0, e: pt.e, d: -pt.alt }, color: brightRose },
        { time_s: 50, position_ned: { n: 0.0, e: ePulse, d: -altPulse }, color: warmPink },
        { time_s: 56, position_ned: { n: 0.0, e: pt.e, d: -pt.alt }, color: deepCrimson },
        { time_s: 82, position_ned: { n: pad.n, e: pad.e, d: -10.0 }, color: padWarm },
        { time_s: 96, position_ned: { n: pad.n, e: pad.e, d: 0.0 }, color: padWarm },
      ],
    };
  });

  return {
    show_id: "demo-heart-pulse",
    origin: BASE_ORIGIN,
    safety_limits: BASE_LIMITS,
    pads,
    tracks,
  };
}

export const HEART_SAMPLE_SHOW: ShowSpec = buildHeartShow();
