// ═══════════════════════════════════════════════════════════
//  Constants & Defaults
// ═══════════════════════════════════════════════════════════

window.DH = window.DH || {};

DH.DEG2RAD = Math.PI / 180;
DH.RAD2DEG = 180 / Math.PI;

DH.JOINT_COLORS = [
  '#d62728','#1f77b4','#2ca02c','#9467bd','#17becf','#e377c2','#ff7f0e','#8c564b','#bcbd22'
];

DH.STORAGE_KEY = 'dhSandbox_savedConfig';   // the old single save, only read now (see storage.js)

// Joint fields:
//   type   = 'R' rotates (revolute) or 'P' slides (prismatic); missing means 'R', so old saves load
//   theta  = joint value q: what the slider, the limits and a datasheet mean. Degrees for R, metres for P
//   offset = the DH theta when the joint reads 0. For a sliding joint, its fixed DH theta
//   R: DH theta = offset + q, DH d = d          P: DH theta = offset, DH d = d + q
//   See DH.dhTheta() and DH.dhD()
//
// ABB IRB 120. The limits are ABB's datasheet values, unchanged.
DH.DEFAULT_JOINTS = [
  { a: 0.000, alpha: -90.0, d: 0.290, offset:   0.0, theta:   0.0, minTheta: -165, maxTheta: 165 },
  { a: 0.270, alpha:   0.0, d: 0.000, offset: -90.0, theta:   0.0, minTheta: -110, maxTheta: 110 },
  { a: 0.070, alpha: -90.0, d: 0.000, offset:   0.0, theta:   0.0, minTheta: -110, maxTheta:  70 },
  { a: 0.000, alpha:  90.0, d: 0.302, offset:   0.0, theta:   0.0, minTheta: -160, maxTheta: 160 },
  { a: 0.000, alpha: -90.0, d: 0.000, offset:   0.0, theta: -90.0, minTheta: -120, maxTheta: 120 },
  { a: 0.000, alpha:   0.0, d: 0.072, offset:   0.0, theta:   0.0, minTheta: -400, maxTheta: 400 },
];

DH.DEFAULT_SETTINGS = {
  zoom: 1.0,
  thickness: 0.025,
  axisLen: 0.12,
  frameThick: 0.002,
  arcArrowGrowth: 1.00,
  taskOrientationMode: 'tool',
  showGrid: true,
  showDropLines: true,
  showVertGrids: false,
  showClaw: true,
  clawAngle: 30,
  showWorkspace: false,
  wsMode: 'exact',
  wsSide: true,
  wsLevel: false,
  wsShell: true,
  wsAboveFloor: true,
  wsDetail: 72,
  wsOpacity: 0.35,
};

// Fixed claw size, so the fingertips stay put when the Thickness slider moves
DH.CLAW_SIZE = 0.025;
DH.CLAW_TIP = 5.1 * DH.CLAW_SIZE;   // flange to fingertips along Z, see the claw in arm.js
DH.CLAW_OPEN_ANGLE = 60;

DH.FLANGE_TCP = { x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0 };
DH.DEFAULT_TCP = { x: 0, y: 0, z: DH.CLAW_TIP, roll: 0, pitch: 0, yaw: 0 };

DH.PLASMA_STOPS = [
  [0.050383, 0.029803, 0.527975],
  [0.236178, 0.031624, 0.614888],
  [0.416331, 0.000000, 0.658390],
  [0.578304, 0.053780, 0.632352],
  [0.715952, 0.172367, 0.548906],
  [0.825622, 0.309690, 0.432937],
  [0.905556, 0.458820, 0.307109],
  [0.951344, 0.619541, 0.179529],
  [0.957281, 0.784222, 0.069960],
  [0.940015, 0.975158, 0.131326],
];

DH.plasmaColor = function(t) {
  t = Math.max(0, Math.min(1, t));
  const idx = t * (DH.PLASMA_STOPS.length - 1);
  const lo = Math.floor(idx), hi = Math.min(lo + 1, DH.PLASMA_STOPS.length - 1);
  const f = idx - lo;
  return [
    DH.PLASMA_STOPS[lo][0] + f * (DH.PLASMA_STOPS[hi][0] - DH.PLASMA_STOPS[lo][0]),
    DH.PLASMA_STOPS[lo][1] + f * (DH.PLASMA_STOPS[hi][1] - DH.PLASMA_STOPS[lo][1]),
    DH.PLASMA_STOPS[lo][2] + f * (DH.PLASMA_STOPS[hi][2] - DH.PLASMA_STOPS[lo][2]),
  ];
};
