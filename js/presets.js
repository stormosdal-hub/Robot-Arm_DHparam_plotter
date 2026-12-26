// ═══════════════════════════════════════════════════════════
//  Robot Presets
//  Standard DH, metres and degrees. To add one, copy a block.
//  Row: [type, a, alpha, d, zero, start q, min, max]
//  R rotates (degrees), P slides (q, min and max in metres)
// ═══════════════════════════════════════════════════════════

(function() {
  function arm(id, name, group, rows) {
    return {
      id: id, name: name, group: group,
      joints: rows.map(function(r) {
        return DH.normalizeJoint({
          type: r[0], a: r[1], alpha: r[2], d: r[3], offset: r[4], theta: r[5], minTheta: r[6], maxTheta: r[7],
        });
      }),
    };
  }

  DH.PRESETS = [
    // The start-up arm; its table lives in constants.js
    { id: 'irb120', name: 'ABB IRB 120', group: 'Real robots', joints: DH.normalizeJoints(DH.DEFAULT_JOINTS) },

    // DH table: Universal Robots, "DH parameters for calculations of kinematics and dynamics"
    arm('ur5e', 'Universal Robots UR5e', 'Real robots', [
      ['R',  0,       90, 0.1625, 0,   0, -360, 360],
      ['R', -0.425,    0, 0,      0, -90, -360, 360],
      ['R', -0.3922,   0, 0,      0, -90, -360, 360],
      ['R',  0,       90, 0.1333, 0, -90, -360, 360],
      ['R',  0,      -90, 0.0997, 0,  90, -360, 360],
      ['R',  0,        0, 0.0996, 0,   0, -360, 360],
    ]),

    // Seven joints, so the elbow can swing while the tool stays still. Limits: KUKA data sheet
    arm('iiwa7', 'KUKA LBR iiwa 7 R800', 'Real robots', [
      ['R', 0, -90, 0.340, 0,   0, -170, 170],
      ['R', 0,  90, 0,     0,  25, -120, 120],
      ['R', 0,  90, 0.400, 0,   0, -170, 170],
      ['R', 0, -90, 0,     0, -85, -120, 120],
      ['R', 0, -90, 0.400, 0,   0, -170, 170],
      ['R', 0,  90, 0,     0,  70, -120, 120],
      ['R', 0,   0, 0.126, 0,   0, -175, 175],
    ]),

    arm('scara', 'SCARA', 'Examples', [
      ['R', 0.25,   0, 0.35, 0, 30,   -130, 130],
      ['R', 0.20, 180, 0,    0, 40,   -140, 140],
      ['P', 0,      0, 0,    0, 0.05,    0, 0.15],
      ['R', 0,      0, 0,    0, 0,    -180, 180],
    ]),

    // The first joint is fixed (min = max). It only turns the frame, so that the first slide lies flat.
    arm('gantry', 'Gantry (X, Y, Z slides)', 'Examples', [
      ['R', 0,  90, 0.70, 90, 0,    0, 0],
      ['P', 0,  90, 0,    90, 0.40, 0, 0.80],
      ['P', 0, -90, 0,    90, 0.30, 0, 0.60],
      ['P', 0,   0, 0.05,  0, 0.10, 0, 0.30],
    ]),

    // Two turns, one slide, then a wrist: the layout of the 1969 Stanford arm. Limits are examples.
    arm('stanford', 'Stanford-type arm', 'Examples', [
      ['R', 0, -90, 0.412,   0,  20, -170, 170],
      ['R', 0,  90, 0.154,   0, -50, -125, 125],
      ['P', 0,   0, 0,     -90, 0.3, 0.15, 0.6],
      ['R', 0, -90, 0,       0,  10, -170, 170],
      ['R', 0,  90, 0,       0,  40, -110, 110],
      ['R', 0,   0, 0.1,     0,   0, -180, 180],
    ]),
  ];
})();
