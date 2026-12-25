// ═══════════════════════════════════════════════════════════
//  Inverse Kinematics — Damped Least-Squares with retries
//
//  Uses the same solver as the workspace view (DH.wsEngine.Arm), so a
//  target inside the workspace shape is one this can reach.
//   1. Continue from the current pose, so dragging stays smooth.
//   2. If that gets stuck, try other elbow / wrist poses and take the
//      one closest to where the arm is now.
//   3. If nothing works, move as near as possible, holding the tool angle.
// ═══════════════════════════════════════════════════════════

(function() {
  var state = DH.state, app = DH.app;
  var POS_TOL = 0.0005, ORI_TOL = 0.002;      // metres, radians
  var RETRIES = 60, TWO_PI = Math.PI * 2;
  var PRIMES = [2, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31, 37];

  function collectJointLimitHits(joints) {
    var hits = [];
    for (var i = 0; i < joints.length; i++) {
      var joint = joints[i];
      var eps = DH.isSliding(joint) ? 0.0005 : 0.05;
      if (Math.abs(joint.theta - joint.maxTheta) <= eps) {
        hits.push({ jointIndex: i, bound: 'max' });
      } else if (Math.abs(joint.theta - joint.minTheta) <= eps) {
        hits.push({ jointIndex: i, bound: 'min' });
      }
    }
    return hits;
  }

  function halton(index, base) {
    var f = 1, r = 0;
    while (index > 0) { f /= base; r += f * (index % base); index = Math.floor(index / base); }
    return r;
  }

  function randomPose(arm, index, q) {         // evenly spread and repeatable
    for (var i = 0; i < arm.n; i++) {
      q[i] = arm.lo[i] + halton(index, PRIMES[i % PRIMES.length]) * (arm.hi[i] - arm.lo[i]);
    }
  }

  function reach(arm, q, t, rot, mode) {
    if (!arm.solve(q, t.x, t.y, t.z, rot, mode, POS_TOL, ORI_TOL, 60, true)) return false;
    var fine = Float64Array.from(q);           // polish; keep it only if it lands
    if (arm.solve(fine, t.x, t.y, t.z, rot, mode, 1e-6, 1e-5, 8, true)) q.set(fine);
    return true;
  }

  // Joints with a full turn or more of range: use the turn nearest to where the joint is now
  function nearestTurn(arm, q, from) {
    for (var i = 0; i < arm.n; i++) {
      if (!arm.free[i]) continue;
      var v = q[i] + TWO_PI * Math.round((from[i] - q[i]) / TWO_PI);
      if (v > arm.hi[i]) v -= TWO_PI;
      if (v < arm.lo[i]) v += TWO_PI;
      if (v >= arm.lo[i] && v <= arm.hi[i]) q[i] = v;
    }
  }

  function solveFromOtherPoses(arm, from, t, rot, mode) {
    var best = null, bestMove = Infinity, q = new Float64Array(arm.n);
    for (var s = 1; s <= RETRIES; s++) {
      randomPose(arm, s + 20, q);
      if (!reach(arm, q, t, rot, mode)) continue;
      nearestTurn(arm, q, from);
      var move = 0;
      for (var k = 0; k < arm.n; k++) move = Math.max(move, Math.abs(q[k] - from[k]));
      if (move < bestMove) { bestMove = move; best = Float64Array.from(q); }
    }
    return best;
  }

  // Out of reach: step downhill until it stops improving. Orientation counts extra, so the arm
  // slides along the edge of its workspace instead of tilting the tool.
  function descend(arm, from, t, rot, mode) {
    var q = Float64Array.from(from), trial = new Float64Array(arm.n), cost = Infinity;
    var lever = arm.lever;
    arm.lever = lever * 6;
    arm.damp = 0.2;
    for (var it = 0; it < 80; it++) {
      trial.set(q);
      if (it > 0) arm.solve(trial, t.x, t.y, t.z, rot, mode, 0, 0, 1, true);
      else arm.solve(trial, t.x, t.y, t.z, rot, mode, 0, 0, 0, true);
      var c = arm.posErr * arm.posErr + (mode === 'any' ? 0 : Math.pow(arm.lever * arm.oriErr, 2));
      if (c < cost) {
        var gain = cost - c;
        q.set(trial); cost = c; arm.damp = Math.max(arm.damp * 0.4, 1e-3);
        if (gain < 1e-10) break;
      } else {
        arm.damp *= 5;
        if (arm.damp > 1e4) break;
      }
    }
    arm.lever = lever;
    arm.damp = 0.02;
    return { q: q, cost: Math.sqrt(cost) };
  }

  // Descending from here can end in a dead end, so a few other starts are tried too. One of those
  // is only used when it is clearly nearer; otherwise the arm would twitch while you drag.
  function closest(arm, from, t, rot, mode) {
    var here = descend(arm, from, t, rot, mode), best = here, q = new Float64Array(arm.n);
    for (var s = 1; s <= 16; s++) {
      randomPose(arm, s + 20, q);
      var other = descend(arm, q, t, rot, mode);
      if (other.cost < best.cost) best = other;
    }
    if (best.cost > here.cost * 0.85 - 0.01) return here.q;
    nearestTurn(arm, best.q, from);
    return best.q;
  }

  function solveIK(t, targetMatrix) {
    var joints = state.joints;
    if (joints.length === 0) return;

    var arm = new DH.wsEngine.Arm(joints, DH.matToRowMajor(DH.getTCPOffsetMatrix()));
    var mode = DH.dofCount(joints) >= 6 ? 'exact' : 'any';       // fewer joints cannot hold a full orientation
    var m = DH.matToRowMajor(targetMatrix);
    var rot = [m[0], m[1], m[2], m[4], m[5], m[6], m[8], m[9], m[10]];

    var from = arm.q0, q = Float64Array.from(from);
    state.ikSwitched = false;
    if (reach(arm, q, t, rot, mode)) {
      nearestTurn(arm, q, from);
    } else {
      var other = solveFromOtherPoses(arm, from, t, rot, mode);
      state.ikSwitched = !!other;
      q = other || closest(arm, from, t, rot, mode);
    }

    for (var i = 0; i < joints.length; i++) {
      joints[i].theta = DH.clamp(q[i] / arm.unit[i], joints[i].minTheta, joints[i].maxTheta);
    }

    arm.fk(q);
    state.ikError = Math.hypot(t.x - arm.p[0], t.y - arm.p[1], t.z - arm.p[2]);
    var trace = 0;
    for (var k = 0; k < 9; k++) trace += arm.R[k] * rot[k];
    state.ikOriError = mode === 'exact' ? Math.acos(DH.clamp((trace - 1) / 2, -1, 1)) : 0;
    state.ikConverged = state.ikError <= POS_TOL * 1.01 && state.ikOriError <= ORI_TOL * 1.5;
    state.ikLimitHits = state.ikConverged ? [] : collectJointLimitHits(joints);
  }

  DH.runIK = function() {
    solveIK(state.taskTarget, DH.getTaskTargetOrientationMatrix());
    for (var i = 0; i < state.joints.length; i++) app.syncJointUI(i);
    app.updateIKStatus();
    app.rebuildArm();
  };
})();
