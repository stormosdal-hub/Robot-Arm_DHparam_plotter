// ═══════════════════════════════════════════════════════════
//  DH Kinematics Math
// ═══════════════════════════════════════════════════════════

// Base rotation: DH frame (Z-up) → Three.js display frame (Y-up)
DH.BASE_ROT = new THREE.Matrix4().makeRotationX(-Math.PI / 2);

DH.dhMatrix = function(a, alphaDeg, d, thetaDeg) {
  var th = thetaDeg * DH.DEG2RAD, al = alphaDeg * DH.DEG2RAD;
  var ct = Math.cos(th), st = Math.sin(th), ca = Math.cos(al), sa = Math.sin(al);
  return new THREE.Matrix4().set(
    ct, -st*ca,  st*sa, a*ct,
    st,  ct*ca, -ct*sa, a*st,
    0,   sa,     ca,    d,
    0,   0,      0,     1
  );
};

// What goes into the DH matrix. A rotating joint adds its value to theta, a sliding one to d.
DH.dhTheta = function(joint) {
  return (joint.offset || 0) + (DH.isSliding(joint) ? 0 : joint.theta);
};
DH.dhD = function(joint) {
  return joint.d + (DH.isSliding(joint) ? joint.theta : 0);
};

DH.fkChain = function(jts) {
  var out = [new THREE.Matrix4().identity()];
  var T = new THREE.Matrix4().identity();
  for (var i = 0; i < jts.length; i++) {
    var j = jts[i];
    T.multiply(DH.dhMatrix(j.a, j.alpha, DH.dhD(j), DH.dhTheta(j)));
    out.push(T.clone());
  }
  return out;
};

DH.matPos = function(m) {
  var e = m.elements;
  return [e[12], e[13], e[14]];
};

// 3x4 pose as [r00 r01 r02 x  r10 r11 r12 y  r20 r21 r22 z]
DH.matToRowMajor = function(m) {
  var e = m.elements;
  return [e[0], e[4], e[8], e[12], e[1], e[5], e[9], e[13], e[2], e[6], e[10], e[14]];
};

DH.matToEulerZYX = function(m) {
  var e = m.elements;
  var r00 = e[0], r10 = e[1], r20 = e[2];
  var r21 = e[6], r22 = e[10];
  var r01 = e[4], r11 = e[5];

  var pitch, roll, yaw;
  if (Math.abs(r20) < 0.99999) {
    pitch = Math.asin(-r20);
    roll = Math.atan2(r21, r22);
    yaw = Math.atan2(r10, r00);
  } else {
    pitch = r20 < 0 ? Math.PI / 2 : -Math.PI / 2;
    roll = 0;
    yaw = Math.atan2(-r01, r11);
  }
  return [roll * DH.RAD2DEG, pitch * DH.RAD2DEG, yaw * DH.RAD2DEG];
};

DH.eulerToMatrix = function(rollDeg, pitchDeg, yawDeg) {
  var r = rollDeg * DH.DEG2RAD, p = pitchDeg * DH.DEG2RAD, y = yawDeg * DH.DEG2RAD;
  var cr = Math.cos(r), sr = Math.sin(r);
  var cp = Math.cos(p), sp = Math.sin(p);
  var cy = Math.cos(y), sy = Math.sin(y);
  return new THREE.Matrix4().set(
    cy*cp,  cy*sp*sr - sy*cr,  cy*sp*cr + sy*sr, 0,
    sy*cp,  sy*sp*sr + cy*cr,  sy*sp*cr - cy*sr, 0,
    -sp,    cp*sr,             cp*cr,             0,
    0,      0,                 0,                 1
  );
};

DH.getRotationMatrix = function(m) {
  return new THREE.Matrix4().extractRotation(m);
};

DH.composeLocalToolRotation = function(toolXDeg, toolYDeg, toolZDeg) {
  return new THREE.Matrix4()
    .makeRotationX(toolXDeg * DH.DEG2RAD)
    .multiply(new THREE.Matrix4().makeRotationY(toolYDeg * DH.DEG2RAD))
    .multiply(new THREE.Matrix4().makeRotationZ(toolZDeg * DH.DEG2RAD));
};

DH.getTaskTargetOrientationMatrix = function() {
  var tt = DH.state.taskTarget;
  if (DH.state.settings.taskOrientationMode === 'world') {
    return DH.eulerToMatrix(tt.roll, tt.pitch, tt.yaw);
  }
  return DH.state.taskBaseOrientation.clone().multiply(
    DH.composeLocalToolRotation(tt.toolX, tt.toolY, tt.toolZ)
  );
};

DH.getTaskTargetMatrix = function() {
  var tt = DH.state.taskTarget;
  var target = DH.getTaskTargetOrientationMatrix();
  target.setPosition(tt.x, tt.y, tt.z);
  return target;
};

DH.quaternionToRotationVector = function(q) {
  var quat = q.clone().normalize();
  if (quat.w < 0) {
    quat.x *= -1;
    quat.y *= -1;
    quat.z *= -1;
    quat.w *= -1;
  }

  var vNorm = Math.sqrt(quat.x * quat.x + quat.y * quat.y + quat.z * quat.z);
  if (vNorm < 1e-9) {
    return [2 * quat.x, 2 * quat.y, 2 * quat.z];
  }

  var angle = 2 * Math.atan2(vNorm, quat.w);
  return [
    (quat.x / vNorm) * angle,
    (quat.y / vNorm) * angle,
    (quat.z / vNorm) * angle,
  ];
};

DH.rotationVectorFromMatrices = function(targetRot, currentRot) {
  var targetQ = new THREE.Quaternion().setFromRotationMatrix(targetRot);
  var currentQ = new THREE.Quaternion().setFromRotationMatrix(currentRot);
  var qErr = targetQ.multiply(currentQ.invert());
  return DH.quaternionToRotationVector(qErr);
};

// Returns the TCP offset as a 4×4 matrix in the EE local frame.
// Post-multiply onto the last FK transform to get the TCP world transform.
DH.getTCPOffsetMatrix = function() {
  var t = DH.state.tcp;
  var M = DH.eulerToMatrix(t.roll, t.pitch, t.yaw);
  M.setPosition(t.x, t.y, t.z);
  return M;
};

DH.runSelfChecks = function() {
  function approx(a, b, eps) {
    return Math.abs(a - b) <= eps;
  }

  function warn(name, details) {
    console.warn('[DH self-check]', name, details || '');
  }

  var identity = DH.dhMatrix(0, 0, 0, 0).elements;
  if (!approx(identity[0], 1, 1e-9) || !approx(identity[5], 1, 1e-9) ||
      !approx(identity[10], 1, 1e-9) || !approx(identity[12], 0, 1e-9)) {
    warn('dhMatrix identity mismatch');
  }

  var testEuler = [25, -30, 40];
  var roundTrip = DH.matToEulerZYX(DH.eulerToMatrix(testEuler[0], testEuler[1], testEuler[2]));
  if (!approx(roundTrip[0], testEuler[0], 1e-6) ||
      !approx(roundTrip[1], testEuler[1], 1e-6) ||
      !approx(roundTrip[2], testEuler[2], 1e-6)) {
    warn('Euler round-trip mismatch', { expected: testEuler, got: roundTrip });
  }

  var testChain = DH.fkChain([{ a: 0.1, alpha: 0, d: 0.2, theta: 90 }]);
  var endPos = DH.matPos(testChain[testChain.length - 1]);
  if (!approx(endPos[0], 0, 1e-6) || !approx(endPos[1], 0.1, 1e-6) || !approx(endPos[2], 0.2, 1e-6)) {
    warn('FK translation mismatch', endPos);
  }

  var slideChain = DH.fkChain([{ type: 'P', a: 0.1, alpha: 0, d: 0.2, offset: 90, theta: 0.05 }]);
  var slidePos = DH.matPos(slideChain[1]);
  if (!approx(slidePos[0], 0, 1e-6) || !approx(slidePos[1], 0.1, 1e-6) || !approx(slidePos[2], 0.25, 1e-6)) {
    warn('Sliding joint FK mismatch', slidePos);
  }
};
