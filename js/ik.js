// ═══════════════════════════════════════════════════════════
//  Numerical IK — Damped Least-Squares Jacobian
// ═══════════════════════════════════════════════════════════

(function() {
  var state = DH.state, app = DH.app;

  function collectJointLimitHits(joints) {
    var eps = 0.05;
    var hits = [];
    for (var i = 0; i < joints.length; i++) {
      var joint = joints[i];
      if (Math.abs(joint.theta - joint.maxTheta) <= eps) {
        hits.push({ jointIndex: i, bound: 'max' });
      } else if (Math.abs(joint.theta - joint.minTheta) <= eps) {
        hits.push({ jointIndex: i, bound: 'min' });
      }
    }
    return hits;
  }

  function computeJacobian(jts) {
    var n = jts.length;
    var J = [];
    for (var i = 0; i < 6; i++) J.push(new Float64Array(n));

    var eps = 1e-5;
    var tcpOff = DH.getTCPOffsetMatrix();
    var T0 = DH.fkChain(jts);
    var eeT0 = T0[T0.length - 1].clone().multiply(tcpOff);
    var p0 = DH.matPos(eeT0);
    var rot0 = DH.getRotationMatrix(eeT0);

    for (var j = 0; j < n; j++) {
      var saved = jts[j].theta;
      jts[j].theta = saved + eps;

      var Tp = DH.fkChain(jts);
      var eeTp = Tp[Tp.length - 1].clone().multiply(tcpOff);
      var pp = DH.matPos(eeTp);
      var rotP = DH.getRotationMatrix(eeTp);
      var rotDelta = DH.rotationVectorFromMatrices(rotP, rot0);

      J[0][j] = (pp[0] - p0[0]) / (eps * DH.DEG2RAD);
      J[1][j] = (pp[1] - p0[1]) / (eps * DH.DEG2RAD);
      J[2][j] = (pp[2] - p0[2]) / (eps * DH.DEG2RAD);
      J[3][j] = rotDelta[0] / (eps * DH.DEG2RAD);
      J[4][j] = rotDelta[1] / (eps * DH.DEG2RAD);
      J[5][j] = rotDelta[2] / (eps * DH.DEG2RAD);

      jts[j].theta = saved;
    }
    return J;
  }

  function solveLinear(A, b, n) {
    var M = [];
    for (var i = 0; i < n; i++) {
      M.push(new Float64Array(n + 1));
      for (var jj = 0; jj < n; jj++) M[i][jj] = A[i][jj];
      M[i][n] = b[i];
    }
    // Bug #1 fix: renamed inner loop variables to avoid var-hoisting shadow
    for (var col = 0; col < n; col++) {
      var maxRow = col, maxVal = Math.abs(M[col][col]);
      for (var pRow = col + 1; pRow < n; pRow++) {
        if (Math.abs(M[pRow][col]) > maxVal) { maxVal = Math.abs(M[pRow][col]); maxRow = pRow; }
      }
      if (maxVal < 1e-12) return null;
      if (maxRow !== col) { var tmp = M[col]; M[col] = M[maxRow]; M[maxRow] = tmp; }
      for (var eRow = col + 1; eRow < n; eRow++) {
        var factor = M[eRow][col] / M[col][col];
        for (var kk = col; kk <= n; kk++) M[eRow][kk] -= factor * M[col][kk];
      }
    }
    var x = new Float64Array(n);
    for (var bRow = n - 1; bRow >= 0; bRow--) {
      x[bRow] = M[bRow][n];
      for (var sj = bRow + 1; sj < n; sj++) x[bRow] -= M[bRow][sj] * x[sj];
      x[bRow] /= M[bRow][bRow];
    }
    return x;
  }

  function solveIK(targetPos, targetRot, maxIter, tolerance) {
    var joints = state.joints;
    var n = joints.length;
    if (n === 0) return;

    var lambda = 0.5;
    var posWeight = 1.0, oriWeight = 0.3;
    var W = [posWeight, posWeight, posWeight, oriWeight, oriWeight, oriWeight];
    var useOri = n >= 6;
    var taskDim = useOri ? 6 : 3;

    for (var iter = 0; iter < maxIter; iter++) {
      var T = DH.fkChain(joints);
      var eeT = T[T.length - 1].clone().multiply(DH.getTCPOffsetMatrix());
      var eePos = DH.matPos(eeT);
      var eeRot = DH.getRotationMatrix(eeT);

      // Bug #2 fix: compute raw (unweighted) errors first for convergence checking
      var rawErr = new Float64Array(6);
      rawErr[0] = targetPos[0] - eePos[0];
      rawErr[1] = targetPos[1] - eePos[1];
      rawErr[2] = targetPos[2] - eePos[2];

      if (useOri) {
        var rotErr = DH.rotationVectorFromMatrices(targetRot, eeRot);
        rawErr[3] = rotErr[0];
        rawErr[4] = rotErr[1];
        rawErr[5] = rotErr[2];
      }

      // Raw errors used for convergence — unaffected by weights
      var posErr = Math.sqrt(rawErr[0]*rawErr[0] + rawErr[1]*rawErr[1] + rawErr[2]*rawErr[2]);
      var oriErr = 0;
      if (useOri) oriErr = Math.sqrt(rawErr[3]*rawErr[3] + rawErr[4]*rawErr[4] + rawErr[5]*rawErr[5]);

      if (posErr < tolerance && oriErr < tolerance * 2) {
        state.ikConverged = true;
        state.ikError = posErr;
        state.ikOriError = oriErr;
        state.ikLimitHits = [];
        return;
      }

      // Weighted error vector passed to the solver
      var err = new Float64Array(taskDim);
      for (var i = 0; i < taskDim; i++) err[i] = rawErr[i] * W[i];

      // Bug #3 note: Jacobian is computed in m/deg for position rows.
      // dTheta below is multiplied by RAD2DEG to produce degree deltas — units cancel correctly.
      var J = computeJacobian(joints);
      for (var i = 0; i < taskDim; i++)
        for (var j = 0; j < n; j++) J[i][j] *= W[i];

      var JJt = [];
      for (var i = 0; i < taskDim; i++) {
        JJt.push(new Float64Array(taskDim));
        for (var j = 0; j < taskDim; j++) {
          var sum = 0;
          for (var k = 0; k < n; k++) sum += J[i][k] * J[j][k];
          JJt[i][j] = sum + (i === j ? lambda * lambda : 0);
        }
      }

      var y = solveLinear(JJt, err, taskDim);
      if (!y) {
        state.ikConverged = false;
        state.ikError = posErr;
        state.ikOriError = oriErr;
        state.ikLimitHits = collectJointLimitHits(joints);
        return;
      }

      var dTheta = new Float64Array(n);
      for (var j = 0; j < n; j++) {
        var sum = 0;
        for (var i = 0; i < taskDim; i++) sum += J[i][j] * y[i];
        dTheta[j] = sum * DH.RAD2DEG;
      }

      var maxStep = 5.0, maxDT = 0;
      for (var j = 0; j < n; j++) maxDT = Math.max(maxDT, Math.abs(dTheta[j]));
      var scale = maxDT > maxStep ? maxStep / maxDT : 1.0;

      for (var j = 0; j < n; j++) {
        joints[j].theta += dTheta[j] * scale;
        joints[j].theta = Math.max(joints[j].minTheta, Math.min(joints[j].maxTheta, joints[j].theta));
      }
    }

    // Final error
    var Tfin = DH.fkChain(joints);
    var eeTfin = Tfin[Tfin.length - 1].clone().multiply(DH.getTCPOffsetMatrix());
    var eePosF = DH.matPos(eeTfin);
    state.ikError = Math.sqrt(
      Math.pow(targetPos[0]-eePosF[0],2) + Math.pow(targetPos[1]-eePosF[1],2) + Math.pow(targetPos[2]-eePosF[2],2)
    );
    var finalOriErr = 0;
    if (n >= 6) {
      var eeRotF = DH.getRotationMatrix(eeTfin);
      var finalRotErr = DH.rotationVectorFromMatrices(targetRot, eeRotF);
      finalOriErr = Math.sqrt(
        finalRotErr[0] * finalRotErr[0] +
        finalRotErr[1] * finalRotErr[1] +
        finalRotErr[2] * finalRotErr[2]
      );
    }
    state.ikConverged = state.ikError < tolerance * 10 && finalOriErr < tolerance * 20;
    state.ikOriError = finalOriErr;
    state.ikLimitHits = state.ikConverged ? [] : collectJointLimitHits(joints);
  }

  DH.runIK = function() {
    var tt = state.taskTarget;
    solveIK([tt.x, tt.y, tt.z], DH.getTaskTargetOrientationMatrix(), 100, 0.0005);
    for (var i = 0; i < state.joints.length; i++) app.syncJointUI(i);
    app.updateIKStatus();
    app.rebuildArm();
  };
})();
