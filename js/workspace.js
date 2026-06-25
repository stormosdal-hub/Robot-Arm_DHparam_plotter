// ═══════════════════════════════════════════════════════════
//  Workspace Dot Cloud — Pieper's Condition Sampler
// ═══════════════════════════════════════════════════════════

(function() {
  var state = DH.state;

  // ── Row-major flat-array math (independent of Three.js) ──

  function wsDHTransform(a, alphaDeg, d, thetaDeg) {
    var alpha = alphaDeg * DH.DEG2RAD, theta = thetaDeg * DH.DEG2RAD;
    var ca = Math.cos(alpha), sa = Math.sin(alpha);
    var ct = Math.cos(theta), st = Math.sin(theta);
    return [
      ct, -st*ca,  st*sa, a*ct,
      st,  ct*ca, -ct*sa, a*st,
      0,      sa,     ca,    d,
      0,       0,      0,    1,
    ];
  }

  function wsMat4Mul(A, B) {
    var R = new Float64Array(16);
    for (var r = 0; r < 4; r++)
      for (var c = 0; c < 4; c++) {
        var s = 0;
        for (var k = 0; k < 4; k++) s += A[r*4+k] * B[k*4+c];
        R[r*4+c] = s;
      }
    return R;
  }

  function wsFKPartial(jointAngles, dhParams, upTo) {
    var T = [1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1];
    for (var i = 0; i <= upTo; i++) {
      T = wsMat4Mul(T, wsDHTransform(dhParams[i][0], dhParams[i][1], dhParams[i][2], jointAngles[i]));
    }
    return T;
  }

  function wsRot3(T) { return [T[0],T[1],T[2], T[4],T[5],T[6], T[8],T[9],T[10]]; }
  function wsMat3T(M) { return [M[0],M[3],M[6], M[1],M[4],M[7], M[2],M[5],M[8]]; }

  function wsMat3Mul(A, B) {
    var R = new Float64Array(9);
    for (var r = 0; r < 3; r++)
      for (var c = 0; c < 3; c++)
        R[r*3+c] = A[r*3]*B[c] + A[r*3+1]*B[3+c] + A[r*3+2]*B[6+c];
    return R;
  }

  function wsNormAngle(a) {
    return ((a + Math.PI) % (2*Math.PI) + 2*Math.PI) % (2*Math.PI) - Math.PI;
  }

  function wsZYZEulerAngles(R) {
    var solutions = [];
    var signs = [1, -1];
    for (var si = 0; si < 2; si++) {
      var sign = signs[si];
      var r20 = R[6], r21 = R[7], r22 = R[8];
      var r02 = R[2], r12 = R[5], r00 = R[0], r01 = R[1];
      var beta = Math.atan2(sign * Math.sqrt(r20*r20 + r21*r21), r22);
      var alpha, gamma;
      if (Math.abs(Math.sin(beta)) < 1e-10) {
        alpha = 0;
        gamma = Math.atan2(-sign * r01, r00);
      } else {
        alpha = Math.atan2(sign * r12, sign * r02);
        gamma = Math.atan2(sign * r21, -sign * r20);
      }
      solutions.push([alpha, beta, gamma]);
    }
    return solutions;
  }

  function wsWristInLimits(R03_3x3, Rdesired_3x3, limitsRad) {
    var R03T = wsMat3T(R03_3x3);
    var R36 = wsMat3Mul(R03T, Rdesired_3x3);
    var sols = wsZYZEulerAngles(R36);
    for (var si = 0; si < sols.length; si++) {
      var a = wsNormAngle(sols[si][0]), b = wsNormAngle(sols[si][1]), g = wsNormAngle(sols[si][2]);
      if (a >= limitsRad[0][0] && a <= limitsRad[0][1] &&
          b >= limitsRad[1][0] && b <= limitsRad[1][1] &&
          g >= limitsRad[2][0] && g <= limitsRad[2][1]) return true;
    }
    return false;
  }

  // ── Generator ──
  function* wsGenerateSamples(dhParams, jointLimits, nSamples, Rd) {
    // Bug #4 fix: guard against being called with fewer than 6 joints
    if (dhParams.length < 6 || jointLimits.length < 6) {
      yield { progress: 1, positions: new Float32Array(0) };
      return;
    }

    var d4 = dhParams.length >= 4 ? dhParams[3][2] : 0;
    var d6 = dhParams.length >= 6 ? dhParams[5][2] : 0;
    var appX = Rd[2], appY = Rd[5], appZ = Rd[8];

    var wristLimsRad = [];
    for (var j = 3; j < 6; j++)
      wristLimsRad.push([jointLimits[j][0] * DH.DEG2RAD, jointLimits[j][1] * DH.DEG2RAD]);

    var ranges = [];
    for (var j = 0; j < 3; j++) {
      var arr = [], lo = jointLimits[j][0], hi = jointLimits[j][1];
      for (var k = 0; k < nSamples; k++) arr.push(lo + k * (hi - lo) / (nSamples - 1));
      ranges.push(arr);
    }

    var total = nSamples * nSamples * nSamples;
    var positions = [];
    var count = 0;

    for (var i0 = 0; i0 < ranges[0].length; i0++) {
      var q0 = ranges[0][i0];
      for (var i1 = 0; i1 < ranges[1].length; i1++) {
        var q1 = ranges[1][i1];
        for (var i2 = 0; i2 < ranges[2].length; i2++) {
          var q2 = ranges[2][i2];
          var T03 = wsFKPartial([q0, q1, q2, 0, 0, 0], dhParams, 2);
          var R03 = wsRot3(T03);
          if (wsWristInLimits(R03, Rd, wristLimsRad)) {
            var z3x = R03[2], z3y = R03[5], z3z = R03[8];
            var wcX = T03[3]  + d4 * z3x;
            var wcY = T03[7]  + d4 * z3y;
            var wcZ = T03[11] + d4 * z3z;
            positions.push(wcX + d6 * appX, wcY + d6 * appY, wcZ + d6 * appZ);
          }
          count++;
        }
      }
      yield { progress: count / total, positions: null };
    }
    yield { progress: 1, positions: new Float32Array(positions) };
  }

  // ── Point Cloud ──

  DH.clearWorkspaceCloud = function() {
    if (state.wsPointsMesh) {
      DH.scene.remove(state.wsPointsMesh);
      state.wsPointsMesh.geometry.dispose();
      state.wsPointsMesh.material.dispose();
      state.wsPointsMesh = null;
    }
  };

  DH.clearWorkspaceData = function() {
    DH.clearWorkspaceCloud();
    state.wsRawPositions = null;
    state.wsRadii = null;
  };

  DH.buildWorkspaceCloud = function(positionsF32, radiusFilter) {
    DH.clearWorkspaceCloud();
    var totalPts = positionsF32.length / 3;
    if (totalPts === 0) return;

    var indices = [];
    if (radiusFilter) {
      var lo = radiusFilter.center - radiusFilter.halfBand;
      var hi = radiusFilter.center + radiusFilter.halfBand;
      for (var i = 0; i < totalPts; i++)
        if (state.wsRadii[i] >= lo && state.wsRadii[i] <= hi) indices.push(i);
    } else {
      for (var i = 0; i < totalPts; i++) indices.push(i);
    }

    var numPts = indices.length;
    if (numPts === 0) return;

    var displayPos = new Float32Array(numPts * 3);
    var colors = new Float32Array(numPts * 3);

    var zMin = Infinity, zMax = -Infinity;
    for (var i = 0; i < totalPts; i++) {
      var rz = positionsF32[i*3+2];
      if (rz < zMin) zMin = rz;
      if (rz > zMax) zMax = rz;
    }
    var zRange = (zMax - zMin) || 0.001;

    for (var k = 0; k < numPts; k++) {
      var i = indices[k];
      var rx = positionsF32[i*3], ry = positionsF32[i*3+1], rz = positionsF32[i*3+2];
      displayPos[k*3]   = rx;
      displayPos[k*3+1] = rz;
      displayPos[k*3+2] = -ry;
      var t = (rz - zMin) / zRange;
      var col = DH.plasmaColor(t);
      colors[k*3] = col[0]; colors[k*3+1] = col[1]; colors[k*3+2] = col[2];
    }

    var geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(displayPos, 3));
    geo.setAttribute('color', new THREE.BufferAttribute(colors, 3));

    var mat = new THREE.PointsMaterial({
      size: state.settings.wsDotSize * 0.003,
      vertexColors: true, sizeAttenuation: true,
      transparent: true, opacity: state.settings.wsOpacity, depthWrite: false,
    });
    state.wsPointsMesh = new THREE.Points(geo, mat);
    DH.scene.add(state.wsPointsMesh);

    var layerInfo = document.getElementById('wsLayerInfo');
    if (radiusFilter && layerInfo) {
      layerInfo.style.display = 'block';
      layerInfo.textContent = numPts.toLocaleString() + ' / ' + totalPts.toLocaleString() + ' pts visible';
    }
    return numPts;
  };

  DH.refreshWorkspaceDisplay = function() {
    if (!state.wsRawPositions) return;
    if (state.wsLayered) {
      var radius = parseFloat(document.getElementById('wsRadius').value);
      var band = parseFloat(document.getElementById('wsBand').value);
      DH.buildWorkspaceCloud(state.wsRawPositions, { center: radius, halfBand: band / 2 });
    } else {
      DH.buildWorkspaceCloud(state.wsRawPositions, null);
      var layerInfo = document.getElementById('wsLayerInfo');
      if (layerInfo) layerInfo.style.display = 'none';
    }
  };

  // ── Compute Runner ──

  DH.computeWorkspace = function() {
    var joints = state.joints, settings = state.settings;
    if (joints.length < 6) {
      var st = document.getElementById('wsStatus');
      st.style.display = 'block';
      st.className = 'ws-status error';
      st.textContent = 'Requires 6 joints (spherical wrist)';
      return;
    }

    var myToken = ++state.wsComputeToken;
    state.wsComputing = true;

    var btn = document.getElementById('wsComputeBtn');
    var st = document.getElementById('wsStatus');
    btn.disabled = true;
    st.style.display = 'block';
    st.className = 'ws-status computing';
    st.textContent = 'Computing\u2026';

    var dhArr = joints.map(function(j) { return [j.a, j.alpha, j.d]; });
    var limArr = joints.map(function(j) { return [j.minTheta, j.maxTheta]; });

    var T = DH.fkChain(joints);
    var eeT = T[T.length - 1];
    var eeEls = eeT.elements;
    var Rd = [
      eeEls[0], eeEls[4], eeEls[8],
      eeEls[1], eeEls[5], eeEls[9],
      eeEls[2], eeEls[6], eeEls[10],
    ];

    var n = settings.wsResolution;
    var t0 = performance.now();
    var gen = wsGenerateSamples(dhArr, limArr, n, Rd);

    function step() {
      if (myToken !== state.wsComputeToken) return;
      var batchDeadline = performance.now() + 25;
      var result;
      while (performance.now() < batchDeadline) {
        result = gen.next();
        if (result.done || result.value.positions) break;
      }
      var val = result.value;

      if (val.positions) {
        var elapsed = ((performance.now() - t0) / 1000).toFixed(2);
        var numPts = val.positions.length / 3;

        state.wsRawPositions = val.positions;
        state.wsRadii = new Float32Array(numPts);
        state.wsRadiusMin = Infinity;
        state.wsRadiusMax = 0;
        for (var i = 0; i < numPts; i++) {
          var x = val.positions[i*3], y = val.positions[i*3+1], z = val.positions[i*3+2];
          var r = Math.sqrt(x*x + y*y + z*z);
          state.wsRadii[i] = r;
          if (r < state.wsRadiusMin) state.wsRadiusMin = r;
          if (r > state.wsRadiusMax) state.wsRadiusMax = r;
        }

        var radiusSlider = document.getElementById('wsRadius');
        radiusSlider.min = state.wsRadiusMin.toFixed(4);
        radiusSlider.max = state.wsRadiusMax.toFixed(4);
        radiusSlider.step = ((state.wsRadiusMax - state.wsRadiusMin) / 200).toFixed(4);
        var mid = (state.wsRadiusMin + state.wsRadiusMax) / 2;
        radiusSlider.value = mid;
        document.getElementById('wsRadiusVal').textContent = mid.toFixed(3) + ' m';

        DH.refreshWorkspaceDisplay();

        st.className = 'ws-status done';
        st.textContent = numPts.toLocaleString() + ' pts \u00b7 ' + elapsed + 's \u00b7 ' + n + '\u00b3';
        btn.disabled = false;
        state.wsComputing = false;
      } else {
        st.textContent = 'Computing\u2026 ' + (val.progress * 100).toFixed(0) + '%';
        requestAnimationFrame(step);
      }
    }
    requestAnimationFrame(step);
  };
})();
