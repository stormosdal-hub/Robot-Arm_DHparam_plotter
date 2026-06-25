// Workspace Dot Cloud - generic FK sampler aligned with the live TCP model.

(function() {
  var state = DH.state;
  var WS_PRIMES = [2, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31, 37];

  function halton(index, base) {
    var f = 1;
    var r = 0;
    while (index > 0) {
      f /= base;
      r += f * (index % base);
      index = Math.floor(index / base);
    }
    return r;
  }

  function sampleTheta(joint, jointIndex, sampleIndex, sampleCount) {
    if (sampleIndex === 0) return joint.theta;
    if (sampleCount <= 1) return 0.5 * (joint.minTheta + joint.maxTheta);
    var t = halton(sampleIndex, WS_PRIMES[jointIndex % WS_PRIMES.length]);
    return joint.minTheta + t * (joint.maxTheta - joint.minTheta);
  }

  function buildSampleJoints(joints, sampleIndex, sampleCount) {
    var sampled = new Array(joints.length);
    for (var i = 0; i < joints.length; i++) {
      sampled[i] = {
        a: joints[i].a,
        alpha: joints[i].alpha,
        d: joints[i].d,
        theta: sampleTheta(joints[i], i, sampleIndex, sampleCount),
      };
    }
    return sampled;
  }

  function sampleTCPPosition(joints, sampleIndex, sampleCount, tcpOffset) {
    var sampledJoints = buildSampleJoints(joints, sampleIndex, sampleCount);
    var chain = DH.fkChain(sampledJoints);
    var tcpMatrix = chain[chain.length - 1].clone().multiply(tcpOffset);
    return DH.matPos(tcpMatrix);
  }

  function* wsGenerateSamples(joints, sampleCount) {
    var tcpOffset = DH.getTCPOffsetMatrix();
    var positions = new Float32Array(sampleCount * 3);
    for (var i = 0; i < sampleCount; i++) {
      var pos = sampleTCPPosition(joints, i, sampleCount, tcpOffset);
      positions[i * 3] = pos[0];
      positions[i * 3 + 1] = pos[1];
      positions[i * 3 + 2] = pos[2];
      if ((i + 1) % 64 === 0 && i + 1 < sampleCount) {
        yield { progress: (i + 1) / sampleCount, positions: null };
      }
    }
    yield { progress: 1, positions: positions };
  }

  function resetWorkspaceUI() {
    var btn = document.getElementById('wsComputeBtn');
    var layerInfo = document.getElementById('wsLayerInfo');
    if (btn) btn.disabled = false;
    if (layerInfo) layerInfo.style.display = 'none';
    state.wsComputing = false;
  }

  DH.requestWorkspaceRefresh = function() {
    if (!state.settings.showWorkspace) return;
    if (state.wsRefreshTimer) clearTimeout(state.wsRefreshTimer);
    state.wsRefreshTimer = setTimeout(function() {
      state.wsRefreshTimer = null;
      DH.computeWorkspace();
    }, 150);
  };

  DH.clearWorkspaceCloud = function() {
    if (state.wsPointsMesh) {
      DH.scene.remove(state.wsPointsMesh);
      state.wsPointsMesh.geometry.dispose();
      state.wsPointsMesh.material.dispose();
      state.wsPointsMesh = null;
    }
  };

  DH.clearWorkspaceData = function() {
    state.wsComputeToken++;
    if (state.wsRefreshTimer) {
      clearTimeout(state.wsRefreshTimer);
      state.wsRefreshTimer = null;
    }
    DH.clearWorkspaceCloud();
    state.wsRawPositions = null;
    state.wsRadii = null;
    state.wsRadiusMin = 0;
    state.wsRadiusMax = 1;
    resetWorkspaceUI();
  };

  DH.buildWorkspaceCloud = function(positionsF32, radiusFilter) {
    DH.clearWorkspaceCloud();
    var totalPts = positionsF32.length / 3;
    var layerInfo = document.getElementById('wsLayerInfo');
    if (totalPts === 0) {
      if (layerInfo) {
        layerInfo.style.display = 'block';
        layerInfo.textContent = 'No sampled points';
      }
      return 0;
    }

    var indices = [];
    if (radiusFilter) {
      var lo = radiusFilter.center - radiusFilter.halfBand;
      var hi = radiusFilter.center + radiusFilter.halfBand;
      for (var i = 0; i < totalPts; i++) {
        if (state.wsRadii[i] >= lo && state.wsRadii[i] <= hi) indices.push(i);
      }
    } else {
      for (var j = 0; j < totalPts; j++) indices.push(j);
    }

    var numPts = indices.length;
    if (numPts === 0) {
      if (layerInfo) {
        layerInfo.style.display = 'block';
        layerInfo.textContent = '0 / ' + totalPts.toLocaleString() + ' pts visible';
      }
      return 0;
    }

    var displayPos = new Float32Array(numPts * 3);
    var colors = new Float32Array(numPts * 3);

    var zMin = Infinity;
    var zMax = -Infinity;
    for (var k = 0; k < totalPts; k++) {
      var rz = positionsF32[k * 3 + 2];
      if (rz < zMin) zMin = rz;
      if (rz > zMax) zMax = rz;
    }
    var zRange = (zMax - zMin) || 0.001;

    for (var m = 0; m < numPts; m++) {
      var index = indices[m];
      var rx = positionsF32[index * 3];
      var ry = positionsF32[index * 3 + 1];
      var rzWorld = positionsF32[index * 3 + 2];
      displayPos[m * 3] = rx;
      displayPos[m * 3 + 1] = rzWorld;
      displayPos[m * 3 + 2] = -ry;
      var t = (rzWorld - zMin) / zRange;
      var col = DH.plasmaColor(t);
      colors[m * 3] = col[0];
      colors[m * 3 + 1] = col[1];
      colors[m * 3 + 2] = col[2];
    }

    var geo = new THREE.BufferGeometry();
    geo.setAttribute('position', new THREE.BufferAttribute(displayPos, 3));
    geo.setAttribute('color', new THREE.BufferAttribute(colors, 3));

    var mat = new THREE.PointsMaterial({
      size: state.settings.wsDotSize * 0.003,
      vertexColors: true,
      sizeAttenuation: true,
      transparent: true,
      opacity: state.settings.wsOpacity,
      depthWrite: false,
    });
    state.wsPointsMesh = new THREE.Points(geo, mat);
    DH.scene.add(state.wsPointsMesh);

    if (layerInfo) {
      if (radiusFilter) {
        layerInfo.style.display = 'block';
        layerInfo.textContent = numPts.toLocaleString() + ' / ' + totalPts.toLocaleString() + ' pts visible';
      } else {
        layerInfo.style.display = 'none';
      }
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
    }
  };

  DH.computeWorkspace = function() {
    var joints = state.joints;
    var settings = state.settings;
    var sampleCount = Math.max(128, Math.round(Math.pow(settings.wsResolution, 3)));

    var myToken = ++state.wsComputeToken;
    state.wsComputing = true;

    var btn = document.getElementById('wsComputeBtn');
    var st = document.getElementById('wsStatus');
    btn.disabled = true;
    st.style.display = 'block';
    st.className = 'ws-status computing';
    st.textContent = 'Computing...';

    var t0 = performance.now();
    var gen = wsGenerateSamples(joints, sampleCount);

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
          var x = val.positions[i * 3];
          var y = val.positions[i * 3 + 1];
          var z = val.positions[i * 3 + 2];
          var r = Math.sqrt(x * x + y * y + z * z);
          state.wsRadii[i] = r;
          if (r < state.wsRadiusMin) state.wsRadiusMin = r;
          if (r > state.wsRadiusMax) state.wsRadiusMax = r;
        }

        var radiusSlider = document.getElementById('wsRadius');
        var radiusSpan = state.wsRadiusMax - state.wsRadiusMin;
        var sliderStep = Math.max(radiusSpan / 200, 0.0005);
        var mid = state.wsRadiusMin + radiusSpan / 2;
        radiusSlider.min = state.wsRadiusMin.toFixed(4);
        radiusSlider.max = state.wsRadiusMax.toFixed(4);
        radiusSlider.step = sliderStep.toFixed(4);
        radiusSlider.value = mid;
        document.getElementById('wsRadiusVal').textContent = mid.toFixed(3) + ' m';

        DH.refreshWorkspaceDisplay();

        st.className = 'ws-status done';
        st.textContent = numPts.toLocaleString() + ' pts \u00b7 ' + elapsed + 's \u00b7 ' + sampleCount.toLocaleString() + ' samples';
        resetWorkspaceUI();
      } else {
        st.textContent = 'Computing... ' + (val.progress * 100).toFixed(0) + '%';
        requestAnimationFrame(step);
      }
    }

    requestAnimationFrame(step);
  };
})();
