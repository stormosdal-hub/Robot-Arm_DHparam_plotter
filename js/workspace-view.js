// ═══════════════════════════════════════════════════════════
//  Workspace View — slices, shell, travel limits, comparison
//  Draws the field that workspace-engine.js computes.
// ═══════════════════════════════════════════════════════════

(function() {
  var state = DH.state, E = DH.wsEngine;
  var TIGHT = [222, 73, 43], MID = [240, 178, 82], ROOMY = [28, 111, 138];   // near a joint stop → plenty of room
  var EDGE = [16, 62, 82], PIN = [70, 52, 74];
  var COARSE = 26, FRAME_MS = 12, SETTLE_MS = 180;

  var ws = state.ws = { field: null, sig: null, token: 0, busy: false, settle: null, frame: 0, pinned: null,
                        shell: null, side: null, level: null, group: new THREE.Group() };
  ws.group.applyMatrix4(DH.BASE_ROT);            // children are in DH coordinates (Z up)
  DH.scene.add(ws.group);

  function el(id) { return document.getElementById(id); }

  function currentTCP() {
    var T = DH.fkChain(state.joints);
    return T[T.length - 1].multiply(DH.getTCPOffsetMatrix());
  }

  // ── Does the shown field still match the arm? ──

  function signature(tcp) {
    var s = state.settings, e = tcp.elements;
    return {
      fixed: JSON.stringify([
        state.joints.map(function(j) { return [j.type, j.a, j.alpha, j.d, j.offset, j.minTheta, j.maxTheta]; }),
        state.tcp, s.wsMode, s.wsAboveFloor, s.wsDetail,
      ]),
      rot: s.wsMode === 'any' ? [] : s.wsMode === 'spin' ? [e[8], e[9], e[10]]
         : [e[0], e[1], e[2], e[4], e[5], e[6], e[8], e[9], e[10]],
    };
  }

  function sameSignature(a, b) {
    if (!a || !b || a.fixed !== b.fixed) return false;
    for (var i = 0; i < a.rot.length; i++) if (Math.abs(a.rot[i] - b.rot[i]) > 0.012) return false;
    return true;
  }

  // Called at the end of every rebuildArm()
  DH.updateWorkspace = function() {
    if (!state.settings.showWorkspace) return;
    var tcp = currentTCP(), sig = signature(tcp);
    if (!sameSignature(sig, ws.sig)) {
      ws.sig = sig;
      run(COARSE, false);
      clearTimeout(ws.settle);
      ws.settle = setTimeout(function() { run(state.settings.wsDetail, true); }, SETTLE_MS);
    }
    if (ws.field && !ws.frame) ws.frame = requestAnimationFrame(function() {   // at most one redraw per frame
      ws.frame = 0;
      if (!ws.field) return;
      var now = currentTCP();
      drawSlices(now); drawTravel(now);
    });
  };

  function run(detail, final) {
    var token = ++ws.token, s = state.settings;
    var gen = E.compute({
      joints: state.joints, tcp: DH.matToRowMajor(DH.getTCPOffsetMatrix()), mode: s.wsMode, aboveFloor: s.wsAboveFloor,
      detail: detail, seeds: final ? 3000 : 400, roomSweeps: final ? 2 : 1,
    });
    status('computing', final ? 'Refining\u2026' : 'Computing\u2026');
    (function step() {
      if (token !== ws.token) return;
      var until = performance.now() + FRAME_MS, r;
      do { r = gen.next(); } while (!r.done && performance.now() < until);
      if (!r.done) { requestAnimationFrame(step); return; }
      show(r.value, final);
    })();
  }

  function status(kind, text) {
    var st = el('wsStatus');
    st.style.display = text ? 'block' : 'none';
    st.className = 'ws-status ' + kind;
    st.textContent = text;
  }

  function show(field, final) {
    ws.field = field;
    var mesh = E.surface(field);
    field.stats = measure(field, mesh);
    var trimmed = E.withoutSlivers(field);
    field.mesh = trimmed === field ? mesh : E.surface(trimmed);
    drawShell();
    var tcp = currentTCP();
    drawSlices(tcp); drawTravel(tcp); drawStats();
    if (field.count === 0) status('error', emptyReason());
    else if (final) status('done', '');
  }

  function emptyReason() {
    return state.settings.wsMode !== 'any' && DH.dofCount(state.joints) < 6
      ? 'Too few joints to keep that angle and still move around. Try "Any angle".'
      : 'Nothing reachable here';
  }

  function measure(F, mesh) {
    var p = mesh.positions, r = 0, lo = Infinity, hi = -Infinity;
    for (var i = 0; i < p.length; i += 3) {
      r = Math.max(r, Math.hypot(p[i], p[i + 1])); lo = Math.min(lo, p[i + 2]); hi = Math.max(hi, p[i + 2]);
    }
    if (F.aboveFloor) lo = Math.max(0, lo);
    return { volume: mesh.volume, radius: r, zmin: lo, zmax: hi, flat: mesh.volume < 0.3 * F.count * F.h * F.h * F.h };
  }

  function dispose(key) {
    var m = ws[key]; if (!m) return;
    ws.group.remove(m); m.geometry.dispose();
    if (m.material.map) m.material.map.dispose();
    m.material.dispose(); ws[key] = null;
  }

  // ── Shell: faint where you look through it, solid at the silhouette ──

  // Average each vertex value with its neighbours along the mesh edges
  function relax(v, idx, amount, out) {
    var n = v.length / 3, sum = new Float32Array(v.length), cnt = new Uint16Array(n), i, c;
    for (i = 0; i < idx.length; i += 3) for (c = 0; c < 3; c++) {
      var a = idx[i + c], b = idx[i + (c + 1) % 3];
      sum[a*3] += v[b*3]; sum[a*3+1] += v[b*3+1]; sum[a*3+2] += v[b*3+2]; cnt[a]++;
      sum[b*3] += v[a*3]; sum[b*3+1] += v[a*3+1]; sum[b*3+2] += v[a*3+2]; cnt[b]++;
    }
    for (i = 0; i < v.length; i++) { c = cnt[(i / 3) | 0]; out[i] = c ? v[i] + amount * (sum[i] / c - v[i]) : v[i]; }
    return out;
  }

  function shellMesh(mesh, color) {
    var p = new Float32Array(mesh.positions), k;
    for (k = 0; k < 4; k++) { relax(p, mesh.index, 0.5, p); relax(p, mesh.index, -0.52, p); }   // smooth without shrinking
    var g = new THREE.BufferGeometry();
    g.setAttribute('position', new THREE.BufferAttribute(p, 3));
    g.setIndex(new THREE.BufferAttribute(mesh.index, 1));
    g.computeVertexNormals();
    var nrm = g.attributes.normal.array;
    for (k = 0; k < 4; k++) relax(nrm, mesh.index, 0.7, nrm);
    var m = new THREE.Mesh(g, new THREE.ShaderMaterial({
      uniforms: { c: { value: new THREE.Color(color) }, k: { value: state.settings.wsOpacity } },
      vertexShader: 'varying vec3 n,v; void main(){ vec4 p=modelViewMatrix*vec4(position,1.); n=normalMatrix*normal; v=-p.xyz; gl_Position=projectionMatrix*p; }',
      fragmentShader: 'uniform vec3 c; uniform float k; varying vec3 n,v; void main(){ float f=1.-abs(dot(normalize(n),normalize(v))); gl_FragColor=vec4(c, k*(.16+1.5*f*f*f)); }',
      transparent: true, depthWrite: false, side: THREE.DoubleSide,
    }));
    m.renderOrder = 3;
    return m;
  }

  function drawShell() {
    dispose('shell');
    if (!state.settings.wsShell || !state.settings.showWorkspace) return;
    if (ws.field && ws.field.count) { ws.shell = shellMesh(ws.field.mesh, '#1c6f8a'); ws.group.add(ws.shell); }
  }

  // ── Slices ──

  function ramp(t, out) {
    t = Math.min(1, t / 0.6);
    var a = t < 0.5 ? TIGHT : MID, b = t < 0.5 ? MID : ROOMY, k = t < 0.5 ? t * 2 : t * 2 - 1;
    for (var i = 0; i < 3; i++) out[i] = a[i] + (b[i] - a[i]) * k;
    return out;
  }

  // origin + u*U + v*V, u and v in metres. All vectors in DH coordinates.
  function drawSlice(key, origin, U, V, u0, u1, v0, v1) {
    var F = ws.field, W = 384, H = Math.max(16, Math.round(W * (v1 - v0) / (u1 - u0))), px = (u1 - u0) / W;
    var m = ws[key];
    if (!m || m.userData.W !== W || m.userData.H !== H) {
      dispose(key);
      var tex = new THREE.DataTexture(new Uint8Array(W * H * 4), W, H, THREE.RGBAFormat);
      tex.magFilter = tex.minFilter = THREE.LinearFilter;
      m = new THREE.Mesh(new THREE.PlaneGeometry(1, 1), new THREE.MeshBasicMaterial({
        map: tex, transparent: true, depthWrite: false, side: THREE.DoubleSide, fog: false }));
      m.userData = { W: W, H: H, f: new Float32Array(W * H), g: new Float32Array(W * H) };
      m.matrixAutoUpdate = false; m.renderOrder = key === 'side' ? 2 : 1;
      ws[key] = m; ws.group.add(m);
    }
    var N = new THREE.Vector3().crossVectors(U, V);
    var c = origin.clone().addScaledVector(U, (u0 + u1) / 2).addScaledVector(V, (v0 + v1) / 2);
    m.matrix.makeBasis(U.clone().multiplyScalar(u1 - u0), V.clone().multiplyScalar(v1 - v0), N).setPosition(c);
    m.matrixWorldNeedsUpdate = true;

    var data = m.material.map.image.data, f = m.userData.f, g = m.userData.g, o = [0, 0], rgb = [0, 0, 0];
    var P = ws.pinned, i, j, k, x, y, z;
    for (j = 0; j < H; j++) for (i = 0; i < W; i++) {
      var u = u0 + (i + 0.5) * px, v = v0 + (j + 0.5) * px; k = j * W + i;
      x = origin.x + U.x * u + V.x * v; y = origin.y + U.y * u + V.y * v; z = origin.z + U.z * u + V.z * v;
      if (P) g[k] = E.sample(P, x, y, z, o)[0];
      E.sample(F, x, y, z, o); f[k] = o[0];
      if (o[0] > 0) ramp(o[1], rgb); else { rgb[0] = EDGE[0]; rgb[1] = EDGE[1]; rgb[2] = EDGE[2]; }
      data[k*4] = rgb[0]; data[k*4+1] = rgb[1]; data[k*4+2] = rgb[2]; data[k*4+3] = o[0] > 0 ? 150 : 0;
    }
    if (P) outline(data, g, W, H, PIN, 1.3, true);
    outline(data, f, W, H, EDGE, 1.7, false);
    m.material.map.needsUpdate = true;
  }

  // Draw the f = 0 contour, a few pixels wide and antialiased
  function outline(data, f, W, H, col, half, dashed) {
    for (var j = 1; j < H - 1; j++) for (var i = 1; i < W - 1; i++) {
      var k = j * W + i, v = f[k];
      if (v >= 0.999 || v <= -0.999) continue;
      var gx = (f[k+1] - f[k-1]) / 2, gy = (f[k+W] - f[k-W]) / 2, g = Math.sqrt(gx*gx + gy*gy);
      if (g < 1e-4) continue;
      var a = Math.min(1, half + 0.5 - Math.abs(v) / g);
      if (a <= 0 || (dashed && ((i + j) % 14) > 8 && ((i - j + 700) % 14) > 8)) continue;
      for (var c = 0; c < 3; c++) data[k*4+c] = data[k*4+c] * (1 - a) + col[c] * a;
      data[k*4+3] = Math.max(data[k*4+3], a * 255);
    }
  }

  // Is there a rotating joint around the vertical base axis?
  function hasTurntable() {
    var T = DH.fkChain(state.joints);
    return state.joints.some(function(j, i) {
      var e = T[i].elements;
      return !DH.isSliding(j) && j.maxTheta > j.minTheta && Math.abs(e[10]) > 0.999 && Math.hypot(e[12], e[13]) < 0.002;
    });
  }

  function drawSlices(tcp) {
    var F = ws.field, s = state.settings, p = DH.matPos(tcp); if (!F) return;
    var ext = Math.max(F.stats.radius, ws.pinned ? ws.pinned.stats.radius : 0) * 1.04 || F.reach;
    var zlo = F.stats.zmin, zhi = F.stats.zmax;
    if (ws.pinned) { zlo = Math.min(zlo, ws.pinned.stats.zmin); zhi = Math.max(zhi, ws.pinned.stats.zmax); }
    if (!isFinite(zlo)) { zlo = 0; zhi = F.reach; }
    var padz = (zhi - zlo) * 0.03;
    if (s.wsSide && F.count) {
      var az = 0, origin = new THREE.Vector3(0, p[1], 0);        // gantry: a plane along X, through the tool
      if (hasTurntable()) {                                      // otherwise: through the base axis and the tool
        az = Math.hypot(p[0], p[1]) > 0.005 ? Math.atan2(p[1], p[0]) : DH.dhTheta(state.joints[0]) * DH.DEG2RAD;
        origin.y = 0;
      }
      drawSlice('side', origin, new THREE.Vector3(Math.cos(az), Math.sin(az), 0),
        new THREE.Vector3(0, 0, 1), -ext, ext, zlo - padz, zhi + padz);
    } else dispose('side');
    if (s.wsLevel && F.count) {
      drawSlice('level', new THREE.Vector3(0, 0, p[2]), new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 1, 0), -ext, ext, -ext, ext);
    } else dispose('level');
  }

  // ── Panel readouts ──

  function drawTravel(tcp) {
    var F = ws.field, p = DH.matPos(tcp), dirs = [[1,0,0], [0,1,0], [0,0,1]];
    ['X', 'Y', 'Z'].forEach(function(name, i) {
      var d = dirs[i];
      var fwd = E.travel(F, p[0], p[1], p[2], d[0], d[1], d[2]);
      var back = E.travel(F, p[0], p[1], p[2], -d[0], -d[1], -d[2]);
      var ok = fwd !== null && back !== null, total = ok ? fwd + back : 0;
      el('wsNeg' + name).textContent = ok ? '\u2212' + (back * 1000).toFixed(0) : '\u2013';
      el('wsPos' + name).textContent = ok ? '+' + (fwd * 1000).toFixed(0) : '\u2013';
      el('wsDot' + name).style.left = (total > 0 ? 100 * back / total : 50).toFixed(1) + '%';
    });
  }

  function drawStats() {
    var s = ws.field.stats, any = ws.field.count > 0, P = ws.pinned;
    el('wsVolume').textContent = !any ? '0' : s.flat ? 'flat' : (s.volume * 1000).toFixed(0);
    el('wsReach').textContent = any ? (s.radius * 1000).toFixed(0) : '\u2013';
    el('wsHeight').textContent = any ? (s.zmin * 1000).toFixed(0) + '\u2009\u2013\u2009' + (s.zmax * 1000).toFixed(0) : '\u2013';
    var c = el('wsCompare');
    c.style.display = P ? 'block' : 'none';
    if (P) {
      var dv = P.stats.volume > 0 ? 100 * (s.volume / P.stats.volume - 1) : 0, dr = (s.radius - P.stats.radius) * 1000;
      var sgn = function(v, d) { var t = Math.abs(v).toFixed(d); return (parseFloat(t) === 0 ? '\u00b1' : v < 0 ? '\u2212' : '+') + t; };
      c.textContent = 'Against ' + P.armName + ': ' + sgn(dv, 0) + '% volume \u00b7 ' + sgn(dr, 0) + ' mm radius';
    }
    el('wsPin').textContent = P ? 'Unpin' : 'Pin to compare';
  }

  // ── Public API ──

  DH.toggleWorkspacePin = function() {
    ws.pinned = ws.pinned ? null : ws.field;
    if (ws.pinned) ws.pinned.armName = DH.currentArmName();
    if (ws.pinned && !state.settings.wsSide && !state.settings.wsLevel) {     // the pinned outline lives on the slices
      state.settings.wsSide = true; el('chkWsSide').checked = true;
    }
    if (ws.field) { drawSlices(currentTCP()); drawStats(); }
  };

  DH.refreshWorkspaceDisplay = function() {              // a view option changed; nothing to recompute
    drawShell();
    if (ws.field && state.settings.showWorkspace) drawSlices(currentTCP());
  };

  DH.clearWorkspaceData = function() {
    ws.token++; clearTimeout(ws.settle);
    ['shell', 'side', 'level'].forEach(dispose);
    ws.field = ws.sig = null;
    status('done', '');
  };

  DH.computeWorkspace = DH.requestWorkspaceRefresh = function() { DH.updateWorkspace(); };
})();
