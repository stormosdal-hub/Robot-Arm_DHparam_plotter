// ═══════════════════════════════════════════════════════════
//  UI — DH Table, Sliders, Task Space, Matrices, Settings
// ═══════════════════════════════════════════════════════════

(function() {
  var state = DH.state, app = DH.app;

  function setControlValue(id, value) {
    var el = document.getElementById(id);
    if (el) el.value = value;
  }

  function setControlChecked(id, checked) {
    var el = document.getElementById(id);
    if (el) el.checked = !!checked;
  }

  var JOINT_FIELDS = ['a', 'alpha', 'd', 'offset', 'theta', 'minTheta', 'maxTheta'];

  // Short enough for a narrow column: no trailing zeros
  function formatJointField(joint, field) {
    var isMetres = field === 'a' || field === 'd' || (DH.isSliding(joint) && isValueField(field));
    var decimals = isMetres ? (field === 'theta' ? 4 : 5) : field === 'theta' ? 2 : 3;
    return String(parseFloat(joint[field].toFixed(decimals)));
  }

  // The fields whose unit depends on the joint type
  function isValueField(field) { return field === 'theta' || field === 'minTheta' || field === 'maxTheta'; }

  function formatReadout(joint) {
    return DH.isSliding(joint) ? joint.theta.toFixed(3) + ' m' : joint.theta.toFixed(1) + '\u00b0';
  }

  function syncJointEditorInputs(i) {
    var joint = state.joints[i];
    if (!joint) return;
    JOINT_FIELDS.forEach(function(field) {
      var inp = document.querySelector('.dh-input[data-joint="' + i + '"][data-field="' + field + '"]');
      if (!inp || document.activeElement === inp) return;
      inp.value = formatJointField(joint, field);
    });
  }

  function syncStaticControls() {
    if (DH.orbit) DH.orbit.radius = 2.2 / state.settings.zoom;
    setControlValue('visZoom', state.settings.zoom);
    setControlValue('visThick', state.settings.thickness);
    setControlValue('visAxis', state.settings.axisLen);
    setControlValue('visFrame', state.settings.frameThick);
    setControlValue('wsDetail', state.settings.wsDetail);
    setControlValue('wsOpacity', state.settings.wsOpacity);

    setControlChecked('chkGrid', state.settings.showGrid);
    setControlChecked('chkDrop', state.settings.showDropLines);
    setControlChecked('chkVertGrid', state.settings.showVertGrids);
    setControlChecked('chkClaw', state.settings.showClaw);
    setControlChecked('chkWorkspace', state.settings.showWorkspace);
    setControlChecked('chkWsSide', state.settings.wsSide);
    setControlChecked('chkWsLevel', state.settings.wsLevel);
    setControlChecked('chkWsShell', state.settings.wsShell);
    setControlChecked('chkWsFloor', state.settings.wsAboveFloor);
    syncWorkspaceMode();

    var wsControlsEl = document.getElementById('wsControls');
    if (wsControlsEl) wsControlsEl.classList.toggle('hidden', !state.settings.showWorkspace);

    var zoomVal = document.getElementById('visZoomVal');
    var thickVal = document.getElementById('visThickVal');
    var axisVal = document.getElementById('visAxisVal');
    var frameVal = document.getElementById('visFrameVal');
    var wsDetailVal = document.getElementById('wsDetailVal');
    var wsOpacityVal = document.getElementById('wsOpacityVal');
    if (zoomVal) zoomVal.textContent = state.settings.zoom.toFixed(3);
    if (thickVal) thickVal.textContent = state.settings.thickness.toFixed(3);
    if (axisVal) axisVal.textContent = state.settings.axisLen.toFixed(3);
    if (frameVal) frameVal.textContent = state.settings.frameThick.toFixed(3);
    if (wsDetailVal) wsDetailVal.textContent = String(state.settings.wsDetail);
    if (wsOpacityVal) wsOpacityVal.textContent = state.settings.wsOpacity.toFixed(2);
    updateTaskOrientationModeUI();
  }

  function syncWorkspaceMode() {
    document.querySelectorAll('[data-ws-mode]').forEach(function(b) {
      b.classList.toggle('active', b.dataset.wsMode === state.settings.wsMode);
    });
  }

  function getTaskOrientationAxes() {
    if (state.settings.taskOrientationMode === 'world') {
      return [
        { key: 'roll',  label: 'Roll',  color: '#ff4444', min: -180, max: 180, step: 0.1, unit: '\u00b0', isAngle: true },
        { key: 'pitch', label: 'Pitch', color: '#44ff44', min: -90,  max: 90,  step: 0.1, unit: '\u00b0', isAngle: true },
        { key: 'yaw',   label: 'Yaw',   color: '#4488ff', min: -180, max: 180, step: 0.1, unit: '\u00b0', isAngle: true },
      ];
    }
    return [
      { key: 'toolX', label: 'Tool X', color: '#ff4444', min: -180, max: 180, step: 0.1, unit: '\u00b0', isAngle: true },
      { key: 'toolY', label: 'Tool Y', color: '#44ff44', min: -90,  max: 90,  step: 0.1, unit: '\u00b0', isAngle: true },
      { key: 'toolZ', label: 'Tool Z', color: '#4488ff', min: -180, max: 180, step: 0.1, unit: '\u00b0', isAngle: true },
    ];
  }

  function updateTaskOrientationModeUI() {
    var mode = state.settings.taskOrientationMode;
    var toolBtn = document.getElementById('btnOrientTool');
    var worldBtn = document.getElementById('btnOrientWorld');
    if (toolBtn) toolBtn.classList.toggle('active', mode === 'tool');
    if (worldBtn) worldBtn.classList.toggle('active', mode === 'world');

    var hint = document.getElementById('taskHint');
    if (hint) {
      hint.textContent = mode === 'tool'
        ? 'Arrow keys on a slider: ±0.1° or ±1 mm · Tool X/Y/Z rotate around TCP axes · Task Space uses Damped Least-Squares IK'
        : 'Arrow keys on a slider: ±0.1° or ±1 mm · Roll/Pitch/Yaw use world-frame orientation · Task Space uses Damped Least-Squares IK';
    }
  }

  DH.updateViewAxisIndicator = function() {
    if (!DH.camera) return;

    var axes = [
      { lineId: 'viewAxisLineX', labelId: 'viewAxisLabelX', dir: new THREE.Vector3(1, 0, 0).transformDirection(DH.BASE_ROT) },
      { lineId: 'viewAxisLineY', labelId: 'viewAxisLabelY', dir: new THREE.Vector3(0, 1, 0).transformDirection(DH.BASE_ROT) },
      { lineId: 'viewAxisLineZ', labelId: 'viewAxisLabelZ', dir: new THREE.Vector3(0, 0, 1).transformDirection(DH.BASE_ROT) },
    ];
    var inverseCamera = DH.camera.quaternion.clone().invert();
    var originX = 40;
    var originY = 40;
    var radius = 24;

    axes.forEach(function(axis) {
      var line = document.getElementById(axis.lineId);
      var label = document.getElementById(axis.labelId);
      if (!line || !label) return;

      var cameraSpace = axis.dir.clone().applyQuaternion(inverseCamera).normalize();
      var endX = cameraSpace.x * radius;
      var endY = -cameraSpace.y * radius;
      var angle = Math.atan2(endY, endX) * DH.RAD2DEG;
      var length = Math.max(10, Math.sqrt(endX * endX + endY * endY));
      var depth = DH.clamp((1 - cameraSpace.z) * 0.5, 0.2, 1);

      line.style.width = length.toFixed(2) + 'px';
      line.style.transform = 'rotate(' + angle.toFixed(2) + 'deg)';
      line.style.opacity = (0.28 + depth * 0.72).toFixed(2);
      line.style.zIndex = String(Math.round(depth * 100));

      label.style.left = (originX + endX + (endX >= 0 ? 6 : -10)).toFixed(2) + 'px';
      label.style.top = (originY + endY - 6).toFixed(2) + 'px';
      label.style.opacity = (0.45 + depth * 0.55).toFixed(2);
      label.style.zIndex = String(120 + Math.round(depth * 100));
    });
  };

  function setTaskOrientationMode(mode) {
    if (mode !== 'tool' && mode !== 'world') return;
    if (state.settings.taskOrientationMode === mode) return;

    var targetRot = DH.getTaskTargetOrientationMatrix();
    state.settings.taskOrientationMode = mode;

    if (mode === 'world') {
      var euler = DH.matToEulerZYX(targetRot);
      state.taskTarget.roll = euler[0];
      state.taskTarget.pitch = euler[1];
      state.taskTarget.yaw = euler[2];
    } else {
      state.taskBaseOrientation.copy(targetRot);
      state.taskTarget.toolX = 0;
      state.taskTarget.toolY = 0;
      state.taskTarget.toolZ = 0;
    }

    updateTaskOrientationModeUI();
    buildTaskSpaceSliders(false);
    app.updateIKStatus();
    app.rebuildArm();
  }

  // ═══════════════════════════════════════════════════════════
  //  Sync Helpers
  // ═══════════════════════════════════════════════════════════

  DH.syncJointUI = function(i) {
    var j = state.joints[i];
    var slider = document.getElementById('slider-' + i);
    if (slider) { slider.min = j.minTheta; slider.max = j.maxTheta; slider.value = j.theta; }
    var readout = document.getElementById('readout-' + i);
    if (readout) readout.textContent = formatReadout(j);
    var inp = document.querySelector('.dh-input.theta[data-joint="' + i + '"]');
    if (inp && document.activeElement !== inp) inp.value = formatJointField(j, 'theta');
  };

  DH.syncTaskFromFK = function() {
    var T = DH.fkChain(state.joints);
    // Apply TCP offset so task-space targets track the tool tip, not the flange
    var eeT = T[T.length - 1].clone().multiply(DH.getTCPOffsetMatrix());
    var p = DH.matPos(eeT);
    var baseOrientation = DH.getRotationMatrix(eeT);
    var euler = DH.matToEulerZYX(eeT);

    state.taskTarget.x = p[0]; state.taskTarget.y = p[1]; state.taskTarget.z = p[2];
    state.taskTarget.roll = euler[0]; state.taskTarget.pitch = euler[1]; state.taskTarget.yaw = euler[2];
    state.taskTarget.toolX = 0; state.taskTarget.toolY = 0; state.taskTarget.toolZ = 0;
    state.taskBaseOrientation.copy(baseOrientation);
    DH.resetIKState();

    ['x','y','z','roll','pitch','yaw','toolX','toolY','toolZ'].forEach(function(f) {
      var slider = document.getElementById('ts-slider-' + f);
      var num = document.getElementById('ts-num-' + f);
      var readout = document.getElementById('ts-readout-' + f);
      if (!slider) return;
      var val = state.taskTarget[f];
      slider.value = val;
      if (num) num.value = ['x', 'y', 'z'].indexOf(f) >= 0 ? val.toFixed(4) : val.toFixed(1);
      if (readout) {
        if (['x','y','z'].indexOf(f) >= 0) readout.textContent = val.toFixed(4) + ' m';
        else readout.textContent = val.toFixed(1) + '\u00b0';
      }
    });
    DH.updateIKStatus();
  };

  // Bug #7 fix: update zoom slider and state when orbit radius changes externally (scroll/pinch)
  DH.syncZoomSlider = function() {
    var zoom = 2.2 / DH.orbit.radius;
    state.settings.zoom = zoom;
    var slider = document.getElementById('visZoom');
    var valEl = document.getElementById('visZoomVal');
    if (slider) slider.value = Math.max(parseFloat(slider.min), Math.min(parseFloat(slider.max), zoom));
    if (valEl) valEl.textContent = zoom.toFixed(3);
  };

  DH.updateIKStatus = function() {
    var el = document.getElementById('ikStatus');
    var txt = document.getElementById('ikStatusText');
    var limitNotice = document.getElementById('ikLimitNotice');
    if (!el) return;

    el.className = 'ik-status';
    var oriStr = DH.dofCount(state.joints) >= 6 ? ' \u00b7 ori ' + (state.ikOriError * DH.RAD2DEG).toFixed(1) + '\u00b0' : '';
    if (state.ikError < 0.001 && state.ikOriError < 0.02) {
      el.classList.add('ok');
      txt.textContent = 'Converged \u00b7 pos ' + (state.ikError * 1000).toFixed(2) + 'mm' + oriStr
        + (state.ikSwitched ? ' \u00b7 switched arm pose' : '');
    } else if (state.ikError < 0.01) {
      el.classList.add('warn');
      txt.textContent = 'Near \u00b7 pos ' + (state.ikError * 1000).toFixed(1) + 'mm' + oriStr;
    } else {
      el.classList.add('fail');
      txt.textContent = 'Unreachable \u00b7 pos ' + (state.ikError * 1000).toFixed(0) + 'mm' + oriStr;
    }

    if (limitNotice) {
      var showLimitNotice = !state.ikConverged && state.ikLimitHits && state.ikLimitHits.length;
      if (showLimitNotice) {
        limitNotice.textContent = 'Joint limit reached: ' + state.ikLimitHits.map(function(hit) {
          return 'J' + (hit.jointIndex + 1) + ' ' + hit.bound;
        }).join(' \u00b7 ');
        limitNotice.classList.add('visible');
      } else {
        limitNotice.textContent = '';
        limitNotice.classList.remove('visible');
      }
    }
  };

  // ═══════════════════════════════════════════════════════════
  //  Build All UI
  // ═══════════════════════════════════════════════════════════

  DH.buildUI = function() {
    syncStaticControls();
    buildDHTable();
    buildSliders();
    buildTaskSpaceSliders();
    buildTCPUI();
    buildMatricesUI();
  };

  // ── DH Table ──

  function isLimitField(field) { return field === 'minTheta' || field === 'maxTheta'; }

  function setJointField(idx, field, val) {
    var nextJoint = DH.cloneJoint(state.joints[idx]);
    nextJoint[field] = val;
    state.joints[idx] = DH.normalizeJoint(nextJoint);
    syncJointEditorInputs(idx);
    DH.syncJointUI(idx);
    if (state.activeTab === 'task') DH.syncTaskFromFK();   // the arm moved, so the target follows it
    app.rebuildArm();
  }

  // a, alpha, d, the zero offset and the joint value update live. Limits wait until the number is
  // finished: half-typed limits ("1" on the way to "150") would push the joint angle or the other limit around.
  function onDHInput(e) {
    var val = parseFloat(e.target.value);
    if (isNaN(val) || isLimitField(e.target.dataset.field)) return;
    setJointField(parseInt(e.target.dataset.joint), e.target.dataset.field, val);
  }

  function onDHCommit(e) {
    var inp = e.target, idx = parseInt(inp.dataset.joint), field = inp.dataset.field;
    var joint = state.joints[idx], val = parseFloat(inp.value);
    if (isLimitField(field) && !isNaN(val)) {
      var isMin = field === 'minTheta', other = isMin ? joint.maxTheta : joint.minTheta;
      if (isMin ? val > other : val < other) {
        showDHNote(inp, 'J' + (idx + 1) + ': ' + (isMin ? 'min cannot be above max (' : 'max cannot be below min (')
          + formatJointField(joint, isMin ? 'maxTheta' : 'minTheta') + (DH.isSliding(joint) ? ' m' : '\u00b0') + '). Kept the old value.');
      } else {
        setJointField(idx, field, val);
      }
    }
    inp.value = formatJointField(state.joints[idx], field);   // show what the arm really uses
  }

  // Rotating <-> sliding. Each type keeps its own q and limits, so switching back undoes it.
  function switchJointType(idx) {
    var joint = state.joints[idx], before = joint.other || {};
    var next = DH.cloneJoint(joint);
    next.type = DH.isSliding(joint) ? 'R' : 'P';
    next.theta = before.theta; next.minTheta = before.minTheta; next.maxTheta = before.maxTheta;
    next.other = { theta: joint.theta, minTheta: joint.minTheta, maxTheta: joint.maxTheta };
    state.joints[idx] = DH.normalizeJoint(next);
    state.activeJointIndex = null;
    DH.buildUI();
    app.rebuildArm();
    var btn = document.querySelector('.joint-type[data-joint="' + idx + '"]');
    if (btn) btn.focus();
  }

  var dhNoteTimer = null;
  function showDHNote(inp, text) {
    var note = document.getElementById('dhNote');
    note.textContent = text;
    note.classList.add('visible');
    inp.classList.add('invalid');
    setTimeout(function() { inp.classList.remove('invalid'); }, 1500);
    clearTimeout(dhNoteTimer);
    dhNoteTimer = setTimeout(function() { note.classList.remove('visible'); }, 6000);
  }

  function buildDHTable() {
    var g = document.getElementById('dhGrid');
    g.innerHTML = '';
    [
      ['', ''],
      ['type', 'R rotates, P slides. Click a letter to switch.'],
      ['a', 'Link length (m)'],
      ['\u03b1\u00b0', 'Link twist'],
      ['d', 'Link offset (m). For a sliding joint, q is added to it'],
      ['zero\u00b0', 'The DH angle \u03b8 when the joint reads 0. For a sliding joint, its fixed angle'],
      ['q', 'Joint value, as on the slider and in a datasheet. Degrees for R, metres for P'],
      ['min', 'Lowest q. Degrees for R, metres for P'],
      ['max', 'Highest q. Degrees for R, metres for P'],
    ].forEach(function(h) {
      var d = document.createElement('div');
      d.className = 'col-head';
      d.textContent = h[0];
      d.title = h[1];
      g.appendChild(d);
    });

    state.joints.forEach(function(j, i) {
      var color = DH.JOINT_COLORS[i % DH.JOINT_COLORS.length];
      var label = document.createElement('div');
      label.className = 'joint-label';
      label.style.color = color;
      label.textContent = 'J' + (i + 1);
      g.appendChild(label);

      var sliding = DH.isSliding(j);
      var type = document.createElement('button');
      type.type = 'button';
      type.className = 'joint-type' + (sliding ? ' slides' : '');
      type.dataset.joint = i;
      type.textContent = sliding ? 'P' : 'R';
      type.title = sliding ? 'Slides. Click to make it rotate.' : 'Rotates. Click to make it slide.';
      type.setAttribute('aria-label', 'Joint ' + (i + 1) + ': ' + type.title);
      type.addEventListener('click', function() { switchJointType(i); });
      g.appendChild(type);

      JOINT_FIELDS.forEach(function(field) {
        var inp = document.createElement('input');
        inp.type = 'number';
        inp.step = field === 'a' || field === 'd' || (sliding && isValueField(field)) ? '0.01' : '1';
        var cls = 'dh-input';
        if (field === 'theta') cls += ' theta';
        if (field === 'offset') cls += ' offset';
        if (field === 'minTheta' || field === 'maxTheta') cls += ' limit';
        if (sliding && isValueField(field)) { cls += ' metres'; inp.title = 'metres'; }
        inp.className = cls;
        inp.value = formatJointField(j, field);
        inp.dataset.joint = i;
        inp.dataset.field = field;
        inp.addEventListener('input', onDHInput);
        inp.addEventListener('change', onDHCommit);
        g.appendChild(inp);
      });
    });
  }

  // ── Joint Sliders ──

  function buildSliders() {
    var container = document.getElementById('sliderContainer');
    container.innerHTML = '';

    state.joints.forEach(function(j, i) {
      var color = DH.JOINT_COLORS[i % DH.JOINT_COLORS.length];
      var row = document.createElement('div');
      row.className = 'slider-row';

      var label = document.createElement('span');
      label.className = 'jlabel';
      label.style.color = color;
      label.textContent = 'J' + (i + 1);

      var slider = document.createElement('input');
      slider.type = 'range';
      slider.min = j.minTheta; slider.max = j.maxTheta; slider.step = DH.isSliding(j) ? 0.001 : 0.1;   // also the arrow-key step
      slider.value = j.theta;
      slider.id = 'slider-' + i;
      slider.style.accentColor = color;

      var readout = document.createElement('span');
      readout.className = 'readout';
      readout.id = 'readout-' + i;
      readout.textContent = formatReadout(j);

      var frameToggle = document.createElement('label');
      frameToggle.className = 'frame-toggle';
      var frameCheckbox = document.createElement('input');
      frameCheckbox.type = 'checkbox';
      frameCheckbox.checked = j.showFrame !== false;
      frameCheckbox.title = 'Show joint frame';
      frameCheckbox.addEventListener('change', (function(idx) {
        return function() {
          state.joints[idx].showFrame = this.checked;
          app.rebuildArm();
        };
      })(i));
      var frameToggleText = document.createElement('span');
      frameToggleText.textContent = 'Frame';
      frameToggle.appendChild(frameCheckbox);
      frameToggle.appendChild(frameToggleText);

      slider.addEventListener('input', (function(idx, ro) {
        return function() {
          var val = parseFloat(this.value);
          state.joints[idx].theta = val;
          ro.textContent = formatReadout(state.joints[idx]);
          var inp = document.querySelector('.dh-input.theta[data-joint="' + idx + '"]');
          if (inp && document.activeElement !== inp) inp.value = formatJointField(state.joints[idx], 'theta');
          app.rebuildArm();
        };
      })(i, readout));

      slider.addEventListener('mousedown', (function(idx) {
        return function() { state.activeJointIndex = idx; app.rebuildArm(); };
      })(i));
      // Bug #8 fix: clear active joint highlight when the slider is released
      slider.addEventListener('mouseup', function() {
        state.activeJointIndex = null;
        app.rebuildArm();
      });
      slider.addEventListener('touchstart', (function(idx) {
        return function() { state.activeJointIndex = idx; app.rebuildArm(); };
      })(i), { passive: true });
      slider.addEventListener('touchend', function() {
        state.activeJointIndex = null;
        app.rebuildArm();
      }, { passive: true });

      row.appendChild(label);
      row.appendChild(slider);
      row.appendChild(readout);
      row.appendChild(frameToggle);
      container.appendChild(row);
    });
  }

  // ── Task Space Sliders ──

  function buildTaskSpaceSliders(shouldSyncFromFK) {
    if (shouldSyncFromFK !== false) DH.syncTaskFromFK();
    updateTaskOrientationModeUI();

    var posContainer = document.getElementById('tsPositionSliders');
    var oriContainer = document.getElementById('tsOrientationSliders');
    posContainer.innerHTML = '';
    oriContainer.innerHTML = '';

    function createTSSlider(ax, container) {
      var row = document.createElement('div');
      row.className = 'ts-slider-row';

      var label = document.createElement('span');
      label.className = 'tslabel';
      label.style.color = ax.color;
      label.textContent = ax.label;

      var slider = document.createElement('input');
      slider.type = 'range';
      slider.min = ax.min; slider.max = ax.max; slider.step = ax.step;
      slider.value = state.taskTarget[ax.key];
      slider.id = 'ts-slider-' + ax.key;
      slider.style.accentColor = ax.color;

      var numInput = document.createElement('input');
      numInput.type = 'number';
      numInput.step = ax.step;
      numInput.value = ax.isAngle ? state.taskTarget[ax.key].toFixed(1) : state.taskTarget[ax.key].toFixed(4);
      numInput.id = 'ts-num-' + ax.key;

      var readout = document.createElement('span');
      readout.className = 'readout';
      readout.id = 'ts-readout-' + ax.key;
      readout.textContent = (ax.isAngle ? state.taskTarget[ax.key].toFixed(1) : state.taskTarget[ax.key].toFixed(4)) + ' ' + ax.unit;

      function onInput(val) {
        state.taskTarget[ax.key] = val;
        slider.value = val;
        numInput.value = ax.isAngle ? val.toFixed(1) : val.toFixed(4);
        readout.textContent = (ax.isAngle ? val.toFixed(1) : val.toFixed(4)) + ' ' + ax.unit;
        app.runIK();
      }

      slider.addEventListener('input', function() { onInput(parseFloat(slider.value)); });
      numInput.addEventListener('input', function() {
        var v = parseFloat(numInput.value);
        if (!isNaN(v)) onInput(v);
      });

      row.appendChild(label);
      row.appendChild(slider);
      row.appendChild(numInput);
      container.appendChild(row);
    }

    // Position
    [
      { key: 'x', label: 'X', color: '#ff4444', min: -1.5, max: 1.5, step: 0.001, unit: 'm', isAngle: false },
      { key: 'y', label: 'Y', color: '#44ff44', min: -1.5, max: 1.5, step: 0.001, unit: 'm', isAngle: false },
      { key: 'z', label: 'Z', color: '#4488ff', min: -1.5, max: 1.5, step: 0.001, unit: 'm', isAngle: false },
    ].forEach(function(ax) { createTSSlider(ax, posContainer); });

    // Orientation
    getTaskOrientationAxes().forEach(function(ax) { createTSSlider(ax, oriContainer); });
  }

  // ── TCP Inputs ──

  function buildTCPUI() {
    var fields = [
      { key: 'x',     label: 'X',     unit: 'm',  step: '0.001', decimals: 4, container: 'tcpPositionInputs' },
      { key: 'y',     label: 'Y',     unit: 'm',  step: '0.001', decimals: 4, container: 'tcpPositionInputs' },
      { key: 'z',     label: 'Z',     unit: 'm',  step: '0.001', decimals: 4, container: 'tcpPositionInputs' },
      { key: 'roll',  label: 'Roll',  unit: '\u00b0', step: '0.5', decimals: 2, container: 'tcpOrientationInputs' },
      { key: 'pitch', label: 'Pitch', unit: '\u00b0', step: '0.5', decimals: 2, container: 'tcpOrientationInputs' },
      { key: 'yaw',   label: 'Yaw',   unit: '\u00b0', step: '0.5', decimals: 2, container: 'tcpOrientationInputs' },
    ];
    ['tcpPositionInputs', 'tcpOrientationInputs'].forEach(function(id) {
      document.getElementById(id).innerHTML = '';
    });
    fields.forEach(function(f) {
      var row = document.createElement('div');
      row.className = 'tcp-row';

      var lbl = document.createElement('span');
      lbl.className = 'tcp-label';
      lbl.textContent = f.label;
      row.appendChild(lbl);

      var inp = document.createElement('input');
      inp.type  = 'number';
      inp.step  = f.step;
      inp.value = state.tcp[f.key].toFixed(f.decimals);
      inp.id    = 'tcp-inp-' + f.key;
      inp.addEventListener('input', (function(field) {
        return function() {
          var v = parseFloat(this.value);
          if (isNaN(v)) return;
          state.tcp[field] = v;
          if (state.activeTab === 'task') {
            DH.syncTaskFromFK();
            app.runIK();
          } else {
            app.rebuildArm();
          }
          app.requestWorkspaceRefresh();
        };
      })(f.key));
      row.appendChild(inp);

      var unit = document.createElement('span');
      unit.className = 'tcp-unit';
      unit.textContent = f.unit;
      row.appendChild(unit);

      document.getElementById(f.container).appendChild(row);
    });
  }

  // ── Matrices ──

  function buildMatricesUI() {
    var container = document.getElementById('matricesContainer');
    container.innerHTML = '';

    var cumBox = document.createElement('div');
    cumBox.className = 'matrix-box';
    cumBox.style.borderColor = 'rgba(214, 39, 40, 0.4)';
    cumBox.style.backgroundColor = 'rgba(214, 39, 40, 0.08)';
    var cumTitle = document.createElement('div');
    cumTitle.className = 'matrix-title';
    cumTitle.style.color = '#d62728';
    cumTitle.textContent = 'Cumulative: Base to EE';
    cumBox.appendChild(cumTitle);
    var cumGrid = document.createElement('div');
    cumGrid.className = 'matrix-grid';
    cumGrid.id = 'matrix-grid-cumulative';
    for (var r = 0; r < 16; r++) {
      var cell = document.createElement('div');
      cell.className = 'matrix-cell';
      cell.textContent = '0.000';
      cumGrid.appendChild(cell);
    }
    cumBox.appendChild(cumGrid);
    container.appendChild(cumBox);

    var div = document.createElement('div');
    div.style.margin = '4px 0 10px 0';
    div.style.borderBottom = '1px dashed rgba(230, 200, 188, 0.6)';
    container.appendChild(div);

    state.joints.forEach(function(j, i) {
      var color = DH.JOINT_COLORS[i % DH.JOINT_COLORS.length];
      var box = document.createElement('div');
      box.className = 'matrix-box';
      var title = document.createElement('div');
      title.className = 'matrix-title';
      title.style.color = color;
      title.textContent = 'Joint ' + (i + 1) + ' Matrix';
      box.appendChild(title);
      var grid = document.createElement('div');
      grid.className = 'matrix-grid';
      grid.id = 'matrix-grid-' + i;
      for (var r = 0; r < 16; r++) {
        var cell = document.createElement('div');
        cell.className = 'matrix-cell';
        cell.textContent = '0.000';
        grid.appendChild(cell);
      }
      box.appendChild(grid);
      container.appendChild(box);
    });
  }

  DH.updateMatricesUI = function(dhTransforms) {
    var details = document.getElementById('matrixDetails');
    if (!details || !details.open) return;
    if (!dhTransforms) dhTransforms = DH.fkChain(state.joints);

    var cumGrid = document.getElementById('matrix-grid-cumulative');
    if (cumGrid) {
      var cumMat = dhTransforms[dhTransforms.length - 1];
      var els = cumMat.elements;
      var cells = cumGrid.children;
      for (var row = 0; row < 4; row++) {
        for (var col = 0; col < 4; col++) {
          var val = els[col * 4 + row];
          if (Math.abs(val) < 0.0001) val = 0;
          cells[row * 4 + col].textContent = val.toFixed(3);
          if (col === 3) cells[row * 4 + col].style.fontWeight = '800';
        }
      }
    }

    state.joints.forEach(function(j, i) {
      var grid = document.getElementById('matrix-grid-' + i);
      if (!grid) return;
      var mat = DH.dhMatrix(j.a, j.alpha, DH.dhD(j), DH.dhTheta(j));
      var els = mat.elements;
      var cells = grid.children;
      for (var row = 0; row < 4; row++) {
        for (var col = 0; col < 4; col++) {
          var val = els[col * 4 + row];
          if (Math.abs(val) < 0.0001) val = 0;
          cells[row * 4 + col].textContent = val.toFixed(3);
        }
      }
    });
  };

  // ═══════════════════════════════════════════════════════════
  //  Event Wiring
  // ═══════════════════════════════════════════════════════════

  DH.initUIEvents = function() {
    // Tabs
    document.querySelectorAll('[data-tab]').forEach(function(btn) {
      btn.addEventListener('click', function() {
        if (!btn.dataset.tab) return;
        var tab = btn.dataset.tab;
        state.activeTab = tab;
        document.querySelectorAll('[data-tab]').forEach(function(b) { b.classList.remove('active'); });
        btn.classList.add('active');
        document.querySelectorAll('.tab-content').forEach(function(c) { c.classList.remove('active'); });
        document.getElementById('tab-' + tab).classList.add('active');
        if (tab === 'task') DH.syncTaskFromFK();
        app.rebuildArm();
      });
    });

    // Matrix toggle
    document.getElementById('matrixDetails').addEventListener('toggle', function(e) {
      if (e.target.open) DH.updateMatricesUI();
    });

    document.querySelectorAll('[data-orient-mode]').forEach(function(btn) {
      btn.addEventListener('click', function() {
        setTaskOrientationMode(btn.dataset.orientMode);
      });
    });

    // TCP presets
    function setTCP(tcp) {
      state.tcp = DH.normalizeTCP(tcp);
      buildTCPUI();
      if (state.activeTab === 'task') DH.syncTaskFromFK();
      app.rebuildArm();
    }
    document.getElementById('btnTcpClaw').addEventListener('click', function() { setTCP(DH.DEFAULT_TCP); });
    document.getElementById('btnTcpFlange').addEventListener('click', function() { setTCP(DH.FLANGE_TCP); });

    // Add / Remove
    document.getElementById('btnAdd').addEventListener('click', function() {
      state.joints.push(DH.normalizeJoint());
      state.activeJointIndex = null;
      app.clearWorkspaceData();
      DH.buildUI();
      app.rebuildArm();
      app.requestWorkspaceRefresh();
    });
    document.getElementById('btnRemove').addEventListener('click', function() {
      if (state.joints.length > 1) {
        state.joints.pop();
        state.activeJointIndex = null;
        app.clearWorkspaceData();
        DH.buildUI();
        app.rebuildArm();
        app.requestWorkspaceRefresh();
      }
    });

    // Visual settings
    document.getElementById('visZoom').addEventListener('input', function() {
      state.settings.zoom = parseFloat(this.value);
      DH.orbit.radius = 2.2 / state.settings.zoom;
      document.getElementById('visZoomVal').textContent = state.settings.zoom.toFixed(3);
    });
    document.getElementById('visThick').addEventListener('input', function() {
      state.settings.thickness = parseFloat(this.value);
      document.getElementById('visThickVal').textContent = state.settings.thickness.toFixed(3);
      app.rebuildArm();
    });
    document.getElementById('visAxis').addEventListener('input', function() {
      state.settings.axisLen = parseFloat(this.value);
      document.getElementById('visAxisVal').textContent = state.settings.axisLen.toFixed(3);
      app.rebuildArm();
    });
    document.getElementById('visFrame').addEventListener('input', function() {
      state.settings.frameThick = parseFloat(this.value);
      document.getElementById('visFrameVal').textContent = state.settings.frameThick.toFixed(3);
      app.rebuildArm();
    });

    document.getElementById('chkGrid').addEventListener('change', function() {
      state.settings.showGrid = this.checked; app.rebuildArm();
    });
    document.getElementById('chkDrop').addEventListener('change', function() {
      state.settings.showDropLines = this.checked; app.rebuildArm();
    });
    document.getElementById('chkVertGrid').addEventListener('change', function() {
      state.settings.showVertGrids = this.checked;
    });
    document.getElementById('chkClaw').addEventListener('change', function() {
      state.settings.showClaw = this.checked; app.rebuildArm();
    });

    // Workspace
    var wsControlsEl = document.getElementById('wsControls');
    document.getElementById('chkWorkspace').addEventListener('change', function() {
      state.settings.showWorkspace = this.checked;
      wsControlsEl.classList.toggle('hidden', !state.settings.showWorkspace);
      if (state.settings.showWorkspace) app.computeWorkspace();
      else app.clearWorkspaceData();
    });
    document.querySelectorAll('[data-ws-mode]').forEach(function(btn) {
      btn.addEventListener('click', function() {
        state.settings.wsMode = btn.dataset.wsMode;
        syncWorkspaceMode();
        app.computeWorkspace();
      });
    });
    [['chkWsSide', 'wsSide'], ['chkWsLevel', 'wsLevel'], ['chkWsShell', 'wsShell']].forEach(function(c) {
      document.getElementById(c[0]).addEventListener('change', function() {
        state.settings[c[1]] = this.checked;
        app.refreshWorkspaceDisplay();
      });
    });
    document.getElementById('chkWsFloor').addEventListener('change', function() {
      state.settings.wsAboveFloor = this.checked;
      app.computeWorkspace();
    });
    document.getElementById('wsDetail').addEventListener('input', function() {
      state.settings.wsDetail = parseInt(this.value);
      document.getElementById('wsDetailVal').textContent = this.value;
      app.computeWorkspace();
    });
    document.getElementById('wsOpacity').addEventListener('input', function() {
      state.settings.wsOpacity = parseFloat(this.value);
      document.getElementById('wsOpacityVal').textContent = parseFloat(this.value).toFixed(2);
      app.refreshWorkspaceDisplay();
    });
    document.getElementById('wsPin').addEventListener('click', function() { DH.toggleWorkspacePin(); });

    // Global active joint reset
    window.addEventListener('mousedown', function(e) {
      if (e.target.tagName !== 'INPUT' && !e.target.closest('#panel')) {
        state.activeJointIndex = null;
        app.rebuildArm();
      }
    });
  };
})();
