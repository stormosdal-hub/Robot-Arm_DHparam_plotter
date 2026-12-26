// ═══════════════════════════════════════════════════════════
//  Arms — presets, named saves, export / import / clear
//
//  A saved arm holds the joints and the TCP. View settings (zoom,
//  workspace options and so on) are not part of it, so switching arms
//  keeps your view. They are remembered on their own between visits.
// ═══════════════════════════════════════════════════════════

(function() {
  var state = DH.state, app = DH.app;
  var ARMS_KEY = 'dhSandbox_arms';
  var VIEW_KEY = 'dhSandbox_view';

  // Which arm is on screen. kind: 'preset', 'saved' or 'other' (cleared from the list, or imported)
  var current = { kind: 'preset', id: 'irb120', name: 'ABB IRB 120' };
  var loadedAs = '';            // signature right after loading, to tell whether it has been edited
  var undo = null;              // { run, untilEdit }

  function el(id) { return document.getElementById(id); }
  function sameName(a, b) { return a.trim().toLowerCase() === b.trim().toLowerCase(); }

  // ── Browser storage ──

  function readArms() {
    var store = null;
    try { store = JSON.parse(localStorage.getItem(ARMS_KEY)); } catch (e) { console.error('Reading saved arms failed:', e); }
    if (store && Array.isArray(store.arms)) {
      return store.arms.filter(function(a) { return a && typeof a.name === 'string' && Array.isArray(a.joints); });
    }
    // First run with named saves: bring the old single save along
    try {
      var old = JSON.parse(localStorage.getItem(DH.STORAGE_KEY));
      if (old && Array.isArray(old.joints)) return [{ name: 'Earlier save', joints: old.joints, tcp: old.tcp }];
    } catch (e) { console.error('Reading the old save failed:', e); }
    return [];
  }

  function writeArms(arms) {
    try {
      localStorage.setItem(ARMS_KEY, JSON.stringify({ version: 1, arms: arms }));
      return true;
    } catch (e) {
      console.error('Saving failed:', e);
      note('The browser blocked saving. Use Export to keep this arm as a file.');
      return false;
    }
  }

  function rememberView() {
    try { localStorage.setItem(VIEW_KEY, JSON.stringify(state.settings)); } catch (e) { /* view just starts at its defaults */ }
  }

  DH.restoreView = function() {
    try {
      var view = JSON.parse(localStorage.getItem(VIEW_KEY));
      if (view) state.settings = DH.normalizeSettings(view);
    } catch (e) { /* keep the defaults */ }
  };

  // ── The arm on screen ──

  // Everything that makes it a different arm. The pose is left out: moving a joint is not an edit.
  function signature() {
    return JSON.stringify([state.joints.map(function(j) {
      return [j.type, j.a, j.alpha, j.d, j.offset, j.minTheta, j.maxTheta];
    }), state.tcp]);
  }

  function isEdited() { return signature() !== loadedAs; }

  DH.currentArmName = function() {
    return (current.name || 'unsaved arm') + (current.name && isEdited() ? ' (edited)' : '');
  };

  function show(joints, tcp, settings) {
    state.joints = DH.normalizeJoints(joints);
    state.tcp = DH.normalizeTCP(tcp);
    if (settings) state.settings = DH.normalizeSettings(settings);
    state.activeJointIndex = null;
    DH.resetIKState();
    app.clearWorkspaceData();
    app.buildUI();
    app.rebuildArm();
  }

  function setCurrent(kind, id, name) {
    current = { kind: kind, id: id, name: name };
    loadedAs = signature();
    drawPicker();
  }

  function snapshot() {
    var s = { joints: DH.cloneJoints(state.joints), tcp: Object.assign({}, state.tcp),
              settings: Object.assign({}, state.settings), current: current, loadedAs: loadedAs };
    return function() {
      show(s.joints, s.tcp, s.settings);
      current = s.current; loadedAs = s.loadedAs;
      drawPicker();
    };
  }

  function loadArm(value) {
    var back = snapshot(), id = value.slice(value.indexOf(':') + 1), arm;
    if (value.indexOf('preset:') === 0) {
      arm = DH.PRESETS.filter(function(p) { return p.id === id; })[0];
      if (!arm) return;
      show(arm.joints, DH.DEFAULT_TCP);
      setCurrent('preset', id, arm.name);
    } else {
      arm = readArms().filter(function(a) { return a.name === id; })[0];
      if (!arm) { drawPicker(); note('That saved arm is gone. It may have been deleted in another tab.'); return; }
      show(arm.joints, arm.tcp);
      setCurrent('saved', arm.name, arm.name);
    }
    note('Loaded ' + arm.name + '.', back, true);
  }

  function saveArm() {
    var name = el('armName').value.trim();
    if (!name) { note('Type a name for the arm first.'); el('armName').focus(); return; }

    var arms = readArms(), before = arms.slice(), was = current, wasLoadedAs = loadedAs;
    var entry = { name: name, joints: DH.cloneJoints(state.joints), tcp: Object.assign({}, state.tcp) };
    var at = arms.findIndex(function(a) { return sameName(a.name, name); });
    var updatingItself = at >= 0 && current.kind === 'saved' && sameName(current.id, name);
    if (at >= 0) arms[at] = entry; else arms.push(entry);
    if (!writeArms(arms)) return;

    setCurrent('saved', name, name);
    note((at < 0 ? 'Saved ' : updatingItself ? 'Updated ' : 'Replaced the earlier ') + name + '.', at < 0 ? null : function() {
      if (!writeArms(before)) return;
      current = was; loadedAs = wasLoadedAs;
      drawPicker();
    });
  }

  function deleteArm() {
    if (current.kind !== 'saved') return;
    var name = current.id, before = readArms(), was = current;
    if (!writeArms(before.filter(function(a) { return a.name !== name; }))) return;
    current = { kind: 'other', id: '', name: name };          // it stays on screen until you load another
    drawPicker();
    note('Deleted ' + name + ' from your saved arms.', function() {
      if (!writeArms(before)) return;
      current = was;
      drawPicker();
    });
  }

  // ── Picker ──

  function drawPicker() {
    var select = el('armSelect'), saved = readArms();
    select.textContent = '';

    function option(parent, value, text) {
      var o = document.createElement('option');
      o.value = value; o.textContent = text;
      parent.appendChild(o);
      return o;
    }
    function group(label) {
      var g = document.createElement('optgroup');
      g.label = label;
      select.appendChild(g);
      return g;
    }

    if (current.kind === 'other') option(select, '', (current.name || 'This arm') + ' (not saved)');
    var groups = {};
    DH.PRESETS.forEach(function(p) {
      if (!groups[p.group]) groups[p.group] = group(p.group);
      option(groups[p.group], 'preset:' + p.id, p.name);
    });
    var mine = group('My saved arms');
    saved.slice().sort(function(a, b) { return a.name.localeCompare(b.name); }).forEach(function(a) {
      option(mine, 'saved:' + a.name, a.name);
    });
    if (!saved.length) option(mine, 'none', 'None yet').disabled = true;

    select.value = current.kind === 'other' ? '' : current.kind + ':' + current.id;
    el('armName').value = current.kind === 'preset' ? '' : current.name;
    el('btnArmReload').disabled = current.kind === 'other';
    el('btnArmDelete').disabled = current.kind !== 'saved';
    DH.updateArmPicker();
  }

  // Called at the end of every rebuildArm()
  DH.updateArmPicker = function() {
    var edited = isEdited();
    el('armEdited').classList.toggle('visible', edited && current.kind !== 'other');
    if (edited && undo && undo.untilEdit) note('');           // going back now would throw the edit away
  };

  function note(text, undoFn, untilEdit) {
    undo = undoFn ? { run: undoFn, untilEdit: !!untilEdit } : null;
    el('armNoteText').textContent = text;
    el('armUndo').style.display = undo ? '' : 'none';
    el('armNote').classList.toggle('visible', !!text);
  }

  // ── Files ──

  function exportArm() {
    var name = el('armName').value.trim() || current.name;
    var config = DH.normalizeConfigData({ joints: state.joints, settings: state.settings, tcp: state.tcp });
    var json = JSON.stringify({ name: name, joints: config.joints, settings: config.settings, tcp: config.tcp }, null, 2);
    var url = URL.createObjectURL(new Blob([json], { type: 'application/json' }));
    var a = document.createElement('a');
    a.href = url;
    a.download = (name.replace(/[^\p{L}\p{N} ._-]+/gu, '').trim() || 'robot arm') + '.json';
    document.body.appendChild(a);
    a.click();
    setTimeout(function() { document.body.removeChild(a); URL.revokeObjectURL(url); }, 0);
    note('Exported ' + a.download + '.');
  }

  function importArm(file) {
    var reader = new FileReader();
    reader.onload = function(ev) {
      var data = null;
      try { data = JSON.parse(ev.target.result); } catch (err) { console.error('Import failed:', err); }
      if (!data || !Array.isArray(data.joints) || !data.joints.length) {
        note(file.name + ' is not a robot arm file. Nothing was changed.');
        return;
      }
      var back = snapshot();
      var name = typeof data.name === 'string' && data.name.trim() ? data.name.trim() : file.name.replace(/\.json$/i, '');
      show(data.joints, data.tcp, data.settings);
      setCurrent('other', '', name.slice(0, 60));
      note('Imported ' + current.name + '. Press Save to keep it in your list.', back, true);
    };
    reader.readAsText(file);
  }

  // ── Wiring ──

  DH.initStorageEvents = function() {
    el('armSelect').addEventListener('change', function() { loadArm(this.value); });
    el('btnArmReload').addEventListener('click', function() { loadArm(current.kind + ':' + current.id); });
    el('btnArmSave').addEventListener('click', saveArm);
    el('armName').addEventListener('keydown', function(e) { if (e.key === 'Enter') saveArm(); });
    el('btnArmDelete').addEventListener('click', deleteArm);
    el('armUndo').addEventListener('click', function() {
      var run = undo && undo.run;
      note('');
      if (run) run();
    });

    el('btnExport').addEventListener('click', exportArm);
    el('btnImport').addEventListener('click', function() { el('fileImport').click(); });
    el('fileImport').addEventListener('change', function(e) {
      if (e.target.files[0]) importArm(e.target.files[0]);
      e.target.value = '';
    });

    el('btnClear').addEventListener('click', function() {
      if (!confirm('Go back to the start-up arm and the default view? Your saved arms are kept.')) return;
      show(DH.DEFAULT_JOINTS, DH.DEFAULT_TCP, DH.DEFAULT_SETTINGS);
      setCurrent('preset', 'irb120', 'ABB IRB 120');
      note('');
    });

    window.addEventListener('pagehide', rememberView);
    document.addEventListener('visibilitychange', function() { if (document.hidden) rememberView(); });
    window.addEventListener('storage', function(e) { if (e.key === ARMS_KEY) drawPicker(); });   // saved in another tab

    loadedAs = signature();
    note('');
    drawPicker();
  };
})();
