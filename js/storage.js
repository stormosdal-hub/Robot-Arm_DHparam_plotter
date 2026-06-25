// ═══════════════════════════════════════════════════════════
//  Save / Load / Export / Import / Clear
// ═══════════════════════════════════════════════════════════

(function() {
  var state = DH.state, app = DH.app;

  function getConfigData() {
    var config = DH.normalizeConfigData({
      joints: state.joints,
      settings: state.settings,
      tcp: state.tcp,
    });
    return {
      joints: DH.cloneJoints(config.joints),
      settings: Object.assign({}, config.settings),
      tcp: Object.assign({}, config.tcp),
    };
  }

  function applyConfigData(data) {
    var config = DH.normalizeConfigData(data);
    state.joints = config.joints;
    state.settings = Object.assign({}, state.settings, config.settings);
    state.tcp = config.tcp;
    state.activeJointIndex = null;
    DH.resetIKState();
    app.clearWorkspaceData();
    app.buildUI();   // rebuilds TCP inputs from state.tcp
    app.rebuildArm();
    if (state.activeTab === 'task') app.syncTaskFromFK();
    app.requestWorkspaceRefresh();
  }

  function flashButton(id, text, color) {
    var btn = document.getElementById(id);
    var orig = btn.innerHTML;
    btn.innerHTML = text;
    btn.style.color = color;
    setTimeout(function() { btn.innerHTML = orig; btn.style.color = ''; }, 1500);
  }

  DH.initStorageEvents = function() {
    document.getElementById('btnSave').addEventListener('click', function() {
      localStorage.setItem(DH.STORAGE_KEY, JSON.stringify(getConfigData()));
      flashButton('btnSave', '\u2714 Saved!', '#2ca02c');
    });

    document.getElementById('btnLoad').addEventListener('click', function() {
      var saved = localStorage.getItem(DH.STORAGE_KEY);
      if (!saved) { flashButton('btnLoad', '\u26a0 No save', '#d62728'); return; }
      try {
        applyConfigData(JSON.parse(saved));
        flashButton('btnLoad', '\u2714 Loaded!', '#2ca02c');
      } catch (e) {
        console.error('Load failed:', e);
        flashButton('btnLoad', '\u26a0 Error', '#d62728');
      }
    });

    document.getElementById('btnExport').addEventListener('click', function() {
      var json = JSON.stringify(getConfigData(), null, 2);
      var blob = new Blob([json], { type: 'application/json' });
      var url = URL.createObjectURL(blob);
      var a = document.createElement('a');
      a.href = url; a.download = 'dh_config.json';
      document.body.appendChild(a);
      a.click();
      setTimeout(function() { document.body.removeChild(a); URL.revokeObjectURL(url); }, 0);
      flashButton('btnExport', '\u2714 Exported!', '#9467bd');
    });

    document.getElementById('btnImport').addEventListener('click', function() {
      document.getElementById('fileImport').click();
    });

    document.getElementById('fileImport').addEventListener('change', function(e) {
      var file = e.target.files[0];
      if (!file) return;
      var reader = new FileReader();
      reader.onload = function(ev) {
        try {
          applyConfigData(JSON.parse(ev.target.result));
          flashButton('btnImport', '\u2714 Imported!', '#2ca02c');
        } catch (err) {
          alert('Invalid DH config JSON file.');
          console.error('Import failed:', err);
        }
      };
      reader.readAsText(file);
      e.target.value = '';
    });

    document.getElementById('btnClear').addEventListener('click', function() {
      if (!confirm('Reset all DH parameters and joint limits to defaults?')) return;
      state.joints = DH.cloneJoints(DH.DEFAULT_JOINTS);
      state.settings = DH.normalizeSettings(DH.DEFAULT_SETTINGS);
      state.tcp = DH.normalizeTCP(DH.DEFAULT_TCP);
      state.activeJointIndex = null;
      DH.resetIKState();
      app.clearWorkspaceData();
      app.buildUI();
      app.rebuildArm();
      app.requestWorkspaceRefresh();
      flashButton('btnClear', '\u2714 Reset!', '#d62728');
    });
  };
})();
