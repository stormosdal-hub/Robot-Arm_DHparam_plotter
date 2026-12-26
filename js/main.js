// ═══════════════════════════════════════════════════════════
//  Main Entry Point — Wires all modules together
// ═══════════════════════════════════════════════════════════

(function() {
  var state = DH.state, app = DH.app;

  // ── Register functions into the app registry ──
  app.rebuildArm          = DH.rebuildArm;
  app.rebuildTargetMarker = DH.rebuildTargetMarker;
  app.buildUI             = DH.buildUI;
  app.syncJointUI         = DH.syncJointUI;
  app.syncTaskFromFK      = DH.syncTaskFromFK;
  app.updateIKStatus      = DH.updateIKStatus;
  app.updateMatricesUI    = DH.updateMatricesUI;
  app.clearWorkspaceData  = DH.clearWorkspaceData;
  app.computeWorkspace    = DH.computeWorkspace;
  app.refreshWorkspaceDisplay = DH.refreshWorkspaceDisplay;
  app.requestWorkspaceRefresh = DH.requestWorkspaceRefresh;
  app.runIK               = DH.runIK;

  // ── Attach renderer to viewport ──
  var viewport = document.getElementById('viewport');
  viewport.appendChild(DH.renderer.domElement);

  // ── Initialize subsystems ──
  DH.initOrbitControls(DH.renderer.domElement);
  DH.initResize(viewport);
  DH.restoreView();
  DH.initUIEvents();
  DH.initStorageEvents();
  DH.runSelfChecks();

  // ── Build initial state ──
  DH.buildUI();
  DH.rebuildArm();

  // ── Animation Loop ──
  function animate() {
    requestAnimationFrame(animate);
    DH.camera.position.copy(DH.orbitPos());
    DH.camera.up.copy(DH.orbit.up);
    DH.camera.lookAt(DH.orbit.target);

    var walls = DH.walls;
    if (state.settings.showVertGrids) {
      walls.xPos.visible = (DH.camera.position.x < 0);
      walls.xNeg.visible = (DH.camera.position.x >= 0);
      walls.zPos.visible = (DH.camera.position.z < 0);
      walls.zNeg.visible = (DH.camera.position.z >= 0);
    } else {
      walls.xPos.visible = false;
      walls.xNeg.visible = false;
      walls.zPos.visible = false;
      walls.zNeg.visible = false;
    }

    if (DH.updateBlinkingArcHighlights) DH.updateBlinkingArcHighlights(performance.now());
    DH.renderer.render(DH.scene, DH.camera);
    if (DH.updateViewAxisIndicator) DH.updateViewAxisIndicator();
  }

  animate();
})();
