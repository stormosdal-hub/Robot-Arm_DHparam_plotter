// ═══════════════════════════════════════════════════════════
//  Shared Application State
// ═══════════════════════════════════════════════════════════

DH.cloneJoint = function(joint) {
  return Object.assign({}, joint);
};

DH.cloneJoints = function(joints) {
  return joints.map(DH.cloneJoint);
};

DH.numOr = function(value, fallback) {
  return typeof value === 'number' && isFinite(value) ? value : fallback;
};

DH.clamp = function(value, min, max) {
  return Math.max(min, Math.min(max, value));
};

DH.isSliding = function(joint) { return joint.type === 'P'; };

// Joints that can actually move (min = max makes a fixed one)
DH.dofCount = function(joints) {
  return joints.filter(function(j) { return j.maxTheta > j.minTheta; }).length;
};

DH.normalizeJoint = function(joint) {
  var safe = joint || {};
  var sliding = DH.isSliding(safe);
  var minTheta = DH.numOr(safe.minTheta, sliding ? 0 : -180);
  var maxTheta = DH.numOr(safe.maxTheta, sliding ? 0.2 : 180);
  if (minTheta > maxTheta) {
    var tmp = minTheta;
    minTheta = maxTheta;
    maxTheta = tmp;
  }
  return {
    type: sliding ? 'P' : 'R',
    a: DH.numOr(safe.a, 0),
    alpha: DH.numOr(safe.alpha, 0),
    d: DH.numOr(safe.d, 0),
    offset: DH.numOr(safe.offset, 0),          // missing in older saves
    theta: DH.clamp(DH.numOr(safe.theta, 0), minTheta, maxTheta),
    minTheta: minTheta,
    maxTheta: maxTheta,
    showFrame: safe.showFrame != null ? !!safe.showFrame : true,
    other: safe.other || null,                 // q and limits from before the type was switched
  };
};

DH.normalizeJoints = function(joints, fallbackJoints) {
  var source = Array.isArray(joints) && joints.length ? joints : (fallbackJoints || DH.DEFAULT_JOINTS);
  return source.map(DH.normalizeJoint);
};

DH.normalizeTCP = function(tcp) {
  var safe = tcp || {};
  return {
    x: DH.numOr(safe.x, 0),
    y: DH.numOr(safe.y, 0),
    z: DH.numOr(safe.z, 0),
    roll: DH.numOr(safe.roll, 0),
    pitch: DH.numOr(safe.pitch, 0),
    yaw: DH.numOr(safe.yaw, 0),
  };
};

DH.normalizeSettings = function(settings) {
  var safe = settings || {};
  return {
    zoom: DH.numOr(safe.zoom, DH.DEFAULT_SETTINGS.zoom),
    thickness: DH.numOr(safe.thickness, DH.DEFAULT_SETTINGS.thickness),
    axisLen: DH.numOr(safe.axisLen, DH.DEFAULT_SETTINGS.axisLen),
    frameThick: DH.numOr(safe.frameThick, DH.DEFAULT_SETTINGS.frameThick),
    arcArrowGrowth: DH.clamp(DH.numOr(safe.arcArrowGrowth, DH.DEFAULT_SETTINGS.arcArrowGrowth), 0, 1),
    taskOrientationMode: safe.taskOrientationMode === 'world' ? 'world' : 'tool',
    showGrid: safe.showGrid != null ? !!safe.showGrid : DH.DEFAULT_SETTINGS.showGrid,
    showDropLines: safe.showDropLines != null ? !!safe.showDropLines : DH.DEFAULT_SETTINGS.showDropLines,
    showVertGrids: safe.showVertGrids != null ? !!safe.showVertGrids : DH.DEFAULT_SETTINGS.showVertGrids,
    showClaw: safe.showClaw != null ? !!safe.showClaw : DH.DEFAULT_SETTINGS.showClaw,
    clawAngle: DH.numOr(safe.clawAngle, DH.DEFAULT_SETTINGS.clawAngle),
    showWorkspace: safe.showWorkspace != null ? !!safe.showWorkspace : DH.DEFAULT_SETTINGS.showWorkspace,
    wsMode: ['exact', 'spin', 'any'].indexOf(safe.wsMode) >= 0 ? safe.wsMode : DH.DEFAULT_SETTINGS.wsMode,
    wsSide: safe.wsSide != null ? !!safe.wsSide : DH.DEFAULT_SETTINGS.wsSide,
    wsLevel: safe.wsLevel != null ? !!safe.wsLevel : DH.DEFAULT_SETTINGS.wsLevel,
    wsShell: safe.wsShell != null ? !!safe.wsShell : DH.DEFAULT_SETTINGS.wsShell,
    wsAboveFloor: safe.wsAboveFloor != null ? !!safe.wsAboveFloor : DH.DEFAULT_SETTINGS.wsAboveFloor,
    wsDetail: DH.clamp(Math.round(DH.numOr(safe.wsDetail, DH.DEFAULT_SETTINGS.wsDetail)), 24, 96),
    wsOpacity: DH.clamp(DH.numOr(safe.wsOpacity, DH.DEFAULT_SETTINGS.wsOpacity), 0.01, 1),
  };
};

DH.normalizeConfigData = function(data) {
  var safe = data || {};
  return {
    joints: DH.normalizeJoints(safe.joints),
    settings: DH.normalizeSettings(safe.settings),
    tcp: DH.normalizeTCP(safe.tcp),
  };
};

DH.resetIKState = function() {
  DH.state.ikConverged = true;
  DH.state.ikError = 0;
  DH.state.ikOriError = 0;
  DH.state.ikLimitHits = [];
  DH.state.ikSwitched = false;
};

DH.state = {
  joints: DH.cloneJoints(DH.DEFAULT_JOINTS),

  settings: DH.normalizeSettings(DH.DEFAULT_SETTINGS),

  taskTarget: { x: 0, y: 0, z: 0, roll: 0, pitch: 0, yaw: 0, toolX: 0, toolY: 0, toolZ: 0 },
  taskBaseOrientation: new THREE.Matrix4().identity(),
  tcp:        DH.normalizeTCP(DH.DEFAULT_TCP),
  activeTab: 'joint',
  ikConverged: true,
  ikError: 0,
  ikOriError: 0,
  ikLimitHits: [],
  ikSwitched: false,   // IK had to jump to another elbow / wrist pose
  activeJointIndex: null,

  // Workspace
  ws: null,   // owned by workspace-view.js
};

// ═══════════════════════════════════════════════════════════
//  App Registry — modules register functions here so other
//  modules can call them without load-order issues.
// ═══════════════════════════════════════════════════════════

DH.app = {
  rebuildArm: null,
  rebuildTargetMarker: null,
  buildUI: null,
  syncJointUI: null,
  syncTaskFromFK: null,
  updateIKStatus: null,
  updateMatricesUI: null,
  clearWorkspaceData: null,
  computeWorkspace: null,
  refreshWorkspaceDisplay: null,
  requestWorkspaceRefresh: null,
  runIK: null,
};
