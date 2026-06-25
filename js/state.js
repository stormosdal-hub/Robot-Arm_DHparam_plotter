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

DH.normalizeJoint = function(joint) {
  var safe = joint || {};
  var minTheta = DH.numOr(safe.minTheta, -180);
  var maxTheta = DH.numOr(safe.maxTheta, 180);
  if (minTheta > maxTheta) {
    var tmp = minTheta;
    minTheta = maxTheta;
    maxTheta = tmp;
  }
  return {
    a: DH.numOr(safe.a, 0),
    alpha: DH.numOr(safe.alpha, 0),
    d: DH.numOr(safe.d, 0),
    theta: DH.clamp(DH.numOr(safe.theta, 0), minTheta, maxTheta),
    minTheta: minTheta,
    maxTheta: maxTheta,
    showFrame: safe.showFrame != null ? !!safe.showFrame : true,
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
    wsResolution: Math.max(6, Math.round(DH.numOr(safe.wsResolution, DH.DEFAULT_SETTINGS.wsResolution))),
    wsDotSize: DH.numOr(safe.wsDotSize, DH.DEFAULT_SETTINGS.wsDotSize),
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
  activeJointIndex: null,

  // Workspace
  wsPointsMesh: null,
  wsRawPositions: null,
  wsRadii: null,
  wsRadiusMin: 0,
  wsRadiusMax: 1,
  wsLayered: false,
  wsComputeToken: 0,
  wsComputing: false,
  wsRefreshTimer: null,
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
