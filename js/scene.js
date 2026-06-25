// ═══════════════════════════════════════════════════════════
//  Three.js Scene Setup
// ═══════════════════════════════════════════════════════════

(function() {
  var state = DH.state;

  // ── Scene, Camera, Renderer ──
  var scene = new THREE.Scene();
  scene.background = new THREE.Color('#ffcfa3');
  scene.fog = new THREE.FogExp2('#ffcfa3', 0.15);

  var camera = new THREE.PerspectiveCamera(50, 1, 0.01, 100);
  var renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
  renderer.setPixelRatio(window.devicePixelRatio);
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFSoftShadowMap;

  // ── Lighting ──
  scene.add(new THREE.AmbientLight('#ffb380', 0.6));
  var dirLight = new THREE.DirectionalLight('#fff5e6', 1.2);
  dirLight.position.set(3, 5, 4);
  dirLight.castShadow = true;
  dirLight.shadow.mapSize.set(1024, 1024);
  scene.add(dirLight);
  var fill = new THREE.DirectionalLight('#d68ba0', 0.6);
  fill.position.set(-2, 3, -3);
  scene.add(fill);
  scene.add(new THREE.HemisphereLight('#ffcfa3', '#a36652', 0.5));

  // ── Ground ──
  var ground = new THREE.Mesh(
    new THREE.PlaneGeometry(10, 10),
    new THREE.MeshStandardMaterial({ color: '#e6ba9c', roughness: 0.9 })
  );
  ground.rotation.x = -Math.PI / 2;
  ground.receiveShadow = true;
  scene.add(ground);

  // ── Grid ──
  var grid = new THREE.GridHelper(4, 40, '#c28d70', '#e0b498');
  grid.position.y = 0.001;
  scene.add(grid);

  // ── Quadrant Walls ──
  function createWallGrid(axis, sign) {
    var size = 2, height = 2, step = 0.1, eps = 0.001;
    var pts = [];
    for (var i = 0; i <= size / step + eps; i++) {
      var val = sign * (i * step);
      if (axis === 'X') {
        pts.push(new THREE.Vector3(val, 0, 0), new THREE.Vector3(val, height, 0));
      } else {
        pts.push(new THREE.Vector3(0, 0, val), new THREE.Vector3(0, height, val));
      }
    }
    for (var j = 0; j <= height / step + eps; j++) {
      var y = j * step;
      if (axis === 'X') {
        pts.push(new THREE.Vector3(0, y, 0), new THREE.Vector3(sign * size, y, 0));
      } else {
        pts.push(new THREE.Vector3(0, y, 0), new THREE.Vector3(0, y, sign * size));
      }
    }
    var geo = new THREE.BufferGeometry().setFromPoints(pts);
    var mat = new THREE.LineBasicMaterial({ color: '#e0b498', transparent: true, opacity: 0.35 });
    return new THREE.LineSegments(geo, mat);
  }

  var wallXPos = createWallGrid('X', 1);
  var wallXNeg = createWallGrid('X', -1);
  var wallZPos = createWallGrid('Z', 1);
  var wallZNeg = createWallGrid('Z', -1);
  scene.add(wallXPos, wallXNeg, wallZPos, wallZNeg);

  // ── Groups ──
  var armGroup = new THREE.Group();
  scene.add(armGroup);
  var targetMarkerGroup = new THREE.Group();
  scene.add(targetMarkerGroup);

  // ── Orbit State ──
  var orbit = {
    phi: 1.0,
    theta: 0.8,
    radius: 2.2,
    target: new THREE.Vector3(0, 0.4, 0),
    up: new THREE.Vector3(0, 1, 0),
  };

  function orbitPos() {
    return new THREE.Vector3(
      orbit.radius * Math.sin(orbit.phi) * Math.cos(orbit.theta),
      orbit.radius * Math.cos(orbit.phi),
      orbit.radius * Math.sin(orbit.phi) * Math.sin(orbit.theta)
    ).add(orbit.target);
  }

  var viewConfigsDH = {
    front:  { dir: new THREE.Vector3(0, -1, 0), up: new THREE.Vector3(0, 0, 1) },
    back:   { dir: new THREE.Vector3(0, 1, 0),  up: new THREE.Vector3(0, 0, 1) },
    left:   { dir: new THREE.Vector3(-1, 0, 0), up: new THREE.Vector3(0, 0, 1) },
    right:  { dir: new THREE.Vector3(1, 0, 0),  up: new THREE.Vector3(0, 0, 1) },
    top:    { dir: new THREE.Vector3(0, 0, 1),  up: new THREE.Vector3(0, 1, 0) },
    bottom: { dir: new THREE.Vector3(0, 0, -1), up: new THREE.Vector3(0, -1, 0) },
  };

  function transformDHVectorToScene(vecDh) {
    return vecDh.clone().transformDirection(DH.BASE_ROT);
  }

  function currentOrbitDirectionScene() {
    return orbitPos().clone().sub(orbit.target).normalize();
  }

  function setOrbitFromSceneDirection(directionScene, upScene) {
    var dir = directionScene.clone().normalize();
    orbit.phi = Math.acos(DH.clamp(dir.y, -1, 1));
    orbit.theta = Math.atan2(dir.z, dir.x);
    orbit.up.copy(upScene.clone().normalize());
  }

  function snapCameraView(name) {
    var cfg = viewConfigsDH[name];
    if (!cfg) return;
    setOrbitFromSceneDirection(
      transformDHVectorToScene(cfg.dir),
      transformDHVectorToScene(cfg.up)
    );
  }

  function getActiveCameraView() {
    var dirScene = currentOrbitDirectionScene();
    var bestName = null;
    var bestDot = 0.995;
    Object.keys(viewConfigsDH).forEach(function(name) {
      var dot = dirScene.dot(transformDHVectorToScene(viewConfigsDH[name].dir));
      if (dot > bestDot) {
        bestDot = dot;
        bestName = name;
      }
    });
    return bestName;
  }

  // ── Orbit Controls ──
  var isDragging = false, isRightDragging = false;
  var lastMouse = { x: 0, y: 0 };

  function initOrbitControls(domElement) {
    domElement.addEventListener('mousedown', function(e) {
      if (e.button === 2) isRightDragging = true;
      else {
        isDragging = true;
        orbit.up.set(0, 1, 0);
      }
      lastMouse = { x: e.clientX, y: e.clientY };
    });
    window.addEventListener('mouseup', function() { isDragging = false; isRightDragging = false; });
    window.addEventListener('mousemove', function(e) {
      var dx = e.clientX - lastMouse.x, dy = e.clientY - lastMouse.y;
      lastMouse = { x: e.clientX, y: e.clientY };
      if (isDragging) {
        orbit.theta -= dx * 0.005;
        orbit.phi = Math.max(0.1, Math.min(Math.PI - 0.1, orbit.phi + dy * 0.005));
      }
      if (isRightDragging) {
        var viewDir = orbitPos().clone().sub(orbit.target).normalize();
        var right = new THREE.Vector3().crossVectors(orbit.up, viewDir);
        if (right.lengthSq() < 1e-8) right.set(1, 0, 0);
        right.normalize();
        var vertical = new THREE.Vector3().crossVectors(viewDir, right).normalize();
        orbit.target.addScaledVector(right, -dx * 0.002);
        orbit.target.addScaledVector(vertical, dy * 0.002);
      }
    });
    domElement.addEventListener('wheel', function(e) {
      e.preventDefault();
      orbit.radius = Math.max(0.5, Math.min(10, orbit.radius + e.deltaY * 0.002));
      // Bug #7 fix: keep zoom slider in sync with manual scroll
      DH.syncZoomSlider();
    }, { passive: false });
    domElement.addEventListener('contextmenu', function(e) { e.preventDefault(); });

    // Bug #6 fix: pinch-to-zoom on touch devices
    var lastPinchDist = null;
    domElement.addEventListener('touchstart', function(e) {
      if (e.touches.length === 2) {
        isDragging = false;
        var dx = e.touches[0].clientX - e.touches[1].clientX;
        var dy = e.touches[0].clientY - e.touches[1].clientY;
        lastPinchDist = Math.sqrt(dx*dx + dy*dy);
      } else {
        isDragging = true;
        orbit.up.set(0, 1, 0);
        lastMouse = { x: e.touches[0].clientX, y: e.touches[0].clientY };
      }
    });
    window.addEventListener('touchend', function() { isDragging = false; lastPinchDist = null; });
    window.addEventListener('touchmove', function(e) {
      if (e.touches.length === 2 && lastPinchDist !== null) {
        // Pinch zoom
        var dx = e.touches[0].clientX - e.touches[1].clientX;
        var dy = e.touches[0].clientY - e.touches[1].clientY;
        var dist = Math.sqrt(dx*dx + dy*dy);
        orbit.radius = Math.max(0.5, Math.min(10, orbit.radius - (dist - lastPinchDist) * 0.005));
        lastPinchDist = dist;
        DH.syncZoomSlider();
        return;
      }
      if (!isDragging) return;
      var dx = e.touches[0].clientX - lastMouse.x, dy = e.touches[0].clientY - lastMouse.y;
      lastMouse = { x: e.touches[0].clientX, y: e.touches[0].clientY };
      orbit.theta -= dx * 0.005;
      orbit.phi = Math.max(0.1, Math.min(Math.PI - 0.1, orbit.phi + dy * 0.005));
    });
  }

  function initResize(viewport) {
    function onResize() {
      var w = viewport.clientWidth, h = viewport.clientHeight;
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
      renderer.setSize(w, h);
    }
    window.addEventListener('resize', onResize);
    onResize();
  }

  // ── Expose to DH namespace ──
  DH.scene = scene;
  DH.camera = camera;
  DH.renderer = renderer;
  DH.grid = grid;
  DH.orbit = orbit;
  DH.orbitPos = orbitPos;
  DH.armGroup = armGroup;
  DH.targetMarkerGroup = targetMarkerGroup;
  DH.walls = { xPos: wallXPos, xNeg: wallXNeg, zPos: wallZPos, zNeg: wallZNeg };
  DH.snapCameraView = snapCameraView;
  DH.getActiveCameraView = getActiveCameraView;
  DH.initOrbitControls = initOrbitControls;
  DH.initResize = initResize;
})();
