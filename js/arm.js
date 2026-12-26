// ═══════════════════════════════════════════════════════════
//  3D Arm Visualization
// ═══════════════════════════════════════════════════════════

(function() {
  var state = DH.state, app = DH.app;
  var POSITIVE_ARC_COLOR = '#bf0202';
  var NEGATIVE_ARC_COLOR = '#00ffff';
  var LIMIT_BLINK_BASE_COLOR = '#ffff00';
  var OFFSET_ARC_COLOR = '#6b5f58';
  var RAIL_COLOR = '#4d5570';

  DH.blinkingArcMaterials = [];
  DH.updateBlinkingArcHighlights = function(timeMs) {
    for (var i = 0; i < DH.blinkingArcMaterials.length; i++) {
      var entry = DH.blinkingArcMaterials[i];
      var blinkOn = Math.floor((timeMs + entry.phaseMs) / 160) % 2 === 0;
      var nextColor = blinkOn ? entry.flashColor : entry.baseColor;
      entry.material.color.set(nextColor);
      if (entry.material.emissive) entry.material.emissive.set(nextColor);
      entry.material.needsUpdate = true;
    }
  };

  function collectDisposableResources(object, geometries, materials) {
    if (object.geometry) geometries.add(object.geometry);
    if (object.material) {
      if (Array.isArray(object.material)) {
        object.material.forEach(function(material) { materials.add(material); });
      } else {
        materials.add(object.material);
      }
    }
    for (var i = 0; i < object.children.length; i++) {
      collectDisposableResources(object.children[i], geometries, materials);
    }
  }

  function clearGroup(group) {
    while (group.children.length) {
      var c = group.children[0];
      var geometries = new Set();
      var materials = new Set();
      collectDisposableResources(c, geometries, materials);
      group.remove(c);
      geometries.forEach(function(geometry) { geometry.dispose(); });
      materials.forEach(function(material) { material.dispose(); });
    }
  }

  function updatePoseReadout(eeRawDH, tcpDH, jointCount) {
    var eePosArr = DH.matPos(eeRawDH);
    document.getElementById('eeX').textContent = eePosArr[0].toFixed(4);
    document.getElementById('eeY').textContent = eePosArr[1].toFixed(4);
    document.getElementById('eeZ').textContent = eePosArr[2].toFixed(4);

    var tcpPosArr = DH.matPos(tcpDH);
    document.getElementById('tcpX').textContent = tcpPosArr[0].toFixed(4);
    document.getElementById('tcpY').textContent = tcpPosArr[1].toFixed(4);
    document.getElementById('tcpZ').textContent = tcpPosArr[2].toFixed(4);

    document.getElementById('subtitle').textContent = 'Three.js \u00b7 ' + jointCount + '-DOF \u00b7 Interactive';
  }

  DH.rebuildTargetMarker = function() {
    clearGroup(DH.targetMarkerGroup);
    if (state.activeTab !== 'task') return;

    var settings = state.settings;
    var targetMatrix = DH.getTaskTargetMatrix();
    var displayMat = DH.BASE_ROT.clone().multiply(targetMatrix);
    var markerFrame = new THREE.Group();
    markerFrame.applyMatrix4(displayMat);
    DH.targetMarkerGroup.add(markerFrame);

    var ghostSphere = new THREE.Mesh(
      new THREE.SphereGeometry(0.018, 16, 16),
      new THREE.MeshStandardMaterial({
        color: '#ff4444', transparent: true, opacity: 0.5,
        emissive: '#ff4444', emissiveIntensity: 0.4,
      })
    );
    markerFrame.add(ghostSphere);

    var ringMat = new THREE.MeshBasicMaterial({ color: '#ff4444', transparent: true, opacity: 0.3 });
    ['x','y','z'].forEach(function(axis) {
      var ring = new THREE.Mesh(new THREE.TorusGeometry(0.03, 0.002, 8, 24), ringMat);
      if (axis === 'x') ring.rotation.y = Math.PI / 2;
      else if (axis === 'y') ring.rotation.x = Math.PI / 2;
      markerFrame.add(ring);
    });

    var al = settings.axisLen * 0.5;
    var xDir = new THREE.Vector3(al, 0, 0);
    var yDir = new THREE.Vector3(0, al, 0);
    var zDir = new THREE.Vector3(0, 0, al);

    function addGhostAxis(dir, color) {
      var len = dir.length();
      var cyl = new THREE.Mesh(
        new THREE.CylinderGeometry(0.002, 0.002, len, 4),
        new THREE.MeshBasicMaterial({ color: color, transparent: true, opacity: 0.5 })
      );
      cyl.position.copy(dir.clone().multiplyScalar(0.5));
      cyl.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir.clone().normalize());
      markerFrame.add(cyl);
    }
    addGhostAxis(xDir, '#ff4444');
    addGhostAxis(yDir, '#44ff44');
    addGhostAxis(zDir, '#4488ff');
  };

  DH.rebuildArm = function() {
    clearGroup(DH.armGroup);
    DH.blinkingArcMaterials = [];

    var joints = state.joints, settings = state.settings, activeJointIndex = state.activeJointIndex;
    var thickness = settings.thickness, axisLen = settings.axisLen, frameThick = settings.frameThick;
    var arcArrowGrowth = settings.arcArrowGrowth;
    var showDropLines = settings.showDropLines, showGrid = settings.showGrid;
    var showClaw = settings.showClaw, clawAngle = DH.CLAW_OPEN_ANGLE;

    var dhTransforms = DH.fkChain(joints);
    var transforms = dhTransforms.map(function(t) { return DH.BASE_ROT.clone().multiply(t); });
    var positions = transforms.map(function(t) { return new THREE.Vector3().setFromMatrixPosition(t); });

    DH.grid.visible = showGrid;

    // ── Links ──
    var addRod = function(p1, p2, radius, color) {
      var dist = p1.distanceTo(p2);
      if (dist < 0.001) return;
      var mid = new THREE.Vector3().addVectors(p1, p2).multiplyScalar(0.5);
      var dir = new THREE.Vector3().subVectors(p2, p1).normalize();
      var cyl = new THREE.Mesh(
        new THREE.CylinderGeometry(radius, radius, dist, 16),
        new THREE.MeshStandardMaterial({ color: color, roughness: 0.4, metalness: 0.6 })
      );
      cyl.position.copy(mid);
      cyl.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir);
      cyl.castShadow = true;
      DH.armGroup.add(cyl);
    };

    for (var i = 0; i < positions.length - 1; i++) {
      if (!DH.isSliding(joints[i])) {
        addRod(positions[i], positions[i + 1], thickness, '#8a8fb5');
        continue;
      }
      // Sliding joint: a thin rail between its two stops, a slim rod out to the carriage, then the link
      var axis = new THREE.Vector3().setFromMatrixColumn(transforms[i], 2).normalize();
      var along = function(dist) { return positions[i].clone().addScaledVector(axis, dist); };
      var lowStop = along(joints[i].d + joints[i].minTheta), highStop = along(joints[i].d + joints[i].maxTheta);
      var carriage = along(DH.dhD(joints[i]));
      addRod(positions[i], carriage, thickness * 0.6, '#c3c8dc');
      addRod(carriage, positions[i + 1], thickness, '#8a8fb5');
      addRod(lowStop, highStop, thickness * 0.2, RAIL_COLOR);
      var lip = axis.clone().multiplyScalar(thickness * 0.12);
      [lowStop, highStop].forEach(function(p) {
        addRod(p.clone().sub(lip), p.clone().add(lip), thickness * 1.1, RAIL_COLOR);
      });
    }

    // ── Joint Spheres ──
    for (var i = 0; i < positions.length; i++) {
      var c = DH.JOINT_COLORS[i % DH.JOINT_COLORS.length];
      var r = i === positions.length - 1 ? thickness * 0.8 : thickness * 1.5;
      var slides = i < joints.length && DH.isSliding(joints[i]);        // a block instead of a ball
      var sphere = new THREE.Mesh(
        slides ? new THREE.BoxGeometry(r * 1.7, r * 1.7, r * 1.7) : new THREE.SphereGeometry(r, 24, 24),
        new THREE.MeshStandardMaterial({ color: c, roughness: 0.3, metalness: 0.5, emissive: c, emissiveIntensity: 0.15 })
      );
      sphere.position.copy(positions[i]);
      if (slides) sphere.quaternion.setFromRotationMatrix(DH.getRotationMatrix(transforms[i]));
      sphere.castShadow = true;
      DH.armGroup.add(sphere);
    }

    // ── Axis Frames ──
    for (var i = 0; i < transforms.length; i++) {
      var t = transforms[i];
      var origin = new THREE.Vector3().setFromMatrixPosition(t);
      var xDir = new THREE.Vector3(t.elements[0], t.elements[1], t.elements[2]).normalize().multiplyScalar(axisLen);
      var yDir = new THREE.Vector3(t.elements[4], t.elements[5], t.elements[6]).normalize().multiplyScalar(axisLen);
      var zDir = new THREE.Vector3(t.elements[8], t.elements[9], t.elements[10]).normalize().multiplyScalar(axisLen);

      var isActiveFrame = (activeJointIndex === i);
      var isNextJoint = (activeJointIndex !== null && i === activeJointIndex + 1);
      var showFrame = i < joints.length ? joints[i].showFrame !== false : true;
      var limitState = null;
      if (i < joints.length) {
        var limitEps = DH.isSliding(joints[i]) ? 0.0005 : 0.05;
        if (Math.abs(joints[i].theta - joints[i].maxTheta) <= limitEps) limitState = 'max';
        else if (Math.abs(joints[i].theta - joints[i].minTheta) <= limitEps) limitState = 'min';
      }
      var isJointAtLimit = limitState !== null;
      if (!showFrame) continue;

      var addAxisLine = function(dir, color, isThick) {
        var len = dir.length();
        var radius = isThick ? (frameThick * 3) : frameThick;
        if (isNextJoint && !isThick) {
          var dashSize = axisLen * 0.15, gapSize = axisLen * 0.1;
          var currentDist = 0;
          while (currentDist < len) {
            var segmentLen = Math.min(dashSize, len - currentDist);
            var cyl = new THREE.Mesh(
              new THREE.CylinderGeometry(radius, radius, segmentLen, 8),
              new THREE.MeshBasicMaterial({ color: color })
            );
            var offset = currentDist + (segmentLen / 2);
            cyl.position.copy(origin.clone().add(dir.clone().normalize().multiplyScalar(offset)));
            cyl.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir.clone().normalize());
            DH.armGroup.add(cyl);
            currentDist += dashSize + gapSize;
          }
        } else {
          var cyl = new THREE.Mesh(
            new THREE.CylinderGeometry(radius, radius, len, 8),
            new THREE.MeshBasicMaterial({ color: color })
          );
          cyl.position.copy(origin.clone().add(dir.clone().multiplyScalar(0.5)));
          cyl.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir.clone().normalize());
          DH.armGroup.add(cyl);
        }
      };

      addAxisLine(xDir, '#ff4444', isActiveFrame);
      addAxisLine(yDir, '#44ff44', isActiveFrame);
      addAxisLine(zDir, '#4488ff', isActiveFrame);

      var addCone = function(dir, color, isActive) {
        var scale = isActive ? 1.6 : 1.0;
        var cone = new THREE.Mesh(
          new THREE.ConeGeometry(axisLen * 0.08 * scale, axisLen * 0.2 * scale, 8),
          new THREE.MeshStandardMaterial({
            color: color, emissive: color, emissiveIntensity: isActive ? 0.8 : 0.3,
            transparent: isNextJoint, opacity: isNextJoint ? 0.4 : 1.0,
          })
        );
        cone.position.copy(origin.clone().add(dir));
        cone.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), dir.clone().normalize());
        DH.armGroup.add(cone);
      };

      addCone(xDir, '#ff4444', isActiveFrame);
      addCone(yDir, '#44ff44', isActiveFrame);
      addCone(zDir, '#4488ff', isActiveFrame);

      // ── Rotation arc, or travel arrow for a sliding joint ──
      // Grey: from the frame to where the joint reads 0. Coloured: the joint value from there.
      var arcRadius = axisLen * 0.35;
      var arcCenter = origin.clone().add(zDir.clone().multiplyScalar(0.75));
      var arcPoints = function(fromDeg, sweepDeg) {
        var xHat = xDir.clone().normalize(), yHat = yDir.clone().normalize();
        var count = Math.max(12, Math.floor(Math.abs(sweepDeg) / 4)), pts = [];
        for (var s = 0; s <= count; s++) {
          var ang = (fromDeg + (s / count) * sweepDeg) * DH.DEG2RAD;
          pts.push(arcCenter.clone()
            .add(xHat.clone().multiplyScalar(arcRadius * Math.cos(ang)))
            .add(yHat.clone().multiplyScalar(arcRadius * Math.sin(ang)))
          );
        }
        return pts;
      };
      // Straight version, beside the rod: from and travel in metres along Z
      var travelPoints = function(from, travel) {
        var start = origin.clone().addScaledVector(xDir.clone().normalize(), Math.max(arcRadius, thickness * 2)), pts = [];
        for (var s = 0; s <= 12; s++) pts.push(start.clone().addScaledVector(zDir.clone().normalize(), from + (s / 12) * travel));
        return pts;
      };
      var addArcTube = function(pts, radius, material) {
        var curve = new THREE.CatmullRomCurve3(pts);
        DH.armGroup.add(new THREE.Mesh(new THREE.TubeGeometry(curve, pts.length - 1, radius, 8, false), material));
      };

      if (i < joints.length && Math.abs(joints[i].offset || 0) > 0.1) {
        addArcTube(arcPoints(0, joints[i].offset), frameThick, new THREE.MeshBasicMaterial({ color: OFFSET_ARC_COLOR }));
      }

      var isSlide = i < joints.length && DH.isSliding(joints[i]);
      if (isSlide && Math.abs(joints[i].d) > 0.002) {
        addArcTube(travelPoints(0, joints[i].d), frameThick, new THREE.MeshBasicMaterial({ color: OFFSET_ARC_COLOR }));
      }

      if (i < joints.length && Math.abs(joints[i].theta) > (isSlide ? 0.002 : 0.1)) {
        var arcPts = isSlide ? travelPoints(joints[i].d, joints[i].theta) : arcPoints(joints[i].offset || 0, joints[i].theta);
        var arcColor = joints[i].theta >= 0 ? POSITIVE_ARC_COLOR : NEGATIVE_ARC_COLOR;
        var tubeRadius = isActiveFrame ? (frameThick * 3) : frameThick;
        var arcTubeMaterial = new THREE.MeshBasicMaterial({ color: arcColor });
        addArcTube(arcPts, tubeRadius, arcTubeMaterial);

        var lastPt = arcPts[arcPts.length - 1];
        var prevPt = arcPts[arcPts.length - 2];
        var tangent = new THREE.Vector3().subVectors(lastPt, prevPt).normalize();

        var baseArcArrowRadius = axisLen * 0.05;
        var baseArcArrowHeight = axisLen * 0.12;
        var thicknessBoost = Math.max(0, tubeRadius - frameThick);
        var arcArrowRadius = baseArcArrowRadius + thicknessBoost * arcArrowGrowth;
        var arcArrowHeight = baseArcArrowHeight + thicknessBoost * arcArrowGrowth * 2;
        var arcArrowMaterial = new THREE.MeshStandardMaterial({ color: arcColor, emissive: arcColor, emissiveIntensity: isActiveFrame ? 0.8 : 0.3 });
        var arcArrow = new THREE.Mesh(
          new THREE.ConeGeometry(arcArrowRadius, arcArrowHeight, 8),
          arcArrowMaterial
        );
        arcArrow.position.copy(lastPt);
        arcArrow.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), tangent);
        DH.armGroup.add(arcArrow);

        if (isJointAtLimit) {
          var limitFlashColor = limitState === 'max' ? POSITIVE_ARC_COLOR : NEGATIVE_ARC_COLOR;
          DH.blinkingArcMaterials.push(
            { material: arcTubeMaterial, baseColor: LIMIT_BLINK_BASE_COLOR, flashColor: limitFlashColor, phaseMs: i * 70 },
            { material: arcArrowMaterial, baseColor: LIMIT_BLINK_BASE_COLOR, flashColor: limitFlashColor, phaseMs: i * 70 }
          );
        }
      }
    }

    // ── Claw ──
    if (showClaw && joints.length > 0) {
      var finalTransform = transforms[transforms.length - 1];
      var clawGroup = new THREE.Group();
      clawGroup.applyMatrix4(finalTransform);
      var t = DH.CLAW_SIZE;
      var clawMat = new THREE.MeshStandardMaterial({ color: '#555555', metalness: 0.8, roughness: 0.3 });

      var base = new THREE.Mesh(new THREE.BoxGeometry(t*2.5, t*1.5, t*0.8), clawMat);
      base.position.set(0, 0, t * 1.2);
      base.castShadow = true;
      clawGroup.add(base);

      var fingerLen = t * 3.5;
      var halfAngle = (clawAngle * DH.DEG2RAD) / 2;
      var pivotZ = t * 1.6;
      var fingerWidth = t * 0.6;
      var jawGap = t * (1.2 + 2.4 * Math.sin(halfAngle));
      var jawOffsetX = (jawGap * 0.5) + (fingerWidth * 0.5);
      var fingerCenterZ = pivotZ + (fingerLen * 0.5);

      var lFinger = new THREE.Mesh(new THREE.BoxGeometry(fingerWidth, t*1.5, fingerLen), clawMat);
      lFinger.position.set(jawOffsetX, 0, fingerCenterZ);
      lFinger.castShadow = true;
      clawGroup.add(lFinger);

      var rFinger = new THREE.Mesh(new THREE.BoxGeometry(fingerWidth, t*1.5, fingerLen), clawMat);
      rFinger.position.set(-jawOffsetX, 0, fingerCenterZ);
      rFinger.castShadow = true;
      clawGroup.add(rFinger);

      DH.armGroup.add(clawGroup);
    }

    // ── TCP Transform (computed once, reused below) ──
    var tcpOffsetMat = DH.getTCPOffsetMatrix();
    var eeRawDH     = dhTransforms[dhTransforms.length - 1];
    var tcpDH       = eeRawDH.clone().multiply(tcpOffsetMat);
    var tcpDispMat  = DH.BASE_ROT.clone().multiply(tcpDH);
    var tcpPos      = new THREE.Vector3().setFromMatrixPosition(tcpDispMat);
    var eeFlange    = positions[positions.length - 1];
    var tcpColor    = '#ff8c00';

    var tcp = DH.state.tcp;
    var hasTCPOffset = Math.abs(tcp.x) > 0.0001 || Math.abs(tcp.y) > 0.0001 || Math.abs(tcp.z) > 0.0001 ||
                      Math.abs(tcp.roll) > 0.01  || Math.abs(tcp.pitch) > 0.01 || Math.abs(tcp.yaw) > 0.01;

    // ── TCP Marker ──
    if (joints.length > 0) {
      // Sphere at TCP
      var tcpSphere = new THREE.Mesh(
        new THREE.SphereGeometry(thickness * 1.4, 16, 16),
        new THREE.MeshStandardMaterial({ color: tcpColor, emissive: tcpColor, emissiveIntensity: 0.45, roughness: 0.3, metalness: 0.5 })
      );
      tcpSphere.position.copy(tcpPos);
      DH.armGroup.add(tcpSphere);

      // Axis frame at TCP (slightly smaller than joint frames)
      var tcpALen  = axisLen * 0.65;
      var tcpFThk  = frameThick * 1.5;
      var tcpXDir  = new THREE.Vector3(tcpDispMat.elements[0], tcpDispMat.elements[1], tcpDispMat.elements[2]).normalize().multiplyScalar(tcpALen);
      var tcpYDir  = new THREE.Vector3(tcpDispMat.elements[4], tcpDispMat.elements[5], tcpDispMat.elements[6]).normalize().multiplyScalar(tcpALen);
      var tcpZDir  = new THREE.Vector3(tcpDispMat.elements[8], tcpDispMat.elements[9], tcpDispMat.elements[10]).normalize().multiplyScalar(tcpALen);

      [{ d: tcpXDir, c: '#ff4444' }, { d: tcpYDir, c: '#44ff44' }, { d: tcpZDir, c: '#4488ff' }].forEach(function(ax) {
        var len = ax.d.length();
        var cyl = new THREE.Mesh(
          new THREE.CylinderGeometry(tcpFThk, tcpFThk, len, 8),
          new THREE.MeshBasicMaterial({ color: ax.c })
        );
        cyl.position.copy(tcpPos.clone().add(ax.d.clone().multiplyScalar(0.5)));
        cyl.quaternion.setFromUnitVectors(new THREE.Vector3(0,1,0), ax.d.clone().normalize());
        DH.armGroup.add(cyl);

        var cone = new THREE.Mesh(
          new THREE.ConeGeometry(tcpALen * 0.08, tcpALen * 0.2, 8),
          new THREE.MeshBasicMaterial({ color: ax.c })
        );
        cone.position.copy(tcpPos.clone().add(ax.d));
        cone.quaternion.setFromUnitVectors(new THREE.Vector3(0,1,0), ax.d.clone().normalize());
        DH.armGroup.add(cone);
      });

      // Dashed stem from flange → TCP (only when there is a real offset)
      if (hasTCPOffset) {
        var stemGeo = new THREE.BufferGeometry().setFromPoints([eeFlange, tcpPos]);
        var stemMat = new THREE.LineDashedMaterial({ color: tcpColor, dashSize: 0.014, gapSize: 0.009 });
        var stem    = new THREE.Line(stemGeo, stemMat);
        stem.computeLineDistances();
        DH.armGroup.add(stem);
      }
    }

    // ── Drop Lines (from TCP point) ──
    if (showDropLines && joints.length > 0) {
      var de = tcpPos;
      var addDash = function(pts, color) {
        var g = new THREE.BufferGeometry().setFromPoints(pts);
        var l = new THREE.Line(g, new THREE.LineDashedMaterial({ color: color, dashSize: 0.03, gapSize: 0.02 }));
        l.computeLineDistances();
        DH.armGroup.add(l);
      };
      addDash([de.clone(), new THREE.Vector3(de.x, 0, de.z)], '#555577');
      addDash([de.clone(), new THREE.Vector3(de.x, de.y, 0)], '#555577');
      addDash([de.clone(), new THREE.Vector3(0, de.y, de.z)], '#555577');

      [new THREE.Vector3(de.x, 0, de.z), new THREE.Vector3(de.x, de.y, 0), new THREE.Vector3(0, de.y, de.z)].forEach(function(p) {
        var dot = new THREE.Mesh(
          new THREE.SphereGeometry(0.008, 8, 8),
          new THREE.MeshBasicMaterial({ color: '#555577' })
        );
        dot.position.copy(p);
        DH.armGroup.add(dot);
      });
    }

    // ── EE / TCP Readout ──
    updatePoseReadout(eeRawDH, tcpDH, DH.dofCount(joints));

    app.updateMatricesUI(dhTransforms);
    DH.rebuildTargetMarker();
    DH.updateWorkspace();
    DH.updateArmPicker();
  };
})()
