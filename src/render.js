// Three.js r128 シーン構築・Scissor PiP・カスタムオービットカメラ (v5.0・プレート3-DOF傾き同期)

import * as THREE from 'three';
import {
  R,
  rRing,
  rHook,
  L_CHAIN,
  CHAIN_BEAD_COUNT,
  N_RING_SEG,
  PLATE_W,
  PLATE_H,
  PLATE_D,
  GANTRY_Y,
  CONTACT_POOL_CAP,
  clamp,
  safeSqrt,
  qRot,
  segCos,
  segSin
} from './constants.js';

function makeFloorLabelTexture(text, color) {
  const c = document.createElement('canvas');
  c.width = 192;
  c.height = 64;
  const g = c.getContext('2d');
  g.clearRect(0, 0, c.width, c.height);
  g.fillStyle = color;
  g.font = 'bold 34px sans-serif';
  g.textAlign = 'center';
  g.textBaseline = 'middle';
  g.fillText(text, 96, 32);
  const tex = new THREE.CanvasTexture(c);
  tex.needsUpdate = true;
  return tex;
}

export function createRenderApp(canvas, stageWrap, S) {
  const renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
  renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
  renderer.autoClear = false;

  const scene = new THREE.Scene();
  scene.background = new THREE.Color(0xe4ecf5);
  scene.fog = new THREE.Fog(0xe4ecf5, 190, 380);

  scene.add(new THREE.HemisphereLight(0xffffff, 0x9fb3c8, 0.95));
  const key = new THREE.DirectionalLight(0xffffff, 0.85);
  key.position.set(28, 65, 42);
  scene.add(key);
  const fill = new THREE.DirectionalLight(0xe0f2fe, 0.45);
  fill.position.set(-30, 30, -25);
  scene.add(fill);

  // 開放型ガントリーフレーム
  const frameMat = new THREE.MeshStandardMaterial({ color: 0x94a3b8, metalness: 0.65, roughness: 0.35 });
  [-24, 28].forEach(z => {
    const rail = new THREE.Mesh(new THREE.BoxGeometry(62, 1.0, 1.0), frameMat);
    rail.position.set(-2, GANTRY_Y, z);
    scene.add(rail);
  });
  const bridgeMesh = new THREE.Mesh(new THREE.BoxGeometry(1.3, 1.0, 52), frameMat);
  bridgeMesh.position.set(S.homeX, GANTRY_Y - 1.0, 2);
  scene.add(bridgeMesh);

  const poleMesh = new THREE.Mesh(
    new THREE.CylinderGeometry(0.55, 0.55, 1, 14),
    new THREE.MeshStandardMaterial({ color: 0xe2e8f0, metalness: 0.82, roughness: 0.22 })
  );
  scene.add(poleMesh);

  // 2本のスチール突っ張り棒
  const barMat = new THREE.MeshStandardMaterial({ color: 0x64748b, metalness: 0.85, roughness: 0.22 });
  [-8.5, 8.5].forEach(z => {
    const bar = new THREE.Mesh(new THREE.CylinderGeometry(0.45, 0.45, 62, 16), barMat);
    bar.rotation.z = Math.PI / 2;
    bar.position.set(0, -1.35, z);
    scene.add(bar);
  });

  // 動的プレートグループ（36 x 28 cm・3-DOF傾きは物理と同じXYZ順）
  const plateGroup = new THREE.Group();
  plateGroup.rotation.order = 'XYZ';
  scene.add(plateGroup);

  const plateMesh = new THREE.Mesh(
    new THREE.BoxGeometry(PLATE_W, PLATE_H, PLATE_D),
    new THREE.MeshStandardMaterial({ color: 0xf8fafc, transparent: true, opacity: 0.88, roughness: 0.28 })
  );
  plateMesh.position.set(0, -PLATE_H * 0.5, 0);
  plateGroup.add(plateMesh);

  const plateEdge = new THREE.LineSegments(
    new THREE.EdgesGeometry(new THREE.BoxGeometry(PLATE_W, PLATE_H, PLATE_D)),
    new THREE.LineBasicMaterial({ color: 0x0284c7 })
  );
  plateEdge.position.set(0, -PLATE_H * 0.5, 0);
  plateGroup.add(plateEdge);

  const crossPts = [
    new THREE.Vector3(-PLATE_W * 0.46, 0.03, 0), new THREE.Vector3(PLATE_W * 0.46, 0.03, 0),
    new THREE.Vector3(0, 0.03, -PLATE_D * 0.46), new THREE.Vector3(0, 0.03, PLATE_D * 0.46)
  ];
  plateGroup.add(new THREE.LineSegments(
    new THREE.BufferGeometry().setFromPoints(crossPts),
    new THREE.LineBasicMaterial({ color: 0x94a3b8, transparent: true, opacity: 0.65 })
  ));

  const lblL = new THREE.Mesh(
    new THREE.PlaneGeometry(6.5, 2.2),
    new THREE.MeshBasicMaterial({ map: makeFloorLabelTexture('口 ←', '#0284c7'), transparent: true })
  );
  lblL.rotation.x = -Math.PI / 2;
  lblL.position.set(-5.6, 0.05, 0);
  plateGroup.add(lblL);

  const lblR = new THREE.Mesh(
    new THREE.PlaneGeometry(6.5, 2.2),
    new THREE.MeshBasicMaterial({ map: makeFloorLabelTexture('→ 背', '#d97706'), transparent: true })
  );
  lblR.rotation.x = -Math.PI / 2;
  lblR.position.set(5.6, 0.05, 0);
  plateGroup.add(lblR);

  const washer = new THREE.Mesh(
    new THREE.CylinderGeometry(1.05, 1.15, 0.16, 24),
    new THREE.MeshStandardMaterial({ color: 0x334155, metalness: 0.8, roughness: 0.35 })
  );
  washer.position.set(0, 0.08, 0);
  plateGroup.add(washer);

  const yMat = new THREE.MeshStandardMaterial({ color: 0xfacc15, roughness: 0.35 });
  for (let i = 0; i < 6; i++) {
    const seg = new THREE.Mesh(new THREE.CylinderGeometry(0.32, 0.32, 0.95, 8), yMat);
    seg.position.set(0, -1.2 - i * 0.95, 0);
    plateGroup.add(seg);
  }
  const prize = new THREE.Mesh(
    new THREE.BoxGeometry(8.5, 4.4, 6.2),
    new THREE.MeshStandardMaterial({ color: 0x0ea5e9, roughness: 0.32 })
  );
  prize.position.set(0, -8.8, 0);
  plateGroup.add(prize);

  // フック用マテリアルは1回だけ生成して再利用
  const brassMat = new THREE.MeshStandardMaterial({
    color: 0xd9a120,
    metalness: 0.85,
    roughness: 0.22
  });
  const hookColMat = new THREE.LineBasicMaterial({ color: 0xdc2626 });
  let hookTubeMesh = null;
  let hookTipMesh = null;
  let hookColLine = null;
  let showColliders = false;

  function rebuildHookMesh(hookPts) {
    if (hookTubeMesh) {
      plateGroup.remove(hookTubeMesh);
      hookTubeMesh.geometry.dispose();
    }
    if (hookTipMesh) {
      plateGroup.remove(hookTipMesh);
      hookTipMesh.geometry.dispose();
    }
    if (hookColLine) {
      plateGroup.remove(hookColLine);
      hookColLine.geometry.dispose();
    }

    const pts = hookPts.map(p => new THREE.Vector3(p[0], p[1], p[2]));
    const curve = new THREE.CatmullRomCurve3(pts);
    hookTubeMesh = new THREE.Mesh(new THREE.TubeGeometry(curve, 32, rHook, 12, false), brassMat);
    plateGroup.add(hookTubeMesh);

    const last = hookPts[hookPts.length - 1];
    hookTipMesh = new THREE.Mesh(new THREE.SphereGeometry(rHook * 1.08, 12, 12), brassMat);
    hookTipMesh.position.set(last[0], last[1], last[2]);
    plateGroup.add(hookTipMesh);

    hookColLine = new THREE.Line(new THREE.BufferGeometry().setFromPoints(pts), hookColMat);
    hookColLine.visible = showColliders;
    plateGroup.add(hookColLine);
  }

  rebuildHookMesh(S.hookPts);

  // 爪なし白ドームUFOヘッド
  const headGroup = new THREE.Group();
  scene.add(headGroup);
  const dome = new THREE.Mesh(
    new THREE.SphereGeometry(4.5, 28, 18, 0, Math.PI * 2, 0, Math.PI * 0.56),
    new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.22 })
  );
  dome.position.y = 0.8;
  headGroup.add(dome);
  const collar = new THREE.Mesh(
    new THREE.CylinderGeometry(4.4, 4.4, 0.55, 28),
    new THREE.MeshStandardMaterial({ color: 0x64748b, metalness: 0.65, roughness: 0.3 })
  );
  collar.position.y = 0.5;
  headGroup.add(collar);
  const eye = new THREE.Mesh(
    new THREE.TorusGeometry(0.45, 0.14, 8, 16),
    new THREE.MeshStandardMaterial({ color: 0xcbd5e1, metalness: 0.9, roughness: 0.2 })
  );
  eye.position.y = 0.05;
  headGroup.add(eye);

  // 22粒ボールチェーン
  const beadGeo = new THREE.SphereGeometry(0.22, 8, 8);
  const beadMat = new THREE.MeshStandardMaterial({ color: 0x94a3b8, metalness: 0.88, roughness: 0.22 });
  const chainBeads = [];
  for (let i = 0; i < CHAIN_BEAD_COUNT; i++) {
    const b = new THREE.Mesh(beadGeo, beadMat);
    scene.add(b);
    chainBeads.push(b);
  }

  // 銀色Oリング（線径 5.0mm）＋スリム回転マーカー
  const ringGroup = new THREE.Group();
  scene.add(ringGroup);
  ringGroup.add(new THREE.Mesh(
    new THREE.TorusGeometry(R, rRing, 18, 48),
    new THREE.MeshStandardMaterial({ color: 0xd0dae6, metalness: 0.86, roughness: 0.2 })
  ));
  const bandOrange = new THREE.MeshStandardMaterial({ color: 0xf97316, roughness: 0.3 });
  const bandBlue = new THREE.MeshStandardMaterial({ color: 0x0284c7, roughness: 0.3 });
  const mkR = new THREE.Mesh(new THREE.SphereGeometry(rRing * 1.28, 10, 10), bandOrange);
  mkR.position.set(R, 0, 0);
  ringGroup.add(mkR);
  const mkL = new THREE.Mesh(new THREE.SphereGeometry(rRing * 1.28, 10, 10), bandOrange);
  mkL.position.set(-R, 0, 0);
  ringGroup.add(mkL);
  const mkTop = new THREE.Mesh(new THREE.CylinderGeometry(rRing * 1.32, rRing * 1.32, 0.68, 12), bandBlue);
  mkTop.rotation.z = Math.PI / 2;
  mkTop.position.set(0, R, 0);
  ringGroup.add(mkTop);
  const mkBot = new THREE.Mesh(new THREE.CylinderGeometry(rRing * 1.24, rRing * 1.24, 0.68, 12), bandBlue);
  mkBot.rotation.z = Math.PI / 2;
  mkBot.position.set(0, -R, 0);
  ringGroup.add(mkBot);

  // リングコライダーデバッグ球
  const colGeo = new THREE.SphereGeometry(rRing, 6, 6);
  const colMat = new THREE.MeshBasicMaterial({ color: 0x16a34a, wireframe: true });
  const ringColMeshes = [];
  for (let i = 0; i < N_RING_SEG; i++) {
    const s = new THREE.Mesh(colGeo, colMat);
    s.position.set(segCos[i], segSin[i], 0);
    s.visible = false;
    ringGroup.add(s);
    ringColMeshes.push(s);
  }

  // 接触点マーカー
  const cGeo = new THREE.SphereGeometry(0.32, 8, 8);
  const cFloorMat = new THREE.MeshBasicMaterial({ color: 0xf97316 });
  const cHookMat = new THREE.MeshBasicMaterial({ color: 0xef4444 });
  const contactMeshes = [];
  for (let i = 0; i < CONTACT_POOL_CAP; i++) {
    const m = new THREE.Mesh(cGeo, cFloorMat);
    m.visible = false;
    scene.add(m);
    contactMeshes.push(m);
  }

  // 目標停止位置ガイドマーカー（任意表示・第3弾UIから連動）
  const targetMarkerGroup = new THREE.Group();
  targetMarkerGroup.visible = false;
  const targetRing = new THREE.Mesh(
    new THREE.RingGeometry(0.7, 1.1, 24),
    new THREE.MeshBasicMaterial({ color: 0x22c55e, side: THREE.DoubleSide, transparent: true, opacity: 0.75, depthWrite: false })
  );
  targetRing.rotation.x = -Math.PI / 2;
  targetMarkerGroup.add(targetRing);
  scene.add(targetMarkerGroup);

  // チェーン根元の真下レーザー垂線＆ドット
  const laserLine = new THREE.Line(
    new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(0, 0, 0), new THREE.Vector3(0, 1, 0)]),
    new THREE.LineBasicMaterial({ color: 0x0284c7, transparent: true, opacity: 0.45 })
  );
  scene.add(laserLine);
  const laserDot = new THREE.Mesh(
    new THREE.CircleGeometry(0.65, 16),
    new THREE.MeshBasicMaterial({ color: 0x0284c7, transparent: true, opacity: 0.65, depthWrite: false })
  );
  laserDot.rotation.x = -Math.PI / 2;
  scene.add(laserDot);

  const mainCam = new THREE.PerspectiveCamera(42, 16 / 9, 0.5, 480);
  const pipCam = new THREE.PerspectiveCamera(36, 4 / 3, 0.5, 240);

  const cam = {
    mode: 'std',
    pipMode: 'near',
    dist: 96.0,
    yaw: -16 * Math.PI / 180,
    pitch: 18 * Math.PI / 180,
    targetX: -7,
    targetY: 19,
    targetZ: 5
  };

  const _pinVec = [0, 0, 0];

  function resize() {
    const w = Math.max(1, stageWrap.clientWidth);
    const h = Math.max(1, stageWrap.clientHeight);
    renderer.setSize(w, h, false);
    mainCam.aspect = w / h;
    mainCam.updateProjectionMatrix();
  }

  function applyCamPreset(mode, snap = false) {
    cam.mode = mode;
    if (mode === 'wide') {
      cam.dist = 132; cam.yaw = -18 * Math.PI / 180; cam.pitch = 20 * Math.PI / 180;
      cam.targetX = -6; cam.targetY = 20; cam.targetZ = 4;
    } else if (mode === 'std') {
      cam.dist = 96; cam.yaw = -16 * Math.PI / 180; cam.pitch = 18 * Math.PI / 180;
      cam.targetX = -7; cam.targetY = 19; cam.targetZ = 5;
    } else if (mode === 'front') {
      cam.dist = 92; cam.yaw = 0; cam.pitch = 10 * Math.PI / 180;
      cam.targetX = -4; cam.targetY = 18; cam.targetZ = 0;
    } else if (mode === 'side') {
      cam.dist = 94; cam.yaw = Math.PI / 2; cam.pitch = 10 * Math.PI / 180;
      cam.targetX = 0; cam.targetY = 18; cam.targetZ = 4;
    } else if (mode === 'top') {
      cam.dist = 102; cam.yaw = 0; cam.pitch = 82 * Math.PI / 180;
      cam.targetX = -6; cam.targetY = 4; cam.targetZ = 5;
    }
    if (snap) {
      const cp = Math.cos(cam.pitch);
      mainCam.position.set(
        cam.targetX + cam.dist * cp * Math.sin(cam.yaw),
        cam.targetY + cam.dist * Math.sin(cam.pitch),
        cam.targetZ + cam.dist * cp * Math.cos(cam.yaw)
      );
      mainCam.lookAt(cam.targetX, cam.targetY, cam.targetZ);
    }
    return cam.dist;
  }

  function setCamDist(d) {
    cam.dist = clamp(d, 24, 180);
    return cam.dist;
  }

  function orbitBy(dx, dy) {
    cam.yaw -= dx * 0.007;
    cam.pitch = clamp(cam.pitch + dy * 0.007, 0.05, Math.PI * 0.48);
    if (cam.mode !== 'auto') {
      cam.mode = 'free';
      return true;
    }
    return false;
  }

  function setShowColliders(flag) {
    showColliders = !!flag;
    if (hookColLine) hookColLine.visible = showColliders;
    for (let i = 0; i < ringColMeshes.length; i++) {
      ringColMeshes[i].visible = showColliders;
    }
  }

  function setTargetGuide(visible, x = 0, z = 0) {
    targetMarkerGroup.visible = !!visible;
    if (visible) {
      targetMarkerGroup.position.set(x, 0.09, z);
    }
  }

  function setPipMode(mode) {
    cam.pipMode = mode;
  }

  function syncVisuals(state) {
    headGroup.position.set(state.hx, state.hy, state.hz);
    bridgeMesh.position.x = state.hx;
    const pLen = Math.max(0.5, (GANTRY_Y - 1.2) - (state.hy + 3.2));
    poleMesh.scale.set(1, pLen, 1);
    poleMesh.position.set(state.hx, state.hy + 3.2 + pLen * 0.5, state.hz);

    plateGroup.position.y = state.plateLift;
    plateGroup.rotation.set(state.plateTiltX || 0, 0, state.plateTiltZ || 0);

    ringGroup.position.set(state.px, state.py, state.pz);
    ringGroup.quaternion.set(state.qx, state.qy, state.qz, state.qw);

    qRot(0, R, 0, state.qx, state.qy, state.qz, state.qw, _pinVec);
    const ax = state.px + _pinVec[0];
    const ay = state.py + _pinVec[1];
    const az = state.pz + _pinVec[2];
    const dist = safeSqrt(
      (state.hx - ax) ** 2 + (state.hy - ay) ** 2 + (state.hz - az) ** 2
    );
    const slack = Math.max(0, L_CHAIN - dist);
    for (let i = 0; i < CHAIN_BEAD_COUNT; i++) {
      const u = i / (CHAIN_BEAD_COUNT - 1);
      const bx = state.hx + (ax - state.hx) * u;
      const bz = state.hz + (az - state.hz) * u;
      const sag = 4 * u * (1 - u) * Math.min(4.0, slack * 0.65);
      const by = Math.max(state.plateLift + 0.22, state.hy + (ay - state.hy) * u - sag);
      chainBeads[i].position.set(bx, by, bz);
    }

    const lp = laserLine.geometry.attributes.position;
    lp.setXYZ(0, ax, ay, az);
    lp.setXYZ(1, ax, Math.max(0.06, state.plateLift + 0.06), az);
    lp.needsUpdate = true;
    laserDot.position.set(ax, Math.max(0.08, state.plateLift + 0.08), az);

    for (let i = 0; i < CONTACT_POOL_CAP; i++) {
      const m = contactMeshes[i];
      if (showColliders && i < state.contactPoolCount) {
        m.position.set(state.contactPoolX[i], state.contactPoolY[i], state.contactPoolZ[i]);
        m.material = state.contactPoolIsHook[i] ? cHookMat : cFloorMat;
        m.visible = true;
      } else {
        m.visible = false;
      }
    }

    if (cam.mode === 'auto') {
      const fx = state.px * 0.45;
      const fy = Math.max(6, state.py * 0.55 + 4);
      const fz = state.pz * 0.45;
      cam.targetX += (fx - cam.targetX) * 0.08;
      cam.targetY += (fy - cam.targetY) * 0.08;
      cam.targetZ += (fz - cam.targetZ) * 0.08;
    }
    const cp = Math.cos(cam.pitch);
    const goalX = cam.targetX + cam.dist * cp * Math.sin(cam.yaw);
    const goalY = cam.targetY + cam.dist * Math.sin(cam.pitch);
    const goalZ = cam.targetZ + cam.dist * cp * Math.cos(cam.yaw);
    mainCam.position.x += (goalX - mainCam.position.x) * 0.14;
    mainCam.position.y += (goalY - mainCam.position.y) * 0.14;
    mainCam.position.z += (goalZ - mainCam.position.z) * 0.14;
    mainCam.lookAt(cam.targetX, cam.targetY, cam.targetZ);

    if (cam.pipMode !== 'off') {
      if (cam.pipMode === 'near') {
        pipCam.position.set(state.px, Math.max(4, state.py + 2), state.pz + 20);
        pipCam.lookAt(state.px, Math.max(1.5, state.py - 1), state.pz);
      } else if (cam.pipMode === 'mid') {
        pipCam.position.set(state.px * 0.5, Math.max(6, state.py * 0.6 + 6), state.pz * 0.5 + 38);
        pipCam.lookAt(state.px * 0.5, Math.max(2, state.py * 0.5), state.pz * 0.5);
      } else if (cam.pipMode === 'side') {
        pipCam.position.set(state.px + 28, Math.max(4, state.py + 1.5), state.pz);
        pipCam.lookAt(state.px, Math.max(1.5, state.py - 1), state.pz);
      } else if (cam.pipMode === 'hook') {
        pipCam.position.set(0.5, 4.5 + state.plateLift, 16);
        pipCam.lookAt(0, 1.4 + state.plateLift, 0);
      }
    }
  }

  function renderFrame(state, pipFrameEl, pipLabelEl) {
    syncVisuals(state);

    const w = Math.max(1, stageWrap.clientWidth);
    const h = Math.max(1, stageWrap.clientHeight);
    renderer.setScissorTest(false);
    renderer.setViewport(0, 0, w, h);
    renderer.clear();
    renderer.render(scene, mainCam);

    if (cam.pipMode !== 'off' && pipFrameEl) {
      const pr = pipFrameEl.getBoundingClientRect();
      const wr = stageWrap.getBoundingClientRect();
      const labelH = pipLabelEl ? Math.ceil(pipLabelEl.getBoundingClientRect().height) : 16;
      const pw = Math.floor(pr.width - 4);
      const ph = Math.floor(pr.height - labelH - 4);
      const px = clamp(Math.floor(pr.left - wr.left + 2), 0, Math.max(0, w - pw));
      const py = clamp(Math.floor(wr.bottom - pr.bottom + 2), 0, Math.max(0, h - ph));
      if (pw >= 40 && ph >= 40) {
        pipCam.aspect = pw / ph;
        pipCam.updateProjectionMatrix();
        renderer.setScissorTest(true);
        renderer.setScissor(px, py, pw, ph);
        renderer.setViewport(px, py, pw, ph);
        renderer.clearDepth();
        renderer.render(scene, pipCam);
        renderer.setScissorTest(false);
      }
    }
  }

  resize();
  applyCamPreset('std', true);

  return {
    cam,
    resize,
    applyCamPreset,
    setCamDist,
    orbitBy,
    setShowColliders,
    setTargetGuide,
    setPipMode,
    rebuildHookMesh,
    renderFrame
  };
}