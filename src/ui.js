// DOM参照・HUD更新・操作イベント配線 v4.7（初見ガイド・スマホ長押し誤爆防止・検証表示トグル対応）

import './ui-polish.css';
import { PHASE_JP, L_CHAIN, R, safeAcos, qRot } from './constants.js';
import {
  resetPhysics,
  setMouthScale,
  startMoveX,
  stopMoveX,
  startMoveZ,
  stopMoveZ,
  getRingHookClearance,
  getEstimatedTopFloatCm
} from './physics.js';

const _hudVec = [0, 0, 0];
const HOME_BASE_Y = L_CHAIN + 2 * R; // リング下端中心=0 となるヘッド基準高さ (30cm)

export function getDomRefs() {
  return {
    errPanel: document.getElementById('errPanel'),
    errText: document.getElementById('errText'),
    btnErrCopy: document.getElementById('btnErrCopy'),
    btnErrReset: document.getElementById('btnErrReset'),
    stageWrap: document.getElementById('stageWrap'),
    canvas: document.getElementById('simCanvas'),
    guidePill: document.getElementById('guidePill'),
    btnCloseGuide: document.getElementById('btnCloseGuide'),
    btnShowGuide: document.getElementById('btnShowGuide'),
    hudPhase: document.getElementById('hudPhase'),
    hudSwing: document.getElementById('hudSwing'),
    hudMetrics: document.getElementById('hudMetrics'),
    hudDx: document.getElementById('hudDx'),
    hudDz: document.getElementById('hudDz'),
    hudGap: document.getElementById('hudGap'),
    pipFrame: document.getElementById('pipFrame'),
    pipLabel: document.getElementById('pipLabel'),
    resultBadge: document.getElementById('resultBadge'),
    diagPill: document.getElementById('diagPill'),
    btnCol: document.getElementById('btnCol'),
    btnDiag: document.getElementById('btnDiag'),
    btnSlow: document.getElementById('btnSlow'),
    btnDrawer: document.getElementById('btnDrawer'),
    btnCloseDrawer: document.getElementById('btnCloseDrawer'),
    drawer: document.getElementById('drawer'),
    btnCamToggle: document.getElementById('btnCamToggle'),
    camBar: document.getElementById('camBar'),
    btnZoomOut: document.getElementById('btnZoomOut'),
    btnZoomIn: document.getElementById('btnZoomIn'),
    slCamDist: document.getElementById('slCamDist'),
    valCamDist: document.getElementById('valCamDist'),
    arcadeBar: document.getElementById('arcadeBar'),
    btnMoveX: document.getElementById('btnMoveX'),
    btnMoveZ: document.getElementById('btnMoveZ'),
    btnReset: document.getElementById('btnReset'),
    btnDemoGood: document.getElementById('btnDemoGood'),
    btnDemoBad: document.getElementById('btnDemoBad'),
    slHomeX: document.getElementById('slHomeX'), valHomeX: document.getElementById('valHomeX'),
    slHomeZ: document.getElementById('slHomeZ'), valHomeZ: document.getElementById('valHomeZ'),
    slHomeGap: document.getElementById('slHomeGap'), valHomeGap: document.getElementById('valHomeGap'),
    slTargetAngle: document.getElementById('slTargetAngle'), valTargetAngle: document.getElementById('valTargetAngle'),
    slPauseSec: document.getElementById('slPauseSec'), valPauseSec: document.getElementById('valPauseSec'),
    slDownSpd: document.getElementById('slDownSpd'), valDownSpd: document.getElementById('valDownSpd'),
    slDelay: document.getElementById('slDelay'), valDelay: document.getElementById('valDelay'),
    slFric: document.getElementById('slFric'), valFric: document.getElementById('valFric'),
    slMouth: document.getElementById('slMouth'), valMouth: document.getElementById('valMouth'),
    slNResid: document.getElementById('slNResid'), valNResid: document.getElementById('valNResid'),
    slNJitter: document.getElementById('slNJitter'), valNJitter: document.getElementById('valNJitter'),
    slNVib: document.getElementById('slNVib'), valNVib: document.getElementById('valNVib'),
    slNTwist: document.getElementById('slNTwist'), valNTwist: document.getElementById('valNTwist')
  };
}

function isEditableTarget(target) {
  if (!target || typeof target !== 'object') return false;
  const tag = target.tagName;
  return tag === 'INPUT' || tag === 'TEXTAREA' || tag === 'SELECT' || !!target.isContentEditable;
}

function preventTouchInterruptions(node) {
  if (!node) return;
  const stop = (e) => e.preventDefault();
  node.addEventListener('contextmenu', stop);
  node.addEventListener('selectstart', stop);
  node.addEventListener('dragstart', stop);
}

function formatTargetAngleLabel(deg) {
  const estFloat = getEstimatedTopFloatCm(deg);
  return `${deg}° (約${estFloat.toFixed(1)}cm)`;
}

export function updateHUD(el, S, fpsVal) {
  const dx = S.px;
  const dz = S.pz;
  const gap = getRingHookClearance(S);

  qRot(0, 1, 0, S.qx, S.qy, S.qz, S.qw, _hudVec);
  const tiltDeg = Math.round(90 - safeAcos(Math.abs(_hudVec[1])) * 180 / Math.PI);
  qRot(1, 0, 0, S.qx, S.qy, S.qz, S.qw, _hudVec);
  const yawDeg = Math.round(Math.atan2(-_hudVec[2], _hudVec[0]) * 180 / Math.PI);

  if (el.hudPhase) {
    el.hudPhase.textContent = S.phase === 'RESULT'
      ? (S.win ? '獲得！' : '終了')
      : (PHASE_JP[S.phase] || S.phase);
    el.hudPhase.className = 'phase-pill' + (S.phase === 'RESULT' ? (S.win ? ' win' : ' lose') : '');
  }
  if (el.hudSwing) {
    const relVx = S.vx - S.hvx;
    if (Math.abs(relVx) < 1.2) {
      el.hudSwing.textContent = '揺れ: 静止';
      el.hudSwing.className = 'swing-ind';
    } else if (relVx < 0) {
      el.hudSwing.textContent = '◀ 左振り';
      el.hudSwing.className = 'swing-ind left';
    } else {
      el.hudSwing.textContent = '右振り ▶';
      el.hudSwing.className = 'swing-ind right';
    }
  }
  if (el.hudDx) el.hudDx.textContent = (dx >= 0 ? '+' : '') + dx.toFixed(1);
  if (el.hudDz) el.hudDz.textContent = (dz >= 0 ? '+' : '') + dz.toFixed(1);
  if (el.hudGap) el.hudGap.textContent = gap.toFixed(1);

  if (el.btnMoveX) el.btnMoveX.disabled = (S.phase !== 'IDLE' && S.phase !== 'MOVE_X') || !!S.demo;
  if (el.btnMoveZ) el.btnMoveZ.disabled = (S.phase !== 'WAIT_Z' && S.phase !== 'MOVE_Z') || !!S.demo;

  if (el.resultBadge) {
    if (S.resultText) {
      el.resultBadge.textContent = S.resultText;
      el.resultBadge.className = S.win ? 'win' : 'lose';
    } else {
      el.resultBadge.className = '';
    }
  }
  if (el.diagPill) {
    el.diagPill.textContent = `構成OK | ΔX:${dx.toFixed(1)} ΔZ:${dz.toFixed(1)} 高:${gap.toFixed(1)} | 傾きα:${tiltDeg}° 回転ψ:${yawDeg}° | リフト:${S.plateLift.toFixed(1)}cm | 接触:${S.contacts} | FPS:${fpsVal}`;
  }
}

export function bindUiEvents({ el, S, renderApp, uiState, onErrorReset }) {
  const pointers = new Map();
  const holdReleasers = [];
  let lastPinchDist = 0;
  let showDiag = false;

  function syncCamDistReadout(d) {
    if (el.slCamDist) el.slCamDist.value = Math.round(d);
    if (el.valCamDist) el.valCamDist.textContent = `${Math.round(d)}cm`;
  }

  function clearActiveButtons(selector) {
    document.querySelectorAll(selector).forEach(b => b.classList.remove('active'));
  }

  function syncFloatPresetButtons(deg) {
    const rounded = Math.round(deg);
    document.querySelectorAll('.d-btn[data-float]').forEach(b => {
      b.classList.toggle('active', parseInt(b.dataset.float, 10) === rounded);
    });
  }

  function applyDiagVisibility(visible) {
    showDiag = !!visible;
    if (el.btnDiag) el.btnDiag.classList.toggle('active', showDiag);
    if (el.diagPill) el.diagPill.classList.toggle('diag-hidden', !showDiag);
    if (el.hudMetrics) el.hudMetrics.classList.toggle('diag-hidden', !showDiag);
  }

  function releaseAllHolds() {
    holdReleasers.forEach(fn => fn());
    if (S.demo) return;
    if (S.phase === 'MOVE_X') stopMoveX(S);
    if (S.phase === 'MOVE_Z') stopMoveZ(S);
  }

  if (el.valTargetAngle) el.valTargetAngle.textContent = formatTargetAngleLabel(S.targetAngleDeg);
  if (el.valPauseSec) el.valPauseSec.textContent = `${S.pauseSec.toFixed(2)} s`;
  syncFloatPresetButtons(S.targetAngleDeg);
  applyDiagVisibility(false);

  // 長押し時のブラウザメニュー・テキスト選択割り込みを抑止
  preventTouchInterruptions(el.canvas);
  preventTouchInterruptions(el.arcadeBar);

  if (typeof ResizeObserver !== 'undefined' && el.stageWrap) {
    new ResizeObserver(() => renderApp.resize()).observe(el.stageWrap);
  }
  window.addEventListener('resize', () => renderApp.resize());

  // 初見ガイドの開閉
  if (el.btnCloseGuide && el.guidePill) {
    el.btnCloseGuide.addEventListener('click', () => {
      el.guidePill.classList.add('is-hidden');
    });
  }
  if (el.btnShowGuide && el.guidePill) {
    el.btnShowGuide.addEventListener('click', () => {
      el.guidePill.classList.remove('is-hidden');
      if (el.drawer) el.drawer.classList.remove('open');
    });
  }

  // スマホ用カメラバー折りたたみ切替
  if (el.btnCamToggle && el.camBar) {
    el.btnCamToggle.addEventListener('click', () => {
      const collapsed = el.camBar.classList.toggle('sp-collapsed');
      const expanded = !collapsed;
      el.btnCamToggle.setAttribute('aria-expanded', String(expanded));
      el.btnCamToggle.textContent = expanded ? '視点カメラ ▴' : '視点カメラ ▾';
      requestAnimationFrame(() => renderApp.resize());
    });
  }

  // 1本指回転 / 2本指ピンチズーム（setPointerCapture で枠外ドラッグ追従）
  if (el.canvas) {
    el.canvas.addEventListener('pointerdown', (e) => {
      if (e.pointerType === 'mouse' && e.button !== 0) return;
      try { el.canvas.setPointerCapture(e.pointerId); } catch (_) {}
      pointers.set(e.pointerId, { x: e.clientX, y: e.clientY });
      if (pointers.size === 2) {
        const arr = Array.from(pointers.values());
        lastPinchDist = Math.hypot(arr[0].x - arr[1].x, arr[0].y - arr[1].y);
      }
    });

    const endCanvasPointer = (e) => {
      if (!pointers.has(e.pointerId)) return;
      pointers.delete(e.pointerId);
      if (pointers.size < 2) lastPinchDist = 0;
    };
    el.canvas.addEventListener('pointerup', endCanvasPointer);
    el.canvas.addEventListener('pointercancel', endCanvasPointer);
    el.canvas.addEventListener('lostpointercapture', endCanvasPointer);
    window.addEventListener('pointerup', endCanvasPointer);
    window.addEventListener('pointercancel', endCanvasPointer);

    window.addEventListener('pointermove', (e) => {
      if (!pointers.has(e.pointerId)) return;
      const prev = pointers.get(e.pointerId);
      const dx = e.clientX - prev.x;
      const dy = e.clientY - prev.y;
      pointers.set(e.pointerId, { x: e.clientX, y: e.clientY });

      if (pointers.size === 2) {
        const arr = Array.from(pointers.values());
        const d = Math.hypot(arr[0].x - arr[1].x, arr[0].y - arr[1].y);
        if (lastPinchDist > 0) {
          const nextDist = renderApp.setCamDist(renderApp.cam.dist - (d - lastPinchDist) * 0.35);
          syncCamDistReadout(nextDist);
        }
        lastPinchDist = d;
      } else if (pointers.size === 1) {
        const becameFree = renderApp.orbitBy(dx, dy);
        if (becameFree) clearActiveButtons('.cam-preset-btn');
      }
    });

    el.canvas.addEventListener('wheel', (e) => {
      e.preventDefault();
      const nextDist = renderApp.setCamDist(renderApp.cam.dist + e.deltaY * 0.08);
      syncCamDistReadout(nextDist);
    }, { passive: false });
  }

  // カメラバー
  if (el.btnZoomOut) {
    el.btnZoomOut.addEventListener('click', () => {
      syncCamDistReadout(renderApp.setCamDist(renderApp.cam.dist + 12));
    });
  }
  if (el.btnZoomIn) {
    el.btnZoomIn.addEventListener('click', () => {
      syncCamDistReadout(renderApp.setCamDist(renderApp.cam.dist - 12));
    });
  }
  if (el.slCamDist) {
    el.slCamDist.addEventListener('input', () => {
      syncCamDistReadout(renderApp.setCamDist(parseFloat(el.slCamDist.value)));
    });
  }
  document.querySelectorAll('.cam-preset-btn').forEach(b => {
    b.addEventListener('click', () => {
      const nextDist = renderApp.applyCamPreset(b.dataset.cam, false);
      syncCamDistReadout(nextDist);
      document.querySelectorAll('.cam-preset-btn').forEach(x => x.classList.toggle('active', x === b));
    });
  });

  // PiP切替
  const pipLabels = { near: '寄り', mid: '中距離', side: '真横', hook: 'フック固定', off: 'OFF' };
  document.querySelectorAll('.pip-btn').forEach(b => {
    b.addEventListener('click', () => {
      const mode = b.dataset.pip;
      renderApp.setPipMode(mode);
      document.querySelectorAll('.pip-btn').forEach(x => x.classList.toggle('active', x === b));
      if (el.pipFrame) el.pipFrame.classList.toggle('hidden', mode === 'off');
      if (el.pipLabel) el.pipLabel.textContent = `PiP: ${pipLabels[mode]}`;
    });
  });

  // アーケード長押しボタン（pointerId 単位管理＋長押しメニュー抑止＋blur時強制解放）
  const bindHold = (btn, onPress, onRelease) => {
    if (!btn) return;
    let activePointerId = null;

    preventTouchInterruptions(btn);

    const forceRelease = () => {
      if (activePointerId === null) return;
      activePointerId = null;
      btn.classList.remove('is-pressed');
      onRelease();
    };
    holdReleasers.push(forceRelease);

    btn.addEventListener('pointerdown', (e) => {
      if (btn.disabled || activePointerId !== null) return;
      if (e.pointerType === 'mouse' && e.button !== 0) return;
      e.preventDefault();
      activePointerId = e.pointerId;
      btn.classList.add('is-pressed');
      try { btn.setPointerCapture(e.pointerId); } catch (_) {}
      onPress();
    });

    const finish = (e) => {
      if (activePointerId === null || e.pointerId !== activePointerId) return;
      activePointerId = null;
      btn.classList.remove('is-pressed');
      if (e.type === 'pointerup') e.preventDefault();
      onRelease();
    };
    btn.addEventListener('pointerup', finish);
    btn.addEventListener('pointercancel', finish);
    btn.addEventListener('lostpointercapture', finish);
  };

  bindHold(
    el.btnMoveX,
    () => { if (!S.demo) startMoveX(S); },
    () => { if (!S.demo) stopMoveX(S); }
  );
  bindHold(
    el.btnMoveZ,
    () => { if (!S.demo) startMoveZ(S); },
    () => { if (!S.demo) stopMoveZ(S); }
  );

  // キーボード操作（スライダー誤爆防止・デモ中keyupガード・フォーカス喪失解除）
  window.addEventListener('keydown', (e) => {
    if (e.repeat || S.demo || isEditableTarget(e.target)) return;
    if (e.key === '1' || e.key === 'ArrowRight') {
      if (S.phase === 'IDLE') { e.preventDefault(); startMoveX(S); }
    } else if (e.key === '2' || e.key === 'ArrowUp') {
      if (S.phase === 'WAIT_Z') { e.preventDefault(); startMoveZ(S); }
    } else if (e.key === 'r' || e.key === 'R') {
      resetPhysics(S, false);
    }
  });

  window.addEventListener('keyup', (e) => {
    if (S.demo || isEditableTarget(e.target)) return;
    if (e.key === '1' || e.key === 'ArrowRight') stopMoveX(S);
    if (e.key === '2' || e.key === 'ArrowUp') stopMoveZ(S);
  });

  window.addEventListener('blur', releaseAllHolds);
  document.addEventListener('visibilitychange', () => {
    if (document.hidden) releaseAllHolds();
  });

  // 操作ボタン群
  if (el.btnReset) {
    el.btnReset.addEventListener('click', () => {
      resetPhysics(S, false);
    });
  }
  if (el.btnDemoGood) {
    el.btnDemoGood.addEventListener('click', () => {
      resetPhysics(S, true);
      S.demo = { type: 'good', step: 'X', timer: 0 };
    });
  }
  if (el.btnDemoBad) {
    el.btnDemoBad.addEventListener('click', () => {
      resetPhysics(S, true);
      S.demo = { type: 'bad', step: 'X', timer: 0 };
    });
  }

  if (el.btnCol) {
    el.btnCol.addEventListener('click', () => {
      uiState.showColliders = !uiState.showColliders;
      el.btnCol.classList.toggle('active', uiState.showColliders);
      renderApp.setShowColliders(uiState.showColliders);
    });
  }
  if (el.btnDiag) {
    el.btnDiag.addEventListener('click', () => {
      applyDiagVisibility(!showDiag);
    });
  }
  if (el.btnSlow) {
    el.btnSlow.addEventListener('click', () => {
      uiState.slowMo = !uiState.slowMo;
      el.btnSlow.classList.toggle('active', uiState.slowMo);
    });
  }
  if (el.btnDrawer && el.drawer) {
    el.btnDrawer.addEventListener('click', () => el.drawer.classList.toggle('open'));
  }
  if (el.btnCloseDrawer && el.drawer) {
    el.btnCloseDrawer.addEventListener('click', () => el.drawer.classList.remove('open'));
  }

  // 初期距離プリセット
  document.querySelectorAll('.d-btn[data-dist]').forEach(b => {
    b.addEventListener('click', () => {
      document.querySelectorAll('.d-btn[data-dist]').forEach(x => x.classList.toggle('active', x === b));
      const m = b.dataset.dist;
      if (m === 'near') { S.homeX = -12; S.homeZ = 10; S.homeY = HOME_BASE_Y + 10; }
      else if (m === 'std') { S.homeX = -22; S.homeZ = 20; S.homeY = HOME_BASE_Y + 18; }
      else { S.homeX = -28; S.homeZ = 24; S.homeY = HOME_BASE_Y + 24; }
      if (el.slHomeX) el.slHomeX.value = Math.abs(S.homeX);
      if (el.valHomeX) el.valHomeX.textContent = `${Math.abs(S.homeX)} cm`;
      if (el.slHomeZ) el.slHomeZ.value = S.homeZ;
      if (el.valHomeZ) el.valHomeZ.textContent = `${S.homeZ} cm`;
      const gap = S.homeY - HOME_BASE_Y;
      if (el.slHomeGap) el.slHomeGap.value = gap;
      if (el.valHomeGap) el.valHomeGap.textContent = `${gap} cm`;
      resetPhysics(S, true);
    });
  });

  if (el.slHomeX) {
    el.slHomeX.addEventListener('input', () => {
      clearActiveButtons('.d-btn[data-dist]');
      S.homeX = -parseFloat(el.slHomeX.value);
      if (el.valHomeX) el.valHomeX.textContent = `${Math.abs(S.homeX)} cm`;
      if (S.phase === 'IDLE') resetPhysics(S, true);
    });
  }
  if (el.slHomeZ) {
    el.slHomeZ.addEventListener('input', () => {
      clearActiveButtons('.d-btn[data-dist]');
      S.homeZ = parseFloat(el.slHomeZ.value);
      if (el.valHomeZ) el.valHomeZ.textContent = `${S.homeZ} cm`;
      if (S.phase === 'IDLE') resetPhysics(S, true);
    });
  }
  if (el.slHomeGap) {
    el.slHomeGap.addEventListener('input', () => {
      clearActiveButtons('.d-btn[data-dist]');
      const g = parseFloat(el.slHomeGap.value);
      S.homeY = HOME_BASE_Y + g;
      if (el.valHomeGap) el.valHomeGap.textContent = `${g} cm`;
      if (S.phase === 'IDLE') resetPhysics(S, true);
    });
  }

  // 上部浮き幅プリセット（約1.5cm=6° / 約2.2cm=10° / 約3.0cm=15°）
  document.querySelectorAll('.d-btn[data-float]').forEach(b => {
    b.addEventListener('click', () => {
      const deg = parseFloat(b.dataset.float);
      if (!Number.isFinite(deg)) return;
      S.targetAngleDeg = deg;
      if (el.slTargetAngle) el.slTargetAngle.value = deg;
      if (el.valTargetAngle) el.valTargetAngle.textContent = formatTargetAngleLabel(deg);
      syncFloatPresetButtons(deg);
    });
  });

  if (el.slTargetAngle) {
    el.slTargetAngle.addEventListener('input', () => {
      S.targetAngleDeg = parseFloat(el.slTargetAngle.value);
      if (el.valTargetAngle) el.valTargetAngle.textContent = formatTargetAngleLabel(S.targetAngleDeg);
      syncFloatPresetButtons(S.targetAngleDeg);
    });
  }
  if (el.slPauseSec) {
    el.slPauseSec.addEventListener('input', () => {
      S.pauseSec = parseFloat(el.slPauseSec.value);
      if (el.valPauseSec) el.valPauseSec.textContent = `${S.pauseSec.toFixed(2)} s`;
    });
  }
  if (el.slDownSpd) {
    el.slDownSpd.addEventListener('input', () => {
      S.vDown = parseFloat(el.slDownSpd.value);
      if (el.valDownSpd) el.valDownSpd.textContent = `${S.vDown.toFixed(1)} cm/s`;
    });
  }
  if (el.slDelay) {
    el.slDelay.addEventListener('input', () => {
      S.tDelay = parseFloat(el.slDelay.value);
      if (el.valDelay) el.valDelay.textContent = `${S.tDelay.toFixed(2)} s`;
    });
  }
  if (el.slFric) {
    el.slFric.addEventListener('input', () => {
      S.plateFriction = parseFloat(el.slFric.value);
      if (el.valFric) el.valFric.textContent = S.plateFriction.toFixed(2);
    });
  }
  if (el.slMouth) {
    el.slMouth.addEventListener('input', () => {
      setMouthScale(S, parseFloat(el.slMouth.value));
      if (el.valMouth) el.valMouth.textContent = `${S.mouthScale.toFixed(2)}x`;
      renderApp.rebuildHookMesh(S.hookPts);
    });
  }

  // ノイズプリセット
  document.querySelectorAll('.d-btn[data-noise]').forEach(b => {
    b.addEventListener('click', () => {
      document.querySelectorAll('.d-btn[data-noise]').forEach(x => x.classList.toggle('active', x === b));
      const m = b.dataset.noise;
      if (m === 'ideal') { S.nResid = 0; S.nJitter = 0; S.nVib = 0; S.nTwist = 0; }
      else if (m === 'real') { S.nResid = 0.20; S.nJitter = 0.03; S.nVib = 0.15; S.nTwist = 0.20; }
      else { S.nResid = 0.65; S.nJitter = 0.08; S.nVib = 0.55; S.nTwist = 0.65; }
      if (el.slNResid) el.slNResid.value = S.nResid;
      if (el.valNResid) el.valNResid.textContent = S.nResid.toFixed(2);
      if (el.slNJitter) el.slNJitter.value = S.nJitter;
      if (el.valNJitter) el.valNJitter.textContent = `${S.nJitter.toFixed(2)} s`;
      if (el.slNVib) el.slNVib.value = S.nVib;
      if (el.valNVib) el.valNVib.textContent = S.nVib.toFixed(2);
      if (el.slNTwist) el.slNTwist.value = S.nTwist;
      if (el.valNTwist) el.valNTwist.textContent = S.nTwist.toFixed(2);
    });
  });

  if (el.slNResid) {
    el.slNResid.addEventListener('input', () => {
      clearActiveButtons('.d-btn[data-noise]');
      S.nResid = parseFloat(el.slNResid.value);
      if (el.valNResid) el.valNResid.textContent = S.nResid.toFixed(2);
    });
  }
  if (el.slNJitter) {
    el.slNJitter.addEventListener('input', () => {
      clearActiveButtons('.d-btn[data-noise]');
      S.nJitter = parseFloat(el.slNJitter.value);
      if (el.valNJitter) el.valNJitter.textContent = `${S.nJitter.toFixed(2)} s`;
    });
  }
  if (el.slNVib) {
    el.slNVib.addEventListener('input', () => {
      clearActiveButtons('.d-btn[data-noise]');
      S.nVib = parseFloat(el.slNVib.value);
      if (el.valNVib) el.valNVib.textContent = S.nVib.toFixed(2);
    });
  }
  if (el.slNTwist) {
    el.slNTwist.addEventListener('input', () => {
      clearActiveButtons('.d-btn[data-noise]');
      S.nTwist = parseFloat(el.slNTwist.value);
      if (el.valNTwist) el.valNTwist.textContent = S.nTwist.toFixed(2);
    });
  }

  // エラーパネル操作
  if (el.btnErrCopy) {
    el.btnErrCopy.addEventListener('click', () => {
      const text = el.errText ? el.errText.textContent : '';
      if (navigator.clipboard && typeof navigator.clipboard.writeText === 'function') {
        navigator.clipboard.writeText(text).catch(() => fallbackCopy(text));
      } else {
        fallbackCopy(text);
      }
    });
  }

  if (el.btnErrReset) {
    el.btnErrReset.addEventListener('click', () => {
      onErrorReset();
    });
  }
}

function fallbackCopy(text) {
  const ta = document.createElement('textarea');
  ta.value = text;
  document.body.appendChild(ta);
  ta.select();
  try { document.execCommand('copy'); } catch (_) {}
  ta.remove();
}