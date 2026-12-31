// DOM参照・HUD更新・操作イベント配線 v5.0（状態管理バグ解消・実戦相対レシピ・手動ズレ計測・揺れ/傾き設定）

import './ui-polish.css';
import { APP_VERSION, PHASE_JP, L_CHAIN, R, safeAcos, qRot } from './constants.js';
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
import { getCachedPlan, createDemoPlannerJob } from './demo-planner.js';

const _hudVec = [0, 0, 0];
const HOME_BASE_Y = L_CHAIN + 2 * R;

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
    btnTargetGuide: document.getElementById('btnTargetGuide'),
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
    slLinDamp: document.getElementById('slLinDamp'), valLinDamp: document.getElementById('valLinDamp'),
    slAngDamp: document.getElementById('slAngDamp'), valAngDamp: document.getElementById('valAngDamp'),
    slPlateTiltK: document.getElementById('slPlateTiltK'), valPlateTiltK: document.getElementById('valPlateTiltK'),
    slHookRest: document.getElementById('slHookRest'), valHookRest: document.getElementById('valHookRest'),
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

function formatSigned(v) {
  return (v >= 0 ? '+' : '') + v.toFixed(1);
}

function formatRelX(x) {
  if (Math.abs(x) < 0.25) return 'フック真上';
  return x > 0 ? `フック右 ${x.toFixed(1)}cm` : `フック左 ${Math.abs(x).toFixed(1)}cm`;
}

function formatRelZ(z) {
  if (Math.abs(z) < 0.25) return 'フック真横';
  return z > 0 ? `フック手前 ${z.toFixed(1)}cm` : `フック奥 ${Math.abs(z).toFixed(1)}cm`;
}

function formatHalfLife(linDamp) {
  const hl = Math.log(2) / Math.max(0.01, linDamp * 0.5);
  return `${linDamp.toFixed(2)} (半減~${hl.toFixed(1)}s)`;
}

function ensureRecipeBanner(stageWrap) {
  if (!stageWrap) return null;
  let banner = document.getElementById('recipeBanner');
  if (!banner) {
    banner = document.createElement('div');
    banner.id = 'recipeBanner';
    banner.setAttribute('role', 'status');
    banner.innerHTML =
      '<div class="recipe-body">' +
        '<div class="recipe-head"></div>' +
        '<div class="recipe-sub"></div>' +
        '<div class="recipe-diff" id="recipeDiff"></div>' +
      '</div>' +
      '<button type="button" id="btnCloseRecipe" aria-label="攻略レシピを閉じる">×</button>';
    stageWrap.appendChild(banner);
  }
  return {
    root: banner,
    head: banner.querySelector('.recipe-head'),
    sub: banner.querySelector('.recipe-sub'),
    diff: banner.querySelector('#recipeDiff'),
    closeBtn: banner.querySelector('#btnCloseRecipe')
  };
}

function updateBannerOffset(stageWrap, guidePill, recipeRoot) {
  if (!stageWrap) return;
  let h = 0;
  if (recipeRoot && recipeRoot.classList.contains('is-visible')) {
    h = Math.ceil(recipeRoot.getBoundingClientRect().height);
  } else if (guidePill && !guidePill.classList.contains('is-hidden')) {
    h = Math.ceil(guidePill.getBoundingClientRect().height);
  }
  stageWrap.style.setProperty('--top-banner-h', `${h}px`);
}

function trackManualPractice(S) {
  const rec = S._manualRec;
  if (!rec) return;

  const now = performance.now();
  const dtRaw = rec.lastTs ? Math.min(0.05, Math.max(0, (now - rec.lastTs) / 1000)) : 0;
  rec.lastTs = now;
  const simDt = dtRaw * (S._uiState && S._uiState.slowMo ? 0.3 : 1.0);

  const prev = rec.prevPhase;
  const cur = S.phase;

  if (S.demo || S._planningDemo) {
    rec.isManual = false;
    rec.shown = false;
    rec.prevPhase = cur;
    return;
  }

  if (cur === 'IDLE') {
    rec.isManual = false;
    rec.shown = false;
    rec.xStop = null;
    rec.waitSec = 0;
    rec.zStop = null;
  } else if (cur === 'MOVE_X') {
    rec.isManual = true;
    rec.shown = false;
    rec.xStop = null;
    rec.waitSec = 0;
    rec.zStop = null;
  } else if (cur === 'WAIT_Z' && rec.isManual) {
    if (prev === 'MOVE_X') rec.xStop = S.hx;
    rec.waitSec += simDt;
  } else if (cur === 'MOVE_Z' && rec.isManual) {
    if (prev === 'MOVE_X') {
      rec.xStop = S.hx;
      rec.waitSec = 0;
    }
  } else if ((cur === 'LAG' || cur === 'DOWN') && prev === 'MOVE_Z' && rec.isManual) {
    rec.zStop = S.hz;
  } else if (cur === 'RESULT' && rec.isManual && !rec.shown) {
    rec.shown = true;
    const plan = S._activePlan;
    const diffEl = document.getElementById('recipeDiff');
    if (diffEl && plan && plan.found && rec.xStop !== null && rec.zStop !== null) {
      const dx = rec.xStop - plan.targetX;
      const dw = rec.waitSec - plan.waitDur;
      const dz = rec.zStop - plan.targetZ;
      diffEl.textContent =
        `前回ズレ: 横 ${formatSigned(dx)}cm / 待ち ${dw >= 0 ? '+' : ''}${dw.toFixed(2)}s / 奥 ${formatSigned(dz)}cm`;
      diffEl.classList.add('is-visible');
      if (S._syncBannerOffset) S._syncBannerOffset();
    }
  }

  rec.prevPhase = cur;
}

export function updateHUD(el, S, fpsVal) {
  trackManualPractice(S);

  const dx = S.px;
  const dz = S.pz;
  const gap = getRingHookClearance(S);

  qRot(0, 1, 0, S.qx, S.qy, S.qz, S.qw, _hudVec);
  const tiltDeg = Math.round(90 - safeAcos(Math.abs(_hudVec[1])) * 180 / Math.PI);
  qRot(1, 0, 0, S.qx, S.qy, S.qz, S.qw, _hudVec);
  const yawDeg = Math.round(Math.atan2(-_hudVec[2], _hudVec[0]) * 180 / Math.PI);
  const plateTiltDeg = Math.round(Math.hypot(S.plateTiltX || 0, S.plateTiltZ || 0) * 180 / Math.PI);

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
  if (el.hudDx) el.hudDx.textContent = formatSigned(dx);
  if (el.hudDz) el.hudDz.textContent = formatSigned(dz);
  if (el.hudGap) el.hudGap.textContent = gap.toFixed(1);

  const locked = !!S.demo || !!S._planningDemo;
  if (el.btnMoveX) el.btnMoveX.disabled = (S.phase !== 'IDLE' && S.phase !== 'MOVE_X') || locked;
  if (el.btnMoveZ) el.btnMoveZ.disabled = (S.phase !== 'WAIT_Z' && S.phase !== 'MOVE_Z') || locked;

  if (el.resultBadge) {
    if (S.resultText) {
      el.resultBadge.textContent = S.resultText;
      el.resultBadge.className = S.win ? 'win' : 'lose';
    } else {
      el.resultBadge.className = '';
    }
  }
  if (el.diagPill) {
    el.diagPill.textContent = `${APP_VERSION} | ΔX:${dx.toFixed(1)} ΔZ:${dz.toFixed(1)} 高:${gap.toFixed(1)} | 傾きα:${tiltDeg}° 回転ψ:${yawDeg}° | 板リフト:${S.plateLift.toFixed(1)}cm(${plateTiltDeg}°) | 接触:${S.contacts} | FPS:${fpsVal}`;
  }
}

export function bindUiEvents({ el, S, renderApp, uiState, onErrorReset }) {
  const pointers = new Map();
  const holdReleasers = [];
  const recipe = ensureRecipeBanner(el.stageWrap);
  let lastPinchDist = 0;
  let showDiag = false;
  let showTargetGuide = true;
  let plannerRafId = 0;
  let activeJob = null;

  S._uiState = uiState;
  S._activePlan = null;
  S._manualRec = {
    prevPhase: S.phase,
    isManual: false,
    shown: false,
    xStop: null,
    waitSec: 0,
    zStop: null,
    lastTs: 0
  };

  const defaultGoodBtnText = el.btnDemoGood ? el.btnDemoGood.textContent : '良い例デモ';

  function syncBannerOffset() {
    updateBannerOffset(el.stageWrap, el.guidePill, recipe ? recipe.root : null);
  }
  S._syncBannerOffset = syncBannerOffset;

  function syncTargetGuideMesh() {
    if (typeof renderApp.setTargetGuide !== 'function') return;
    const plan = S._activePlan;
    if (showTargetGuide && plan && plan.found) {
      renderApp.setTargetGuide(true, plan.targetX, plan.targetZ);
    } else {
      renderApp.setTargetGuide(false);
    }
  }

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

  function clearManualDiff() {
    if (recipe && recipe.diff) {
      recipe.diff.textContent = '';
      recipe.diff.classList.remove('is-visible');
      syncBannerOffset();
    }
  }

  function hideRecipe() {
    if (!recipe) return;
    recipe.root.className = '';
    clearManualDiff();
    S._activePlan = null;
    syncTargetGuideMesh();
    syncBannerOffset();
  }

  function showRecipeLoading(progress, total, stageLabel) {
    if (!recipe) return;
    if (el.guidePill) el.guidePill.classList.add('is-hidden');
    clearManualDiff();
    recipe.root.className = 'is-visible is-loading';
    recipe.head.textContent = `最適ルート探索中… (${progress}/${total})`;
    recipe.sub.textContent = `${stageLabel}（もう一度押すと中止）`;
    syncBannerOffset();
  }

  function showRecipeResult(plan) {
    if (!recipe) return;
    if (el.guidePill) el.guidePill.classList.add('is-hidden');
    clearManualDiff();
    S._activePlan = plan;
    syncTargetGuideMesh();

    if (!plan.found) {
      recipe.root.className = 'is-visible tier-low';
      recipe.head.textContent = `獲得ルートなし（0/${plan.trials}勝・撤退推奨）`;
      recipe.sub.textContent = `角度 ${S.targetAngleDeg}° / 開口 ${S.mouthScale.toFixed(2)}x / 減衰 ${S.linDampRate.toFixed(2)} では安定解が見つかりませんでした`;
      syncBannerOffset();
      return;
    }

    const tier = plan.winRate >= 60 ? 'tier-high' : (plan.winRate >= 30 ? 'tier-mid' : 'tier-low');
    const warn = plan.winRate < 30 ? ' ⚠撤退圏' : '';
    const noiseNote = (S.nJitter > 0 || S.nVib > 0 || S.nTwist > 0) ? '・実戦ブレ込み再生' : '';

    recipe.root.className = `is-visible ${tier}`;
    recipe.head.textContent =
      `[${plan.zone}] ${plan.wins}/${plan.trials}勝 (${plan.winRate}% / 95%圏 ${plan.ciLow}〜${plan.ciHigh}%)${warn}`;
    recipe.sub.textContent =
      `①横: ${formatRelX(plan.targetX)} → ${plan.phaseLabel} → ②奥: ${formatRelZ(plan.targetZ)} [目安 ${plan.tMoveX.toFixed(2)}s/${plan.tMoveZ.toFixed(2)}s${noiseNote}]`;
    syncBannerOffset();
  }

  function cancelPlanner(clearBanner = false) {
    const wasPlanning = !!activeJob || !!S._planningDemo;
    if (plannerRafId) {
      cancelAnimationFrame(plannerRafId);
      plannerRafId = 0;
    }
    activeJob = null;
    S._planningDemo = false;
    if (el.btnDemoGood) el.btnDemoGood.textContent = defaultGoodBtnText;
    // 探索中に中断/リセットされた場合は必ずローディングバナーも閉じる（固着バグ防止）
    if (clearBanner || wasPlanning) hideRecipe();
  }

  function onConfigChanged() {
    cancelPlanner(true);
    if (S.demo) {
      S.demo = null;
      resetPhysics(S, true);
    }
  }

  function playPlannedGoodDemo(plan) {
    showRecipeResult(plan);
    resetPhysics(S, true);
    if (!plan.found) return;
    S.demo = {
      type: 'good',
      step: 'X',
      timer: 0,
      targetX: plan.targetX,
      waitDur: plan.waitDur,
      targetZ: plan.targetZ
    };
  }

  function startAdaptiveGoodDemo() {
    if (activeJob) {
      cancelPlanner(true);
      return;
    }
    const cached = getCachedPlan(S);
    if (cached) {
      playPlannedGoodDemo(cached);
      return;
    }

    resetPhysics(S, true);
    S._planningDemo = true;
    if (el.btnDemoGood) el.btnDemoGood.textContent = '探索中…';
    const job = createDemoPlannerJob(S);
    activeJob = job;
    showRecipeLoading(0, 44, '3戦術ゾーン走査中');

    const tick = () => {
      if (activeJob !== job) return;
      try {
        const tStart = performance.now();
        let st;
        do {
          st = job.step();
        } while (!st.done && (performance.now() - tStart) < 12);

        if (!st.done) {
          showRecipeLoading(st.progress, st.total, st.stageLabel);
          plannerRafId = requestAnimationFrame(tick);
        } else {
          plannerRafId = 0;
          activeJob = null;
          S._planningDemo = false;
          if (el.btnDemoGood) el.btnDemoGood.textContent = defaultGoodBtnText;
          playPlannedGoodDemo(st.result);
        }
      } catch (err) {
        cancelPlanner(true);
        throw err;
      }
    };

    plannerRafId = requestAnimationFrame(tick);
  }

  function releaseAllHolds() {
    holdReleasers.forEach(fn => fn());
    pointers.clear();
    lastPinchDist = 0;
    if (S.demo || S._planningDemo) return;
    if (S.phase === 'MOVE_X') stopMoveX(S);
    if (S.phase === 'MOVE_Z') stopMoveZ(S);
  }

  function performManualReset() {
    cancelPlanner(false);
    clearManualDiff();
    resetPhysics(S, false);
  }

  // 初期ラベル同期
  if (el.valTargetAngle) el.valTargetAngle.textContent = formatTargetAngleLabel(S.targetAngleDeg);
  if (el.valPauseSec) el.valPauseSec.textContent = `${S.pauseSec.toFixed(2)} s`;
  if (el.valLinDamp) el.valLinDamp.textContent = formatHalfLife(S.linDampRate);
  if (el.valAngDamp) el.valAngDamp.textContent = S.angDampRate.toFixed(2);
  if (el.valPlateTiltK) el.valPlateTiltK.textContent = `${Math.round(S.plateTiltK)}`;
  if (el.valHookRest) el.valHookRest.textContent = S.hookRestitution.toFixed(2);
  if (el.btnTargetGuide) el.btnTargetGuide.classList.toggle('active', showTargetGuide);
  syncFloatPresetButtons(S.targetAngleDeg);
  applyDiagVisibility(false);

  preventTouchInterruptions(el.canvas);
  preventTouchInterruptions(el.arcadeBar);

  if (typeof ResizeObserver !== 'undefined') {
    const ro = new ResizeObserver(() => {
      renderApp.resize();
      syncBannerOffset();
    });
    if (el.stageWrap) ro.observe(el.stageWrap);
    if (el.guidePill) ro.observe(el.guidePill);
    if (recipe && recipe.root) ro.observe(recipe.root);
  }
  window.addEventListener('resize', () => {
    renderApp.resize();
    syncBannerOffset();
  });
  requestAnimationFrame(syncBannerOffset);

  if (recipe && recipe.closeBtn) {
    recipe.closeBtn.addEventListener('click', () => {
      cancelPlanner(true);
    });
  }

  if (el.btnCloseGuide && el.guidePill) {
    el.btnCloseGuide.addEventListener('click', () => {
      el.guidePill.classList.add('is-hidden');
      syncBannerOffset();
    });
  }
  if (el.btnShowGuide && el.guidePill) {
    el.btnShowGuide.addEventListener('click', () => {
      cancelPlanner(true);
      el.guidePill.classList.remove('is-hidden');
      if (el.drawer) el.drawer.classList.remove('open');
      syncBannerOffset();
    });
  }

  if (el.btnCamToggle && el.camBar) {
    el.btnCamToggle.addEventListener('click', () => {
      const collapsed = el.camBar.classList.toggle('sp-collapsed');
      const expanded = !collapsed;
      el.btnCamToggle.setAttribute('aria-expanded', String(expanded));
      el.btnCamToggle.textContent = expanded ? '視点カメラ ▴' : '視点カメラ ▾';
      requestAnimationFrame(() => {
        renderApp.resize();
        syncBannerOffset();
      });
    });
  }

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
    () => { if (!S.demo && !S._planningDemo) startMoveX(S); },
    () => { if (!S.demo && !S._planningDemo) stopMoveX(S); }
  );
  bindHold(
    el.btnMoveZ,
    () => { if (!S.demo && !S._planningDemo) startMoveZ(S); },
    () => { if (!S.demo && !S._planningDemo) stopMoveZ(S); }
  );

  // Rキーはデモ中・探索中でも中断リセットできるようガード前に判定
  window.addEventListener('keydown', (e) => {
    if (e.repeat || isEditableTarget(e.target)) return;
    if (e.key === 'r' || e.key === 'R') {
      e.preventDefault();
      performManualReset();
      return;
    }
    if (S.demo || S._planningDemo) return;
    if (e.key === '1' || e.key === 'ArrowRight') {
      if (S.phase === 'IDLE') { e.preventDefault(); startMoveX(S); }
    } else if (e.key === '2' || e.key === 'ArrowUp') {
      if (S.phase === 'WAIT_Z') { e.preventDefault(); startMoveZ(S); }
    }
  });

  window.addEventListener('keyup', (e) => {
    if (S.demo || S._planningDemo || isEditableTarget(e.target)) return;
    if (e.key === '1' || e.key === 'ArrowRight') stopMoveX(S);
    if (e.key === '2' || e.key === 'ArrowUp') stopMoveZ(S);
  });

  window.addEventListener('blur', releaseAllHolds);
  document.addEventListener('visibilitychange', () => {
    if (document.hidden) releaseAllHolds();
  });

  if (el.btnReset) {
    el.btnReset.addEventListener('click', performManualReset);
  }
  if (el.btnDemoGood) {
    el.btnDemoGood.addEventListener('click', startAdaptiveGoodDemo);
  }
  if (el.btnDemoBad) {
    el.btnDemoBad.addEventListener('click', () => {
      cancelPlanner(true);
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
  if (el.btnTargetGuide) {
    el.btnTargetGuide.addEventListener('click', () => {
      showTargetGuide = !showTargetGuide;
      el.btnTargetGuide.classList.toggle('active', showTargetGuide);
      syncTargetGuideMesh();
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

  document.querySelectorAll('.d-btn[data-dist]').forEach(b => {
    b.addEventListener('click', () => {
      onConfigChanged();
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
      onConfigChanged();
      clearActiveButtons('.d-btn[data-dist]');
      S.homeX = -parseFloat(el.slHomeX.value);
      if (el.valHomeX) el.valHomeX.textContent = `${Math.abs(S.homeX)} cm`;
      if (S.phase === 'IDLE') resetPhysics(S, true);
    });
  }
  if (el.slHomeZ) {
    el.slHomeZ.addEventListener('input', () => {
      onConfigChanged();
      clearActiveButtons('.d-btn[data-dist]');
      S.homeZ = parseFloat(el.slHomeZ.value);
      if (el.valHomeZ) el.valHomeZ.textContent = `${S.homeZ} cm`;
      if (S.phase === 'IDLE') resetPhysics(S, true);
    });
  }
  if (el.slHomeGap) {
    el.slHomeGap.addEventListener('input', () => {
      onConfigChanged();
      clearActiveButtons('.d-btn[data-dist]');
      const g = parseFloat(el.slHomeGap.value);
      S.homeY = HOME_BASE_Y + g;
      if (el.valHomeGap) el.valHomeGap.textContent = `${g} cm`;
      if (S.phase === 'IDLE') resetPhysics(S, true);
    });
  }

  document.querySelectorAll('.d-btn[data-float]').forEach(b => {
    b.addEventListener('click', () => {
      const deg = parseFloat(b.dataset.float);
      if (!Number.isFinite(deg)) return;
      onConfigChanged();
      S.targetAngleDeg = deg;
      if (el.slTargetAngle) el.slTargetAngle.value = deg;
      if (el.valTargetAngle) el.valTargetAngle.textContent = formatTargetAngleLabel(deg);
      syncFloatPresetButtons(deg);
    });
  });

  if (el.slTargetAngle) {
    el.slTargetAngle.addEventListener('input', () => {
      onConfigChanged();
      S.targetAngleDeg = parseFloat(el.slTargetAngle.value);
      if (el.valTargetAngle) el.valTargetAngle.textContent = formatTargetAngleLabel(S.targetAngleDeg);
      syncFloatPresetButtons(S.targetAngleDeg);
    });
  }
  if (el.slPauseSec) {
    el.slPauseSec.addEventListener('input', () => {
      onConfigChanged();
      S.pauseSec = parseFloat(el.slPauseSec.value);
      if (el.valPauseSec) el.valPauseSec.textContent = `${S.pauseSec.toFixed(2)} s`;
    });
  }
  if (el.slDownSpd) {
    el.slDownSpd.addEventListener('input', () => {
      onConfigChanged();
      S.vDown = parseFloat(el.slDownSpd.value);
      if (el.valDownSpd) el.valDownSpd.textContent = `${S.vDown.toFixed(1)} cm/s`;
    });
  }
  if (el.slDelay) {
    el.slDelay.addEventListener('input', () => {
      onConfigChanged();
      S.tDelay = parseFloat(el.slDelay.value);
      if (el.valDelay) el.valDelay.textContent = `${S.tDelay.toFixed(2)} s`;
    });
  }
  if (el.slFric) {
    el.slFric.addEventListener('input', () => {
      onConfigChanged();
      S.plateFriction = parseFloat(el.slFric.value);
      if (el.valFric) el.valFric.textContent = S.plateFriction.toFixed(2);
    });
  }
  if (el.slMouth) {
    el.slMouth.addEventListener('input', () => {
      onConfigChanged();
      setMouthScale(S, parseFloat(el.slMouth.value));
      if (el.valMouth) el.valMouth.textContent = `${S.mouthScale.toFixed(2)}x`;
      renderApp.rebuildHookMesh(S.hookPts);
    });
  }

  // v5.0 揺れ・傾きやすさ・反発スライダー
  if (el.slLinDamp) {
    el.slLinDamp.addEventListener('input', () => {
      onConfigChanged();
      S.linDampRate = parseFloat(el.slLinDamp.value);
      if (el.valLinDamp) el.valLinDamp.textContent = formatHalfLife(S.linDampRate);
    });
  }
  if (el.slAngDamp) {
    el.slAngDamp.addEventListener('input', () => {
      onConfigChanged();
      S.angDampRate = parseFloat(el.slAngDamp.value);
      if (el.valAngDamp) el.valAngDamp.textContent = S.angDampRate.toFixed(2);
    });
  }
  if (el.slPlateTiltK) {
    el.slPlateTiltK.addEventListener('input', () => {
      onConfigChanged();
      S.plateTiltK = parseFloat(el.slPlateTiltK.value);
      if (el.valPlateTiltK) el.valPlateTiltK.textContent = `${Math.round(S.plateTiltK)}`;
    });
  }
  if (el.slHookRest) {
    el.slHookRest.addEventListener('input', () => {
      onConfigChanged();
      S.hookRestitution = parseFloat(el.slHookRest.value);
      S.plateRestitution = Number((S.hookRestitution * 0.7).toFixed(2));
      if (el.valHookRest) el.valHookRest.textContent = S.hookRestitution.toFixed(2);
    });
  }

  document.querySelectorAll('.d-btn[data-noise]').forEach(b => {
    b.addEventListener('click', () => {
      onConfigChanged();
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
      onConfigChanged();
      clearActiveButtons('.d-btn[data-noise]');
      S.nResid = parseFloat(el.slNResid.value);
      if (el.valNResid) el.valNResid.textContent = S.nResid.toFixed(2);
    });
  }
  if (el.slNJitter) {
    el.slNJitter.addEventListener('input', () => {
      onConfigChanged();
      clearActiveButtons('.d-btn[data-noise]');
      S.nJitter = parseFloat(el.slNJitter.value);
      if (el.valNJitter) el.valNJitter.textContent = `${S.nJitter.toFixed(2)} s`;
    });
  }
  if (el.slNVib) {
    el.slNVib.addEventListener('input', () => {
      onConfigChanged();
      clearActiveButtons('.d-btn[data-noise]');
      S.nVib = parseFloat(el.slNVib.value);
      if (el.valNVib) el.valNVib.textContent = S.nVib.toFixed(2);
    });
  }
  if (el.slNTwist) {
    el.slNTwist.addEventListener('input', () => {
      onConfigChanged();
      clearActiveButtons('.d-btn[data-noise]');
      S.nTwist = parseFloat(el.slNTwist.value);
      if (el.valNTwist) el.valNTwist.textContent = S.nTwist.toFixed(2);
    });
  }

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
      cancelPlanner(true);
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