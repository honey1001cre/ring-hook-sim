// エントリーポイント：固定480Hzループ・エラー診断パネル・各モジュール結合

import './styles.css';
import { clamp } from './constants.js';
import { createSimState, resetPhysics, advanceSimulation } from './physics.js';
import { createRenderApp } from './render.js';
import { getDomRefs, bindUiEvents, updateHUD } from './ui.js';

const el = getDomRefs();
const S = createSimState();
const uiState = {
  showColliders: false,
  slowMo: false
};

let renderApp = null;
let eventsBound = false;
let rafId = null;
let stopped = false;
let lastTs = 0;
let fpsFrames = 0;
let fpsLast = 0;
let fpsVal = 60;

function showFatalError(err) {
  stopped = true;
  if (rafId !== null) {
    cancelAnimationFrame(rafId);
    rafId = null;
  }
  const msg = (err && err.message) ? err.message : String(err);
  const stack = (err && err.stack) ? err.stack.split('\n').slice(0, 6).join('\n') : '';
  if (el.errText) el.errText.textContent = `${msg}${stack ? '\n' + stack : ''}`;
  if (el.errPanel) el.errPanel.classList.add('show');
}

function animate(ts) {
  if (stopped) return;
  rafId = requestAnimationFrame(animate);
  try {
    if (!lastTs) {
      lastTs = ts;
      fpsLast = ts;
    }
    const rawDt = clamp((ts - lastTs) / 1000, 0.001, 0.033);
    lastTs = ts;
    const simDt = rawDt * (uiState.slowMo ? 0.3 : 1.0);

    fpsFrames++;
    if (ts - fpsLast >= 500) {
      fpsVal = Math.round((fpsFrames * 1000) / Math.max(1, ts - fpsLast));
      fpsFrames = 0;
      fpsLast = ts;
    }

    advanceSimulation(S, simDt);
    renderApp.renderFrame(S, el.pipFrame, el.pipLabel);
    updateHUD(el, S, fpsVal);
  } catch (err) {
    showFatalError(err);
  }
}

function startApp() {
  try {
    if (!renderApp) {
      renderApp = createRenderApp(el.canvas, el.stageWrap, S);
      el.canvas.addEventListener('webglcontextlost', (e) => {
        e.preventDefault();
        showFatalError(new Error('WebGLコンテキストが失われました。物理リセットまたはページ再読み込みを行ってください。'));
      });
      el.canvas.addEventListener('webglcontextrestored', () => {
        if (el.errPanel) el.errPanel.classList.remove('show');
        stopped = false;
        lastTs = 0;
        rafId = requestAnimationFrame(animate);
      });
    }
    if (!eventsBound) {
      bindUiEvents({
        el,
        S,
        renderApp,
        uiState,
        onErrorReset: () => {
          if (el.errPanel) el.errPanel.classList.remove('show');
          S.demo = null;
          resetPhysics(S, true);
          stopped = false;
          lastTs = 0;
          if (!renderApp) {
            startApp();
          } else {
            rafId = requestAnimationFrame(animate);
          }
        }
      });
      eventsBound = true;
    }
    stopped = false;
    lastTs = 0;
    rafId = requestAnimationFrame(animate);
  } catch (err) {
    showFatalError(err);
  }
}

window.addEventListener('error', (e) => {
  if (!stopped) showFatalError(e.error || new Error(e.message || '未捕捉エラーが発生しました。'));
});
window.addEventListener('unhandledrejection', (e) => {
  if (!stopped) showFatalError(e.reason || new Error('Promiseの未処理拒否が発生しました。'));
});

if (document.readyState === 'loading') {
  window.addEventListener('DOMContentLoaded', startApp);
} else {
  startApp();
}
