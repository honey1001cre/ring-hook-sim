// Web Worker 並列探索クライアント (v6.6・メインスレッド完全ノンブロック・即キャンセル＆フォールバック対応)

import {
  snapshotConfig,
  getPlanConfigKey,
  selectPlateauBasins,
  isBetterMc,
  buildThreeStageSamples
} from './solver-core.js';
import PlannerWorker from './planner.worker.js?worker';
import {
  saveCachedPlan,
  createDemoPlannerJob
} from './demo-planner.js';

const DEFAULT_MC_TRIALS = 20;

function getDefaultWorkerCount() {
  const hc = typeof navigator !== 'undefined' && Number.isFinite(navigator.hardwareConcurrency)
    ? navigator.hardwareConcurrency
    : 4;
  return Math.max(1, Math.min(hc - 1, 6));
}

export function createPlannerClient(options = {}) {
  const maxWorkers = Math.max(1, Math.floor(options.maxWorkers ?? getDefaultWorkerCount()));
  let activeRunId = 0;
  let activeWorkers = [];
  let rafFallbackId = 0;
  let activeFallbackJob = null;

  function terminateWorkers() {
    for (const w of activeWorkers) {
      try { w.terminate(); } catch (_) {}
    }
    activeWorkers = [];
  }

  function cancel() {
    activeRunId++;
    if (rafFallbackId) {
      cancelAnimationFrame(rafFallbackId);
      rafFallbackId = 0;
    }
    activeFallbackJob = null;
    terminateWorkers();
  }

  function isRunning() {
    return activeWorkers.length > 0 || activeFallbackJob !== null;
  }

  // Worker非対応環境向けのrAF逐次フォールバック
  function startFallback(S, { mcTrials, onProgress, onDone, onError }) {
    const runId = ++activeRunId;
    const job = createDemoPlannerJob(S, { mcTrials });
    activeFallbackJob = job;

    const tick = () => {
      if (runId !== activeRunId || activeFallbackJob !== job) return;
      try {
        const tStart = performance.now();
        let st;
        do {
          st = job.step();
        } while (!st.done && (performance.now() - tStart) < 12);

        if (runId !== activeRunId) return;
        if (!st.done) {
          if (onProgress) onProgress(st.progress, st.total, st.stageLabel);
          rafFallbackId = requestAnimationFrame(tick);
        } else {
          rafFallbackId = 0;
          activeFallbackJob = null;
          if (onDone) onDone(st.result);
        }
      } catch (err) {
        cancel();
        if (onError) onError(err);
      }
    };

    rafFallbackId = requestAnimationFrame(tick);
  }

  async function runParallel(S, runId, { mcTrials, humanMargin, onProgress, onDone, onError }) {
    const cfgKey = getPlanConfigKey(S);
    const cfg = snapshotConfig(S);
    const { searchSamples, selectSamples, holdoutSamples } =
      buildThreeStageSamples(cfgKey, mcTrials, humanMargin);

    const isCanceled = () => runId !== activeRunId;
    const workerCount = maxWorkers;
    const workers = [];

    try {
      for (let i = 0; i < workerCount; i++) {
        workers.push(new PlannerWorker());
      }
    } catch (_) {
      terminateWorkers();
      startFallback(S, { mcTrials, onProgress, onDone, onError });
      return;
    }

    activeWorkers = workers;
    let taskSeq = 1;

    const runOnPool = (tasks, onEachDone) => new Promise((resolve, reject) => {
      if (tasks.length === 0) {
        resolve([]);
        return;
      }
      const results = new Array(tasks.length);
      let nextIdx = 0;
      let finished = 0;
      let settled = false;

      const fail = (err) => {
        if (settled) return;
        settled = true;
        reject(err);
      };

      const dispatch = (worker) => {
        if (settled || isCanceled()) {
          if (!settled) {
            settled = true;
            resolve(null);
          }
          return;
        }
        if (nextIdx >= tasks.length) return;
        const idx = nextIdx++;
        const task = tasks[idx];
        const msgId = taskSeq++;

        worker.onmessage = (ev) => {
          if (settled || isCanceled()) {
            if (!settled) {
              settled = true;
              resolve(null);
            }
            return;
          }
          const res = ev.data;
          if (!res || res.id !== msgId) return;
          if (!res.ok) {
            fail(new Error(res.error || 'Worker task failed'));
            return;
          }
          results[idx] = res.data;
          finished++;
          if (onEachDone) onEachDone(finished, tasks.length);
          if (finished >= tasks.length) {
            settled = true;
            resolve(results);
          } else {
            dispatch(worker);
          }
        };

        worker.onerror = (ev) => {
          fail(new Error(ev.message || 'Worker runtime error'));
        };

        worker.postMessage({
          id: msgId,
          type: task.type,
          cfgKey,
          cfg,
          payload: task.payload
        });
      };

      const launchCount = Math.min(workers.length, tasks.length);
      for (let i = 0; i < launchCount; i++) {
        dispatch(workers[i]);
      }
    });

    const parallelTag = workerCount > 1 ? `${workerCount}並列` : '探索';
    let progress = 0;
    let total = 40;
    const emit = (label) => {
      if (!isCanceled() && onProgress) {
        onProgress(progress, Math.max(progress + 1, total), `${label} [${parallelTag}]`);
      }
    };

    try {
      emit('物理特性をプローブ中');

      // Stage 0: 幾何到達判定＋台固有の実効周期・振幅プローブ
      const probeArr = await runOnPool([{ type: 'probe', payload: null }]);
      if (!probeArr || isCanceled()) return;
      const probe = probeArr[0];
      progress = 1;

      if (probe.impossible) {
        const resArr = await runOnPool([{
          type: 'build_plan',
          payload: { cand: null, wins: 0, trials: mcTrials, period: probe.period }
        }]);
        if (!resArr || isCanceled()) return;
        const plan = resArr[0];
        saveCachedPlan(cfgKey, plan);
        terminateWorkers();
        if (onDone) onDone(plan);
        return;
      }

      const gridTasks = probe.xs.map((x, ix) => ({
        type: 'grid_slice',
        payload: { ix, targetX: x, ws: probe.ws, zsDesc: probe.zsDesc }
      }));
      total = 1 + gridTasks.length + 12 + 4 + 4 + Math.min(workerCount, mcTrials);
      emit(`全空間グリッド走査中 (0/${gridTasks.length})`);

      // Stage 1: 全Xスライスを並列走査
      const sliceResults = await runOnPool(gridTasks, (done, n) => {
        progress = 1 + done;
        emit(`全空間グリッド走査中 (${done}/${n})`);
      });
      if (!sliceResults || isCanceled()) return;

      const gridScored = [];
      for (const slice of sliceResults) {
        for (const item of slice) gridScored.push(item);
      }

      const basins = selectPlateauBasins(
        gridScored, probe.xs.length, probe.ws.length, probe.zsDesc.length, 12
      );

      // Stage 2a: 非獲得ニアミス盆地のみ並列決定論山登り
      const anyGridWin = basins.some((b) => b.win);
      const climbTasks = [];
      const climbIndices = [];
      for (let i = 0; i < basins.length; i++) {
        if (!basins[i].win) {
          climbIndices.push(i);
          climbTasks.push({
            type: 'climb',
            payload: { basin: basins[i], bounds: probe.bounds, extraRound: !anyGridWin && i < 3 }
          });
        }
      }
      const climbed = basins.map((b) => ({ ...b }));
      if (climbTasks.length > 0) {
        emit(`ニアミス盆地を引き上げ中 (0/${climbTasks.length})`);
        const climbOut = await runOnPool(climbTasks, (done, n) => {
          emit(`ニアミス盆地を引き上げ中 (${done}/${n})`);
        });
        if (!climbOut || isCanceled()) return;
        for (let k = 0; k < climbIndices.length; k++) {
          climbed[climbIndices[k]] = climbOut[k];
        }
      }

      climbed.sort((a, b) => (b.plateauScore - a.plateauScore) || (b.score - a.score));
      const uniqClimbed = [];
      for (const item of climbed) {
        const dup = uniqClimbed.some((u) =>
          Math.abs(u.targetX - item.targetX) < 0.70 &&
          Math.abs(u.targetZ - item.targetZ) < 0.80 &&
          Math.abs(u.waitDur - item.waitDur) < 0.09
        );
        if (!dup) uniqClimbed.push(item);
      }

      // Stage 2b: 全盆地を並列ノイズ選別（並列順序依存ゼロ）
      const screenBase = progress;
      const screenTasks = uniqClimbed.map((cand) => ({
        type: 'eval_mc',
        payload: { cand, samples: searchSamples, minWinsToMatch: 0 }
      }));
      emit(`実戦ノイズ込みで盆地を選別中 (0/${screenTasks.length})`);
      const screenOut = await runOnPool(screenTasks, (done, n) => {
        progress = screenBase + done;
        emit(`実戦ノイズ込みで盆地を選別中 (${done}/${n})`);
      });
      if (!screenOut || isCanceled()) return;

      const screened = uniqClimbed.map((c, idx) => ({
        ...c,
        ...screenOut[idx],
        _initEval: screenOut[idx]
      }));
      screened.sort((a, b) => (isBetterMc(a, b) ? -1 : 1));

      const topBasins = [];
      for (const item of screened) {
        if (topBasins.length >= 4) break;
        const dup = topBasins.some((u) =>
          Math.abs(u.targetX - item.targetX) < 0.85 &&
          Math.abs(u.targetZ - item.targetZ) < 0.95 &&
          Math.abs(u.waitDur - item.waitDur) < 0.09
        );
        if (!dup) topBasins.push(item);
      }

      if (topBasins.length === 0) {
        const resArr = await runOnPool([{
          type: 'build_plan',
          payload: { cand: null, wins: 0, trials: mcTrials, period: probe.period }
        }]);
        if (!resArr || isCanceled()) return;
        const plan = resArr[0];
        saveCachedPlan(cfgKey, plan);
        terminateWorkers();
        if (onDone) onDone(plan);
        return;
      }

      // Stage 2c: 上位4盆地を同時並列ロバスト最適化
      const polishBase = progress;
      const polishTasks = topBasins.map((b) => ({
        type: 'polish',
        payload: { basin: b, bounds: probe.bounds, searchSamples, initialEval: b._initEval }
      }));
      emit(`上位${polishTasks.length}盆地をロバスト最適化中`);
      const polishOut = await runOnPool(polishTasks, (done, n) => {
        progress = polishBase + done;
        emit(`上位盆地をロバスト最適化中 (${done}/${n})`);
      });
      if (!polishOut || isCanceled()) return;

      polishOut.sort((a, b) => (isBetterMc(a, b) ? -1 : 1));
      const uniqPolished = [];
      for (const item of polishOut) {
        const dup = uniqPolished.some((u) =>
          Math.abs(u.targetX - item.targetX) < 0.25 &&
          Math.abs(u.targetZ - item.targetZ) < 0.25 &&
          Math.abs(u.waitDur - item.waitDur) < 0.03
        );
        if (!dup) uniqPolished.push(item);
      }

      // Stage 2d: 完全独立の selectSamples で最終勝者を並列比較
      let finalCand = uniqPolished[0] || null;
      let backupCand = uniqPolished[1] || null;

      if (uniqPolished.length >= 2) {
        const selectBase = progress;
        const selectTasks = uniqPolished.map((cand) => ({
          type: 'eval_mc',
          payload: { cand, samples: selectSamples, minWinsToMatch: 0 }
        }));
        emit(`最終候補を独立比較中 (0/${selectTasks.length})`);
        const selectOut = await runOnPool(selectTasks, (done, n) => {
          progress = selectBase + done;
          emit(`最終候補を独立比較中 (${done}/${n})`);
        });
        if (!selectOut || isCanceled()) return;

        const selected = uniqPolished.map((c, idx) => ({ ...c, ...selectOut[idx] }));
        selected.sort((a, b) => (isBetterMc(a, b) ? -1 : 1));
        finalCand = selected[0];
        backupCand = selected[1] || null;
      }

      if (!finalCand || (finalCand.wins <= 0 && (!backupCand || backupCand.wins <= 0))) {
        const resArr = await runOnPool([{
          type: 'build_plan',
          payload: { cand: null, wins: 0, trials: mcTrials, period: probe.period }
        }]);
        if (!resArr || isCanceled()) return;
        const plan = resArr[0];
        saveCachedPlan(cfgKey, plan);
        terminateWorkers();
        if (onDone) onDone(plan);
        return;
      }

      // Stage 3: 完全独立ホールドアウト検証(20試行)をワーカーへ均等分割して並列実行
      const evalHoldoutParallel = async (cand, labelPrefix) => {
        const chunks = [];
        const chunkCount = Math.min(workerCount, holdoutSamples.length);
        const baseSize = Math.floor(holdoutSamples.length / chunkCount);
        const rem = holdoutSamples.length % chunkCount;
        let offset = 0;
        for (let i = 0; i < chunkCount; i++) {
          const sz = baseSize + (i < rem ? 1 : 0);
          chunks.push(holdoutSamples.slice(offset, offset + sz));
          offset += sz;
        }
        const hBase = progress;
        const hTasks = chunks.map((samples) => ({
          type: 'eval_trials',
          payload: { cand, samples }
        }));
        emit(`${labelPrefix} (0/${chunkCount})`);
        const hOut = await runOnPool(hTasks, (done, n) => {
          progress = hBase + done;
          emit(`${labelPrefix} (${done}/${n})`);
        });
        if (!hOut || isCanceled()) return null;
        return hOut.reduce((sum, item) => sum + item.wins, 0);
      };

      let activeCand = finalCand;
      let holdoutWins = await evalHoldoutParallel(activeCand, '独立検証(480Hz)で再現率を確定中');
      if (holdoutWins === null || isCanceled()) return;

      if (holdoutWins === 0 && backupCand && backupCand.wins > 0) {
        activeCand = backupCand;
        holdoutWins = await evalHoldoutParallel(activeCand, '次点候補を独立検証中');
        if (holdoutWins === null || isCanceled()) return;
      }

      const planArr = await runOnPool([{
        type: 'build_plan',
        payload: { cand: activeCand, wins: holdoutWins, trials: mcTrials, period: probe.period }
      }]);
      if (!planArr || isCanceled()) return;

      const plan = planArr[0];
      saveCachedPlan(cfgKey, plan);
      terminateWorkers();
      if (onDone) onDone(plan);
    } catch (err) {
      terminateWorkers();
      if (!isCanceled() && onError) onError(err);
    }
  }

  return {
    start(S, { mcTrials = DEFAULT_MC_TRIALS, humanMargin = true, onProgress, onDone, onError } = {}) {
      cancel();
      const runId = ++activeRunId;
      if (typeof Worker === 'undefined') {
        startFallback(S, { mcTrials, onProgress, onDone, onError });
        return;
      }
      runParallel(S, runId, { mcTrials, humanMargin, onProgress, onDone, onError });
    },
    cancel,
    dispose: cancel,
    isRunning
  };
}