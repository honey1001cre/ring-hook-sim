// 汎用最適ルート探索 Web Worker (v6.6・Vite ESM Worker / SimState再利用)

import {
  createConfiguredSim,
  probePhysicsAndGrid,
  evaluateGridSlice,
  hillClimbDeterministic,
  evaluateCandMc,
  polishBasinRobust,
  runTrialOnSim,
  buildPlanResult
} from './solver-core.js';

let cachedKey = '';
let cachedSim = null;

function getReusableSim(cfgKey, cfg) {
  if (cachedSim && cachedKey === cfgKey) {
    return cachedSim;
  }
  cachedKey = cfgKey;
  cachedSim = createConfiguredSim(cfg, 1);
  return cachedSim;
}

self.onmessage = (e) => {
  const { id, type, cfgKey, cfg, payload } = e.data;
  try {
    const sim = getReusableSim(cfgKey, cfg);
    let data;

    if (type === 'probe') {
      data = probePhysicsAndGrid(cfg);
    } else if (type === 'grid_slice') {
      const { ix, targetX, ws, zsDesc } = payload;
      const out = evaluateGridSlice(cfg, ix, targetX, ws, zsDesc, sim, null);
      data = out.results;
    } else if (type === 'climb') {
      const { basin, bounds, extraRound } = payload;
      data = hillClimbDeterministic(cfg, basin, bounds, extraRound, sim);
    } else if (type === 'eval_mc') {
      const { cand, samples, minWinsToMatch } = payload;
      data = evaluateCandMc(cfg, cand, samples, { minWinsToMatch: minWinsToMatch || 0, simReuse: sim });
    } else if (type === 'polish') {
      const { basin, bounds, searchSamples, initialEval } = payload;
      data = polishBasinRobust(cfg, basin, bounds, searchSamples, sim, initialEval);
    } else if (type === 'eval_trials') {
      const { cand, samples } = payload;
      let wins = 0;
      for (let i = 0; i < samples.length; i++) {
        const s = samples[i];
        const r = runTrialOnSim(sim, cfg, cand, {
          useNoise: true,
          hardReset: false,
          seed: s.seed,
          jx: s.jx,
          jw: s.jw,
          jz: s.jz
        });
        if (r.win) wins++;
      }
      data = { wins, count: samples.length };
    } else if (type === 'build_plan') {
      const { cand, wins, trials, period } = payload;
      data = buildPlanResult(cfg, cand, wins, trials, period, sim);
    } else {
      throw new Error(`Unknown worker task type: ${type}`);
    }

    self.postMessage({ id, ok: true, data });
  } catch (err) {
    self.postMessage({
      id,
      ok: false,
      error: err && err.message ? err.message : String(err)
    });
  }
};