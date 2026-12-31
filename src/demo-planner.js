// 汎用最適ルート探索プランナーファサード v6.0（ハードコード完全撤廃・キャッシュ管理）

import {
  getPlanConfigKey,
  computeWilsonCI,
  computeMaxSimSteps,
  createSolverJob
} from './solver-core.js';

const MAX_CACHE = 32;
const planCache = new Map();

export {
  getPlanConfigKey,
  computeWilsonCI,
  computeMaxSimSteps
};

export function clearPlanCache() {
  planCache.clear();
}

export function getCachedPlan(S) {
  return planCache.get(getPlanConfigKey(S)) || null;
}

export function saveCachedPlan(key, plan) {
  if (planCache.size >= MAX_CACHE) {
    const oldest = planCache.keys().next().value;
    if (oldest !== undefined) planCache.delete(oldest);
  }
  planCache.set(key, plan);
}

export function createDemoPlannerJob(S, options = {}) {
  return createSolverJob(S, {
    ...options,
    onComplete(key, res) {
      saveCachedPlan(key, res);
    }
  });
}