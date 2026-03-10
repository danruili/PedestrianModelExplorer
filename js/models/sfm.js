import { add, computeAgentForce, computeGoalForce, computeWallForce, mul, updateNoise } from "./shared.js";

export const sfmConfig = {
  A: 2000,
  B: 0.08,
  K: 1.2 * 100000,
  KAPPA: 2.4 * 100000,
  WALL_A: 2000,
  WALL_B: 0.08,
  WALL_K: 1.2 * 100000,
  WALL_KAPPA: 2.4 * 100000,
  speedCap: 2.2,
  noiseRefreshInterval: 0.9
};

export const sfmInfo = {
  title: "SFM",
  summary: "Helbing-style social force dynamics. Each pedestrian accelerates toward a desired velocity while repelling nearby pedestrians and walls.",
  papers: [
    {
      citation: "Helbing et al. (2000)",
      note: "The reference implementation annotates the baseline model as 'Helbing 2000'."
    }
  ],
  formula: String.raw`\[
      \mathbf f_i=\mathbf f_i^{\mathrm{goal}}+\sum_j \mathbf f_{ij}^{\mathrm{ped}}+\sum_W \mathbf f_{iW}^{\mathrm{wall}}+\mathbf f_i^{\mathrm{noise}}
    \]
    \[
      \mathbf f_i^{\mathrm{goal}}=\frac{v_i^0\mathbf e_i-\mathbf v_i}{T}
    \]`,
  notes: "Colored arrows are direct force terms. The black arrow is the summed acceleration used before speed clamping."
};

export function stepSfm(agent, others, dt, ui) {
  updateNoise(agent, dt, ui, sfmConfig.noiseRefreshInterval);
  const goalForce = computeGoalForce(agent, ui);
  const pedestrianForce = computeAgentForce(agent, others, sfmConfig);
  const wallForce = mul(computeWallForce(agent, sfmConfig), agent.wallForceWeight);
  const noiseForce = agent.noiseForce;
  const totalForce = add(add(goalForce, pedestrianForce), add(wallForce, noiseForce));

  return {
    totalForce,
    appliedForce: {
      goal: goalForce,
      pedestrian: pedestrianForce,
      wall: wallForce,
      noise: noiseForce,
      total: totalForce
    },
    utility: null,
    prediction: null,
    speedCap: sfmConfig.speedCap
  };
}
