import {
  add,
  computeAgentForce,
  computeGoalForce,
  computeWallForce,
  mul,
  updateNoise
} from "./shared.js";
import { sfmConfig } from "./sfm.js";
import { dot, mag, normalize, sub, tangent, vec } from "../math.js";

export const sfmanisoConfig = {
  lambda: 0.35,
  speedCap: 2.2
};

export const sfmanisoInfo = {
  title: "SFM-AN",
  summary: "Classic SFM with anisotropic perception. The pedestrian repulsive force is multiplied by an angular weight so pedestrians react less to people outside their field of view.",
  papers: [
    {
      citation: "Helbing and Molnar (1995), Social force model for pedestrian dynamics",
      note: "Used here as the baseline social-force reference that the anisotropic weighting extends."
    },
    {
      citation: "Johansson, Helbing and Shukla (2007), Specification of the social force pedestrian model by evolutionary adjustment to video tracking data",
      note: "Relevant for directional weighting and perception-field refinements around the social-force family."
    }
  ],
  formula: String.raw`\[
      \mathbf f_{\alpha\beta}^{\mathrm{ped}} = f_{\mathrm{weight}}(\alpha,\beta)\,u_0 e^{-\lVert\mathbf r_{\alpha\beta}\rVert/r_0}
    \]
    \[
      f_{\mathrm{weight}}(\alpha,\beta)=\lambda+(1-\lambda)\frac{1+\cos(\varphi_{\alpha\beta})}{2},\quad
      \cos(\varphi_{\alpha\beta})=\frac{\dot{\mathbf r}_{\alpha}}{\lVert\dot{\mathbf r}_{\alpha}\rVert}\cdot\frac{\mathbf r_{\alpha\beta}}{\lVert\mathbf r_{\alpha\beta}\rVert}
    \]`,
  notes: "This keeps the classic circular SFM distance term and only adds an angular weight based on the dot product between the agent velocity direction and the relative position."
};

function computeAnisotropicAgentForce(agent, others, sfmBaseConfig, anisotropicConfig) {
  let total = vec(0, 0);
  const agentHeading = normalize(agent.velocity);
  for (const other of others) {
    if (other.id === agent.id) continue;
    const positionDiff = sub(other.position, agent.position);
    const distance = mag(positionDiff);
    if (distance > 3.2 || distance < 1e-6) continue;

    const dir = normalize(mul(positionDiff, -1));
    const overlap = agent.radius + other.radius - distance;
    let force = mul(dir, sfmBaseConfig.A * Math.exp(overlap / sfmBaseConfig.B));

    const relativeDir = normalize(positionDiff);
    const cosine = mag(agentHeading) < 1e-8 ? 1 : dot(agentHeading, relativeDir);
    const weight = anisotropicConfig.lambda + (1 - anisotropicConfig.lambda) * (1 + cosine) / 2;
    force = mul(force, weight);

    if (overlap > 0) {
      force = add(force, mul(dir, sfmBaseConfig.K));
      const slidingDirection = tangent(dir);
      const sliding = dot(sub(agent.velocity, other.velocity), slidingDirection);
      force = add(force, mul(slidingDirection, sfmBaseConfig.KAPPA * overlap * sliding));
    }
    total = add(total, mul(force, 1 / agent.mass));
  }
  return total;
}

export function stepSFMAniso(agent, others, dt, ui) {
  updateNoise(agent, dt, ui, sfmConfig.noiseRefreshInterval);
  const goalForce = computeGoalForce(agent, ui);
  const basePedestrianForce = computeAgentForce(agent, others, sfmConfig);
  const pedestrianForce = computeAnisotropicAgentForce(agent, others, sfmConfig, sfmanisoConfig);
  const wallForce = mul(computeWallForce(agent, sfmConfig), agent.wallForceWeight);
  const noiseForce = agent.noiseForce;
  const totalForce = add(add(goalForce, pedestrianForce), add(wallForce, noiseForce));

  return {
    totalForce,
    appliedForce: {
      goal: goalForce,
      pedestrian: pedestrianForce,
      pedestrianBase: basePedestrianForce,
      wall: wallForce,
      noise: noiseForce,
      total: totalForce
    },
    utility: null,
    prediction: null,
    speedCap: sfmanisoConfig.speedCap
  };
}
