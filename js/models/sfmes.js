import { add, computeGoalForce, computeSFMESAgentForce, computeWallForce, mul, updateNoise } from "./shared.js";
import { sfmConfig } from "./sfm.js";

export const sfmesConfig = {
  tau: 0.53,
  A: 0.11,
  B: 1.19,
  bodyCollisionForceWeight: 5000,
  velocityBias: -0.16,
  positionBias: 0.16,
  speedCap: 2.2
};

export const sfmesInfo = {
  title: "SFM-ES",
  summary: "Elliptical specification of the social force model. Pedestrian repulsion depends on both relative position and the neighbor's heading velocity, stretching the perception field in motion direction.",
  papers: [
    {
      citation: "Johansson, Helbing and Shukla (2007), Specification of the social force pedestrian model by evolutionary adjustment to video tracking data",
      note: "Listed in the reference code as the original work for the elliptical specification."
    },
    {
      citation: "Zanlungo, Ikeda and Kanda (2011), Social force model with explicit collision prediction",
      doi: "10.1209/0295-5075/93/68005",
      note: "The reference code cites this paper for the Elliptical Specification 1 implementation."
    },
    {
      citation: "Zanlungo, Ikeda and Kanda (2012), A Microscopic Social Norm Model to Obtain Realistic Macroscopic Velocity and Density Pedestrian Distributions",
      doi: "10.1371/journal.pone.0050720",
      note: "The reference code cites this for the tilt-position variation comments."
    }
  ],
  formula: String.raw`\[
      \mathbf f_{\alpha\beta}=w_{\alpha\beta}\nabla_{\mathbf r_{\alpha\beta}}\left(u_0 r_0 e^{-b_{\alpha\beta}/r_0}\right)
    \]
    \[
      b_{\alpha\beta}=\frac12\sqrt{\left(\lVert \mathbf r_{\alpha\beta}\rVert+\lVert \mathbf r_{\alpha\beta}-\dot{\mathbf r}_{\beta}\Delta t\rVert\right)^2-\lVert \dot{\mathbf r}_{\beta}\Delta t\rVert^2}
    \]`,
  notes: "Compared with classic SFM, the pedestrian term is elongated along neighbors' motion. The control panel can optionally apply tilt-position and tilt-velocity biasing for side-by-side comparison. Goal and wall forces remain baseline."
};

export function stepSFMES(agent, others, dt, ui) {
  updateNoise(agent, dt, ui, sfmConfig.noiseRefreshInterval);
  const goalForce = computeGoalForce(agent, ui);
  const pedestrianForce = computeSFMESAgentForce(agent, others, sfmesConfig, {
    tiltPosition: ui.tiltPosition.checked,
    tiltVelocity: ui.tiltVelocity.checked
  });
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
    speedCap: sfmesConfig.speedCap
  };
}
