import { computeGoalForce, computeWallForce } from "./shared.js";
import { sfmConfig } from "./sfm.js";
import { add, dot, mag, mul, normalize, rotate, sub, vec } from "../math.js";

export const sfmnesConfig = {
  tau: 1.78,
  A: 1.33,
  B: 0.34,
  bodyCollisionForceWeight: 5000,
  velocityBias: -0.16,
  positionBias: 0.16,
  lambdaAlpha: 0.29,
  speedCap: 2.2
};

export const sfmnesInfo = {
  title: "SFMNES",
  summary: "Norm-extended elliptical specification. This variant combines the elliptical SFM interaction term with direction-aware weighting plus velocity-tilt and position-tilt biasing from the social-norm extensions.",
  papers: [
    {
      citation: "Johansson, Helbing and Shukla (2008), Specification of the social force pedestrian model by evolutionary adjustment to video tracking data",
      doi: "10.48550/arXiv.0810.4587",
      note: "Used here for the elliptical specification and direction-aware weighting term."
    },
    {
      citation: "Zanlungo, Ikeda and Kanda (2011), Social force model with explicit collision prediction",
      doi: "10.1209/0295-5075/93/68005",
      note: "The reference implementation cites this alongside the predictive interaction structure."
    },
    {
      citation: "Zanlungo, Ikeda and Kanda (2012), A Microscopic Social Norm Model to Obtain Realistic Macroscopic Velocity and Density Pedestrian Distributions",
      doi: "10.1371/journal.pone.0050720",
      note: "Source for the tilt-velocity and tilt-position social-norm bias terms used in the reference code."
    }
  ],
  formula: String.raw`\[
      \mathbf f_{\alpha\beta}^{\mathrm{nes}} =
      w_{\alpha\beta}\,A e^{-b_{\alpha\beta}/B}
      \frac{\lVert \mathbf r_{\alpha\beta}\rVert+\lVert \mathbf y_{\alpha\beta}\rVert}{4b_{\alpha\beta}}
      \left(\hat{\mathbf r}_{\alpha\beta}+\hat{\mathbf y}_{\alpha\beta}\right)
    \]
    \[
      \mathbf y_{\alpha\beta}=\mathbf r_{\alpha\beta}-\left(\tilde{\mathbf v}_{\beta}-\mathbf v_{\alpha}\right)\tau,\quad
      w_{\alpha\beta}=\lambda_\alpha+(1-\lambda_\alpha)\frac{1+\cos\varphi_{\alpha\beta}}{2}
    \]`,
  notes: "This view uses the SFMNES pedestrian interaction with elliptical anticipation and a forward-looking directional weight. The control panel can independently enable tilt-velocity and tilt-position social-norm biases. Goal and wall forces stay baseline."
};

function computeTiltedInteractionForce(agent, others, config, options = {}) {
  const useTiltPosition = Boolean(options.tiltPosition);
  const useTiltVelocity = Boolean(options.tiltVelocity);
  let total = vec(0, 0);
  const agentVelocity = agent.velocity;
  const agentHeading = normalize(agentVelocity);

  for (const other of others) {
    if (other.id === agent.id) continue;

    let neighborVelocity = other.velocity;
    if (useTiltVelocity && mag(agentVelocity) > 1e-8 && mag(neighborVelocity) > 1e-8) {
      const cosineTheta = dot(normalize(agentVelocity), normalize(neighborVelocity));
      neighborVelocity = rotate(neighborVelocity, cosineTheta * config.velocityBias);
    }

    let positionDiff = sub(agent.position, other.position);
    const realDistance = mag(positionDiff) - (agent.radius + other.radius);

    if (useTiltPosition && mag(neighborVelocity) > 1e-8 && mag(agentVelocity) > 1e-8) {
      const cosineTheta = dot(normalize(neighborVelocity), normalize(agentVelocity));
      positionDiff = rotate(positionDiff, cosineTheta * config.positionBias);
    }

    const velocityDiff = sub(neighborVelocity, agentVelocity);
    const yij = sub(positionDiff, mul(velocityDiff, config.tau));
    const bijSquared = ((mag(positionDiff) + mag(yij)) ** 2 - mag(mul(velocityDiff, config.tau)) ** 2) / 4;
    const bij = Math.sqrt(Math.max(1e-8, bijSquared));
    const term1 = (mag(positionDiff) + mag(yij)) / (4 * bij);
    const term2 = add(normalize(positionDiff), normalize(yij));
    let interactionComponent = mul(term2, config.A * Math.exp(-bij / config.B) * term1);

    const toNeighbor = sub(other.position, agent.position);
    const cosine = mag(agentHeading) < 1e-8 || mag(toNeighbor) < 1e-8
      ? 1
      : dot(agentHeading, normalize(toNeighbor));
    const directionFactor = config.lambdaAlpha + (1 - config.lambdaAlpha) * (1 + cosine) / 2;
    interactionComponent = mul(interactionComponent, directionFactor);

    let physicalComponent = vec(0, 0);
    if (realDistance < 0 && mag(positionDiff) > 1e-8) {
      physicalComponent = mul(normalize(positionDiff), config.bodyCollisionForceWeight / agent.mass);
    }

    total = add(total, add(interactionComponent, physicalComponent));
  }

  return total;
}

export function stepSFMNES(agent, others, _dt, ui) {
  const goalForce = computeGoalForce(agent, ui);
  const pedestrianForce = computeTiltedInteractionForce(agent, others, sfmnesConfig, {
    tiltPosition: ui.tiltPosition.checked,
    tiltVelocity: ui.tiltVelocity.checked
  });
  const wallForce = mul(computeWallForce(agent, sfmConfig), agent.wallForceWeight);
  const totalForce = add(add(goalForce, pedestrianForce), wallForce);

  return {
    totalForce,
    appliedForce: {
      goal: goalForce,
      pedestrian: pedestrianForce,
      wall: wallForce,
      noise: vec(0, 0),
      total: totalForce
    },
    utility: null,
    prediction: null,
    speedCap: sfmnesConfig.speedCap
  };
}
