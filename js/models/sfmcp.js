import { add, computeGoalForce, corridor, mul, vec } from "./shared.js";
import { angleBetween, dot, mag, normalize, sub } from "../math.js";

export const sfmcpConfig = {
  maxCollisionTime: 2.2,
  agentForceWeight: 2.4,
  agentForceDiscount: 0.8,
  asymmetryFactor: 0.3,
  bodyCollisionForceWeight: 5000,
  wallForceWeight: 2.2,
  wallForceDiscount: 0.8,
  speedCap: 2.4
};

export const sfmcpInfo = {
  title: "SFMCP",
  summary: "Collision-prediction SFM estimates the earliest future encounter, evaluates forces at that prediction horizon, and biases motion away from anticipated conflicts.",
  papers: [
    {
      citation: "Zanlungo, Ikeda and Kanda (2011), Social force model with explicit collision prediction",
      doi: "10.1209/0295-5075/93/68005"
    },
    {
      citation: "Zanlungo, Ikeda and Kanda (2012), A Microscopic Social Norm Model to Obtain Realistic Macroscopic Velocity and Density Pedestrian Distributions",
      doi: "10.1371/journal.pone.0050720",
      note: "The reference code cites this for the social-norm extension around tilt-based variants."
    }
  ],
  formula: String.raw`\[
      \mathbf f_{ij}^{\mathrm{cp}} \propto \frac{\lVert \mathbf v_i \rVert}{t_c}\exp\!\left(-\frac{d_{ij}-2r}{B_{\mathrm{cp}}}\right)\mathbf n_{ij}^{\mathrm{future}}
    \]
    \[
      \mathbf f_{iW}^{\mathrm{cp}} \propto \frac{\lVert \mathbf v_i \rVert}{t_W}\exp\!\left(\frac{r-d_{iW}}{B_W}\right)\mathbf n_{iW}
    \]`,
  notes: "Dashed guides are prediction geometry. Green links the future self/neighbor positions used in the pedestrian term; cyan shows the future wall encounter."
};

function computeSFMCPAgentForce(agent, others, config) {
  const agentVelocity = agent.velocity;
  let minClosestTime = Infinity;

  for (const other of others) {
    if (other.id === agent.id) continue;
    const positionDiff = sub(other.position, agent.position);
    const velocityDiff = sub(agentVelocity, other.velocity);
    if (mag(velocityDiff) < 1e-8) continue;
    if (angleBetween(positionDiff, velocityDiff) < Math.PI / 4) {
      const closestTime = (dot(positionDiff, normalize(velocityDiff)) - agent.radius * 2) / mag(velocityDiff);
      if (closestTime < minClosestTime) minClosestTime = closestTime;
    }
  }

  let total = vec(0, 0);
  let highlightedNeighbor = null;
  if (Number.isFinite(minClosestTime)) {
    minClosestTime = Math.max(1 / 60, Math.min(config.maxCollisionTime, minClosestTime));
    for (const other of others) {
      if (other.id === agent.id) continue;
      const positionDiff = sub(other.position, agent.position);
      const velocityDiff = sub(other.velocity, agentVelocity);
      const expectedPositionDiff = add(positionDiff, mul(velocityDiff, minClosestTime));
      if (mag(expectedPositionDiff) < 1e-8) continue;
      let component = mul(
        normalize(mul(expectedPositionDiff, -1)),
        config.agentForceWeight * (mag(agentVelocity) / minClosestTime) *
          Math.exp(-(mag(positionDiff) - agent.radius * 2) / config.agentForceDiscount)
      );
      const directionFactor = config.asymmetryFactor +
        (1 - config.asymmetryFactor) * (1 + dot(normalize(agentVelocity), normalize(positionDiff))) / 2;
      component = mul(component, directionFactor);
      total = add(total, component);
      if (!highlightedNeighbor || mag(expectedPositionDiff) < highlightedNeighbor.distance) {
        highlightedNeighbor = {
          id: other.id,
          futureOffset: expectedPositionDiff,
          distance: mag(expectedPositionDiff),
          futureSelf: add(agent.position, mul(agentVelocity, minClosestTime)),
          futureOther: add(other.position, mul(other.velocity, minClosestTime))
        };
      }
    }
  }

  for (const other of others) {
    if (other.id === agent.id) continue;
    const diff = sub(agent.position, other.position);
    const distance = mag(diff);
    const overlap = agent.radius + other.radius - distance;
    if (overlap > 0 && distance > 1e-8) {
      total = add(total, mul(normalize(diff), config.bodyCollisionForceWeight / agent.mass));
    }
  }

  return {
    force: total,
    minClosestTime: Number.isFinite(minClosestTime) ? minClosestTime : null,
    highlightedNeighbor
  };
}

function computeSFMCPWallForce(agent, config) {
  const walls = [
    { distance: agent.position.y - corridor.wallInset, normal: vec(0, 1), point: vec(agent.position.x, corridor.wallInset) },
    { distance: corridor.worldHeight - corridor.wallInset - agent.position.y, normal: vec(0, -1), point: vec(agent.position.x, corridor.worldHeight - corridor.wallInset) }
  ];
  let total = vec(0, 0);
  let minClosestTime = Infinity;
  let bestWall = null;

  for (const wall of walls) {
    const overlap = agent.radius - wall.distance;
    if (overlap > 0) {
      total = add(total, mul(wall.normal, config.bodyCollisionForceWeight / agent.mass));
    }
    const approach = -dot(agent.velocity, wall.normal);
    if (approach > 1e-8) {
      const closestTime = Math.max(0, (wall.distance - agent.radius) / approach);
      if (closestTime < minClosestTime) {
        minClosestTime = closestTime;
        bestWall = wall;
      }
    }
  }

  if (bestWall && Number.isFinite(minClosestTime)) {
    minClosestTime = Math.max(1 / 60, Math.min(config.maxCollisionTime, minClosestTime));
    const overlap = agent.radius - bestWall.distance;
    total = add(
      total,
      mul(bestWall.normal, config.wallForceWeight * (mag(agent.velocity) / minClosestTime) * Math.exp(overlap / config.wallForceDiscount))
    );
  } else {
    minClosestTime = null;
  }

  return { force: total, minClosestTime, bestWall };
}

export function stepSFMCP(agent, others, _dt, ui) {
  const goalForce = computeGoalForce(agent, ui);
  const pedestrian = computeSFMCPAgentForce(agent, others, sfmcpConfig);
  const wall = computeSFMCPWallForce(agent, sfmcpConfig);
  const totalForce = add(add(goalForce, pedestrian.force), wall.force);

  return {
    totalForce,
    appliedForce: {
      goal: goalForce,
      pedestrian: pedestrian.force,
      wall: wall.force,
      noise: vec(0, 0),
      total: totalForce
    },
    utility: null,
    prediction: {
      agentTime: pedestrian.minClosestTime,
      wallTime: wall.minClosestTime,
      highlightedNeighbor: pedestrian.highlightedNeighbor,
      bestWall: wall.bestWall
    },
    speedCap: sfmcpConfig.speedCap
  };
}
