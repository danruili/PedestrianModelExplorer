import {
  add,
  corridor,
  mul,
  vec
} from "./shared.js";
import { dot, mag, normalize, rotate, sub } from "../math.js";

export const moussaidConfig = {
  angularResolution: 50,
  visionPhi: 75 * (Math.PI / 180),
  visionRange: 10,
  tau: 0.5,
  K: 5000,
  speedCap: 2.4
};

export const moussaidInfo = {
  title: "Moussaid",
  summary: "Velocity is chosen by scanning many candidate headings, estimating the first collision distance along each ray, and minimizing a utility.",
  papers: [
    {
      citation: "Moussaid, Helbing and Theraulaz (2011), How simple rules determine pedestrian behavior and crowd disasters",
      doi: "10.1073/pnas.1016507108"
    }
  ],
  formula: String.raw`\[
      U(\alpha)=d_{\max}^2+f(\alpha)^2-2d_{\max}f(\alpha)\cos(\alpha_0-\alpha)
    \]
    \[
      \mathbf f_i^{\mathrm{vel}}=\frac{\mathbf v_i^{\mathrm{desired}}-\mathbf v_i}{\tau}
    \]`,
  notes: "The colored fan is the utility field for the selected pedestrian. The green direction marker shows the best scanned heading."
};

function raySegmentIntersection(origin, dir, a, b) {
  const segment = sub(b, a);
  const cross = dir.x * segment.y - dir.y * segment.x;
  if (Math.abs(cross) < 1e-8) return null;
  const ao = sub(a, origin);
  const t = (ao.x * segment.y - ao.y * segment.x) / cross;
  const u = (ao.x * dir.y - ao.y * dir.x) / cross;
  return t >= 0 && u >= 0 && u <= 1 ? t : null;
}

function rayCircleIntersection(origin, dir, center, radius) {
  const oc = sub(origin, center);
  const b = 2 * dot(dir, oc);
  const c = dot(oc, oc) - radius * radius;
  const discriminant = b * b - 4 * c;
  if (discriminant < 0) return null;
  const root = Math.sqrt(discriminant);
  const t1 = (-b - root) / 2;
  const t2 = (-b + root) / 2;
  if (t1 >= 0) return t1;
  if (t2 >= 0) return t2;
  return null;
}

function computeMoussaidVelocity(agent, others, config) {
  const agentToGoal = sub(agent.destination, agent.position);
  let heading = normalize(agent.velocity);
  if (mag(heading) < 1e-6) heading = normalize(agentToGoal);
  if (mag(heading) < 1e-6) heading = vec(agent.side === "right" ? 1 : -1, 0);

  const startAngle = -config.visionPhi;
  const stepAngle = (config.visionPhi * 2) / config.angularResolution;
  const scan = [];
  let minUtility = Infinity;
  let best = null;
  let bestIndex = 0;

  for (let i = 0; i < config.angularResolution; i += 1) {
    const angle = startAngle + stepAngle * i;
    const dir = normalize(rotate(heading, angle));
    let distanceToCollision = config.visionRange;
    const wallHits = [
      raySegmentIntersection(agent.position, dir, vec(0, corridor.wallInset + agent.radius), vec(corridor.worldWidth, corridor.wallInset + agent.radius)),
      raySegmentIntersection(agent.position, dir, vec(0, corridor.worldHeight - corridor.wallInset - agent.radius), vec(corridor.worldWidth, corridor.worldHeight - corridor.wallInset - agent.radius))
    ];
    for (const hit of wallHits) {
      if (hit !== null) distanceToCollision = Math.min(distanceToCollision, hit);
    }
    for (const other of others) {
      if (other.id === agent.id) continue;
      const hit = rayCircleIntersection(agent.position, dir, other.position, agent.radius + other.radius);
      if (hit !== null) distanceToCollision = Math.min(distanceToCollision, Math.max(0, hit - agent.radius));
    }
    distanceToCollision = Math.max(0, Math.min(config.visionRange, distanceToCollision));
    const goalDir = normalize(agentToGoal);
    const cosine = Math.max(-1, Math.min(1, dot(dir, goalDir)));
    const angularDiff = Math.acos(cosine);
    const utility = config.visionRange ** 2 + distanceToCollision ** 2
      - 2 * config.visionRange * distanceToCollision * Math.cos(angularDiff);
    const sample = { dir, distance: distanceToCollision, utility };
    scan.push(sample);
    if (utility < minUtility) {
      minUtility = utility;
      best = sample;
      bestIndex = i;
    }
  }

  const expectedSpeed = Math.min(best.distance / config.tau, agent.desiredSpeed);
  const expectedVelocity = mul(best.dir, expectedSpeed);
  return {
    force: mul(sub(expectedVelocity, agent.velocity), 1 / config.tau),
    scan,
    bestIndex,
    expectedVelocity
  };
}

function computeMoussaidAgentCollision(agent, others, config) {
  let total = vec(0, 0);
  for (const other of others) {
    if (other.id === agent.id) continue;
    const diff = sub(agent.position, other.position);
    const distance = mag(diff);
    const overlap = agent.radius + other.radius - distance;
    if (overlap > 0 && distance > 1e-6) {
      total = add(total, mul(normalize(diff), config.K / agent.mass));
    }
  }
  return total;
}

function computeMoussaidWallCollision(agent, config) {
  let total = vec(0, 0);
  const bottomOverlap = agent.radius - (agent.position.y - corridor.wallInset);
  const topOverlap = agent.radius - (corridor.worldHeight - corridor.wallInset - agent.position.y);
  if (bottomOverlap > 0) total = add(total, mul(vec(0, 1), config.K / agent.mass));
  if (topOverlap > 0) total = add(total, mul(vec(0, -1), config.K / agent.mass));
  return total;
}

export function stepMoussaid(agent, others) {
  const velocity = computeMoussaidVelocity(agent, others, moussaidConfig);
  const pedestrian = computeMoussaidAgentCollision(agent, others, moussaidConfig);
  const wall = computeMoussaidWallCollision(agent, moussaidConfig);
  const totalForce = add(add(velocity.force, pedestrian), wall);

  return {
    totalForce,
    appliedForce: {
      goal: velocity.force,
      pedestrian,
      wall,
      noise: vec(0, 0),
      total: totalForce
    },
    utility: velocity,
    prediction: null,
    speedCap: moussaidConfig.speedCap
  };
}
