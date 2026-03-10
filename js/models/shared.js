import { corridor } from "../config.js";
import {
  add,
  dot,
  gaussian,
  mag,
  mul,
  normalize,
  rotate,
  sub,
  tangent,
  vec
} from "../math.js";

export { corridor };

export function computeGoalForce(agent, ui) {
  const desiredDirection = normalize(sub(agent.destination, agent.position));
  const desiredVelocity = mul(desiredDirection, agent.desiredSpeed);
  return mul(sub(desiredVelocity, agent.velocity), 1 / Number(ui.relaxation.value));
}

export function computeAgentForce(agent, others, sfmConfig) {
  let total = vec(0, 0);
  for (const other of others) {
    if (other.id === agent.id) continue;
    const positionDiff = sub(other.position, agent.position);
    const distance = mag(positionDiff);
    if (distance > 3.2 || distance < 1e-6) continue;
    const dir = normalize(mul(positionDiff, -1));
    const overlap = agent.radius + other.radius - distance;
    let force = mul(dir, sfmConfig.A * Math.exp(overlap / sfmConfig.B));
    if (overlap > 0) {
      force = add(force, mul(dir, sfmConfig.K));
      const t = tangent(dir);
      const sliding = dot(sub(agent.velocity, other.velocity), t);
      force = add(force, mul(t, sfmConfig.KAPPA * overlap * sliding));
    }
    total = add(total, mul(force, 1 / agent.mass));
  }
  return total;
}

export function computeWallForce(agent, sfmConfig) {
  let total = vec(0, 0);
  const walls = [
    { distance: agent.position.y - corridor.wallInset, normal: vec(0, 1) },
    { distance: corridor.worldHeight - corridor.wallInset - agent.position.y, normal: vec(0, -1) }
  ];
  for (const wall of walls) {
    const overlap = agent.radius - wall.distance;
    let force = mul(wall.normal, sfmConfig.WALL_A * Math.exp(overlap / sfmConfig.WALL_B));
    if (overlap > 0) {
      force = add(force, mul(wall.normal, sfmConfig.WALL_K));
      const t = tangent(wall.normal);
      const sliding = dot(agent.velocity, t);
      force = add(force, mul(t, sfmConfig.WALL_KAPPA * overlap * sliding));
    }
    total = add(total, mul(force, 1 / agent.mass));
  }
  return total;
}

export function computeSFMESAgentForce(agent, others, config, options = {}) {
  const useTiltPosition = Boolean(options.tiltPosition);
  const useTiltVelocity = Boolean(options.tiltVelocity);
  let total = vec(0, 0);
  for (const other of others) {
    if (other.id === agent.id) continue;
    let neighborVelocity = other.velocity;
    if (useTiltVelocity && mag(agent.velocity) > 1e-8 && mag(neighborVelocity) > 1e-8) {
      const cosineTheta = dot(normalize(agent.velocity), normalize(neighborVelocity));
      neighborVelocity = rotate(neighborVelocity, cosineTheta * config.velocityBias);
    }

    let positionDiff = sub(agent.position, other.position);
    if (useTiltPosition && mag(neighborVelocity) > 1e-8 && mag(agent.velocity) > 1e-8) {
      const cosineTheta = dot(normalize(neighborVelocity), normalize(agent.velocity));
      positionDiff = rotate(positionDiff, cosineTheta * config.positionBias);
    }

    const realDistance = mag(positionDiff) - (agent.radius + other.radius);
    const yij = sub(positionDiff, mul(neighborVelocity, config.tau));
    const bijSquared = ((mag(positionDiff) + mag(yij)) ** 2 - mag(mul(neighborVelocity, config.tau)) ** 2) / 4;
    const bij = Math.sqrt(Math.max(1e-8, bijSquared));
    const term1 = (mag(positionDiff) + mag(yij)) / (4 * bij);
    const term2 = add(normalize(positionDiff), normalize(yij));
    let force = mul(term2, config.A * Math.exp(-bij / config.B) * term1);

    if (realDistance < 0 && mag(positionDiff) > 1e-8) {
      force = add(force, mul(normalize(positionDiff), config.bodyCollisionForceWeight / agent.mass));
    }
    total = add(total, force);
  }
  return total;
}

export function updateNoise(agent, dt, ui, noiseRefreshInterval) {
  if (!ui.showNoise.checked) {
    agent.noiseForce = vec(0, 0);
    return;
  }
  agent.nextNoiseAt -= dt;
  if (agent.nextNoiseAt <= 0) {
    agent.noiseForce = vec((gaussian() * 10) / agent.mass, (gaussian() * 10) / agent.mass);
    agent.nextNoiseAt = noiseRefreshInterval;
  }
}

export { add, mul, vec };
