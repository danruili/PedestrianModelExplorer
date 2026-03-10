import { corridor } from "./config.js";
import { sfmConfig } from "./models/sfm.js";
import { add, clampMagnitude, mag, mul, rand, sub, vec } from "./math.js";
import { getModelStep } from "./models.js";

export function createSimulation(ui) {
  let agents = [];
  let selectedAgentId = null;
  let paused = false;
  let simTime = 0;
  let nextAgentId = 1;

  function isSpawnClear(position, radius, existingAgents) {
    for (const other of existingAgents) {
      const minDistance = radius + other.radius + 0.08;
      if (mag(sub(position, other.position)) < minDistance) {
        return false;
      }
    }
    return true;
  }

  function createAgent(side, existingAgents = []) {
    const radius = rand(0.24, 0.34);
    const desiredSpeed = Number(ui.desiredSpeed.value) + rand(-0.18, 0.18);
    const yMin = side === "right" ? corridor.worldHeight * 0.12 : corridor.worldHeight * 0.48;
    const yMax = side === "right" ? corridor.worldHeight * 0.52 : corridor.worldHeight * 0.88;

    let position = vec(
      rand(radius + 0.8, corridor.worldWidth - radius - 0.8),
      rand(Math.max(corridor.wallInset + radius, yMin), Math.min(corridor.worldHeight - corridor.wallInset - radius, yMax))
    );

    for (let attempt = 0; attempt < 60; attempt += 1) {
      const candidate = vec(
        rand(radius + 0.8, corridor.worldWidth - radius - 0.8),
        rand(Math.max(corridor.wallInset + radius, yMin), Math.min(corridor.worldHeight - corridor.wallInset - radius, yMax))
      );
      if (isSpawnClear(candidate, radius, existingAgents)) {
        position = candidate;
        break;
      }
    }

    return {
      id: nextAgentId++,
      side,
      radius,
      mass: 80,
      desiredSpeed,
      position,
      velocity: vec(side === "right" ? desiredSpeed * 0.4 : -desiredSpeed * 0.4, rand(-0.04, 0.04)),
      destination: side === "right" ? vec(corridor.worldWidth + 4, position.y) : vec(-4, position.y),
      wallForceWeight: Math.random(),
      noiseForce: vec(0, 0),
      nextNoiseAt: rand(0, sfmConfig.noiseRefreshInterval),
      trail: [],
      lastForces: null,
      lastUtility: null,
      lastPrediction: null
    };
  }

  function updateAgentTargets(agent) {
    if (agent.side === "right" && agent.position.x > corridor.worldWidth + 1.5) {
      agent.position.x = -1.5;
      agent.position.y = rand(1.5, corridor.worldHeight - 1.5);
      agent.destination = vec(corridor.worldWidth + 4, agent.position.y);
      agent.trail = [];
      agent.lastUtility = null;
      agent.lastPrediction = null;
    } else if (agent.side === "left" && agent.position.x < -1.5) {
      agent.position.x = corridor.worldWidth + 1.5;
      agent.position.y = rand(1.5, corridor.worldHeight - 1.5);
      agent.destination = vec(-4, agent.position.y);
      agent.trail = [];
      agent.lastUtility = null;
      agent.lastPrediction = null;
    }
  }

  function reset() {
    agents = [];
    nextAgentId = 1;
    simTime = 0;
    const countPerSide = Number(ui.population.value);
    for (let i = 0; i < countPerSide; i += 1) {
      agents.push(createAgent("right", agents));
      agents.push(createAgent("left", agents));
    }
    selectedAgentId = agents[0]?.id ?? null;
  }

  function step(dt) {
    const nextStates = [];
    for (const agent of agents) {
      const modelStep = getModelStep(agent, agents, dt, ui);
      const proposedVelocity = add(agent.velocity, mul(modelStep.totalForce, dt));
      const clampedVelocity = clampMagnitude(proposedVelocity, modelStep.speedCap);
      const effectiveForce = mul(sub(clampedVelocity, agent.velocity), 1 / dt);
      nextStates.push({
        id: agent.id,
        position: add(agent.position, mul(add(agent.velocity, mul(effectiveForce, dt)), dt)),
        velocity: add(agent.velocity, mul(effectiveForce, dt)),
        forces: modelStep.appliedForce,
        utility: modelStep.utility,
        prediction: modelStep.prediction
      });
    }

    for (const next of nextStates) {
      const agent = agents.find((item) => item.id === next.id);
      if (!agent) continue;
      agent.position = next.position;
      agent.velocity = next.velocity;
      agent.position.y = Math.max(corridor.wallInset + agent.radius, Math.min(corridor.worldHeight - corridor.wallInset - agent.radius, agent.position.y));
      agent.lastForces = next.forces;
      agent.lastUtility = next.utility;
      agent.lastPrediction = next.prediction;
      updateAgentTargets(agent);
      if (ui.showTrails.checked) {
        agent.trail.push({ ...agent.position });
        if (agent.trail.length > 140) agent.trail.shift();
      } else {
        agent.trail = [];
      }
    }

    simTime += dt;
  }

  function updateDesiredSpeeds() {
    const targetSpeed = Number(ui.desiredSpeed.value);
    for (const agent of agents) {
      agent.desiredSpeed = targetSpeed + rand(-0.18, 0.18);
    }
  }

  return {
    getAgents: () => agents,
    getAgentCount: () => agents.length,
    getSelectedAgent: () => agents.find((agent) => agent.id === selectedAgentId) ?? null,
    getSelectedAgentId: () => selectedAgentId,
    getSimTime: () => simTime,
    isPaused: () => paused,
    reset,
    setPaused: (value) => { paused = value; },
    setSelectedAgentId: (id) => { selectedAgentId = id; },
    step,
    togglePaused: () => {
      paused = !paused;
      return paused;
    },
    updateDesiredSpeeds
  };
}
