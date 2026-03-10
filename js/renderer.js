import { corridor, palette } from "./config.js";
import { add, mag, mul, sub, vec } from "./math.js";
import { moussaidConfig } from "./models/moussaid.js";

export function createRenderer({ canvas, ctx, simulation, ui }) {
  function worldToScreen(p) {
    const pad = 38;
    const scaleX = (canvas.width - pad * 2) / corridor.worldWidth;
    const scaleY = (canvas.height - pad * 2) / corridor.worldHeight;
    const scale = Math.min(scaleX, scaleY);
    const offsetX = (canvas.width - corridor.worldWidth * scale) / 2;
    const offsetY = (canvas.height - corridor.worldHeight * scale) / 2;
    return { x: offsetX + p.x * scale, y: offsetY + p.y * scale, scale };
  }

  function screenToWorld(x, y) {
    const pad = 38;
    const scaleX = (canvas.width - pad * 2) / corridor.worldWidth;
    const scaleY = (canvas.height - pad * 2) / corridor.worldHeight;
    const scale = Math.min(scaleX, scaleY);
    const offsetX = (canvas.width - corridor.worldWidth * scale) / 2;
    const offsetY = (canvas.height - corridor.worldHeight * scale) / 2;
    return { x: (x - offsetX) / scale, y: (y - offsetY) / scale };
  }

  function utilityColor(t) {
    const clamped = Math.max(0, Math.min(1, t));
    const hue = 28 + (190 - 28) * clamped;
    const lightness = 72 - 24 * clamped;
    return `hsla(${hue}, 82%, ${lightness}%, 0.42)`;
  }

  function drawArrow(from, vector, color, width = 2, scale = Number(ui.forceScale.value)) {
    const toWorld = add(from, mul(vector, scale));
    const start = worldToScreen(from);
    const end = worldToScreen(toWorld);
    const angle = Math.atan2(end.y - start.y, end.x - start.x);
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = width;
    ctx.beginPath();
    ctx.moveTo(start.x, start.y);
    ctx.lineTo(end.x, end.y);
    ctx.stroke();
    const head = 10;
    ctx.beginPath();
    ctx.moveTo(end.x, end.y);
    ctx.lineTo(end.x - head * Math.cos(angle - Math.PI / 6), end.y - head * Math.sin(angle - Math.PI / 6));
    ctx.lineTo(end.x - head * Math.cos(angle + Math.PI / 6), end.y - head * Math.sin(angle + Math.PI / 6));
    ctx.closePath();
    ctx.fill();
  }

  function drawCorridor() {
    ctx.clearRect(0, 0, canvas.width, canvas.height);
    const topLeft = worldToScreen(vec(0, corridor.wallInset));
    const bottomRight = worldToScreen(vec(corridor.worldWidth, corridor.worldHeight - corridor.wallInset));
    const height = bottomRight.y - topLeft.y;
    ctx.fillStyle = "rgba(255, 253, 247, 0.82)";
    ctx.fillRect(topLeft.x, topLeft.y, bottomRight.x - topLeft.x, height);
    ctx.fillStyle = "rgba(28, 43, 51, 0.1)";
    ctx.fillRect(topLeft.x, topLeft.y - 18, bottomRight.x - topLeft.x, 18);
    ctx.fillRect(topLeft.x, bottomRight.y, bottomRight.x - topLeft.x, 18);
    ctx.strokeStyle = "rgba(27, 36, 41, 0.12)";
    ctx.setLineDash([12, 14]);
    ctx.beginPath();
    ctx.moveTo(topLeft.x, (topLeft.y + bottomRight.y) / 2);
    ctx.lineTo(bottomRight.x, (topLeft.y + bottomRight.y) / 2);
    ctx.stroke();
    ctx.setLineDash([]);
  }

  function drawUtilityField() {
    if (ui.model.value !== "moussaid" || !ui.showUtilityField.checked) return;
    const selected = simulation.getSelectedAgent();
    if (!selected?.lastUtility?.scan?.length) return;
    const { scan, bestIndex } = selected.lastUtility;
    if (!Number.isInteger(bestIndex) || !scan[bestIndex]) return;
    const minUtility = Math.min(...scan.map((sample) => sample.utility));
    const maxUtility = Math.max(...scan.map((sample) => sample.utility));
    const origin = worldToScreen(selected.position);
    for (let i = 1; i < scan.length; i += 1) {
      const a = scan[i - 1];
      const b = scan[i];
      const utilityMid = (a.utility + b.utility) / 2;
      const normalized = (utilityMid - minUtility) / Math.max(1e-6, maxUtility - minUtility);
      const outerA = worldToScreen(add(selected.position, mul(a.dir, a.distance)));
      const outerB = worldToScreen(add(selected.position, mul(b.dir, b.distance)));
      ctx.beginPath();
      ctx.moveTo(origin.x, origin.y);
      ctx.lineTo(outerA.x, outerA.y);
      ctx.lineTo(outerB.x, outerB.y);
      ctx.closePath();
      ctx.fillStyle = utilityColor(1 - normalized);
      ctx.fill();
    }
    const best = scan[bestIndex];
    if (best) drawArrow(selected.position, mul(best.dir, best.distance / moussaidConfig.tau), "rgba(14, 107, 92, 0.95)", 3, 0.45);
  }

  function drawSFMCPPrediction() {
    if (ui.model.value !== "sfmcp") return;
    const selected = simulation.getSelectedAgent();
    const prediction = selected?.lastPrediction;
    if (!selected || !prediction) return;

    if (prediction.highlightedNeighbor) {
      const futureSelf = worldToScreen(prediction.highlightedNeighbor.futureSelf);
      const futureOther = worldToScreen(prediction.highlightedNeighbor.futureOther);
      ctx.strokeStyle = "rgba(14, 107, 92, 0.75)";
      ctx.setLineDash([6, 6]);
      ctx.beginPath();
      ctx.moveTo(futureSelf.x, futureSelf.y);
      ctx.lineTo(futureOther.x, futureOther.y);
      ctx.stroke();
      ctx.setLineDash([]);

      ctx.fillStyle = "rgba(14, 107, 92, 0.9)";
      ctx.beginPath();
      ctx.arc(futureSelf.x, futureSelf.y, 5, 0, Math.PI * 2);
      ctx.fill();
      ctx.beginPath();
      ctx.arc(futureOther.x, futureOther.y, 5, 0, Math.PI * 2);
      ctx.fill();
    }

    if (prediction.bestWall && prediction.wallTime !== null) {
      const futureSelfOnWallHorizon = add(selected.position, mul(selected.velocity, prediction.wallTime));
      const wallPoint = worldToScreen(prediction.bestWall.point);
      const futureSelf = worldToScreen(futureSelfOnWallHorizon);
      ctx.strokeStyle = "rgba(0, 166, 166, 0.8)";
      ctx.setLineDash([4, 8]);
      ctx.beginPath();
      ctx.moveTo(futureSelf.x, futureSelf.y);
      ctx.lineTo(wallPoint.x, wallPoint.y);
      ctx.stroke();
      ctx.setLineDash([]);
    }
  }

  function drawAgents() {
    for (const agent of simulation.getAgents()) {
      if (agent.trail.length > 1) {
        ctx.strokeStyle = `${agent.side === "right" ? palette.right : palette.left}33`;
        ctx.lineWidth = 2;
        ctx.beginPath();
        agent.trail.forEach((point, index) => {
          const p = worldToScreen(point);
          if (index === 0) ctx.moveTo(p.x, p.y);
          else ctx.lineTo(p.x, p.y);
        });
        ctx.stroke();
      }
    }

    for (const agent of simulation.getAgents()) {
      const p = worldToScreen(agent.position);
      const radiusPx = agent.radius * p.scale;
      const isSelected = agent.id === simulation.getSelectedAgentId();
      ctx.beginPath();
      ctx.fillStyle = agent.side === "right" ? palette.right : palette.left;
      ctx.arc(p.x, p.y, radiusPx, 0, Math.PI * 2);
      ctx.fill();
      ctx.beginPath();
      ctx.fillStyle = "rgba(255,255,255,0.9)";
      ctx.arc(p.x + radiusPx * 0.2, p.y - radiusPx * 0.2, radiusPx * 0.28, 0, Math.PI * 2);
      ctx.fill();
      ctx.lineWidth = isSelected ? 3 : 1;
      ctx.strokeStyle = isSelected ? "#111111" : "rgba(17,17,17,0.2)";
      ctx.stroke();
      if (ui.showAllVectors.checked && agent.lastForces) {
        drawArrow(agent.position, agent.lastForces.total, "rgba(19, 21, 21, 0.35)", 1.2, Number(ui.forceScale.value) * 0.5);
      }
    }
  }

  function drawSelectedForces() {
    const selected = simulation.getSelectedAgent();
    if (!selected || !selected.lastForces) return;
    drawArrow(selected.position, selected.lastForces.goal, palette.goal, 3);
    if (ui.model.value === "sfmaniso" && selected.lastForces.pedestrianBase) {
      drawArrow(selected.position, selected.lastForces.pedestrianBase, "rgba(42, 125, 225, 0.35)", 2);
    }
    drawArrow(selected.position, selected.lastForces.pedestrian, palette.agent, 3);
    drawArrow(selected.position, selected.lastForces.wall, palette.wall, 3);
    if ((ui.model.value === "sfm" || ui.model.value === "sfmaniso" || ui.model.value === "sfmes") && ui.showNoise.checked) {
      drawArrow(selected.position, selected.lastForces.noise, palette.noise, 3);
    }
    drawArrow(selected.position, selected.lastForces.total, palette.total, 4);

    const lines = [
      `Agent #${selected.id} (${selected.side === "right" ? "left-to-right" : "right-to-left"})`,
      `model ${ui.model.value}`,
      `speed ${mag(selected.velocity).toFixed(2)} m/s`,
      `goal ${mag(selected.lastForces.goal).toFixed(2)} m/s^2`,
      `ped ${mag(selected.lastForces.pedestrian).toFixed(2)} m/s^2`,
      `wall ${mag(selected.lastForces.wall).toFixed(2)} m/s^2`,
      `noise ${mag(selected.lastForces.noise).toFixed(2)} m/s^2`,
      `total ${mag(selected.lastForces.total).toFixed(2)} m/s^2`
    ];
    const bestUtilitySample = selected.lastUtility?.scan?.[selected.lastUtility?.bestIndex];
    if (ui.model.value === "moussaid" && bestUtilitySample) {
      lines.push(`best utility ${bestUtilitySample.utility.toFixed(2)}`);
    }
    if (ui.model.value === "sfmcp") {
      const agentTime = selected.lastPrediction?.agentTime;
      const wallTime = selected.lastPrediction?.wallTime;
      lines.push(`ped horizon ${agentTime == null ? "none" : `${agentTime.toFixed(2)} s`}`);
      lines.push(`wall horizon ${wallTime == null ? "none" : `${wallTime.toFixed(2)} s`}`);
    }

    ctx.fillStyle = "#1a1a17";
    ctx.font = "14px Georgia";
    const columnGap = 212;
    lines.forEach((line, index) => {
      const column = index % 4;
      const row = Math.floor(index / 4);
      ctx.fillText(line, 40 + column * columnGap, 48 + row * 20);
    });
  }

  function render() {
    drawCorridor();
    drawUtilityField();
    drawSFMCPPrediction();
    drawAgents();
    drawSelectedForces();
  }

  function pickAgentAtCanvasPoint(x, y) {
    const world = screenToWorld(x, y);
    let best = null;
    let bestDistance = Infinity;
    for (const agent of simulation.getAgents()) {
      const distance = mag(sub(agent.position, world));
      if (distance < agent.radius * 1.6 && distance < bestDistance) {
        best = agent;
        bestDistance = distance;
      }
    }
    return best;
  }

  return {
    pickAgentAtCanvasPoint,
    render
  };
}
