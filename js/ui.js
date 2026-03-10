import { modelInfo } from "./models.js";

export function updateModelInfo(ui) {
  const info = modelInfo[ui.model.value];
  if (!info) return;
  ui.modelTitle.textContent = info.title;
  ui.modelSummary.textContent = info.summary;
  ui.modelFormula.innerHTML = info.formula;
  ui.modelNotes.textContent = info.notes;
  const papers = Array.isArray(info.papers) ? info.papers : [];
  ui.modelReferences.innerHTML = papers.length
    ? papers.map((paper) => {
      const parts = [paper.citation];
      if (paper.doi) parts.push(`DOI: ${paper.doi}`);
      if (paper.note) parts.push(paper.note);
      return `<p>${parts.join("<br>")}</p>`;
    }).join("")
    : "<p>No paper reference listed for this model.</p>";
  if (window.MathJax?.typesetPromise) {
    window.MathJax.typesetPromise([ui.modelFormula]).catch(() => {});
  }
}

export function syncUiReadout(ui, simulation) {
  ui.populationValue.textContent = ui.population.value;
  ui.desiredSpeedValue.textContent = `${Number(ui.desiredSpeed.value).toFixed(2)} m/s`;
  ui.relaxationValue.textContent = `${Number(ui.relaxation.value).toFixed(2)} s`;
  ui.forceScaleValue.textContent = `${ui.forceScale.value}x`;
  ui.agentCount.textContent = String(simulation.getAgentCount());
  const selected = simulation.getSelectedAgent();
  ui.selectedAgent.textContent = selected ? `#${selected.id}` : "None";
  ui.simTime.textContent = `${simulation.getSimTime().toFixed(1)} s`;
}
