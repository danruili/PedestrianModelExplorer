import { canvas, ctx, ui } from "./dom.js";
import { createRenderer } from "./renderer.js";
import { createSimulation } from "./simulation.js";
import { syncUiReadout, updateModelInfo } from "./ui.js";

export function startApp() {
  const simulation = createSimulation(ui);
  const renderer = createRenderer({ canvas, ctx, simulation, ui });

  let lastFrame = performance.now();

  function resetAndRender() {
    simulation.reset();
    syncUiReadout(ui, simulation);
    renderer.render();
  }

  function handleCanvasClick(event) {
    try {
      const rect = canvas.getBoundingClientRect();
      const x = ((event.clientX - rect.left) / rect.width) * canvas.width;
      const y = ((event.clientY - rect.top) / rect.height) * canvas.height;
      const selected = renderer.pickAgentAtCanvasPoint(x, y);
      if (selected) {
        simulation.setSelectedAgentId(selected.id);
        syncUiReadout(ui, simulation);
      }
    } catch (error) {
      console.error("Pedestrian Model Explorer click error", error);
    }
  }

  function setActiveTab(tabName) {
    const showControls = tabName === "controls";
    ui.controlsTab.classList.toggle("is-active", showControls);
    ui.explanationTab.classList.toggle("is-active", !showControls);
    ui.controlsTab.setAttribute("aria-selected", String(showControls));
    ui.explanationTab.setAttribute("aria-selected", String(!showControls));
    ui.controlsTab.setAttribute("tabindex", showControls ? "0" : "-1");
    ui.explanationTab.setAttribute("tabindex", showControls ? "-1" : "0");
    ui.controlsPanel.classList.toggle("is-active", showControls);
    ui.controlsPanel.classList.toggle("is-hidden", !showControls);
    ui.controlsPanel.hidden = !showControls;
    ui.controlsPanel.setAttribute("aria-hidden", String(!showControls));
    ui.explanationPanel.classList.toggle("is-active", !showControls);
    ui.explanationPanel.classList.toggle("is-hidden", showControls);
    ui.explanationPanel.hidden = showControls;
    ui.explanationPanel.setAttribute("aria-hidden", String(showControls));
  }

  function syncModelSpecificControls() {
    const supportsTilt = ui.model.value === "sfmes" || ui.model.value === "sfmnes";
    ui.tiltPositionControl.classList.toggle("is-hidden", !supportsTilt);
    ui.tiltVelocityControl.classList.toggle("is-hidden", !supportsTilt);
    ui.tiltPosition.disabled = !supportsTilt;
    ui.tiltVelocity.disabled = !supportsTilt;
  }

  function tick(now) {
    const dt = Math.min((now - lastFrame) / 1000, 0.033);
    lastFrame = now;
    try {
      if (!simulation.isPaused()) {
        simulation.step(dt);
        syncUiReadout(ui, simulation);
      }
      renderer.render();
    } catch (error) {
      console.error("Pedestrian Model Explorer render error", error);
    }
    requestAnimationFrame(tick);
  }

  ui.population.addEventListener("input", () => syncUiReadout(ui, simulation));
  ui.model.addEventListener("change", () => {
    ui.showUtilityField.checked = ui.model.value === "moussaid";
    syncModelSpecificControls();
    updateModelInfo(ui);
    resetAndRender();
  });
  ui.desiredSpeed.addEventListener("input", () => {
    simulation.updateDesiredSpeeds();
    syncUiReadout(ui, simulation);
  });
  ui.relaxation.addEventListener("input", () => syncUiReadout(ui, simulation));
  ui.forceScale.addEventListener("input", () => syncUiReadout(ui, simulation));
  ui.showUtilityField.addEventListener("change", () => renderer.render());
  ui.tiltPosition.addEventListener("change", resetAndRender);
  ui.tiltVelocity.addEventListener("change", resetAndRender);
  ui.controlsTab.addEventListener("click", () => setActiveTab("controls"));
  ui.explanationTab.addEventListener("click", () => setActiveTab("explanation"));
  ui.pauseButton.addEventListener("click", () => {
    const paused = simulation.togglePaused();
    ui.pauseButton.textContent = paused ? "Resume" : "Pause";
  });
  ui.resetButton.addEventListener("click", resetAndRender);
  ui.population.addEventListener("change", resetAndRender);
  canvas.addEventListener("click", handleCanvasClick);

  syncModelSpecificControls();
  updateModelInfo(ui);
  setActiveTab("controls");
  resetAndRender();
  requestAnimationFrame((now) => {
    lastFrame = now;
    tick(now);
  });
}
