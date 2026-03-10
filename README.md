# Pedestrian Model Explorer

Pedestrian Model Explorer is a browser-based educational demo for comparing several social-force and velocity-selection crowd models in a steady two-way corridor scenario.

The app is implemented as a static HTML/CSS/JavaScript project. It renders a cyclic bi-directional corridor on a canvas, lets you switch between models in real time, and exposes model-specific visualizations such as force vectors and the Moussaid utility field.

## Included Models

- `SFM`: baseline Helbing-style social force model
- `SFM-AN`: anisotropic social force variant
- `SFM-ES`: elliptical specification variant
- `SFMNES`: non-elliptical / tilted interaction variant
- `Moussaid`: heading scan and velocity-selection model
- `SFMCP`: collision-prediction-based social force variant

Reference C# implementations used for comparison are kept in [`reference/`](./reference).

## Project Structure

```text
.
|- index.html          # main UI shell
|- styles.css          # layout and visual styling
|- app.js              # application entrypoint
|- js/
|  |- bootstrap.js     # app wiring and event listeners
|  |- simulation.js    # agent lifecycle and stepping loop
|  |- renderer.js      # canvas rendering and overlays
|  |- models/          # model-specific dynamics
|  |- ui.js            # model explanation panel + readouts
|  `- ...
`- reference/          # reference C# model implementations
```

## Running Locally

Because the app uses ES modules, serve the directory over a local HTTP server instead of opening `index.html` directly from the filesystem.

### Option 1: VS Code Live Server

Open the folder in VS Code and run `Open with Live Server` on [`index.html`](./index.html).

### Option 2: Python

```bash
python -m http.server 8000
```

Then open `http://localhost:8000`.

### Option 3: Node

```bash
npx serve .
```

## Using the Simulator

1. Choose a model from the `Model` dropdown.
2. Adjust `Population per side`, `Desired speed`, `Relaxation time`, and `Force scale`.
3. Toggle overlays such as trails, force vectors, SFM noise, or the Moussaid utility field.
4. Click a pedestrian in the canvas to inspect model-specific overlays for that agent.
5. Use `Pause` and `Reset` to control the run.

The corridor is cyclic: pedestrians leaving one end are reinserted on the opposite side to maintain continuous counterflow.

## Notes

- Math rendering in the explanation panel is provided by MathJax via CDN.
- The simulator is client-side only and does not require a build step.
- If you add new models, update both `js/models.js` and the UI explanation metadata in the corresponding model module.
