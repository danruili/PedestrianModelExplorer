import { moussaidInfo, stepMoussaid } from "./models/moussaid.js";
import { stepSfm, sfmInfo } from "./models/sfm.js";
import { stepSFMAniso, sfmanisoInfo } from "./models/sfmaniso.js";
import { stepSFMCP, sfmcpInfo } from "./models/sfmcp.js";
import { stepSFMES, sfmesInfo } from "./models/sfmes.js";
import { stepSFMNES, sfmnesInfo } from "./models/sfmnes.js";

const modelSteps = {
  sfm: stepSfm,
  sfmaniso: stepSFMAniso,
  sfmes: stepSFMES,
  sfmnes: stepSFMNES,
  moussaid: stepMoussaid,
  sfmcp: stepSFMCP
};

export const modelInfo = {
  sfm: sfmInfo,
  sfmaniso: sfmanisoInfo,
  sfmes: sfmesInfo,
  sfmnes: sfmnesInfo,
  moussaid: moussaidInfo,
  sfmcp: sfmcpInfo
};

export function getModelStep(agent, others, dt, ui) {
  const step = modelSteps[ui.model.value] ?? modelSteps.sfm;
  return step(agent, others, dt, ui);
}
