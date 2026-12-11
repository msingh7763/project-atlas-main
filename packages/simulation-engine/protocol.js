/**
 * Language-Agnostic Tool RPC Dispatcher for PROJECT ATLAS.
 *
 * Pure ES module (no Node/DOM imports) mapping JSON tool calls
 * `{ tool: string, args?: any[] }` onto `createRobotTools(engine)`.
 */

export const ALLOWED_TOOLS = Object.freeze([
  'getRobotSpec',
  'getRobotState',
  'getJointPositions',
  'getEndEffectorPose',
  'scanEnvironment',
  'getObjectPose',
  'computeFK',
  'solveIK',
  'createTopDownPose',
  'checkCollision',
  'moveJoints',
  'moveToPose',
  'closeGripper',
  'openGripper',
  'inspectGripper',
  'resetSimulation',
  'getMissionStatus',
  'getExecutionLogs',
  'runScenario',
  'setPlannedPath',
]);

const ALLOWED_SET = new Set(ALLOWED_TOOLS);

/**
 * Dispatch a single JSON-serializable tool invocation against `tools`.
 *
 * @param {ReturnType<import('../robot-tools/index.js').createRobotTools>} tools
 * @param {{ tool: string, args?: any[] }} request
 */
export function dispatchToolCall(tools, request) {
  if (!request || typeof request.tool !== 'string') {
    return { ok: false, code: 'INVALID_REQUEST', message: 'Request must include a string "tool" field.' };
  }
  const { tool } = request;
  if (!ALLOWED_SET.has(tool) || typeof tools[tool] !== 'function') {
    return {
      ok: false,
      code: 'UNKNOWN_TOOL',
      message: `Tool "${tool}" is not a valid low-level ATLAS tool. Allowed: ${ALLOWED_TOOLS.join(', ')}`,
    };
  }
  const args = Array.isArray(request.args) ? request.args : request.args !== undefined ? [request.args] : [];
  try {
    return tools[tool](...args);
  } catch (err) {
    return {
      ok: false,
      code: 'TOOL_EXECUTION_ERROR',
      message: err?.message || String(err),
    };
  }
}
