import type { PlannerService } from "./types";
import { WasmWorkerBackend } from "./WasmWorkerBackend";

/**
 * every platform runs the wasm worker backend, the Tauri webview included, so
 * desktop and browser plan through the same pipeline and carry the same
 * keyframe and velocity fields. The factory is injectable for tests.
 */
export async function createPlanner(makeBackend: () => PlannerService = () => new WasmWorkerBackend()): Promise<PlannerService> {
  const backend = makeBackend();
  await backend.init();
  return backend;
}
