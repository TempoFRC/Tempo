import type { PackResult } from "./types";

/**
 * normalize the JSON string emitted by `parse_pack` into a typed `PackResult`.
 *
 * pure, with no DOM or Worker globals, so `plannerWorker.ts` and plain Node
 * tests can both import it without bundler configuration. The `fieldCenter`
 * field `parse_pack` may emit is not read here.
 */
export function normalizePack(jsonStr: string): PackResult {
  const pk = JSON.parse(jsonStr);
  return {
    length: pk.length,
    width: pk.width,
    shapes: pk.shapes ?? [],
  };
}
