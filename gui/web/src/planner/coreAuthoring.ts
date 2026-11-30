import { authoring_query } from "@pkg/wasm.js";

/** The main-thread wasm instance is initialized before stores and derived route views load. */
export function coreAuthoring<T>(request: unknown): T {
  return JSON.parse(authoring_query(JSON.stringify(request))) as T;
}
