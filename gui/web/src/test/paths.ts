import { dirname, resolve } from "node:path";
import { fileURLToPath } from "node:url";

const editorRoot = resolve(dirname(fileURLToPath(import.meta.url)), "../../..");

// library fixtures may come from another checkout; generated WASM belongs to this editor.
export const repoRoot = process.env.TEMPO_CORE ?? resolve(editorRoot, "..");
export const wasmPackageDir = resolve(editorRoot, "wasm/web");
export const bundledFieldPath = resolve(editorRoot, "../assets/fields/rebuilt-2026.toml");
export const bundledFieldImagePath = resolve(editorRoot, "web/public/fields/field-2026.png");
