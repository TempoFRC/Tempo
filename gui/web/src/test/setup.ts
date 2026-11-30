import "@testing-library/jest-dom/vitest";
import { readFileSync } from "node:fs";
import { join } from "node:path";
import { initSync } from "@pkg/wasm.js";
import { wasmPackageDir } from "./paths";
import { useSettingsStore } from "../features/settings/settingsStore";
import { ownFileDestinations } from "./destinations";

initSync({ module: readFileSync(join(wasmPackageDir, "wasm_bg.wasm")) });

// A new project gives no piece of generated code a file. Tests of generated
// and written files need files to write, so every test starts with each
// piece in a whole file of its own; the store's initial state carries them
// too, since many tests reset the store to it.
useSettingsStore.getInitialState().robotCode = ownFileDestinations();
useSettingsStore.getInitialState().codebaseFile = "frc/robot/TempoPaths.java";
useSettingsStore.setState({ robotCode: ownFileDestinations(), codebaseFile: "frc/robot/TempoPaths.java" });

// Source editors measure caret and wrapped-line geometry through DOM ranges.
Range.prototype.getClientRects = () => [] as unknown as DOMRectList;
Range.prototype.getBoundingClientRect = () => new DOMRect();

// jsdom stubs for Canvas + ResizeObserver (not implemented in jsdom)
;(globalThis as typeof globalThis & { ResizeObserver: unknown }).ResizeObserver =
  class ResizeObserver {
    observe() {}
    unobserve() {}
    disconnect() {}
  };

Object.defineProperty(HTMLCanvasElement.prototype, "getContext", {
  value: () => ({
    setTransform: () => {},
    clearRect: () => {},
    fillRect: () => {},
    strokeRect: () => {},
    rect: () => {},
    beginPath: () => {},
    closePath: () => {},
    moveTo: () => {},
    lineTo: () => {},
    stroke: () => {},
    fill: () => {},
    arc: () => {},
    save: () => {},
    restore: () => {},
    translate: () => {},
    rotate: () => {},
    // jsdom's canvas 2D context lacks several path/text methods; stub them so
    // real draw code (fieldRender, robotArt) runs without throwing in tests.
    arcTo: () => {},
    quadraticCurveTo: () => {},
    bezierCurveTo: () => {},
    ellipse: () => {},
    roundRect: () => {},
    clip: () => {},
    setLineDash: () => {},
    getLineDash: () => [],
    drawImage: () => {},
    fillText: () => {},
    measureText: () => ({ width: 0 }),
    textAlign: "",
    textBaseline: "",
    font: "",
    globalAlpha: 1,
    strokeStyle: "",
    fillStyle: "",
    lineWidth: 1,
    lineCap: "",
  }),
  writable: true,
});
