// a 2D context for every canvas that records what each one shows: each
// stroke, fill, text and copied canvas with the style it was painted in,
// since the canvas was last cleared from its corner. Two runs that end
// showing the same picture record the same lists, canvas on the page by
// canvas on the page in the order they first asked for a context, with what
// an offscreen canvas copied onto one shows written out in its place.
import { vi } from "vitest";

export interface CanvasRecording {
  /** what each canvas on the page shows: its paint since its last clear, offscreen canvases copied onto it written out. */
  picture(): string[][];
  /** forget every canvas, for a second run in the same test. */
  reset(): void;
}

export function recordCanvases(): CanvasRecording {
  let logs: string[][] = [];
  let canvases: HTMLCanvasElement[] = [];
  let ids = new WeakMap<HTMLCanvasElement, number>();
  let contexts = new WeakMap<HTMLCanvasElement, CanvasRenderingContext2D>();

  const contextFor = (canvas: HTMLCanvasElement): CanvasRenderingContext2D => {
    const known = contexts.get(canvas);
    if (known) return known;
    const id = logs.length;
    ids.set(canvas, id);
    canvases.push(canvas);
    logs.push([]);
    const log = (entry: string) => logs[id].push(entry);
    const state: Record<string, unknown> = {
      canvas, fillStyle: "#000000", strokeStyle: "#000000", globalAlpha: 1, lineWidth: 1, font: "", textAlign: "start",
      textBaseline: "alphabetic", lineCap: "butt", lineJoin: "miter", globalCompositeOperation: "source-over",
    };
    const paint = () => `${String(state.globalAlpha)} ${String(state.globalCompositeOperation)}`;
    const saved: Record<string, unknown>[] = [];
    const methods: Record<string, (...args: never[]) => unknown> = {
      save: () => { saved.push({ ...state }); },
      restore: () => { const last = saved.pop(); if (last) Object.assign(state, last); },
      clearRect: (x: number, y: number) => { if (x === 0 && y === 0) logs[id] = []; },
      stroke: () => log(`stroke ${String(state.strokeStyle)} ${String(state.lineWidth)} ${paint()}`),
      strokeRect: () => log(`strokeRect ${String(state.strokeStyle)} ${paint()}`),
      fill: () => log(`fill ${String(state.fillStyle)} ${paint()}`),
      fillRect: () => log(`fillRect ${String(state.fillStyle)} ${paint()}`),
      fillText: (text: string) => log(`text ${text} ${String(state.fillStyle)} ${paint()}`),
      drawImage: (source: unknown) => log(source instanceof HTMLCanvasElement && ids.has(source)
        ? `image ${paint()} #${ids.get(source)}` : `image picture ${paint()}`),
      measureText: (text: string) => ({ width: String(text).length * 6 }),
      getLineDash: () => [],
      createLinearGradient: () => ({ addColorStop: () => {} }),
      createRadialGradient: () => ({ addColorStop: () => {} }),
    };
    const context = new Proxy(state, {
      get: (target, key) => typeof key !== "string" ? undefined : key in target ? target[key] : methods[key] ?? (() => {}),
      set: (target, key, value) => { target[key as string] = value; return true; },
    }) as unknown as CanvasRenderingContext2D;
    contexts.set(canvas, context);
    return context;
  };

  vi.spyOn(HTMLCanvasElement.prototype, "getContext").mockImplementation(function (this: HTMLCanvasElement) {
    return contextFor(this);
  } as unknown as HTMLCanvasElement["getContext"]);

  /** canvas `id`'s paint, each copied canvas's own paint written out under the copy. */
  const shows = (id: number): string[] => logs[id].flatMap((entry) => {
    const copied = /^image (.*) #(\d+)$/.exec(entry);
    return copied ? shows(Number(copied[2])).map((inner) => `${copied[1]} > ${inner}`) : [entry];
  });
  return {
    picture: () => canvases.flatMap((canvas, id) => canvas.isConnected ? [shows(id)] : []),
    reset: () => { logs = []; canvases = []; ids = new WeakMap(); contexts = new WeakMap(); },
  };
}
