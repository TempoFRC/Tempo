import assert from "node:assert/strict";
import { mkdir, writeFile } from "node:fs/promises";
import { chromium } from "playwright-core";
import { fileURLToPath } from "node:url";

const baseline = process.env.TEMPO_FLASH_BASELINE === "1";
const output = process.env.TEMPO_FLASH_OUTPUT ?? fileURLToPath(new URL("../test-results/flash-timing/", import.meta.url));
await mkdir(output, { recursive: true });
const browser = await chromium.launch({ executablePath: process.env.TEMPO_CHROMIUM_EXECUTABLE ?? "/usr/bin/chromium", args: ["--no-sandbox"] });
const errors = [], results = [];
async function createContext() {
  const context = await browser.newContext({ viewport: { width: 1280, height: 900 } });
  // Probes record actual draw arguments and Canvas2D fills.
  await context.route(/\/src\/canvas\/(CanvasStage\.tsx|AutoCanvas\.tsx|robot\/robotArt\.ts)(\?|$)/, async route => {
    const response = await route.fetch();
    let body = await response.text();
    if (!baseline) body = body.replace("framePlayer.sample(", "window.__sampleCalls++;\nframePlayer.sample(");
    body = body.replace("const [cpx, cpy] = t.fieldToPx(cur.x, cur.y);", "$&\nwindow.__drawSample = { time: st.cursorT, pose: {...cur} };");
    body = body.replace("const [rpx, rpy] = t.fieldToPx(pose.x, pose.y);", "$&\nwindow.__drawSample = { time: cursorS, pose: {...pose} };");
    body = body.replace("export function draw(ctx, cx, cy, s, headingRad, R, opts = {}) {", "$&\nif (opts.commandFlash) window.__frames.push({ ...window.__drawSample, flash: {...opts.commandFlash}, pixel: [cx, cy], scale: s, canvas: ctx.canvas.dataset.testid, element: ctx.canvas });");
    body = body.replace(/(ctx.fillStyle = opts.commandFlash.color;\s*ctx.fill\(\);)/, "$1\nwindow.__frames.at(-1).painted = true; window.__frames.at(-1).rgba = Array.from(ctx.getImageData(Math.round(cx), Math.round(cy), 1, 1).data);");
    await route.fulfill({ response, body });
  });
  await context.addInitScript(() => {
    performance.setResourceTimingBufferSize(10000);
    window.moduleAt = path => import(performance.getEntriesByType("resource").findLast(entry => new URL(entry.name).pathname === path)?.name ?? path);
    window.__frames = []; window.__sampleCalls = 0;
    const raf = window.requestAnimationFrame.bind(window), cancel = window.cancelAnimationFrame.bind(window);
    const pending = new Map();
    let next = 10000000;
    window.__manual = false;
    window.requestAnimationFrame = callback => {
      if (!window.__manual) return raf(callback);
      pending.set(++next, callback); return next;
    };
    window.cancelAnimationFrame = id => { pending.delete(id); cancel(id); };
    window.__collect = view => {
      const state = window.stores[view === "path" ? "pathStore" : "autoStore"].getState();
      return window.__frames.splice(0).map(({ element, ...sample }) => ({ ...sample,
        visible: element.isConnected && element.getBoundingClientRect().width > 0 && getComputedStyle(element).visibility !== "hidden",
        cursorAfterFrame: view === "path" ? state.cursorT : state.cursorS }));
    };
    window.__tick = async time => {
      const callbacks = [...pending.values()]; pending.clear();
      callbacks.forEach(callback => callback(time));
      await new Promise(resolve => raf(() => raf(resolve)));
    };
  });
  return context;
}

async function setup(host, scenario) {
  const { view, shape, practice } = scenario;
  let page = host;
  await host.goto(`${process.env.TEMPO_EDITOR_URL ?? "http://127.0.0.1:1440/"}${practice ? `?lesson=${view === "auto" ? "autos" : "first-motion"}` : ""}`);
  if (practice) {
    const iframe = await host.locator('iframe[title="Tempo practice lessons"]').elementHandle();
    page = await iframe.contentFrame();
    await page.locator(".tutorial-coach").waitFor();
  } else {
    await page.getByTestId("app-root").waitFor({ state: "attached" });
    await page.evaluate(async () => (await window.moduleAt("/src/app/router.ts")).navigate({ view: "home" }));
    await page.getByTestId("home-screen").waitFor();
  }
  await page.evaluate(async ({ view, shape, phase = "at" }) => {
    const { useProjectStore: projects } = await window.moduleAt("/src/workspace/projectStore.ts");
    const { useBindingsStore: bindings } = await window.moduleAt("/src/features/bindings/bindingsStore.ts");
    const { usePackStore: packs } = await window.moduleAt("/src/features/packs/packStore.ts");
    const { useEditorStore: pathStore } = await window.moduleAt("/src/features/paths/pathEditorStore.ts");
    const { useAutoEditorStore: autoStore } = await window.moduleAt("/src/features/autos/autoEditorStore.ts");
    const { navigate } = await window.moduleAt("/src/app/router.ts");
    const { useRobotStore } = await window.moduleAt("/src/features/robot/robotStore.ts");
    const { DRIVE_SETUP_EXAMPLES } = await window.moduleAt("/src/features/robot/driveSetup.ts");
    window.stores = { projects, bindings, packs, pathStore, autoStore };
    useRobotStore.setState({ config: { ...useRobotStore.getState().config, driveSetup: DRIVE_SETUP_EXAMPLES } });
    packs.setState({ activePackId: null });
    bindings.setState({ bindings: { version: 1, sensors: [], commands: [{ id: "collect", label: "Collect", name: "Collect", effect: { kind: "none" }, driveOwnership: "none",
      codeRefs: { java: "collect", python: "collect", cpp: "collect" } }] } });
    const path = projects.getState().newPath("Flash measurement");
    const end = shape === "straight" ? { x: 8, y: 2 } : { x: 8, y: 6 };
    const waypoints = [{ id: "a", x: 2, y: 2, heading: { fixedRad: 0 } },
      ...(shape === "connected" ? [{ id: "junction", x: 2, y: 4, heading: "hold", junction: { type: "wait", seconds: 0.5 } }] : []),
      { id: "b", ...end, heading: "hold", events: shape === "run" ? [] : [{ id: "hook", name: "Collect", phase, fraction: 0.5 }] }];
    projects.getState().updatePath(path.id, { waypoints });
    const drive = { kind: "composer", id: "drive", composerId: path.id, ...(shape === "run" ? { commands: [{ id: "run", phase: "at", commandId: "collect", leg: "b", at: { kind: "progress", fraction: 0.5 } }] } : {}) };
    let children = [{ kind: "wait", id: "wait", seconds: 0.5 }, drive];
    if (shape === "stationary" || shape === "instant") children = [...(shape === "stationary" ? [children[0]] : []),
      { kind: "command", id: "command", commandId: "collect", ...(shape === "stationary" ? { estDurationS: 1 } : {}) }];
    if (shape === "nested") {
      const nested = projects.getState().newAuto("Nested flash");
      projects.getState().updateAuto(nested.id, { root: { kind: "group", id: "inner", type: "sequence", children } });
      children = [{ kind: "wait", id: "outer-wait", seconds: 0.25 }, { kind: "setlist", id: "nested", setlistId: nested.id }];
    }
    if (["parallel", "race", "deadline"].includes(shape)) children = [{ kind: "group", id: "concurrent", type: shape,
      children: [{ kind: "wait", id: "stop", seconds: 2 }, { kind: "group", id: "route", type: "sequence", children }] }];
    const auto = projects.getState().newAuto("Flash auto");
    projects.getState().updateAuto(auto.id, { startPose: { x: 2, y: 2, headingRad: 0 }, root: { kind: "group", type: "sequence", id: "root", children } });
    window.example = { path: path.id, auto: auto.id };
    navigate({ view, id: window.example[view] });
  }, scenario);
  await page.getByTestId(view === "path" ? "field-canvas" : "auto-canvas").waitFor();
  await page.waitForTimeout(400);
  if (scenario.selected) {
    await page.evaluate(() => window.stores.autoStore.getState().startPathEditing("drive"));
    await page.getByTestId("auto-path-field").waitFor();
    await page.waitForTimeout(400);
  }
  const planned = await page.evaluate(async ({ view, shape, selected, duration: requestedDuration }) => {
    const { projects, pathStore, autoStore } = window.stores;
    const path = projects.getState().paths[window.example.path];
    const samples = shape === "straight" ? [0, 2, 2, 0, 0, 1, 3, 2, 0, 1, 4, 8, 2, 0, 0]
      : shape === "connected" ? [0, 2, 2, 0, 0, 1, 2, 4, 0, 0, 1.5, 2, 4, 0, 0, 2.5, 2, 6, 0, 1, 5.5, 8, 6, 0, 0]
      : [0, 2, 2, 0, 0, 1, 2, 6, 0, 1, 4, 8, 6, 0, 0];
    if (requestedDuration != null) {
      const factor = requestedDuration / samples.at(-5);
      for (let i = 0; i < samples.length; i += 5) samples[i] *= factor;
    }
    const connected = shape === "connected", duration = samples.at(-5);
    const plan = { samples: new Float64Array(samples), count: samples.length / 5, stride: 5, duration,
      waypointTimes: new Float64Array(connected ? [0, 1, duration] : [0, duration]),
      waypointDepartures: new Float64Array(connected ? [0, 1.5, duration] : [0, duration]) };
    if (view === "path" || selected) pathStore.getState().setPlan(plan);
    if (view === "auto") {
      autoStore.getState().setPlan(path.id, plan);
      if (connected) {
        const { connectorKey } = await window.moduleAt("/src/features/autos/connectors.ts");
        autoStore.getState().setConnections([{ nodeId: "drive", routeNodeId: "drive", composerId: path.id, toName: "Route", to: { xM: 2, yM: 2, headingRad: 0 },
          from: { xM: 1, yM: 2, headingRad: 0 }, fromName: "Start", distanceM: 1, headingRad: 0 }]);
        autoStore.getState().setPlan(connectorKey("drive"), { samples: new Float64Array([0, 1, 2, 0, 0, 0.75, 2, 2, 0, 0]), stride: 5, count: 2, duration: 0.75 });
      }
    }
    const { pathRouteEvents, runRouteEvents, routePoint } = await window.moduleAt("/src/canvas/path/routeEvents.ts");
    const { buildPathTimeline } = await window.moduleAt("/src/features/autos/playbackTimeline.ts");
    const timeline = view === "path" ? buildPathTimeline(plan, path.waypoints) : autoStore.getState().timeline;
    const indexList = connected ? [0, 1, 4] : [0, 2];
    const names = { command: id => id, terrainCenters: () => [] };
    const event = shape === "run" ? runRouteEvents(autoStore.getState().auto.root.children[1].commands, plan, indexList, () => 1, names, "", "drive")[0]
      : pathRouteEvents(path.waypoints, plan, indexList, [], connected ? [0, 0.5, 1] : [0, 1], names, "", () => "b").find(event => event.kind === "command");
    const index = event?.from ?? 0, lo = Math.floor(index), u = index - lo;
    const markerTime = samples[lo * 5] + u * ((samples[(lo + 1) * 5] ?? samples[lo * 5]) - samples[lo * 5]);
    window.__manual = true; window.__frames = [];
    const stationary = shape === "stationary" || shape === "instant";
    return { scheduled: timeline.commands[0]?.startS, marker: stationary ? { x: 2, y: 2 } : event ? routePoint(plan, index) : null,
      markerTime: stationary ? timeline.commands[0]?.startS : markerTime + (view === "auto" ? timeline.drives[0]?.startS ?? 0 : 0), total: timeline.totalS };
  }, scenario);
  return { page, planned };
}

const scenarios = [
  { view: "path", shape: "straight" }, { view: "path", shape: "curved" },
  { view: "auto", shape: "straight" }, { view: "auto", shape: "curved" }, { view: "auto", shape: "stationary" },
  ...["instant", "run", "connected", "nested", "parallel", "race", "deadline"].map(shape => ({ view: "auto", shape })),
  { view: "auto", shape: "curved", phase: "after" },
  ...["before", "during", "after"].map(phase => ({ view: "auto", shape: "curved", phase, selected: true })),
  { view: "path", shape: "curved", phase: "after", speed: 4, practice: true },
  ...[0.25, 0.5, 2, 4].flatMap(speed => ["path", "auto"].map(view => ({ view, shape: "curved", speed }))),
  ...["path", "auto"].map(view => ({ view, shape: "curved", practice: true })),
  { view: "auto", shape: "curved", phase: "after", selected: true, practice: true },
  ...[1, 1.013].map(duration => ({ view: "path", shape: "straight", duration, loops: 3 })),
  ...[30, 60, 144].flatMap(fps => [0.1, 1 / fps].map(duration => ({ view: "path", shape: "straight", duration, fps, speed: 4, loops: 8, ...(duration === 1 / fps ? { phase: "during" } : {}) }))),
];
try {
  for (const scenario of scenarios) {
    const { view, shape, speed = 1, phase = "at", practice = false, selected = false, fps = 60 } = scenario;
    const name = [view, shape, ...(phase === "at" ? [] : [phase]), ...(selected ? ["selected"] : []), ...(practice ? ["practice"] : []), ...(speed === 1 ? [] : [`${speed}x`]),
      ...(scenario.loops ? [`${scenario.duration}s-${fps}Hz-loop`] : [])].join("-");
    if (process.env.TEMPO_FLASH_CASE && !new RegExp(process.env.TEMPO_FLASH_CASE).test(name)) continue;
    const context = await createContext();
    const host = await context.newPage();
    host.on("pageerror", error => { errors.push(error.message); console.error(`${name}: ${error.message}`); });
    const { page, planned } = await setup(host, scenario).catch(async error => {
      console.error(`${name}: ${await host.locator("body").innerText()}`);
      throw error;
    });
    await page.waitForTimeout(60);
    const records = await page.evaluate(async view => {
      await window.__tick(10000); window.__frames = [];
      window.stores[view === "path" ? "pathStore" : "autoStore"].getState().setPlaying(true);
      await window.__tick(10000); return window.__collect(view);
    }, view);
    let first = records.find(sample => sample.visible && sample.flash.alpha > 0), frame = 0;
    for (frame = 1; !first && frame <= Math.ceil(planned.total * fps / speed) + 3; frame++) {
      const draw = await page.evaluate(async ({ time, view }) => { await window.__tick(time); return window.__collect(view); }, { time: 10000 + frame * 1000 / fps * speed, view });
      records.push(...draw); first = draw.find(sample => sample.visible && sample.flash.alpha > 0);
    }
    const reached = records.find(sample => sample.visible && sample.time >= planned.scheduled);
    const result = { name, planned, first: first ?? null, firstReachedTime: reached?.time ?? null,
      observedDraws: records.length, renderedFrames: records.filter(sample => sample.visible).length };
    results.push(result);
    await host.screenshot({ path: `${output}/${name}-${baseline ? "before" : "after"}.png` });
    if (!baseline) {
      assert(first?.painted, `${name}: flash not painted`);
      assert.equal(first, reached, `${name}: first lit and first reached frames differ`);
      if (!["stationary", "instant"].includes(shape)) assert(Math.abs(planned.scheduled - planned.markerTime) < 1e-8, `${name}: marker and trigger differ`);
      const origin = records.find(sample => sample.visible);
      for (const sample of records.filter(sample => sample.visible)) {
        assert(Math.abs(sample.time - sample.cursorAfterFrame) < 1e-10, `${name}: rendered frame trails the playback cursor`);
        assert(Math.abs((sample.pixel[0] - origin.pixel[0]) / sample.scale - (sample.pose.x - origin.pose.x)) < 1e-8, `${name}: drawn x differs from sampled pose`);
        assert(Math.abs((origin.pixel[1] - sample.pixel[1]) / sample.scale - (sample.pose.y - origin.pose.y)) < 1e-8, `${name}: drawn y differs from sampled pose`);
      }
      const control = await page.evaluate(async ({ view, scheduled, now }) => {
        const store = window.stores[view === "path" ? "pathStore" : "autoStore"];
        store.getState().setPlaying(false);
        await window.__tick(now); window.__frames = [];
        const cursor = view === "path" ? "cursorT" : "cursorS";
        const paused = store.getState()[cursor], samplesBefore = window.__sampleCalls;
        await window.__tick(now + 500);
        if (store.getState()[cursor] !== paused) throw new Error("Paused playback advanced");
        const pausedSamples = window.__sampleCalls - samplesBefore;
        const seek = view === "path" ? "setCursorT" : "setCursorS";
        store.getState()[seek](Math.max(0, scheduled - 0.01));
        await window.__tick(now + 1000);
        return { paused, pausedSamples, scrubbed: window.__collect(view).filter(sample => sample.visible).at(-1) };
      }, { view, scheduled: planned.scheduled, now: 10000 + (frame + 1) * 1000 / fps * speed });
      if (planned.scheduled > 0) assert.equal(control.scrubbed?.flash.alpha, 0, `${name}: backward scrub leaves a flash`);
      result.pausedTime = control.paused;
      result.pausedSamples = control.pausedSamples;
      if (control.paused < planned.total) assert.equal(control.pausedSamples, 0, `${name}: unchanged pause sampled a frame`);
      result.scrubbed = control.scrubbed;
      if (shape === "curved" && phase === "at" && !practice) {
        const now = 20000 + (frame + 1) * 1000 / fps * speed;
        await page.evaluate(async ({ view, total, now }) => {
          const store = window.stores[view === "path" ? "pathStore" : "autoStore"];
          const seek = view === "path" ? "setCursorT" : "setCursorS";
          store.getState()[seek](total);
          await window.__tick(now);
          if (view === "path") {
            store.getState().setPlaying(true);
            await window.__tick(now + 1);
          }
        }, { view, total: planned.total, now });
        if (view === "auto") await page.getByRole("button", { name: "Play auto", exact: true }).click();
        const replay = await page.evaluate(async ({ view, now }) => {
          window.__frames = [];
          await window.__tick(now + 2);
          return window.__collect(view);
        }, { view, now });
        let relit = replay.find(sample => sample.visible && sample.flash.alpha > 0);
        for (let step = 1; !relit && step <= Math.ceil(planned.total * fps / speed) + 3; step++) {
          const draw = await page.evaluate(async ({ view, time }) => {
            await window.__tick(time); return window.__collect(view);
          }, { view, time: now + 2 + step * 1000 / fps * speed });
          replay.push(...draw); relit = draw.find(sample => sample.visible && sample.flash.alpha > 0);
        }
        assert(relit?.painted, `${name}: loop or replay lost the flash`);
        assert.equal(relit, replay.find(sample => sample.visible && sample.time >= planned.scheduled), `${name}: loop or replay lit on a different frame`);
        result.restarted = relit;
      }
      if (shape === "curved" && phase === "at" && speed === 1) {
        result.seeks = [];
        for (const [i, kind] of ["End", "Home", "PageUp", "PageDown", "Shift+ArrowRight", "Shift+ArrowLeft", "forward", "backward", "scrub"].entries()) {
          const now = 40000 + i * 3000;
          await page.evaluate(async ({ view, before, now }) => {
            const store = window.stores[view === "path" ? "pathStore" : "autoStore"];
            const seek = view === "path" ? "setCursorT" : "setCursorS";
            store.getState().setPlaying(false); store.getState()[seek](before);
            await window.__tick(now);
            store.getState().setPlaying(true);
            await window.__tick(now + 1); window.__frames = [];
          }, { view, before: planned.scheduled - 0.1, now });
          if (kind === "forward" || kind === "backward") {
            await page.evaluate(({ view, destination }) => {
              const store = window.stores[view === "path" ? "pathStore" : "autoStore"];
              store.getState()[view === "path" ? "setCursorT" : "setCursorS"](destination);
            }, { view, destination: kind === "forward" ? planned.total - 0.1 : 0.1 });
          } else if (kind === "scrub") {
            const box = await page.getByTestId("playback-track").boundingBox();
            await host.mouse.move(box.x + 14, box.y + 4); await host.mouse.down();
            await host.mouse.move(box.x + box.width - 15, box.y + 4); await host.mouse.up();
          } else await page.getByRole("slider", { name: "playback position" }).press(kind);
          const sought = await page.evaluate(async ({ view, now }) => {
            await window.__tick(now + 18);
            const samples = window.__collect(view).filter(sample => sample.visible);
            const state = window.stores[view === "path" ? "pathStore" : "autoStore"].getState();
            return { time: view === "path" ? state.cursorT : state.cursorS, samples };
          }, { view, now });
          assert(sought.samples.every(sample => sample.flash.alpha === 0), `${name}: ${kind} replayed a skipped command`);
          result.seeks.push({ kind, time: sought.time, alpha: sought.samples.at(-1)?.flash.alpha ?? 0 });
        }
      }
    }
    if (scenario.loops) {
      const now = 80000;
      await page.evaluate(async now => {
        const store = window.stores.pathStore;
        store.getState().setPlaying(false); store.getState().setCursorT(0);
        await window.__tick(now);
        store.getState().setPlaying(true);
        await window.__tick(now); window.__frames = [];
      }, now);
      result.loopFrames = [];
      for (let index = 1; index <= Math.ceil(scenario.loops * planned.total * fps / speed); index++) {
        const samples = await page.evaluate(async time => {
          await window.__tick(time); return window.__collect("path").filter(sample => sample.visible);
        }, now + index * 1000 / fps * speed);
        const sample = samples.at(-1);
        const elapsed = index * speed / fps, cycles = elapsed / planned.total;
        const expected = Math.abs(cycles - Math.round(cycles)) < 1e-9 ? 0 : elapsed % planned.total;
        if (!baseline) {
          assert(sample && sample.time === sample.cursorAfterFrame, `${name}: loop pose trails the cursor`);
          assert(Math.abs(sample.time - expected) < 1e-9, `${name}: loop phase at frame ${index}: ${sample.time} != ${expected}`);
        }
        result.loopFrames.push({ frame: index, expected, time: sample?.time, pose: sample?.pose });
      }
      result.loopFrameRate = fps;
      await host.screenshot({ path: `${output}/${name}-${baseline ? "before" : "after"}.png` });
    }
    console.log(JSON.stringify(result));
    await context.close();
  }
  assert.deepEqual(errors, []);
} finally {
  await writeFile(`${output}/${baseline ? "before" : "after"}${process.env.TEMPO_FLASH_CASE ? "-subset" : ""}.json`, JSON.stringify(results, null, 2) + "\n");
  await browser.close();
}
