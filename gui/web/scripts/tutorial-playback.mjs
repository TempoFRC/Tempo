import assert from "node:assert/strict";
import { mkdir, writeFile } from "node:fs/promises";
import { gzipSync } from "node:zlib";
import { chromium } from "playwright-core";
import { playbackTraceCosts } from "./tutorial-playback-trace.mjs";

const base = process.env.TEMPO_TUTORIAL_URL ?? "http://127.0.0.1:1439/";
const output = process.env.TEMPO_PLAYBACK_OUTPUT ?? "/tmp/tempo-tutorial-playback";
const label = process.env.TEMPO_PLAYBACK_LABEL ?? "after";
const repeats = Number(process.env.TEMPO_PLAYBACK_REPEATS ?? 3);
const cpuRate = Number(process.env.TEMPO_PLAYBACK_CPU_RATE ?? 1);
const auto = process.env.TEMPO_PLAYBACK_SCENARIO === "auto";
const browser = await chromium.launch({ executablePath: process.env.TEMPO_CHROMIUM_EXECUTABLE ?? "/usr/bin/chromium", args: ["--no-sandbox"] });
await mkdir(output, { recursive: true });
const results = [];
const errors = [];
try {
  const context = await browser.newContext({ viewport: { width: 1440, height: 1000 }, deviceScaleFactor: 1 });
  await context.addInitScript(() => {
    window.playbackProbe = { evaluations: 0, coachCommits: 0, messages: 0, targetReads: 0 };
    window.__REACT_DEVTOOLS_GLOBAL_HOOK__ = { supportsFiber: true, renderers: new Map(),
      inject(renderer) { this.renderers.set(1, renderer); return 1; }, onCommitFiberUnmount() {},
      onCommitFiberRoot(_id, root) {
        const visit = (fiber) => {
          if (fiber.type?.name === "Coach" && (fiber.flags & 1)) window.playbackProbe.coachCommits++;
          if (fiber.child) visit(fiber.child);
          if (fiber.sibling) visit(fiber.sibling);
        };
        visit(root.current);
      } };
    addEventListener("message", (event) => { if (event.data?.type?.startsWith("tempo-practice-")) window.playbackProbe.messages++; });
    const read = Element.prototype.getBoundingClientRect;
    Element.prototype.getBoundingClientRect = function () {
      if (this.hasAttribute("data-tutorial-target") || this.classList.contains("tutorial-coach")) window.playbackProbe.targetReads++;
      return read.call(this);
    };
  });
  const host = await context.newPage();
  host.on("pageerror", (error) => { errors.push(error.message); console.error(error.message); });
  await host.goto(base);
  await host.locator('[data-nav="learn"]').click();
  console.log("Practice host opened");
  const practice = await (await host.locator('iframe[title="Tempo practice lessons"]').elementHandle()).contentFrame();
  await practice.locator(".learn-lesson").first().waitFor();
  await practice.evaluate(async () => {
    const { TutorialRuntime } = await import("/src/tutorial/runtime.ts");
    const evaluate = TutorialRuntime.prototype.evaluate;
    TutorialRuntime.prototype.evaluate = function () { window.playbackProbe.evaluations++; return evaluate.call(this); };
  });
  await practice.locator(".learn-lesson").filter({ hasText: auto ? "Build an auto" : "First motion" }).click();
  await practice.locator(`[data-testid="card-tutorial-${auto ? "auto" : "route"}"] .project-card__open`).click();
  if (auto) await practice.locator('.tutorial-coach[data-step="select-practice-return"]').waitFor();
  else {
    await practice.locator('.tutorial-coach[data-step="play-route"]').waitFor();
    await practice.getByRole("button", { name: "Skip step", exact: true }).click();
    await practice.locator('.tutorial-coach[data-step="select-leg"]').waitFor();
  }
  console.log("Practice path opened");
  const workspace = await practice.evaluate(async () => (await import("/src/tutorial/practiceWorkspace.ts")).capturePractice());
  const normal = await context.newPage();
  normal.on("pageerror", (error) => errors.push(error.message));
  await normal.goto(base);
  await normal.locator('[data-nav="learn"]').waitFor();
  await normal.evaluate(async ({ bundle, activePackId, settings, auto }) => {
    const [projects, robot, packs, bindings, preferences, editor] = await Promise.all([
      import("/src/workspace/projectStore.ts"), import("/src/features/robot/robotStore.ts"),
      import("/src/features/packs/packStore.ts"), import("/src/features/bindings/bindingsStore.ts"),
      import("/src/features/settings/settingsStore.ts"), import("/src/features/paths/pathEditorStore.ts"),
    ]);
    robot.useRobotStore.setState({ config: bundle.robot });
    packs.usePackStore.setState({ packs: bundle.packs, activePackId });
    bindings.useBindingsStore.setState({ bindings: bundle.bindings });
    preferences.useSettingsStore.setState(settings);
    projects.useProjectStore.setState({ paths: bundle.paths, autos: bundle.autos });
    if (auto) {
      (await import("/src/features/autos/autoEditorStore.ts")).useAutoEditorStore.getState().loadAuto("tutorial-auto");
      editor.useEditorStore.getState().setScreen({ view: "auto", id: "tutorial-auto" });
    } else {
      editor.useEditorStore.getState().loadProject(bundle.paths["tutorial-route"]);
      editor.useEditorStore.getState().setScreen({ view: "path", id: "tutorial-route" });
    }
  }, { ...workspace, auto });
  for (const target of [practice, normal]) {
    await target.evaluate(async (auto) => {
      window.playbackAuto = auto;
      window.playbackStore = auto ? (await import("/src/features/autos/autoEditorStore.ts")).useAutoEditorStore
        : (await import("/src/features/paths/pathEditorStore.ts")).useEditorStore;
      window.playbackDuration = () => auto ? window.playbackStore.getState().timeline.totalS : window.playbackStore.getState().plan?.duration;
    }, auto);
    await target.waitForFunction(() => window.playbackDuration() > 0);
  }
  console.log("Both routed plans ready");
  const sessions = new Map();
  for (const page of [host, normal]) {
    const cdp = await context.newCDPSession(page);
    await cdp.send("Emulation.setCPUThrottlingRate", { rate: cpuRate });
    sessions.set(page, cdp);
  }
  const duration = await practice.evaluate(() => window.playbackDuration());
  assert.equal(await normal.evaluate(() => window.playbackDuration()), duration, "Both editors play the same routed trajectory");
  const sampleMs = Math.min(4000, duration * 800);
  for (let round = -1; round < repeats; round++) {
    for (const kind of round % 2 ? ["practice", "normal"] : ["normal", "practice"]) {
      const page = kind === "practice" ? host : normal;
      const target = kind === "practice" ? practice : normal;
      await page.bringToFront();
      console.log(`Sampling ${kind}, round ${round}`);
      await target.evaluate(() => window.playbackStore.setState({ [window.playbackAuto ? "cursorS" : "cursorT"]: 0, playing: true }));
      await page.waitForTimeout(300);
      const cdp = sessions.get(page);
      if (round === 0) {
        await cdp.send("Profiler.enable");
        await cdp.send("Profiler.start");
        await cdp.send("Tracing.start", { categories: "devtools.timeline,v8.execute,blink.user_timing,disabled-by-default-devtools.timeline", transferMode: "ReturnAsStream" });
      }
      const hostMessages = await page.evaluate(() => window.playbackProbe.messages);
      const sample = await target.evaluate((sampleMs) => new Promise((resolve, reject) => {
        const timeout = setTimeout(() => reject(new Error("Playback frame sampling timed out")), sampleMs + 5000);
        const start = performance.now(), frames = [];
        let previous;
        const before = { ...window.playbackProbe };
        const frame = (now) => {
          if (previous !== undefined) frames.push(now - previous);
          previous = now;
          if (now - start < sampleMs) requestAnimationFrame(frame);
          else { clearTimeout(timeout); resolve({ frames, counters: Object.fromEntries(Object.entries(window.playbackProbe).map(([key, value]) => [key, value - before[key]])),
            playing: window.playbackStore.getState().playing }); }
        };
        requestAnimationFrame(frame);
      }), sampleMs);
      if (kind === "practice") sample.counters.messages += await page.evaluate(() => window.playbackProbe.messages) - hostMessages;
      if (round === 0) {
        const { profile } = await cdp.send("Profiler.stop");
        const complete = new Promise((resolve) => cdp.once("Tracing.tracingComplete", resolve));
        await cdp.send("Tracing.end");
        const { stream } = await complete;
        let data = "";
        for (;;) { const part = await cdp.send("IO.read", { handle: stream }); data += part.data; if (part.eof) break; }
        await cdp.send("IO.close", { handle: stream });
        const trace = JSON.parse(data);
        if (trace.metadata) delete trace.metadata.command_line;
        await writeFile(`${output}/${label}-${kind}-trace.json.gz`, gzipSync(JSON.stringify(trace)));
        sample.traceCosts = playbackTraceCosts(trace, kind === "practice");
        const nodes = new Map(profile.nodes.map((node) => [node.id, node.callFrame]));
        const costs = new Map();
        profile.samples.forEach((id, i) => {
          const frame = nodes.get(id);
          const key = `${frame.functionName || "(anonymous)"} ${frame.url?.replace(base, "").split("?")[0]}:${frame.lineNumber + 1}`;
          costs.set(key, (costs.get(key) ?? 0) + profile.timeDeltas[i] / 1000);
        });
        sample.topCpuMs = [...costs].filter(([name]) => !name.startsWith("(idle)")).sort((a, b) => b[1] - a[1]).slice(0, 20);
        await writeFile(`${output}/${label}-${kind}.cpuprofile.gz`, gzipSync(JSON.stringify(profile)));
      }
      await target.evaluate(() => window.playbackStore.setState({ playing: false, [window.playbackAuto ? "cursorS" : "cursorT"]: 0 }));
      if (round >= 0) {
        const { frames, ...observed } = sample;
        frames.sort((a, b) => a - b);
        const percentile = (p) => frames[Math.floor((frames.length - 1) * p)];
        const result = { kind, round, ...observed, frames: frames.length, meanMs: frames.reduce((a, b) => a + b, 0) / frames.length,
          p50Ms: percentile(0.5), p95Ms: percentile(0.95), p99Ms: percentile(0.99), maxMs: frames.at(-1),
          over25Ms: frames.filter((ms) => ms > 25).length };
        results.push(result);
        console.log(JSON.stringify({ ...result, topCpuMs: undefined, traceCosts: undefined }));
        assert.ok(sample.playing, "The sampled interval contains continuous playback");
      }
    }
  }
  const median = (values) => values.sort((a, b) => a - b)[Math.floor(values.length / 2)];
  const summary = Object.fromEntries(["normal", "practice"].map((kind) => [kind, Object.fromEntries(["meanMs", "p50Ms", "p95Ms", "p99Ms"].map((key) => [key, median(results.filter((r) => r.kind === kind).map((r) => r[key]))]))]));
  await writeFile(`${output}/${label}.json`, `${JSON.stringify({ browser: browser.version(), mode: "vite development", scenario: auto ? "auto" : "path", cpuRate, duration, sampleMs, results, summary, errors }, null, 2)}\n`);
  assert.deepEqual(errors, []);
  if (process.env.TEMPO_PLAYBACK_CHECK === "1") {
    assert.ok(summary.practice.p95Ms <= summary.normal.p95Ms + 2, "Lesson p95 frame time is within 2 ms of the normal editor");
    assert.ok(summary.practice.meanMs <= summary.normal.meanMs * 1.05, "Lesson mean frame time is within 5% of the normal editor");
    assert.ok(results.filter((r) => r.kind === "practice").every((r) => r.counters.evaluations <= 4 && r.counters.coachCommits <= 4
      && r.counters.targetReads <= 4 && r.counters.messages === 0), "Tutorial work is bounded during playback");
  }
  console.log(JSON.stringify(summary));
} finally { await browser.close(); }
