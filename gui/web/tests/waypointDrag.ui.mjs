// a waypoint dragged at a 1 kHz pointer rate, in a browser against a running
// editor (TEMPO_EDITOR_URL), Chromium by default or WebKit with
// TEMPO_EDITOR_BROWSER=webkit. WebKit delivers pointer moves at the device
// rate rather than once a frame; the moves here are dispatched in the page at
// 1 kHz so both engines see that rate. The path's plan lands again and again
// while the waypoint moves, no move aborts a running preview, the plan for
// where it was let go lands, and nothing logs an error.
import assert from 'node:assert/strict';
import { chromium, webkit } from 'playwright-core';

const engine = process.env.TEMPO_EDITOR_BROWSER === 'webkit' ? webkit : chromium;
const browser = await engine.launch({
  ...(engine === chromium && process.env.TEMPO_EDITOR_CHROMIUM_PATH ? { executablePath: process.env.TEMPO_EDITOR_CHROMIUM_PATH } : {}),
  headless: true,
});
const context = await browser.newContext({ viewport: { width: 1440, height: 900 } });
// records the requests the page sends its planner worker
await context.addInitScript(() => {
  window.__plannerOps = [];
  const post = Worker.prototype.postMessage;
  Worker.prototype.postMessage = function (message, ...rest) { window.__plannerOps.push(message?.op); return post.call(this, message, ...rest); };
});
const page = await context.newPage();
const errors = [];
page.on('pageerror', (error) => errors.push(error.message));
page.on('console', (message) => { if (message.type() === 'error') errors.push(message.text()); });
const sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));
const planCurrent = async () => {
  const { useEditorStore, currentEditorPlanStamp } = await window.__mod('/src/features/paths/pathEditorStore.ts');
  const s = useEditorStore.getState();
  return s.plan != null && s.planStamp === currentEditorPlanStamp();
};

try {
  await page.goto(process.env.TEMPO_EDITOR_URL ?? 'http://127.0.0.1:1432');
  await page.waitForFunction(() => window.__tempoEditor?.homeReady === true, null, { timeout: 60000 });
  // the app's own module instances, which a hot update renames with a query
  await page.evaluate(() => {
    window.__mod = (path) => {
      const url = performance.getEntriesByType('resource').map((entry) => entry.name).find((name) => new URL(name).pathname === path);
      return import(url ?? path);
    };
  });
  // a path routed around both hubs, with waypoint b in the middle of the field
  await page.evaluate(async () => {
    const { useProjectStore } = await window.__mod('/src/workspace/projectStore.ts');
    useProjectStore.setState((s) => ({ paths: { ...s.paths, 'waypoint-drag': { id: 'waypoint-drag', name: 'Waypoint drag', createdAt: 0, updatedAt: 0,
      fieldLen: 16.541, fieldWid: 8.0693, maxV: 4, maxA: 3, maxC: 8,
      waypoints: [{ id: 'a', x: 2.5, y: 4, heading: { fixedRad: 0 } }, { id: 'b', x: 7.5, y: 4, heading: { fixedRad: 1.5 } },
        { id: 'c', x: 14, y: 4.1, heading: 'any' }] } } }));
    window.__tempoEditor.openPath('waypoint-drag');
  });
  const canvas = page.getByTestId('field-canvas');
  await canvas.waitFor();
  await page.waitForFunction(planCurrent, null, { timeout: 30000, polling: 100 });

  // field meters <-> client pixels, from the coordinate readout at two points of the canvas
  const box = await canvas.boundingBox();
  const fieldAt = async (x, y) => {
    await page.keyboard.down('Control');
    await page.mouse.move(x, y);
    await sleep(150);
    const text = await page.evaluate(() => [...document.querySelectorAll('output, div, span')].map((e) => e.textContent?.trim() ?? '')
      .find((t) => /^X: -?[\d.]+ m\s+Y: -?[\d.]+ m$/.test(t)));
    await page.keyboard.up('Control');
    const match = /X: (-?[\d.]+) m\s+Y: (-?[\d.]+) m/.exec(text ?? '');
    assert.ok(match, 'the coordinate readout shows under Ctrl');
    return [Number(match[1]), Number(match[2])];
  };
  await page.evaluate(async () => {
    const { useSettingsStore } = await window.__mod('/src/features/settings/settingsStore.ts');
    useSettingsStore.getState().update({ units: 'm' });
  });
  const a = [box.x + box.width * 0.2, box.y + box.height * 0.25], b = [box.x + box.width * 0.8, box.y + box.height * 0.75];
  const fa = await fieldAt(...a), fb = await fieldAt(...b);
  const scale = [(b[0] - a[0]) / (fb[0] - fa[0]), (b[1] - a[1]) / (fb[1] - fa[1])];
  const toPx = (x, y) => [a[0] + (x - fa[0]) * scale[0], a[1] + (y - fa[1]) * scale[1]];
  await sleep(300);

  await page.mouse.move(...toPx(7.5, 4));
  await page.mouse.down();
  // 1.5 s of moves, one a millisecond, sweeping b 2 m right and back across 1.5 m
  const drag = await page.evaluate(async ({ origin, scale, ms }) => {
    const { useEditorStore } = await window.__mod('/src/features/paths/pathEditorStore.ts');
    const canvas = document.querySelector('[data-testid="field-canvas"]');
    const landed = [];
    const stop = useEditorStore.subscribe((s, p) => { if (s.plan != null && s.plan !== p.plan) landed.push(performance.now()); });
    const ops = window.__plannerOps.length;
    const channel = new MessageChannel();
    const yieldTask = () => new Promise((resolve) => { channel.port1.onmessage = () => resolve(); channel.port2.postMessage(null); });
    const t0 = performance.now();
    let moves = 0;
    for (let now = t0; now - t0 < ms; now = performance.now()) {
      const f = (now - t0) / ms;
      const x = origin[0] + 2 * f * scale[0], y = origin[1] + 1.5 * Math.sin(f * 6) * scale[1];
      canvas.dispatchEvent(new PointerEvent('pointermove', { clientX: x, clientY: y, pointerId: 1, pointerType: 'mouse', buttons: 1, bubbles: true }));
      moves++;
      const next = t0 + moves;
      while (performance.now() < next) await yieldTask();
    }
    const end = performance.now();
    stop();
    channel.port1.close();
    const gaps = [t0, ...landed, end].map((t, i, all) => (i ? t - all[i - 1] : 0));
    return { moves, ms: end - t0, landed: landed.length, longestGapMs: Math.max(...gaps), ops: window.__plannerOps.slice(ops) };
  }, { origin: toPx(7.5, 4), scale, ms: 1500 });
  await page.mouse.up();
  const routed = drag.ops.filter((op) => op === 'planRouted').length, cancels = drag.ops.filter((op) => op === 'cancelRouted').length;
  const summary = `${drag.moves} moves in ${drag.ms.toFixed(0)} ms, ${routed} plan requests, ${cancels} cancels, ${drag.landed} plans landed, longest gap ${drag.longestGapMs.toFixed(0)} ms`;
  assert.ok(drag.moves >= 1000, `the page dispatched ${summary}`);
  // the field follows the drag: a plan lands at least every 250 ms, and a move never aborts a running preview
  assert.ok(drag.landed >= 15, `too few plans landed: ${summary}`);
  assert.ok(drag.longestGapMs < 250, `the field went without a plan too long: ${summary}`);
  assert.equal(cancels, 0, `moves aborted running previews: ${summary}`);
  // the plan for where the waypoint was let go lands without another move
  await page.waitForFunction(planCurrent, null, { timeout: 10000, polling: 50 });

  await page.evaluate(async () => {
    const { useProjectStore } = await window.__mod('/src/workspace/projectStore.ts');
    window.__tempoEditor.showHome();
    useProjectStore.setState((s) => { const paths = { ...s.paths }; delete paths['waypoint-drag']; return { paths }; });
  });
  assert.deepEqual(errors, []);
  console.log(`Waypoint drag browser checks passed: ${summary}.`);
} finally {
  await browser.close();
}
