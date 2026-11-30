// a bias handle dragged with real pointer events at frame pace, in a browser
// against a running editor (TEMPO_EDITOR_URL): the stored handle follows the
// pointer at every move, the path plans again as it moves and lands the plan
// for where it was let go, the drag is one undo step, Escape puts the bias
// back, and nothing logs an error.
import assert from 'node:assert/strict';
import { chromium } from 'playwright-core';

const browser = await chromium.launch({ executablePath: process.env.TEMPO_EDITOR_CHROMIUM_PATH, headless: true });
const context = await browser.newContext({ viewport: { width: 1440, height: 900 } });
// counts the requests the page sends its planner worker
await context.addInitScript(() => {
  window.__plannerPosts = 0;
  const post = Worker.prototype.postMessage;
  Worker.prototype.postMessage = function (...args) { window.__plannerPosts++; return post.apply(this, args); };
});
const page = await context.newPage();
const errors = [];
page.on('pageerror', (error) => errors.push(error.message));
page.on('console', (message) => { if (message.type() === 'error') errors.push(message.text()); });
const sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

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
  await page.evaluate(async () => {
    const { useProjectStore } = await window.__mod('/src/workspace/projectStore.ts');
    useProjectStore.setState((s) => ({ paths: { ...s.paths, 'bias-drag': { id: 'bias-drag', name: 'Bias drag', createdAt: 0, updatedAt: 0,
      fieldLen: 16.541, fieldWid: 8.0693, maxV: 4, maxA: 3, maxC: 8,
      waypoints: [{ id: 'a', x: 9.3, y: 1.2, heading: { fixedRad: Math.PI / 2 } }, { id: 'b', x: 9.3, y: 4, heading: 'any' },
        { id: 'c', x: 9.3, y: 6.8, heading: 'any' }] } } }));
    window.__tempoEditor.openPath('bias-drag');
  });
  const canvas = page.getByTestId('field-canvas');
  await canvas.waitFor();
  const state = () => page.evaluate(async () => {
    const { useEditorStore, currentEditorPlanStamp } = await window.__mod('/src/features/paths/pathEditorStore.ts');
    const s = useEditorStore.getState();
    return { waypoints: s.waypoints, past: s.past.length, current: s.plan != null && s.planStamp === currentEditorPlanStamp() };
  });
  await page.waitForFunction(async () => {
    const { useEditorStore, currentEditorPlanStamp } = await window.__mod('/src/features/paths/pathEditorStore.ts');
    const s = useEditorStore.getState();
    return s.plan != null && s.planStamp === currentEditorPlanStamp();
  }, null, { timeout: 30000, polling: 100 });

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
  const sx = (b[0] - a[0]) / (fb[0] - fa[0]), sy = (b[1] - a[1]) / (fb[1] - fa[1]);
  const toPx = (x, y) => [a[0] + (x - fa[0]) * sx, a[1] + (y - fa[1]) * sy];

  await page.evaluate(async () => {
    const { useEditorStore } = await window.__mod('/src/features/paths/pathEditorStore.ts');
    useEditorStore.getState().select(1);
  });
  await sleep(200);
  // waypoint 1's faint ahead handle: a third of its automatic tangent ahead, along the straight path
  const before = await state();
  const tip = { x: 9.3, y: 4 + 2.8 / 3 };
  await page.mouse.move(...toPx(tip.x, tip.y));
  await page.mouse.down();
  const posts = await page.evaluate(() => window.__plannerPosts);
  for (let k = 1; k <= 40; k++) {
    const x = tip.x + 0.03 * k, y = tip.y + 0.01 * k;
    await page.mouse.move(...toPx(x, y));
    await sleep(16);
    const { waypoints } = await state();
    const { dirRad, reachM } = waypoints[1].bias;
    // the handle the pointer holds sits under it: within a pixel
    const [hx, hy] = toPx(9.3 + reachM * Math.cos(dirRad), 4 + reachM * Math.sin(dirRad));
    const [px, py] = toPx(x, y);
    assert.ok(Math.hypot(hx - px, hy - py) < 1.5, `step ${k}: handle ${Math.hypot(hx - px, hy - py).toFixed(1)} px from the pointer`);
  }
  // the field shows the real plan while dragging: at most one request a move, never a pile-up
  const during = await page.evaluate(() => window.__plannerPosts) - posts;
  assert.ok(during >= 1 && during <= 40, `the planner got ${during} requests during a 40-move drag`);
  await page.mouse.up();
  // the plan for where the handle was let go lands without another move
  await page.waitForFunction(async () => {
    const { useEditorStore, currentEditorPlanStamp } = await window.__mod('/src/features/paths/pathEditorStore.ts');
    const s = useEditorStore.getState();
    return s.plan != null && s.planStamp === currentEditorPlanStamp();
  }, null, { timeout: 10000, polling: 50 });
  const after = await state();
  assert.equal(after.past - before.past, 1, 'the drag is one undo step');
  const kept = after.waypoints[1].bias;

  // Escape mid-drag puts the bias back and adds no undo step
  await page.mouse.move(...toPx(9.3 + kept.reachM * Math.cos(kept.dirRad), 4 + kept.reachM * Math.sin(kept.dirRad)));
  await page.mouse.down();
  for (let k = 1; k <= 10; k++) { await page.mouse.move(...toPx(8.8, 4.5 + 0.05 * k)); await sleep(16); }
  await page.keyboard.press('Escape');
  await page.mouse.up();
  const escaped = await state();
  assert.deepEqual(escaped.waypoints[1].bias, kept);
  assert.equal(escaped.past, after.past);

  await page.evaluate(async () => {
    const { useProjectStore } = await window.__mod('/src/workspace/projectStore.ts');
    window.__tempoEditor.showHome();
    useProjectStore.setState((s) => { const paths = { ...s.paths }; delete paths['bias-drag']; return { paths }; });
  });
  assert.deepEqual(errors, []);
  console.log('Bias drag browser checks passed: 40 frame-paced moves under the pointer, the plan for the release lands, one undo step, Escape restores.');
} finally {
  await browser.close();
}
