import assert from "node:assert/strict";
import { displayKeys, setParentPreferences } from "./tutorial-preference-controls.mjs";
import { mkdir, readFile, writeFile } from "node:fs/promises";
import { fileURLToPath } from "node:url";

const { chromium } = await import(process.env.TEMPO_PLAYWRIGHT_MODULE ?? "playwright");
const browser = await chromium.launch({ executablePath: process.env.TEMPO_CHROMIUM_EXECUTABLE, args: ["--no-sandbox"] });
const screenshots = process.env.TEMPO_TUTORIAL_SCREENSHOTS ?? fileURLToPath(new URL("../test-results/tutorial-walkthrough/", import.meta.url));
const modes = (process.env.TEMPO_TUTORIAL_MODES ?? "pointer,keyboard,reload,back").split(",");
const unitMode = process.env.TEMPO_TUTORIAL_UNITS ?? "m-rad";
assert.ok(["m-rad", "m-deg", "in-deg", "in-rad"].includes(unitMode));
const imperial = unitMode.startsWith("in-");
const units = { units: imperial ? "in" : "m", angularUnit: unitMode.endsWith("deg") ? "deg" : "rad",
  massUnit: imperial ? "lb" : "kg", speedUnit: imperial ? "ft/s" : "m/s", accelerationUnit: imperial ? "ft/s²" : "m/s²" };
const robotMode = process.env.TEMPO_TUTORIAL_ROBOT_UNITS ?? "editor";
assert.ok(["editor", "separate"].includes(robotMode));
const robotUnits = robotMode === "editor" ? "editor" : imperial
  ? { units: "m", angularUnit: "rad", massUnit: "kg", speedUnit: "ft/s", accelerationUnit: "ft/s²", inertiaUnit: "kg·m²" }
  : { units: "in", angularUnit: "deg", massUnit: "lb", speedUnit: "m/s", accelerationUnit: "m/s²", inertiaUnit: "lb·in²" };
const simpleNames = process.env.TEMPO_TUTORIAL_SIMPLE_NAMES === "1";
const switchPreferences = process.env.TEMPO_TUTORIAL_SWITCH_PREFERENCES === "1";
assert.ok(modes.every((mode) => ["pointer", "keyboard", "reload", "back", "unit-resume"].includes(mode)));
/** in the practice frame: the coach shows, or lesson `index` is marked Completed in the picker. */
const finishedOrCoached = (index) => document.querySelector(".tutorial-coach")
  || /Completed/.test(document.querySelectorAll(".learn-lesson")[index]?.innerText ?? "");
const terms = JSON.parse(await readFile(new URL("../src/tutorial/terms.json", import.meta.url), "utf8"));
const summaries = [];
try {
  for (const mode of modes) summaries.push(await run(mode));
  await writeFile(`${screenshots}/matrix.json`, `${JSON.stringify(summaries, null, 2)}\n`);
} finally { await browser.close(); }

async function run(mode) {
  const keyboard = mode !== "pointer" && mode !== "unit-resume";
  let entryImperial = imperial;
  const page = await browser.newPage({ viewport: { width: 1440, height: 1000 }, deviceScaleFactor: 1,
    permissions: ["clipboard-read", "clipboard-write"] });
  page.setDefaultTimeout(15_000);
  await page.addInitScript(() => {
    window.noviceWrites = [];
    window.noviceDatabases = [];
    for (const method of ["setItem", "removeItem", "clear"]) {
      const original = Storage.prototype[method];
      Storage.prototype[method] = function (...args) {
        window.noviceWrites.push({ method, key: args[0] });
        return original.apply(this, args);
      };
    }
    const open = IDBFactory.prototype.open;
    IDBFactory.prototype.open = function (...args) {
      window.noviceDatabases.push(args[0]);
      return open.apply(this, args);
    };
  });
  const report = { mode, simpleNames, units, robotUnits, lessons: [], steps: [], reloads: [], backs: [], regressions: [], recoveries: [], typing: [], preferenceChanges: [], errors: [] };
  const visited = new Set(), reloaded = new Set(), backed = new Set(), redone = new Set();
  let typeaheadChecked = false;
  let actions = 0;
  page.on("pageerror", (error) => report.errors.push(error.message));
  page.on("crash", () => report.errors.push("Browser renderer crashed."));
  page.on("requestfailed", (request) => console.error("Request failed:", request.url(), request.failure()?.errorText));
  const base = process.env.TEMPO_TUTORIAL_URL ?? "http://127.0.0.1:1431/";
  await mkdir(screenshots, { recursive: true });
  let frame;
  async function reach(target, prepareOnly = false) {
    const control = typeof target.elementHandle === "function" ? await target.elementHandle() : target;
    const guided = await control.evaluate((element) => element.matches('[data-tutorial-target="true"]'));
    let graphKey = "ArrowDown";
    for (let attempt = 0; attempt < 300; attempt++) {
      const focus = await control.evaluate((element, { guided, prepareOnly }) => {
        if (!element.isConnected || guided && !element.matches('[data-tutorial-target="true"]')) return { changed: true };
        const active = document.activeElement;
        const row = element.matches("[data-row-label], .step__row") ? element.closest('[role="option"], [role="treeitem"]') : null;
        const owner = row ?? (element instanceof HTMLLabelElement ? element.control : element);
        const list = element.closest('[role="listbox"]');
        const combo = list?.id ? [...document.querySelectorAll('[role="combobox"]')].find((button) => button.getAttribute("aria-controls") === list.id) : null;
        if (combo && active === combo) {
          if (combo.getAttribute("aria-activedescendant") === element.id) return { ready: true };
          const options = [...list.querySelectorAll('[role="option"]:not([aria-disabled="true"])')];
          const current = options.findIndex((option) => option.id === combo.getAttribute("aria-activedescendant"));
          return { key: options.indexOf(element) < current ? "ArrowUp" : "ArrowDown" };
        }
        if (active === owner || owner?.contains(active) && owner?.matches('[contenteditable="true"]')) return { ready: true };
        const rows = owner?.closest('[role="listbox"]');
        if (rows && rows.contains(active) && active?.matches('[role="option"]') && owner?.matches('[role="option"]')) {
          const choices = [...rows.querySelectorAll('[role="option"]')];
          const before = choices.indexOf(owner) < choices.indexOf(active);
          // options that are each a tab stop, like the timeline's waypoint bars, are reached with Tab.
          if (owner.tabIndex >= 0 && active.tabIndex >= 0) return { key: before ? "Shift+Tab" : "Tab" };
          return { key: before ? "ArrowUp" : "ArrowDown" };
        }
        const tree = owner?.closest('[role="tree"]');
        if (tree && active?.matches('[role="treeitem"]') && owner?.matches('[role="treeitem"]') && tree.contains(active)) {
          const choices = [...tree.querySelectorAll('[role="treeitem"]')];
          return { key: choices.indexOf(owner) < choices.indexOf(active) ? "ArrowUp" : "ArrowDown" };
        }
        if (owner instanceof HTMLInputElement && owner.type === "radio" && active instanceof HTMLInputElement
          && active.type === "radio" && active.name === owner.name) {
          if (prepareOnly) return { ready: true };
          const choices = [...document.querySelectorAll('input[type="radio"]')].filter((input) => input.name === owner.name);
          return { key: choices.indexOf(owner) < choices.indexOf(active) ? "ArrowUp" : "ArrowDown" };
        }
        const radios = owner?.closest('[role="radiogroup"]');
        if (radios && radios.contains(active) && owner?.getAttribute("role") === "radio" && active?.getAttribute("role") === "radio") {
          if (prepareOnly) return { ready: true };
          const choices = [...radios.querySelectorAll('[role="radio"]:not(:disabled)')];
          return { key: choices.indexOf(owner) < choices.indexOf(active) ? "ArrowLeft" : "ArrowRight" };
        }
        // an auto's step graph is one tab stop; Up and Down walk its steps and groups in reading order,
        // which the page's element order does not follow, so the runner walks until it arrives.
        const graph = owner?.closest("[data-step-graph]");
        if (graph && graph.contains(active) && active?.matches("[data-step-graph] [data-step-id]") && owner?.matches("[data-step-id]")) {
          // the walk selects each step it passes, so preparing leaves the walk to the action.
          if (prepareOnly) return { ready: true };
          return { graph: active.dataset.stepId };
        }
        const tabs = owner?.closest('[role="tablist"]');
        if (tabs && tabs.contains(active) && owner?.getAttribute("role") === "tab") {
          const choices = [...tabs.querySelectorAll('[role="tab"]')];
          const before = choices.indexOf(owner) < choices.indexOf(active);
          // tabs that are each a tab stop, like the Code screen's panel tabs, are reached with Tab.
          if (owner.tabIndex >= 0 && active.tabIndex >= 0 && active.matches('[role="tab"]')) return { key: before ? "Shift+Tab" : "Tab" };
          return { key: before ? "ArrowLeft" : "ArrowRight" };
        }
        return { key: "Tab", escape: active?.matches('textarea.code-editor__input, [contenteditable="true"]') };
      }, { guided, prepareOnly });
      if (focus.changed) return false;
      if (focus.ready) return true;
      if (focus.graph) {
        await page.keyboard.press(graphKey);
        // the last step keeps focus on Down; the target is then behind, so walk Up.
        if (await control.evaluate(() => document.activeElement?.dataset.stepId) === focus.graph) graphKey = graphKey === "ArrowDown" ? "ArrowUp" : "ArrowDown";
        continue;
      }
      if (focus.escape) await page.keyboard.press("Escape");
      await page.keyboard.press(focus.key);
    }
    assert.fail(`Keyboard cannot reach ${await target.evaluate((element) => element.outerHTML.slice(0, 300))}`);
  }
  async function activate(target) {
    if (!keyboard) { await target.click(); return; }
    const control = typeof target.elementHandle === "function" ? await target.elementHandle() : target;
    const checked = (element) => {
      const owner = element instanceof HTMLLabelElement ? element.control : element;
      return owner instanceof HTMLInputElement && owner.type === "radio" ? owner.checked
        : owner?.getAttribute("role") === "radio" ? owner.getAttribute("aria-checked") === "true"
        // a step graph's arrow keys select the step they reach, as a click does.
        : owner?.matches("[data-step-graph] [data-step-id]") ? owner.getAttribute("aria-pressed") === "true" : null;
    };
    const arrowSelects = await control.evaluate(checked) === false;
    if (!await reach(control)) return;
    if (arrowSelects && await control.evaluate(checked) === true) return;
    const key = await control.evaluate((element) => {
      const control = element instanceof HTMLLabelElement ? element.control : element;
      // Space selects a step graph's step, as a click does; Enter there opens its settings.
      return control?.matches('input[type="checkbox"], input[type="radio"], [data-step-graph] [data-step-id]') ? "Space" : "Enter";
    });
    await page.keyboard.press(key);
  }
  async function enter(target, value, source) {
    const coach = frame.locator(".tutorial-coach");
    const step = await coach.getAttribute("data-step");
    const lesson = await coach.getAttribute("data-lesson");
    const trace = { lesson, step, intermediateStates: 0, backspaces: 0, retyped: 0 };
    report.typing.push(trace);
    const stay = async () => {
      await page.waitForTimeout(400);
      assert.equal(await coach.getAttribute("data-step"), step,
        `${lesson}/${step}: advanced during unfinished typing`);
      trace.intermediateStates++;
    };
    const erase = async () => { await page.keyboard.press("Backspace"); trace.backspaces++; await stay(); };
    if (!keyboard) await target.click();
    else if (!await reach(target)) return;
    let insertion = value;
    if (source === undefined) {
      await page.keyboard.press("ControlOrMeta+A");
      await erase();
    } else {
      let from = 0, end = source.length, to = value.length;
      while (from < end && from < to && source[from] === value[from]) from++;
      while (end > from && to > from && source[end - 1] === value[to - 1]) { end--; to--; }
      await page.keyboard.press("ControlOrMeta+Home");
      for (let offset = 0; offset < end; offset++) await page.keyboard.press("ArrowRight");
      for (let offset = end; offset > from; offset--) await erase();
      insertion = value.slice(from, to);
    }
    assert.ok(insertion.length > 0, `${lesson}/${step}: the edit must type a result`);
    const correction = insertion.length > 1 ? insertion[0] : insertion === "7" ? "6" : "7";
    await page.keyboard.type(correction); await stay();
    await erase();
    await page.keyboard.type(correction); trace.retyped++; await stay();
    await erase();
    for (let index = 0; index < insertion.length; index++) {
      await page.keyboard.type(insertion[index]);
      if (index < insertion.length - 1) await stay();
    }
  }
  /**
   * the client pixels of the selected waypoint and one of its bias handles,
   * found as a learner finds them: the waypoint from its X and Y fields and the
   * canvas's Ctrl coordinate readout at two points, the handle by moving the
   * pointer outward from the waypoint until the canvas tooltip offers the
   * handle's drag.
   */
  async function biasHandlePixel(canvas) {
    const box = await canvas.boundingBox();
    const meters = { m: 1, cm: 0.01, mm: 0.001, in: 0.0254, ft: 0.3048 };
    const readout = frame.locator('output[aria-label="Field coordinates"]');
    let unit;
    const fieldAt = async (x, y) => {
      await page.mouse.move(x, y);
      await page.keyboard.down("Control");
      await page.mouse.move(x + 1, y);
      await page.mouse.move(x, y);
      await readout.waitFor();
      const text = await readout.innerText();
      await page.keyboard.up("Control");
      const match = /X: (-?[\d.]+) (\S+)\s+Y: (-?[\d.]+) (\S+)/.exec(text);
      assert.ok(match && meters[match[2]], `the coordinate readout names a length: ${text}`);
      unit = meters[match[2]];
      return [Number(match[1]), Number(match[3])];
    };
    const a = [box.x + box.width * 0.2, box.y + box.height * 0.25], b = [box.x + box.width * 0.8, box.y + box.height * 0.75];
    const fa = await fieldAt(...a), fb = await fieldAt(...b);
    // the X and Y fields show the waypoint in the readout's length unit.
    const shown = async (name) => {
      const value = await frame.locator(`input[aria-label="${name}"]`).inputValue();
      assert.ok(Number.isFinite(Number.parseFloat(value)), `${name} shows a number: ${value}`);
      return Number.parseFloat(value);
    };
    const field = [await shown("waypoint x"), await shown("waypoint y")];
    const waypoint = [a[0] + (field[0] - fa[0]) * (b[0] - a[0]) / (fb[0] - fa[0]), a[1] + (field[1] - fa[1]) * (b[1] - a[1]) / (fb[1] - fa[1])];
    const handle = await canvas.elementHandle();
    const offers = async ([x, y]) => {
      await page.mouse.move(x, y);
      return /control point/.test(await handle.getAttribute("title") ?? "");
    };
    // a handle's hit radius is at least 7 CSS pixels, so a 9-pixel grid lands inside it.
    const pixelsPerMeter = Math.abs((b[0] - a[0]) / (fb[0] - fa[0])) / unit;
    const farthest = Math.min(Math.max(box.width, box.height), 4 * pixelsPerMeter);
    for (let ring = 1; ring * 9 <= farthest; ring++) {
      for (let dx = -ring; dx <= ring; dx++) {
        for (let dy = -ring; dy <= ring; dy++) {
          if (Math.max(Math.abs(dx), Math.abs(dy)) !== ring) continue;
          const point = [waypoint[0] + dx * 9, waypoint[1] + dy * 9];
          if (point[0] < box.x || point[1] < box.y || point[0] > box.x + box.width || point[1] > box.y + box.height) continue;
          if (await offers(point)) return { handle: point, waypoint };
        }
      }
    }
    assert.fail(`no bias handle offers a drag near ${waypoint.map(Math.round)}`);
  }
  async function practiceFrame() {
    // the host mounts the frame, then points it at the practice editor; wait for that document.
    const host = page.locator('iframe[title="Tempo practice lessons"]');
    await host.waitFor();
    for (let attempt = 0; attempt < 100; attempt++) {
      const frame = await (await host.elementHandle()).contentFrame();
      if (frame?.url().includes("practice=1")) { await frame.waitForLoadState(); return frame; }
      await page.waitForTimeout(100);
    }
    throw new Error("The practice frame did not load.");
  }
  async function isolation() {
    assert.deepEqual(await frame.evaluate(() => window.noviceWrites.filter(({ method, key }) =>
      method !== "setItem" || key !== "tempo-tutorial-progress:v1")), [], "practice writes only its progress key");
    assert.deepEqual(await frame.evaluate(() => window.noviceDatabases), [], "practice never opens IndexedDB");
  }
  try {
    await page.goto(base);
    await setParentPreferences(page, { units, robotUnits, simpleNames });
    await activate(page.locator('[data-nav="learn"]'));
    frame = await practiceFrame();
    await frame.locator(".learn-lesson").first().waitFor();
    const count = await frame.locator(".learn-lesson").count();
    assert.equal(count, 17);
    const from = Number(process.env.TEMPO_TUTORIAL_FROM ?? 1) - 1;
    const through = Number(process.env.TEMPO_TUTORIAL_THROUGH ?? count);
    for (let index = from; index < through; index++) {
      let switched = false;
      await activate(frame.locator(".learn-lesson").nth(index));
      await frame.locator(".tutorial-coach").waitFor();
      const expectedSteps = Number((await frame.locator(".tutorial-coach .tutorial-coach__count").innerText()).match(/of\s*(\d+)/)?.[1]);
      assert.ok(expectedSteps > 0, "the coach exposes the lesson's step count");
      let ordinal = 0, iterations = 0;
      const completed = new Set();
      while (true) {
        // the lesson list stays beside the stage, so a finished lesson is the coach going away with
        // the lesson marked Completed. The coach also leaves for a moment when it moves between a
        // dialog and the page.
        await frame.waitForFunction(finishedOrCoached, index);
        if (!await frame.locator(".tutorial-coach").count()) break;
        const coach = frame.locator(".tutorial-coach");
        await coach.waitFor();
        const step = await coach.getAttribute("data-step");
        const lesson = await coach.getAttribute("data-lesson");
        const identity = `${lesson}/${step}`;
        assert.ok(++iterations < 600, `${identity}: recovery must converge`);
        if (switchPreferences && !switched && ordinal > 0) {
          switched = true;
          const next = index % 2 === 0
            ? { units: { units: "in", angularUnit: "deg", massUnit: "lb", speedUnit: "ft/s", accelerationUnit: "ft/s²" }, robotUnits: "editor", simpleNames: true }
            : { units: { units: "m", angularUnit: "rad", massUnit: "kg", speedUnit: "m/s", accelerationUnit: "m/s²" },
              robotUnits: { units: "in", angularUnit: "rad", massUnit: "lb", speedUnit: "m/s", accelerationUnit: "ft/s²", inertiaUnit: "lb·ft²" }, simpleNames: false };
          await setParentPreferences(page, next);
          assert.equal(await practiceFrame(), frame, "Preference changes keep the practice realm mounted");
          report.preferenceChanges.push({ lesson, step, preferences: next });
          continue;
        }
        if (mode === "reload" && !reloaded.has(identity)) {
          reloaded.add(identity);
          await isolation();
          await page.reload();
          frame = await practiceFrame();
          await frame.locator(".tutorial-coach").waitFor();
          const resumed = await frame.locator(".tutorial-coach").getAttribute("data-step");
          report.reloads.push({ lesson, step, resumed });
          console.log(`reload ${identity} -> ${resumed}`);
          continue;
        }
        await frame.waitForFunction(() => document.querySelector('[data-tutorial-target="true"]'));
        await page.waitForTimeout(200);
        if (await coach.getAttribute("data-step") !== step) continue;
        const recovery = await coach.getAttribute("data-recovery");
        const goal = await coach.locator("h2").innerText();
        if (mode === "pointer" || mode === "keyboard") assert.equal(recovery, null, `${lesson}/${step}: missing authored navigation step`);
        const action = JSON.parse(await coach.getAttribute("data-action"));
        const target = frame.locator('[data-tutorial-target="true"]');
        assert.equal(await target.count(), 1, `${lesson}/${step}: exactly one target`);
        // a drag or double-click on the field has no keyboard form; every mode makes it with the pointer.
        const pointerOnly = ["drag", "dblclick"].includes(action.kind);
        if (keyboard && !pointerOnly) {
          const highlighted = await target.elementHandle();
          if (!await reach(highlighted, true)) continue;
          await page.waitForTimeout(240);
          if (!await highlighted.evaluate((element) => element.matches('[data-tutorial-target="true"]'))) continue;
          if (await coach.getAttribute("data-step") !== step || await coach.getAttribute("data-recovery") !== recovery
            || await coach.locator("h2").innerText() !== goal) continue;
        }
        if (!recovery && identity === "editor-tools/contrast") {
          // the Theme menu's option: highlighting it while reaching it leaves the theme unchanged.
          assert.equal(await target.getAttribute("aria-selected"), "false",
            "Reaching High contrast must not select it before its action");
        }
        const geometry = await target.evaluate((element) => {
          // the part of the target that shows: a code line with no break is wider than the editor that scrolls it.
          let { left, top, right, bottom } = element.getBoundingClientRect();
          for (let parent = element.parentElement; parent; parent = parent.parentElement) {
            const style = getComputedStyle(parent), frame = parent.getBoundingClientRect();
            if (style.overflowX !== "visible") { left = Math.max(left, frame.left); right = Math.min(right, frame.right); }
            if (style.overflowY !== "visible") { top = Math.max(top, frame.top); bottom = Math.min(bottom, frame.bottom); }
          }
          const r = new DOMRect(left, top, Math.max(0, right - left), Math.max(0, bottom - top));
          const card = document.querySelector(".tutorial-coach").getBoundingClientRect();
          const hits = [[0.5, 0.5], [0.15, 0.5], [0.85, 0.5]].map(([x, y]) => {
            const hit = document.elementFromPoint(r.x + r.width * x, r.y + r.height * y);
            return hit === element || element.contains(hit);
          });
          return { visible: element.checkVisibility({ checkOpacity: true, checkVisibilityCSS: true }), hits,
            disabled: element.matches(':disabled, [aria-disabled="true"]'),
            bounds: r.x >= 0 && r.y >= 44 && r.right <= innerWidth && r.bottom <= innerHeight,
            overlap: r.left < card.right && r.right > card.left && r.top < card.bottom && r.bottom > card.top,
            target: { x: r.x, y: r.y, width: r.width, height: r.height },
            coach: { x: card.x, y: card.y, width: card.width, height: card.height },
            tag: element.tagName, label: element.getAttribute("aria-label"), text: element.textContent?.slice(0, 100) };
        });
        assert.ok(geometry.visible && geometry.bounds && geometry.hits.every(Boolean) && !geometry.disabled,
          `${lesson}/${step}: target must be visible, enabled and unobstructed: ${JSON.stringify(geometry)}`);
        const copy = await coach.evaluate((element) => ({ step: element.getAttribute("data-step"), recovery: element.getAttribute("data-recovery"),
          instruction: element.querySelector("h2").innerText, why: element.querySelector(".tutorial-coach__why")?.innerText ?? "",
          spoken: element.querySelector(".tutorial-announcement").textContent, text: element.innerText }));
        if (copy.step !== step || copy.recovery !== recovery || copy.instruction !== goal) continue;
        assert.doesNotMatch(copy.text, /[\u2013\u2014]|Neutral[- ]zone run/i, `${identity}: plain names and punctuation`);
        for (const word of goal.match(/\b(?:red|blue|yellow|green|purple|orange|white|black|gray|grey)\b/gi) ?? []) {
          assert.equal(geometry.text?.trim().toLowerCase(), word.toLowerCase(),
            `${identity}: a color word must be the highlighted control's own label`);
        }
        assert.ok(action.kind !== "key" || action.key !== "Enter", `${identity}: inputs advance without an extra Enter step`);
        if (action.kind === "type" && /(?:Velocity|Finish speed|End speed)/i.test(goal))
          assert.ok(action.quantity?.unit === "m/s" && action.quantity.value >= 2, `${identity}: speed exercises must stay quick`);
        if (action.kind !== "wrap") assert.equal(geometry.overlap, false, `${lesson}/${step}: coach covers target`);
        assert.ok(await coach.locator("h2").evaluate((heading) => {
          const r = heading.getBoundingClientRect();
          return heading.contains(document.elementFromPoint(r.x + r.width / 2, r.y + r.height / 2));
        }), `${lesson}/${step}: the instruction must be unobstructed`);
        const { instruction, why, spoken } = copy;
        if (action.kind === "wrap") {
          assert.equal(instruction, "Finish lesson.", `${identity}: no closing explanation`);
          assert.equal(why, "");
        }
        if (!recovery) for (const term of terms.filter((term) => term.at === identity || term.alsoAt?.includes(identity))) {
          const pattern = term.definition.split(/(\{[^}]+\})/).map((part) => part.startsWith("{")
            ? ".+" : part.replace(/[.*+?^${}()|[\]\\]/g, "\\$&")).join("");
          assert.match(why, new RegExp(`^${pattern}$`), `${identity}: explain ${term.term} before using it`);
        }
        const words = `${instruction} ${why}`.trim().split(/\s+/).length;
        assert.ok(words <= 25, `${lesson}/${step}: ${words} words exceeds 25`);
        assert.ok(spoken.includes(instruction) && (!why || spoken.includes(why)), `${identity}: the live region announces the instruction`);
        if (recovery) {
          const capture = mode === "reload" && ["first-motion/pause", "auto-control/hook-command-menu"].includes(identity)
            || mode === "back" && identity === "packs-and-zones/open-packs";
          const filename = `${mode === "back" ? "back" : "resume"}-${lesson}-${step}-${report.recoveries.filter((item) => item.lesson === lesson && item.step === step).length + 1}.png`;
          if (capture) await page.screenshot({ path: `${screenshots}/${filename}` });
          report.recoveries.push({ lesson, step, instruction, ...(capture ? { screenshot: filename } : {}) });
        }
        else if (!visited.has(identity)) {
          visited.add(identity); ordinal++;
          const filename = `${String(index + 1).padStart(2, "0")}-${String(ordinal).padStart(2, "0")}-${step}.png`;
          if (mode === "pointer") await page.screenshot({ path: `${screenshots}/${filename}` });
          report.steps.push({ lesson, step, action: action.kind, words, instruction, why, target: geometry.target, coach: geometry.coach,
            ...(mode === "pointer" ? { screenshot: filename } : {}) });
        }
        console.log(`${mode} ${index + 1}/${ordinal} ${identity}: ${recovery ? "recovery" : action.kind} (${words} words)`);
        if (keyboard && !recovery && identity === "heading-and-aim/angle-mode" && !typeaheadChecked) {
          typeaheadChecked = true;
          // Heading is a radio group, where an arrow key checks the option it moves to: reaching
          // Angle by keyboard leaves the mode as it was until the step's own action.
          await page.waitForTimeout(300);
          assert.equal(await coach.getAttribute("data-step"), step, "reaching Angle must not advance its step");
          assert.equal(await frame.locator('[aria-label="heading mode"] [data-value="fixed"]').getAttribute("aria-checked"), "false",
            "Reaching Angle must not select it before its action");
          const filename = `${mode}-angle-reached.png`;
          await page.screenshot({ path: `${screenshots}/${filename}` });
          report.regressions.push({ interaction: "Reach Angle by keyboard", result: "The heading mode stays unchanged", screenshot: filename });
        }
        const actionStarted = Date.now();
        actions++;
        switch (action.kind) {
          case "click": case "play": case "wrap": await activate(target); break;
          case "type":
            for (const token of action.value.match(/[+-]?(?:\d+\.?\d*|\.\d+)(?:e[+-]?\d+)?/gi) ?? []) {
              assert.doesNotMatch(token, /e/i, `${identity}: typed numbers must be short and round`);
              assert.ok((token.split(".")[1]?.length ?? 0) <= 2
                && token.replace(/\D/g, "").replace(/^0+/, "").length <= 4,
              `${identity}: ${token} is not a short, round target`);
            }
            await enter(target, action.value);
            break;
          case "replace": {
            const source = await target.evaluate((element) => "value" in element ? element.value
              : [...element.querySelectorAll(".cm-line")].map((line) => line.textContent).join("\n"));
            if (lesson === "code-round-trip") {
              assert.match(instruction, /\.to\(/, `${identity}: name the call and argument to edit`);
              assert.match(instruction, /(?:change|replace).+(?:to|with)/, `${identity}: name both values`);
            }
            const changed = source.replace(new RegExp(action.find, "m"), action.value);
            assert.notEqual(changed, source, `${lesson}/${step}: the described code must exist`);
            await enter(target, changed, source);
            break;
          }
          case "key":
            if (keyboard) await page.keyboard.press(action.key);
            else { await target.press(action.key); }
            break;
          case "range": {
            if (keyboard) {
              for (let key = 0; key < 200; key++) {
                const value = Number(await target.inputValue());
                if (Math.abs(value - action.value) < 0.000001) break;
                await page.keyboard.press(value < action.value ? "ArrowRight" : "ArrowLeft");
              }
              break;
            }
            const r = await target.boundingBox();
            await page.mouse.move(r.x + 8 + (r.width - 16) * Number(await target.inputValue()) / 100, r.y + r.height / 2);
            await page.mouse.down();
            await page.mouse.move(r.x + 8 + (r.width - 16) * action.value / 100, r.y + r.height / 2, { steps: 6 });
            await page.mouse.up();
            break;
          }
          case "drag": {
            const { handle, waypoint } = await biasHandlePixel(target);
            // across the handle's line, so the curve bends without folding back on the waypoint.
            const length = Math.hypot(handle[0] - waypoint[0], handle[1] - waypoint[1]);
            const across = [-(handle[1] - waypoint[1]) / length, (handle[0] - waypoint[0]) / length];
            await page.mouse.down();
            await page.mouse.move(handle[0] + across[0] * 30, handle[1] + across[1] * 30, { steps: 10 });
            await page.mouse.up();
            if (keyboard) await page.mouse.move(0, 0);
            break;
          }
          case "dblclick": {
            const { handle } = await biasHandlePixel(target);
            await page.mouse.dblclick(...handle);
            // a keyboard run leaves the pointer where it is, and resting over a later screen's
            // control would hover it open.
            if (keyboard) await page.mouse.move(0, 0);
            break;
          }
          case "download": {
            const pending = page.waitForEvent("download");
            await activate(target); await pending; break;
          }
          default: assert.fail(`Unknown learner action ${action.kind}`);
        }
        if (lesson === "save-and-deploy" && step === "copy") {
          await frame.waitForFunction(async () => (await navigator.clipboard.readText()).includes("Composer pickupRoute"));
        }
        if (!recovery && lesson === "save-and-deploy" && ["copy-setup", "copy-autos"].includes(step)) {
          // the setup line alone, so the path code copied before it cannot pass for it.
          const expected = step === "copy-setup" ? { has: ["TempoSetup.configure(this)"], lacks: ["Composer"] } : { has: ["Composer pickupRoute", "Setlist"], lacks: [] };
          await frame.waitForFunction(async ({ has, lacks }) => {
            const copied = await navigator.clipboard.readText();
            return has.every((part) => copied.includes(part)) && lacks.every((part) => !copied.includes(part));
          }, expected);
          report.regressions.push({ interaction: identity, result: "The selected code block reached the clipboard" });
        }
        await frame.waitForFunction((previous) => {
          const coach = document.querySelector(".tutorial-coach");
          return !coach ? /Completed/.test(document.querySelectorAll(".learn-lesson")[previous.index]?.innerText ?? "")
            : coach.getAttribute("data-step") !== previous.step
            || previous.recovery && (coach.getAttribute("data-recovery") !== previous.recovery || coach.querySelector("h2").textContent !== previous.instruction);
        }, { step, recovery, instruction, index }, { timeout: 15_000 });
        const elapsed = Date.now() - actionStarted;
        if (!recovery && ["autos/done-path", "auto-control/whole-auto"].includes(identity)) {
          assert.equal(await frame.locator('[data-tutorial="path-done"]').count(), 0, "Done closes path editing");
          const drive = lesson === "autos" ? "practice-return" : "practice-drive";
          assert.equal(await frame.locator(`[data-testid="step-${drive}"]`).getAttribute("aria-selected"), "true",
            "Done keeps the drive selected in the auto");
          report.regressions.push({ interaction: identity, result: "Done returned to the auto with the drive selected" });
        }
        const pointGoal = ["arrivals/through", "arrivals/through-slow", "arrivals/through-fast", "arrivals/stop", "arrivals/wait", "heading-and-aim/replay-angle", "code-round-trip/replay-code", "events-and-hooks/replay-event", "events-and-hooks/after-event"].includes(identity);
        if (!recovery && action.kind === "play" && !pointGoal)
          assert.ok(elapsed < 1800, `${identity}: playback should allow continuing as soon as it starts (${elapsed} ms)`);
        if (!recovery && action.kind === "play") report.regressions.push({ interaction: identity, elapsed, pointGoal });
        if (!recovery) {
          completed.add(identity);
          if (mode === "unit-resume" && ["type", "replace"].includes(action.kind)) {
            const readRecord = () => frame.evaluate((id) => JSON.parse(localStorage.getItem("tempo-tutorial-progress:v1")).lessons[id], lesson);
            const entered = await readRecord();
            assert.equal(entered.checkpoints[step], "passed");
            for (let change = 0; change < 5; change++) {
              const inch = change % 2 === 0 ? !entryImperial : entryImperial;
              const nextUnits = inch ? { units: "in", angularUnit: "deg", massUnit: "lb", speedUnit: "ft/s", accelerationUnit: "ft/s²" }
                : { units: "m", angularUnit: "rad", massUnit: "kg", speedUnit: "m/s", accelerationUnit: "m/s²" };
              const next = { units: nextUnits, robotUnits: change === 3 ? "editor" : { ...nextUnits,
                inertiaUnit: inch ? change === 2 ? "lb·in²" : "lb·ft²" : "kg·m²" }, simpleNames: inch };
              await setParentPreferences(page, next);
              const stored = await page.evaluate(() => JSON.parse(localStorage.getItem("tempo.settings.v2")));
              for (const [key, value] of Object.entries({ ...next.units, robotUnits: next.robotUnits, simpleNames: next.simpleNames }))
                assert.deepEqual(stored[key], value, `${identity}: parent persists ${key} during practice`);
              assert.equal(await practiceFrame(), frame);
              const current = await readRecord();
              for (const [id, result] of Object.entries(entered.checkpoints))
                assert.equal(current.checkpoints[id], result, `${identity}: preferences preserve ${id}`);
              for (const [id, quantity] of Object.entries(entered.quantities))
                assert.deepEqual(current.quantities[id], quantity, `${identity}: preferences preserve ${id}'s target`);
              report.preferenceChanges.push({ lesson, step, preferences: next });
            }
            entryImperial = !entryImperial;
            await page.reload();
            frame = await practiceFrame();
            await frame.locator(".tutorial-coach").waitFor();
            const resumed = await readRecord();
            const preferences = report.preferenceChanges.at(-1).preferences;
            const query = new URL(frame.url()).searchParams;
            for (const [key, parameter] of Object.entries({ units: "lengthUnit", angularUnit: "angleUnit", massUnit: "massUnit", speedUnit: "speedUnit", accelerationUnit: "accelerationUnit" }))
              assert.equal(query.get(parameter), preferences.units[key], `${identity}: resume uses current ${key}`);
            assert.deepEqual(JSON.parse(query.get("robotUnits")), preferences.robotUnits);
            assert.equal(query.get("names"), preferences.simpleNames ? "simple" : "code");
            for (const [id, result] of Object.entries(entered.checkpoints))
              assert.equal(resumed.checkpoints[id], result, `${identity}: resume preserves ${id}`);
            report.reloads.push({ lesson, step, resumed: resumed.stepId });
            console.log(`unit-resume ${identity} -> ${resumed.stepId}`);
          }
          if (mode === "back" && backed.has(identity)) {
            redone.add(identity);
            if (identity === "draw-route/add-point") {
              assert.equal(await frame.locator('[data-testid^="leg-bar-"]').count(), 2, "Add leg after Back restores exactly three waypoints");
              const filename = "back-add-leg-redone.png";
              await page.screenshot({ path: `${screenshots}/${filename}` });
              report.regressions.push({ interaction: "Add leg, Back, Add leg", result: "Exactly three waypoints", screenshot: filename });
            }
          }
          if (mode === "back" && action.kind !== "wrap" && !backed.has(identity)) {
            backed.add(identity);
            const nextStep = await coach.getAttribute("data-step");
            await activate(frame.locator(".tutorial-coach").getByRole("button", { name: "Back", exact: true }));
            await frame.waitForFunction((previous) => document.querySelector(".tutorial-coach")?.getAttribute("data-step") !== previous,
              nextStep);
            const resumed = await coach.getAttribute("data-step");
            report.backs.push({ lesson, step, resumed });
            console.log(`back ${identity} -> ${resumed}`);
          }
        }
      }
      await frame.locator(".learn-lesson").first().waitFor();
      assert.match(await frame.locator(".learn-lesson").nth(index).innerText(), /Completed/);
      const saved = await frame.evaluate((id) => JSON.parse(localStorage.getItem("tempo-tutorial-progress:v1")).lessons[id],
        report.steps.at(-1).lesson);
      for (const key of displayKeys) {
        assert.equal(Object.hasOwn(saved.workspace.settings, key), false, `Progress excludes ${key}`);
        assert.equal(JSON.stringify(saved.stepUndo).includes(`"${key}"`), false, `Back history excludes ${key}`);
      }
      assert.equal(Object.keys(saved.checkpoints).length, expectedSteps, "every step has a checkpoint, including satisfied goals");
      assert.ok(Object.values(saved.checkpoints).every((state) => state === "passed"), "no step may be skipped");
      report.lessons.push({ index: index + 1, steps: ordinal });
    }
    // Arrivals is the sixth lesson.
    if (from <= 5 && through >= 6) {
      const arrivals = report.steps.filter((step) => step.lesson === "arrivals").map((step) => step.step);
      for (const step of ["passing-slow", "through-slow", "passing-fast", "through-fast"])
        assert.ok(arrivals.includes(step), `THROUGH must compare both passing speeds: ${step}`);
    }
    const entered = new Set(report.typing.map(({ lesson, step }) => `${lesson}/${step}`));
    for (const step of report.steps.filter((step) => ["type", "replace"].includes(step.action)))
      assert.ok(entered.has(`${step.lesson}/${step.step}`), "Every text-entry action needs a typing trace");
    for (const trace of report.typing) {
      assert.ok(trace.intermediateStates > 0 && trace.backspaces > 0 && trace.retyped > 0,
        `${trace.lesson}/${trace.step}: typing must pause, backspace and retype`);
    }
    await isolation();
    report.progressChars = await frame.evaluate(() => localStorage.getItem("tempo-tutorial-progress:v1")?.length ?? 0);
    assert.ok(report.progressChars > 0 && report.progressChars <= 256_000);
    assert.equal(await frame.locator(".tutorial-notice").count(), 0, "all lesson progress remains durable");
    await activate(frame.getByRole("button", { name: "Back to Tempo", exact: true }));
    await page.locator('iframe[title="Tempo practice lessons"]').waitFor({ state: "detached" });
    await page.locator('[data-nav="learn"]').waitFor();
    report.isolation = "Only tutorial progress was persisted; no IndexedDB access; Exit returned to Home.";
    console.log("Browser errors:", report.errors);
    assert.deepEqual(report.errors, []);
    report.maxWords = Math.max(...report.steps.map((step) => step.words));
    report.meanWords = Number((report.steps.reduce((sum, step) => sum + step.words, 0) / report.steps.length).toFixed(1));
    await writeFile(`${screenshots}/${mode === "pointer" ? "results" : mode}.json`, `${JSON.stringify(report, null, 2)}\n`);
    console.log(`PASS ${mode}: ${report.lessons.length} lessons, ${report.steps.length} steps, ${report.reloads.length} reloads; max ${report.maxWords} words, mean ${report.meanWords}.`);
    return { mode, simpleNames, units, robotUnits, preferenceChanges: report.preferenceChanges, lessons: report.lessons.length, steps: report.steps.length, reloads: report.reloads.length, backs: report.backs.length, redone: redone.size, regressions: report.regressions.length, typing: report.typing, progressChars: report.progressChars,
      recoveries: report.recoveries.length, actions, maxWords: report.maxWords, meanWords: report.meanWords, errors: report.errors };
  } catch (error) {
    console.error({ url: page.url(), closed: page.isClosed(), errors: report.errors });
    await page.screenshot({ path: `${screenshots}/failure-${mode}.png` }).catch((reason) => console.error("Failure capture:", reason.message));
    console.error(error);
    if (frame && !frame.isDetached()) console.error((await frame.locator("body").innerText()).slice(-6500));
    throw error;
  } finally { await page.context().close(); }
}
