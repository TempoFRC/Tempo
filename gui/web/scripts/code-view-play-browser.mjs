import assert from "node:assert/strict";
import { mkdir } from "node:fs/promises";
import { fileURLToPath } from "node:url";

const { chromium } = await import(process.env.TEMPO_PLAYWRIGHT_MODULE ?? "playwright");
const browser = await chromium.launch({ executablePath: process.env.TEMPO_CHROMIUM_EXECUTABLE, args: ["--no-sandbox"] });
const base = process.env.TEMPO_EDITOR_URL ?? "http://127.0.0.1:1437/";
const before = process.env.TEMPO_CODE_BASELINE === "1";
const images = process.env.TEMPO_CODE_IMAGES ?? fileURLToPath(new URL("../test-results/code-view-play/", import.meta.url));
await mkdir(images, { recursive: true });
const context = await browser.newContext({ viewport: { width: 1024, height: 1000 }, permissions: ["clipboard-read", "clipboard-write"] });
const page = await context.newPage();
const errors = [];
page.on("pageerror", error => errors.push(error.message));
await page.addInitScript(() => {
  performance.setResourceTimingBufferSize(5000);
  window.moduleAt = path => {
    const resource = performance.getEntriesByType("resource").findLast(entry => new URL(entry.name).pathname === path);
    return import(resource?.name ?? path);
  };
  window.sourceView = async label => {
    const resource = performance.getEntriesByType("resource").find(entry => new URL(entry.name).pathname.endsWith("/@codemirror_view.js"));
    if (!resource) throw new Error("The source editor module is not loaded");
    const { EditorView } = await import(resource.name);
    return EditorView.findFromDOM(document.querySelector(`[aria-label="${label}"]`));
  };
});
/** the auto Code tab's editor is named for the auto: "<name> code, editable". */
const autoCode = () => page.locator('[data-testid="code-authored"] [aria-label$=" code, editable"]').first().getAttribute("aria-label");
const source = label => page.evaluate(async label => (await window.sourceView(label)).state.doc.toString(), label);
const shot = name => page.screenshot({ path: `${images}/${name}-${before ? "before" : "after"}.png` });
const navigate = view => page.evaluate(async view => {
  const { navigate } = await window.moduleAt("/src/app/router.ts");
  navigate({ view, ...(view === "robot" ? {} : { id: window.example[view] }) });
}, view);
const settled = async () => {
  await page.getByRole("button", { name: "Copy", exact: true }).waitFor();
  await page.waitForFunction(() => ![...document.querySelectorAll("button")].find(button => button.textContent === "Copy")?.disabled);
};
async function layout(label, unwrapped = false) {
  await page.waitForTimeout(120);
  await page.evaluate(() => new Promise(resolve => requestAnimationFrame(() => requestAnimationFrame(resolve))));
  const result = await page.evaluate(async ({ label, unwrapped }) => {
    const view = await window.sourceView(label);
    const lines = [...view.contentDOM.querySelectorAll(".cm-line")];
    const numbers = [...view.dom.querySelectorAll(".cm-lineNumbers .cm-gutterElement")].filter(element => getComputedStyle(element).visibility !== "hidden");
    const problems = [];
    // an auto's code numbers its lines on from the path blocks shown above it.
    const offset = lines.length && numbers.length ? Number(numbers[0].textContent) - view.state.doc.lineAt(view.posAtDOM(lines[0])).number : 0;
    let wrapped = 0;
    for (const line of lines) {
      const rect = line.getBoundingClientRect();
      const height = parseFloat(getComputedStyle(line).lineHeight);
      const number = view.state.doc.lineAt(view.posAtDOM(line)).number;
      const gutter = numbers.find(element => Number(element.textContent) === number + offset)?.getBoundingClientRect();
      if (!gutter || Math.abs(gutter.top - rect.top) > 1 || Math.abs(gutter.height - rect.height) > 1) problems.push(`gutter ${number}: ${gutter?.top}/${gutter?.height} vs ${rect.top}/${rect.height}`);
      if (rect.height > height + 1) {
        wrapped++;
        if (unwrapped) problems.push(`unexpected wrap ${number}`);
        const rows = new Map();
        const walker = document.createTreeWalker(line, NodeFilter.SHOW_TEXT);
        for (let node; (node = walker.nextNode());) for (let i = 0; i < node.length; i++) {
          if (/\s/.test(node.data[i])) continue;
          const range = document.createRange(); range.setStart(node, i); range.setEnd(node, i + 1);
          const char = range.getBoundingClientRect();
          rows.set(char.top, Math.min(rows.get(char.top) ?? Infinity, char.left));
        }
        const xs = [...rows.values()];
        if (xs.slice(1).some(x => x < xs[0] + 1)) problems.push(`hanging indent ${number}`);
      }
      for (const token of line.querySelectorAll(".source-editor__token")) {
        const range = document.createRange(); range.selectNodeContents(token);
        if (new Set([...range.getClientRects()].map(rect => rect.top)).size > 1) problems.push(`split token ${token.textContent}`);
      }
    }
    return { problems, wrapped, lines: lines.length };
  }, { label, unwrapped });
  assert.deepEqual(result.problems, [], `${label}: ${JSON.stringify(result)}`);
  return result;
}
async function paste(label, text) {
  await page.evaluate(text => navigator.clipboard.writeText(text), text);
  await page.getByRole("textbox", { name: label, exact: true }).focus();
  await page.keyboard.press("Control+a");
  await page.keyboard.press("Control+v");
  await settled();
  assert.equal(await source(label), text.replace(/\r\n?/g, "\n"));
}
/**
 * the code in the panel, which holds it at a fixed width: lines too long for
 * it wrap with a hanging indent and keep their gutter, and the text is
 * unchanged. A shot records it.
 */
async function narrow(label) {
  const original = await source(label);
  await layout(label);
  assert.equal(await source(label), original);
  await shot(label.startsWith("path") ? "path-wrapped" : "auto-wrapped");
}

try {
  await page.goto(base);
  await page.getByTestId("home-screen").waitFor();
  await page.evaluate(async () => {
    const { useProjectStore } = await window.moduleAt("/src/workspace/projectStore.ts");
    const { useSettingsStore } = await window.moduleAt("/src/features/settings/settingsStore.ts");
    useSettingsStore.setState({ units: "m" });
    const store = useProjectStore.getState();
    const path = store.newPath("New Path");
    store.updatePath(path.id, { waypoints: [
      { x: 2.304, y: 0.729, heading: { fixedRad: 0 } }, { x: 9.574, y: 1.749, heading: "hold" },
      { x: 7.918, y: 7.061, heading: "hold" }, { x: 7.401, y: 4.255, heading: "hold" },
    ] });
    const auto = store.newAuto("New Auto");
    store.updateAuto(auto.id, { root: { id: "root", kind: "group", type: "sequence", children: [{ id: "drive", kind: "composer", composerId: path.id }] } });
    window.example = { path: path.id, auto: auto.id };
    document.documentElement.style.setProperty("--ui-scale", "1.333333");
  });
  await navigate("path");
  await page.getByRole("tab", { name: /^Code/ }).click();
  await settled();
  await page.waitForTimeout(400);
  await shot("path");
  if (!before) {
    await narrow("path code");
    const path = await source("path code");
    await paste("path code", path.replaceAll("\n    ", "\r\n\t\t").replace("2.304, 0.729, 0", "2.304,\r\n\t\t\t0.729,\r\n\t\t\t0"));
    await layout("path code");
    // a path's code follows the robot project's language, set in settings.
    for (const language of ["python", "cpp", "java"]) {
      await page.evaluate(async (defaultLang) => (await window.moduleAt("/src/features/settings/settingsStore.ts")).useSettingsStore.getState().update({ defaultLang }), language);
      await settled(); await layout("path code");
    }
  }
  await navigate("auto");
  await page.getByRole("tab", { name: /^Code/ }).click();
  await settled();
  await page.waitForTimeout(400);
  await shot("auto");
  if (!before) {
    await narrow(await autoCode());
    const auto = await source(await autoCode());
    const longName = `New Auto ${"complete source ".repeat(6)}`.trim();
    const longIdentifier = `auto${"UnbrokenIdentifier".repeat(5)}`;
    await page.evaluate(async ({ name, codeName }) => {
      (await window.moduleAt("/src/features/autos/autoEditorStore.ts")).useAutoEditorStore.getState().setAutoField({ name, codeName });
    }, { name: longName, codeName: longIdentifier });
    await settled();
    assert((await source(await autoCode())).includes(JSON.stringify(longName)));
    assert((await source(await autoCode())).includes(longIdentifier));
    await layout(await autoCode());
    assert(await page.getByLabel(await autoCode(), { exact: true }).evaluate(element => {
      const scroller = element.closest(".cm-scroller");
      return scroller.scrollWidth > scroller.clientWidth;
    }));
    for (const value of [JSON.stringify(longName), longIdentifier]) {
      const token = page.getByLabel(await autoCode(), { exact: true }).locator(".source-editor__token").filter({ hasText: value }).first();
      await token.evaluate(element => element.closest(".cm-scroller").scrollTo({ left: 100000 }));
      assert(await token.evaluate(element => {
        const box = element.getBoundingClientRect(), viewport = element.closest(".cm-scroller").getBoundingClientRect();
        return box.right <= viewport.right && box.right > viewport.left;
      }));
    }
    await page.evaluate(async () => {
      (await window.moduleAt("/src/features/autos/autoEditorStore.ts")).useAutoEditorStore.getState().setAutoField({ name: "New Auto", codeName: "newAuto" });
    });
    await settled();
    await paste(await autoCode(), auto.replaceAll("\n    ", "\r\n\t\t"));
    await page.keyboard.press("Control+End");
    await page.keyboard.press("Backspace");
    await page.keyboard.press("Enter");
    await page.keyboard.type(".wait(Seconds.of(0.5));");
    await settled();
    assert((await source(await autoCode())).endsWith("\n\t\t.wait(Seconds.of(0.5));"));
    assert.equal(await page.evaluate(async () => (await window.moduleAt("/src/features/autos/autoEditorStore.ts")).useAutoEditorStore.getState().auto.root.children.at(-1).seconds), 0.5);
    // the auto's Code tab copies its paths' definitions and the auto it shows.
    const complete = await source(await autoCode());
    await page.getByRole("button", { name: "Copy", exact: true }).click();
    assert((await page.evaluate(() => navigator.clipboard.readText())).endsWith(complete));
    for (const language of ["python", "cpp", "java"]) {
      await page.evaluate(async (defaultLang) => (await window.moduleAt("/src/features/settings/settingsStore.ts")).useSettingsStore.getState().update({ defaultLang }), language);
      await settled(); await layout(await autoCode());
    }
  }
  await page.getByRole("tab", { name: "Properties", exact: true }).click();
  await page.evaluate(async () => (await window.moduleAt("/src/features/autos/autoEditorStore.ts")).useAutoEditorStore.getState().startPathEditing("drive"));
  await page.getByTestId("auto-path-field").waitFor();
  await page.getByRole("button", { name: "Play auto", exact: true }).click();
  await page.waitForTimeout(700);
  const cursor = () => page.evaluate(async () => (await window.moduleAt("/src/features/autos/autoEditorStore.ts")).useAutoEditorStore.getState().cursorS);
  if (before) assert.equal(await cursor(), 0); else assert((await cursor()) > 0.3);
  await shot("play");
  await page.getByRole("button", { name: "Pause auto", exact: true }).click();
  if (!before) {
    await page.setViewportSize({ width: 1440, height: 1000 });
    await page.evaluate(async () => (await window.moduleAt("/src/features/paths/pathEditorStore.ts")).useEditorStore.getState().select(1));
    const coordinate = page.getByLabel("waypoint x", { exact: true });
    await coordinate.fill("9.6");
    const previous = await cursor();
    await page.keyboard.press("Control+Enter");
    await page.waitForTimeout(350);
    assert((await cursor()) > previous);
    assert.equal(await page.evaluate(async () => (await window.moduleAt("/src/features/paths/pathEditorStore.ts")).useEditorStore.getState().waypoints[1].x), 9.6);
    await page.keyboard.press("Control+Enter");
    assert.equal(await coordinate.evaluate(element => element === document.activeElement), true);
    assert.equal(await page.evaluate(async () => (await window.moduleAt("/src/features/paths/pathEditorStore.ts")).useEditorStore.getState().selected), 1);
    for (const selected of [null, "drive"]) {
      await page.evaluate(async selected => (await window.moduleAt("/src/features/autos/autoEditorStore.ts")).useAutoEditorStore.getState().selectNode(selected), selected);
      await page.getByRole("button", { name: "Play auto", exact: true }).focus();
      await page.keyboard.press("Space");
      await page.getByRole("button", { name: "Pause auto", exact: true }).waitFor();
      await page.keyboard.press("Space");
      await page.getByRole("button", { name: "Play auto", exact: true }).waitFor();
    }
  }
  await page.setViewportSize({ width: 1440, height: 1000 });
  await navigate("robot");
  // Robot's Setup code opens the drivetrain file on the Code screen, drawn as read-only source.
  await page.locator('[data-tutorial="robot-setup-code"]').click();
  const setupCode = () => page.locator('.rcode-file__code [aria-label$=" code"]').first().getAttribute("aria-label");
  // the setup generates once the drivetrain's methods are named, in each language, in Settings > Robot code.
  const nameMethods = async (language) => {
    await page.locator('[data-nav="settings"]').click();
    await page.getByRole("tab", { name: "Robot code", exact: true }).click();
    if (language) await page.getByRole("radiogroup", { name: "Robot code language", exact: true }).getByRole("radio", { name: language, exact: true }).click();
    for (const [method, name] of [["Read pose", "getPose"], ["Reset pose", "resetPose"], ["Read robot-relative speeds", "getRobotRelativeSpeeds"], ["Drive robot-relative", "driveRobotRelative"]])
      await page.getByLabel(method, { exact: true }).fill(name);
    await page.getByRole("button", { name: "Done", exact: true }).click();
  };
  await nameMethods();
  await page.locator('.rcode-file__code [aria-label$=" code"]').first().waitFor();
  await page.waitForTimeout(150);
  await shot("robot");
  if (!before) {
    for (const language of ["Java", "Python", "C++"]) {
      await nameMethods(language);
      await page.locator('.rcode-file__code [aria-label$=" code"]').first().waitFor();
      await page.waitForTimeout(150);
      const label = await setupCode();
      const complete = await source(label);
      await page.setViewportSize({ width: 390, height: 900 });
      await page.waitForTimeout(150);
      // CodeMirror lays out only an editor in view.
      await page.getByLabel(label, { exact: true }).scrollIntoViewIfNeeded();
      await layout(label);
      await page.getByLabel(label, { exact: true }).evaluate(element => element.closest(".cm-scroller").scrollTo({ top: 100000, left: 100000 }));
      await page.waitForTimeout(150);
      assert.equal(await source(label), complete);
      const last = complete.trimEnd().split("\n").at(-1);
      assert((await page.getByLabel(label, { exact: true }).textContent()).includes(last.trim()));
      await page.setViewportSize({ width: 1440, height: 1000 });
      await page.waitForTimeout(150);
    }
  }
  assert.deepEqual(errors, []);
  console.log(before ? "Baseline: wrapped previews and selected-path playback stalled at zero." : "Passed: sizing, token wrapping, hanging indents, gutters, paste, typed indentation, copy, scrolling, selected-path playback and keyboard controls.");
} catch (error) {
  console.error("Browser errors:", errors);
  console.error((await page.locator("body").innerText()).slice(0, 1500));
  throw error;
} finally {
  await browser.close();
}
