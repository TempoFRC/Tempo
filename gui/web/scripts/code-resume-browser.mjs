import assert from "node:assert/strict";

const { chromium } = await import(process.env.TEMPO_PLAYWRIGHT_MODULE ?? "playwright");
const browser = await chromium.launch({ executablePath: process.env.TEMPO_CHROMIUM_EXECUTABLE, args: ["--no-sandbox"] });
const page = await browser.newPage({ viewport: { width: 1440, height: 1000 } });
page.setDefaultTimeout(20_000);
const base = process.env.TEMPO_TUTORIAL_URL ?? "http://127.0.0.1:5187/";
const errors = [];
page.on("pageerror", (error) => errors.push(error.message));
await page.addInitScript(() => {
  performance.setResourceTimingBufferSize(5000);
  window.tutorialModule = (path) => {
    const loaded = performance.getEntriesByType("resource").findLast((entry) => new URL(entry.name).pathname === path);
    return import(loaded?.name ?? path);
  };
  window.tutorialSourceView = async () => {
    const element = document.querySelector('[aria-label="path code"]');
    if (!element) return null;
    const resource = performance.getEntriesByType("resource").find((entry) => new URL(entry.name).pathname.endsWith("/@codemirror_view.js"));
    const { EditorView } = await import(resource.name);
    return EditorView.findFromDOM(element);
  };
  Object.defineProperty(navigator, "clipboard", { configurable: true,
    value: { writeText: async (text) => { window.copiedCode = text; } } });
  window.tutorialStorageWrites = [];
  for (const method of ["setItem", "removeItem", "clear"]) {
    const original = Storage.prototype[method];
    Storage.prototype[method] = function (...args) {
      window.tutorialStorageWrites.push({ method, key: args[0] });
      return original.apply(this, args);
    };
  }
});

async function reachCode(frame) {
  await frame.locator(".tutorial-coach").waitFor();
  const card = frame.locator('[data-testid="card-tutorial-route"] .project-card__open');
  if (await card.isVisible()) {
    const opening = await frame.locator(".tutorial-coach").getAttribute("data-step") === "open-tutorial-route";
    await frame.locator('[data-testid="card-tutorial-route"] .project-card__open[data-tutorial-target="true"]').waitFor();
    await card.click();
    if (opening) await frame.waitForFunction(() => document.querySelector(".tutorial-coach")?.getAttribute("data-step") !== "open-tutorial-route");
  }
  const enteringCode = await frame.locator(".tutorial-coach").getAttribute("data-step") === "code";
  const code = frame.locator('[aria-label="Panel"] [role="tab"][data-value="code"]');
  if (enteringCode) {
    if (await code.getAttribute("aria-selected") === "true") await frame.locator('[aria-label="Panel"] [role="tab"][data-value="list"]').click();
    await frame.locator('[data-value="code"][data-tutorial-target="true"]').waitFor();
  }
  await code.click();
  if (enteringCode) await frame.waitForFunction(() => document.querySelector(".tutorial-coach")?.getAttribute("data-step") !== "code");
  await frame.getByLabel("path code", { exact: true }).waitFor();
}

async function practice() {
  await page.goto(new URL("?lesson=code-round-trip", base).href);
  const host = page.locator('iframe[title="Tempo practice lessons"]');
  await host.waitFor();
  const frame = await host.elementHandle().then((element) => element.contentFrame());
  await reachCode(frame);
  await frame.getByLabel("path code", { exact: true }).waitFor();
  return frame;
}
async function consistent(context) {
  await context.waitForFunction(async () => (await window.tutorialSourceView())?.state.doc.toString().includes(".to(8.5, 4)"));
  const copy = context.getByRole("button", { name: "Copy", exact: true });
  await copy.click();
  await context.waitForFunction(() => window.copiedCode?.includes(".to(8.5, 4)"));
  assert.equal(await context.evaluate(async () => (await window.tutorialModule("/src/features/paths/pathEditorStore.ts")).useEditorStore.getState().waypoints[1].x), 8.5);
}
async function editAndLeave(context, action) {
  await context.getByLabel("path code", { exact: true }).waitFor();
  return context.evaluate(async (action) => {
    const { useEditorStore } = await window.tutorialModule("/src/features/paths/pathEditorStore.ts");
    const view = await window.tutorialSourceView();
    const original = view.state.doc.toString();
    const text = original.replace(".to(8, 4)", ".to(8.5, 4)");
    if (text === original) throw new Error("Expected the unedited destination.");
    view.dispatch({ changes: { from: 0, to: view.state.doc.length, insert: text }, userEvent: "input" });
    if (useEditorStore.getState().waypoints[1].x !== 8) throw new Error("The edit must still be waiting for its debounce.");
    const pending = localStorage.getItem("tempo-tutorial-progress:v1");
    if (action === "reload") location.reload();
    else [...document.querySelectorAll("button")].find((button) => button.textContent === "Exit lesson").click();
    return pending;
  }, action);
}
async function editAndReload(context) {
  const origin = await context.evaluate(() => performance.timeOrigin);
  await Promise.all([context.waitForNavigation(), editAndLeave(context, "reload")]);
  // Same-document route updates can finish before the reload commits.
  await context.waitForFunction(previous => performance.timeOrigin !== previous, origin);
}

try {
  let pending;
  for (const action of ["exit", "reload"]) {
    let frame = await practice();
    await frame.getByRole("button", { name: "Reset lesson", exact: true }).click();
    await reachCode(frame);
    if (action === "reload") {
      await editAndReload(frame);
      await reachCode(frame);
    } else {
      pending = await editAndLeave(frame, action);
      await page.locator("iframe").waitFor({ state: "detached" });
      frame = await practice();
    }
    await consistent(frame);
    assert.deepEqual(await frame.evaluate(() => window.tutorialStorageWrites.filter(({ method, key }) =>
      method !== "setItem" || key !== "tempo-tutorial-progress:v1")), [], "practice writes only its progress key");
    if (action === "reload") {
      // the properties key hides the panel and shows it again, and the code survives both.
      await frame.locator("body").press("Control+Alt+b");
      await frame.getByRole("complementary", { name: "Selection" }).waitFor({ state: "hidden" });
      await frame.locator("body").press("Control+Alt+b");
      await frame.getByLabel("path code", { exact: true }).waitFor();
    }
    await frame.getByRole("button", { name: "Exit lesson", exact: true }).click();
    await page.locator("iframe").waitFor({ state: "detached" });
    console.log(`Practice ${action}: pending edit applied; displayed code, geometry and Copy agree.`);
  }
  const saved = JSON.parse(pending).lessons["code-round-trip"];
  assert.equal(saved.draft.waypoints[1].x, 8);
  assert.equal(saved.codeDrafts["tutorial-route:java"].pending, true);
  await page.evaluate((pending) => localStorage.setItem("tempo-tutorial-progress:v1", pending), pending);
  const frame = await practice();
  await consistent(frame);
  await frame.getByRole("button", { name: "Exit lesson", exact: true }).click();
  await page.locator("iframe").waitFor({ state: "detached" });
  console.log("Saved pending draft: resume applies the draft to its document.");

  await page.evaluate(async () => {
    const { seedPath } = await window.tutorialModule("/src/tutorial/lessons.ts");
    const { useProjectStore } = await window.tutorialModule("/src/workspace/projectStore.ts");
    const { navigate } = await window.tutorialModule("/src/app/router.ts");
    const { writePreference } = await window.tutorialModule("/src/workspace/preferences.ts");
    const path = { ...seedPath("code-round-trip"), id: "code-reload", name: "Code reload" };
    useProjectStore.getState().addPath(path);
    writePreference("tempo-editor-mode:path", "code");
    navigate({ view: "path", id: path.id });
  });
  await page.getByLabel("path code", { exact: true }).waitFor();
  await editAndReload(page);
  await consistent(page);
  console.log("Normal workspace reload: pending edit persisted; displayed code, geometry and Copy agree.");
  assert.deepEqual(errors, []);
} finally {
  await browser.close();
}
