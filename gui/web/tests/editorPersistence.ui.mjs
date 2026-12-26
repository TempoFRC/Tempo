import assert from "node:assert/strict";
import { chromium } from "playwright-core";

const browser = await chromium.launch({ executablePath: process.env.TEMPO_EDITOR_CHROMIUM_PATH, headless: true });
const url = process.env.TEMPO_EDITOR_URL ?? "http://127.0.0.1:1432";
const key = "tempo.paths.v2";
const savedWaypoints = (page) => page.evaluate((key) => Object.values(JSON.parse(localStorage.getItem(key) ?? "{}"))[0].waypoints.length, key);
const savedCount = (page, count) => page.waitForFunction(({ key, count }) =>
  Object.values(JSON.parse(localStorage.getItem(key) ?? "{}"))[0]?.waypoints.length === count, { key, count });
const newContext = () => browser.newContext({ viewport: { width: 1440, height: 960 } });
async function openEditor(context) {
  const page = await context.newPage();
  await page.goto(url);
  await page.waitForFunction(() => window.__tempoEditor?.homeReady === true);
  return page;
}
function navigate(page, name) { return page.getByRole("link", { name, exact: true }).click(); }
function openPath(page) { return page.getByRole("button", { name: "Open Audit path", exact: true }).click(); }
async function waypoint(page, x, y) {
  const field = page.getByTestId("field-canvas");
  await field.waitFor();
  const box = await field.boundingBox();
  const tool = page.locator('[data-tool="waypoint"]');
  if (await tool.getAttribute("aria-pressed") !== "true") await tool.click();
  await field.click({ position: { x: Math.round(box.width * x), y: Math.round(box.height * y) } });
}
async function newPath(context) {
  const page = await openEditor(context);
  await page.getByRole("button", { name: "new path", exact: true }).click();
  await page.getByRole("textbox", { name: "Path name", exact: true }).fill("Audit path");
  await page.keyboard.press("Enter");
  await openPath(page);
  await waypoint(page, .21, .57);
  await waypoint(page, .35, .66);
  await savedCount(page, 2);
  return page;
}

try {
  const tabs = await newContext();
  const a = await newPath(tabs);
  const b = await openEditor(tabs);
  await openPath(b);
  await waypoint(b, .49, .58);
  await savedCount(b, 3);
  await navigate(a, "Robot");
  assert.equal(await savedWaypoints(a), 3, "leaving a clean tab does not replace the other tab's save");
  await navigate(a, "Paths");
  await a.getByText("Waypoint 2", { exact: true }).first().waitFor();
  await tabs.close();

  const quota = await newContext();
  const c = await newPath(quota);
  await c.evaluate(() => {
    let lo = 0, hi = 10 * 1024 * 1024;
    while (hi - lo > 1) {
      const n = (lo + hi) >> 1;
      try { localStorage.setItem("quota-fill", "x".repeat(n)); lo = n; }
      catch (error) { if (error.name !== "QuotaExceededError") throw error; hi = n; }
    }
  });
  await waypoint(c, .49, .58);
  await c.getByText("Changes could not be saved", { exact: true }).waitFor();
  await c.getByText("Paths could not be saved", { exact: true }).waitFor();
  assert.equal(await savedWaypoints(c), 2, "failed storage does not report a saved waypoint");
  await navigate(c, "Robot");
  await c.getByRole("button", { name: "Retry save" }).waitFor();
  await c.evaluate(() => localStorage.removeItem("quota-fill"));
  await c.getByRole("button", { name: "Retry save" }).click();
  await savedCount(c, 3);
  await c.reload();
  await navigate(c, "Paths");
  await c.getByText("Waypoint 2", { exact: true }).first().waitFor();
  assert.equal(await savedWaypoints(c), 3, "retry durably writes the pending edit");
  await quota.close();
  console.log("Editor persistence checks passed: clean navigation, storage quota, retry and reload.");
} finally { await browser.close(); }
