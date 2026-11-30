import assert from "node:assert/strict";
import { mkdir, writeFile } from "node:fs/promises";
import { fileURLToPath } from "node:url";
import { assertPracticePreferences, displayKeys, parentSettings, setParentPreferences, setUnits } from "./tutorial-preference-controls.mjs";

const { chromium } = await import(process.env.TEMPO_PLAYWRIGHT_MODULE ?? "playwright");
const browser = await chromium.launch({ executablePath: process.env.TEMPO_CHROMIUM_EXECUTABLE, args: ["--no-sandbox"] });
const output = process.env.TEMPO_TUTORIAL_SCREENSHOTS ?? fileURLToPath(new URL("../test-results/tutorial-preferences/", import.meta.url));
const si = { units: "m", angularUnit: "rad", massUnit: "kg", speedUnit: "m/s", accelerationUnit: "m/s²" };
const inches = { units: "in", angularUnit: "deg", massUnit: "lb", speedUnit: "ft/s", accelerationUnit: "ft/s²" };
const preferences = { units: { ...inches }, robotUnits: "editor", simpleNames: false };
const results = { fields: [], errors: [] };
try {
  await mkdir(output, { recursive: true });
  const page = await browser.newPage({ viewport: { width: 1440, height: 1000 } });
  page.on("pageerror", (error) => results.errors.push(error.message));
  page.setDefaultTimeout(15_000);
  await page.goto(process.env.TEMPO_TUTORIAL_URL ?? "http://127.0.0.1:1439/");
  await setParentPreferences(page, preferences);
  await page.locator('[data-nav="learn"]').click();
  const getFrame = async () => (await page.locator('iframe[title="Tempo practice lessons"]').elementHandle()).contentFrame();
  let frame = await getFrame();
  await frame.locator(".learn-lesson").nth(1).click();
  const reachX = async () => {
    for (let attempt = 0; attempt < 12; attempt++) {
      await frame.locator('[data-tutorial-target="true"]').waitFor();
      const coach = frame.locator(".tutorial-coach");
      if (await coach.getAttribute("data-step") === "place-x" && !(await coach.getAttribute("data-recovery"))) return;
      await frame.locator('[data-tutorial-target="true"]').click();
      await page.waitForTimeout(350);
    }
    assert.fail("Draw and reroute did not reach X");
  };
  await reachX();
  assert.equal(await frame.locator(".tutorial-coach h2").innerText(), "Enter 375 in X.");
  await frame.locator('[data-nav="home"]').click();
  await frame.locator('[data-nav="settings"]').click();
  await frame.getByRole("tab", { name: "Units", exact: true }).click();
  for (const [key, value] of Object.entries(si)) {
    preferences.units[key] = value;
    await parentSettings(page, () => setUnits(page.getByRole("region", { name: "Paths and field", exact: true }), { [key]: value }));
    await assertPracticePreferences(frame, preferences);
    results.fields.push(`editor.${key}`);
  }
  preferences.robotUnits = { ...si, inertiaUnit: "kg·m²" };
  await setParentPreferences(page, preferences);
  await assertPracticePreferences(frame, preferences);
  for (const [key, value] of Object.entries({ ...inches, inertiaUnit: "lb·ft²" })) {
    preferences.robotUnits[key] = value;
    await parentSettings(page, () => setUnits(page.getByRole("region", { name: "Robot configuration", exact: true }), { [key]: value }));
    await assertPracticePreferences(frame, preferences);
    results.fields.push(`robot.${key}`);
  }
  preferences.simpleNames = true;
  await setParentPreferences(page, preferences);
  await assertPracticePreferences(frame, preferences);
  results.fields.push("simpleNames", "robotUnits");
  assert.equal(await getFrame(), frame);
  await frame.getByRole("button", { name: "Close", exact: true }).click();
  await reachX();
  assert.equal(await frame.locator(".tutorial-coach h2").innerText(), "Enter 9.5 in X.");
  assert.equal(await frame.locator('[data-tutorial-target="true"]').getAttribute("aria-label"), "waypoint x");
  assert.equal(JSON.parse(await frame.locator(".tutorial-coach").getAttribute("data-action")).value, "9.5");
  await page.screenshot({ path: `${output}/after-live.png` });
  results.live = "All Editor and Robot units and Simple names follow the parent without remounting.";
  await frame.getByRole("button", { name: "Exit lesson", exact: true }).click();
  await page.locator("iframe").waitFor({ state: "detached" });
  await setParentPreferences(page, preferences);
  await page.evaluate((old) => {
    const key = "tempo-tutorial-progress:v1", progress = JSON.parse(localStorage.getItem(key));
    for (const record of Object.values(progress.lessons)) {
      Object.assign(record.workspace.settings, old, { simpleNames: false, robotUnits: "editor", packEditorUnit: "in" });
      record.stepUndo = [{ id: "open-tutorial-route", changes: [{ path: ["workspace", "settings"], value: { ...record.workspace.settings } }] }];
    }
    localStorage.setItem(key, JSON.stringify(progress));
  }, inches);
  await page.locator('[data-nav="learn"]').click();
  frame = await getFrame();
  await frame.waitForFunction(() => document.querySelector(".tutorial-coach, .learn-lesson"));
  if (await frame.locator(".learn-lesson").count()) await frame.locator(".learn-lesson").nth(1).click();
  await reachX();
  assert.equal(await frame.locator(".tutorial-coach h2").innerText(), "Enter 9.5 in X.");
  await page.screenshot({ path: `${output}/after-resume.png` });
  await page.reload();
  frame = await getFrame();
  await reachX();
  assert.equal(await frame.locator(".tutorial-coach h2").innerText(), "Enter 9.5 in X.");
  const progress = await frame.evaluate(() => JSON.parse(localStorage.getItem("tempo-tutorial-progress:v1")));
  for (const record of Object.values(progress.lessons)) for (const key of displayKeys) {
    assert.equal(Object.hasOwn(record.workspace.settings, key), false);
    assert.equal(JSON.stringify(record.stepUndo).includes(`"${key}"`), false);
  }
  results.resume = "Legacy inches and naming preferences are removed from progress and Back history; current settings survive resume and reload.";
  assert.deepEqual(results.errors, []);
  await writeFile(`${output}/preferences.json`, `${JSON.stringify(results, null, 2)}\n`);
  console.log(JSON.stringify(results, null, 2));
} finally { await browser.close(); }
