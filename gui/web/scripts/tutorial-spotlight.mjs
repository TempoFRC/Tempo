import assert from "node:assert/strict";
import { mkdir, writeFile } from "node:fs/promises";

const { chromium } = await import(process.env.TEMPO_PLAYWRIGHT_MODULE ?? "playwright");
const browser = await chromium.launch({ executablePath: process.env.TEMPO_CHROMIUM_EXECUTABLE, args: ["--no-sandbox"] });
const output = process.env.TEMPO_TUTORIAL_SCREENSHOTS;
const page = await browser.newPage({ viewport: { width: 1440, height: 1000 } });
const report = { cases: [], errors: [] };
page.on("pageerror", (error) => report.errors.push(error.message));
try {
  await page.goto(process.env.TEMPO_TUTORIAL_URL ?? "http://127.0.0.1:1439/");
  await page.locator('[data-nav="learn"]').click();
  const host = page.locator('iframe[title="Tempo practice lessons"]');
  await host.waitFor();
  const frame = await (await host.elementHandle()).contentFrame();
  await frame.locator(".learn-lesson").nth(1).click();
  for (let action = 0; action < 15; action++) {
    const target = frame.locator('[data-tutorial-target="true"]');
    await target.waitFor();
    await page.waitForTimeout(500);
    const coach = frame.locator(".tutorial-coach");
    if (await coach.getAttribute("data-step") === "place-x" && !await coach.getAttribute("data-recovery")) break;
    await target.click();
  }
  assert.equal(await frame.locator(".tutorial-coach").getAttribute("data-step"), "place-x");
  for (const width of [850, 760]) for (const motion of ["default", "slow", "reduced"]) {
    await page.setViewportSize({ width, height: 850 });
    await page.emulateMedia({ reducedMotion: motion === "reduced" ? "reduce" : "no-preference" });
    const style = await frame.addStyleTag({ content: `.editor { --dur-slow: ${motion === "slow" ? 700 : 240}ms; }` });
    await page.waitForTimeout(800);
    // the properties key hides the panel and shows it again; the spotlight comes back on the X field.
    const panel = frame.getByRole("complementary", { name: "Selection" });
    await frame.locator("body").press("Control+Alt+b");
    await panel.waitFor({ state: "hidden" });
    await frame.locator("body").press("Control+Alt+b");
    await panel.waitFor();
    await page.waitForTimeout(850);
    const rects = await frame.evaluate(() => {
      const target = document.querySelector('input[aria-label="waypoint x"]');
      const ring = document.querySelector(".tutorial-spotlight").getBoundingClientRect();
      const { left, top, width, height } = target.getBoundingClientRect();
      return { target: { left, top, width, height }, highlighted: target.getAttribute("data-tutorial-target") === "true",
        highlight: { left: ring.left + 3, top: ring.top + 3, width: ring.width - 6, height: ring.height - 6 } };
    });
    assert.equal(rects.highlighted, true, "The open inspector's X field is the target");
    const error = Math.max(...Object.keys(rects.target).map((key) => Math.abs(rects.target[key] - rects.highlight[key])));
    assert.ok(error <= 0.75, `${width}px ${motion}: spotlight error ${error}px`);
    report.cases.push({ width, motion, error, ...rects });
    if (output) {
      await mkdir(output, { recursive: true });
      await page.screenshot({ path: `${output}/drawer-${width}-${motion}.png` });
    }
    await style.evaluate((element) => element.remove());
  }
  assert.deepEqual(report.errors, []);
  if (output) await writeFile(`${output}/spotlight.json`, `${JSON.stringify(report, null, 2)}\n`);
  console.log(JSON.stringify(report));
} finally { await browser.close(); }
