import assert from "node:assert/strict";

export const unitLabels = { units: "Length", speedUnit: "Speed", accelerationUnit: "Acceleration", massUnit: "Mass", angularUnit: "Rotation", inertiaUnit: "Rotational inertia" };
export const displayKeys = [...Object.keys(unitLabels), "robotUnits", "simpleNames", "packEditorUnit"];

export async function setUnits(section, preferences) {
  for (const [key, label] of Object.entries(unitLabels)) if (preferences[key]) {
    const choice = section.getByRole("radiogroup", { name: `${label} units`, exact: true })
      .getByRole("radio", { name: preferences[key], exact: true });
    await choice.click();
    assert.equal(await choice.getAttribute("aria-checked"), "true");
  }
}

/** Expose the mounted parent controls while leaving the practice frame alive. */
export async function parentSettings(page, change) {
  await page.locator('[data-testid="app-root"]').waitFor({ state: "attached" });
  const visibility = await page.evaluate(() => {
    const app = document.querySelector('[data-testid="app-root"]'), host = document.querySelector(".tutorial-host");
    const previous = { hidden: app.hidden, host: host?.style.visibility };
    app.hidden = false;
    if (host) host.style.visibility = "hidden";
    return previous;
  });
  try {
    await page.locator('[data-nav="settings"]').click();
    await page.getByRole("tab", { name: "Units", exact: true }).click();
    await change();
    await page.getByRole("button", { name: "Close", exact: true }).click();
  } finally {
    await page.evaluate((previous) => {
      document.querySelector('[data-testid="app-root"]').hidden = previous.hidden;
      const host = document.querySelector(".tutorial-host");
      if (host) host.style.visibility = previous.host ?? "";
    }, visibility);
  }
}

export async function setParentPreferences(page, { units, robotUnits, simpleNames }) {
  await parentSettings(page, async () => {
    // Simple names is under General; the units, which the dialog opened on, under Units.
    await page.getByRole("tab", { name: "General", exact: true }).click();
    const names = page.getByRole("switch", { name: "Simple names", exact: true });
    if ((await names.getAttribute("aria-checked") === "true") !== simpleNames) await names.click();
    await page.getByRole("tab", { name: "Units", exact: true }).click();
    await setUnits(page.getByRole("region", { name: "Paths and field", exact: true }), units);
    const robot = page.getByRole("region", { name: "Robot configuration", exact: true });
    const linked = robot.getByRole("switch", { name: "Same units as paths", exact: true });
    if ((await linked.getAttribute("aria-checked") === "true") !== (robotUnits === "editor")) await linked.click();
    if (robotUnits !== "editor") await setUnits(robot, robotUnits);
  });
}

export async function assertPracticePreferences(frame, { units, robotUnits, simpleNames }) {
  const robot = robotUnits === "editor" ? { ...units, inertiaUnit: "kg·m²" } : robotUnits;
  // with the same units as paths, Robot configuration lists only mass and rotational inertia.
  const linkedRobot = robotUnits === "editor";
  for (const [title, preferences] of [["Paths and field", units], ["Robot configuration", robot]]) {
    const section = frame.getByRole("region", { name: title, exact: true });
    for (const [key, label] of Object.entries(unitLabels)) if (preferences[key]) {
      if (title === "Robot configuration" && linkedRobot && key !== "massUnit" && key !== "inertiaUnit") continue;
      const choice = section.getByRole("radiogroup", { name: `${label} units`, exact: true }).getByRole("radio", { checked: true });
      assert.equal(await choice.innerText(), preferences[key], `${title} ${label}`);
      assert.equal(await choice.isDisabled(), true);
    }
  }
  const linked = frame.getByRole("switch", { name: "Same units as paths", exact: true });
  assert.equal(await linked.getAttribute("aria-checked"), String(robotUnits === "editor"));
  assert.equal(await linked.isDisabled(), true);
  await frame.getByRole("tab", { name: "General", exact: true }).click();
  const names = frame.getByRole("switch", { name: "Simple names", exact: true });
  assert.equal(await names.getAttribute("aria-checked"), String(simpleNames));
  assert.equal(await names.isDisabled(), true);
  await frame.getByRole("tab", { name: "Units", exact: true }).click();
}
