import assert from 'node:assert/strict';
import { mkdir } from 'node:fs/promises';
import { chromium } from 'playwright-core';

const browser = await chromium.launch({ executablePath: process.env.TEMPO_EDITOR_CHROMIUM_PATH, headless: true });
const errors = [];
const pictures = process.env.TEMPO_EDITOR_SCREENSHOTS;
if (pictures) await mkdir(pictures, { recursive: true });
try {
  const fresh = await browser.newPage({ viewport: { width: 1440, height: 960 } });
  fresh.on('pageerror', (error) => errors.push(error.message));
  await fresh.goto(process.env.TEMPO_EDITOR_URL ?? 'http://127.0.0.1:1437');
  await fresh.getByRole('button', { name: 'Settings', exact: true }).click();
  await fresh.getByRole('tab', { name: 'Units', exact: true }).click();
  const paths = fresh.getByRole('region', { name: 'Paths and field', exact: true });
  for (const [quantity, unit] of Object.entries({ Length: 'm', Speed: 'm/s', Acceleration: 'm/s²', Mass: 'kg', Rotation: 'rad' })) {
    const selected = paths.getByRole('radiogroup', { name: `${quantity} units`, exact: true }).getByRole('radio', { checked: true });
    assert.equal(await selected.textContent(), unit);
  }
  const robotUnits = fresh.getByRole('region', { name: 'Robot configuration', exact: true });
  assert.equal(await robotUnits.getByRole('switch', { name: 'Same units as paths' }).getAttribute('aria-checked'), 'true');
  assert.equal(await robotUnits.getByRole('radiogroup', { name: 'Rotational inertia units' }).getByRole('radio', { checked: true }).textContent(), 'kg·m²');
  assert.equal(await paths.getByText('Rotational inertia').count(), 0);
  await fresh.getByRole('region', { name: 'Units', exact: true }).scrollIntoViewIfNeeded();
  if (pictures) await fresh.screenshot({ path: `${pictures}/si-defaults.png` });
  await fresh.close();
  for (const width of [1440, 700, 560, 559, 320]) {
    const page = await browser.newPage({ viewport: { width, height: 960 } });
    page.on('pageerror', (error) => errors.push(error.message));
    await page.addInitScript(() => { if (!localStorage.getItem('tempo.settings.v2')) localStorage.setItem('tempo.settings.v2', JSON.stringify({
      tourSeen: true, units: 'in', angularUnit: 'deg', massUnit: 'kg', robotUnits: 'editor',
    })); });
    await page.goto(process.env.TEMPO_EDITOR_URL ?? 'http://127.0.0.1:1437');
    await page.getByTestId('home-screen').waitFor();
    await page.getByRole('button', { name: 'Settings', exact: true }).click();
    await page.getByRole('tab', { name: 'Units', exact: true }).click();
    const units = page.getByRole('region', { name: 'Units', exact: true });
    const editor = units.getByRole('region', { name: 'Paths and field', exact: true });
    const robot = units.getByRole('region', { name: 'Robot configuration', exact: true });
    const settle = () => page.evaluate(async () => {
      await document.fonts.ready;
      await new Promise((resolve) => requestAnimationFrame(() => requestAnimationFrame(resolve)));
    });
    const screenshot = async (name) => {
      if (pictures && [1440, 700, 320].includes(width)) await page.screenshot({ path: `${pictures}/${name}-${width}.png` });
    };
    for (const linked of [true, false]) {
      if (!linked) {
        await robot.getByRole('switch', { name: 'Same units as paths' }).click();
        for (const name of ['m', 'lb', 'rad', 'lb·in²']) await robot.getByRole('radio', { name, exact: true }).click();
      }
      await units.scrollIntoViewIfNeeded();
      await settle();
      // the two groups stack, Robot configuration under Paths and field, and nothing scrolls sideways.
      const layout = await units.evaluate((section) => ({
        groups: [...section.querySelectorAll(':scope > .app-settings-section')].map((group) => group.getBoundingClientRect().toJSON()),
        overflowing: [...section.querySelectorAll('*')].filter((element) => element.clientWidth > 0 && element.scrollWidth > element.clientWidth + 1)
          .map((element) => `${element.tagName}.${element.className}`),
      }));
      assert.deepEqual(layout.overflowing, [], `Overflow at ${width}px, linked=${linked}`);
      const [top, bottom] = layout.groups;
      assert.ok(top.bottom <= bottom.top + 1, `Unit groups do not stack at ${width}px`);
      assert.ok(Math.abs(top.left - bottom.left) < 1);
      assert.equal(await editor.getByRole('radiogroup').count(), 5);
      // linked, Robot configuration lists only mass and rotational inertia, following the paths units.
      assert.equal(await robot.getByRole('radiogroup').count(), linked ? 2 : 6);
      for (const radio of await robot.getByRole('radio').all()) assert.equal(await radio.isDisabled(), linked);
      const state = linked ? 'linked' : 'custom';
      if (width < 700) await editor.getByRole('heading').scrollIntoViewIfNeeded();
      await screenshot(`after-${state}`);
      if (width < 700) {
        await robot.scrollIntoViewIfNeeded();
        await screenshot(`after-${state}-robot`);
      }
    }
    await page.getByRole('button', { name: 'Done', exact: true }).click();
    await page.locator('[data-nav="robot"]').click();
    const screen = page.getByTestId('robot-config');
    const baseline = await page.evaluate(async () => {
      const { useRobotStore } = await import('/src/features/robot/robotStore.ts');
      const { deriveConstraintDetails } = await import('/src/features/robot/deriveConstraints.ts');
      const config = useRobotStore.getState().config;
      return { config, inertia: deriveConstraintDetails(config).momentOfInertiaKgM2 };
    });
    const readInertia = async (unit, factor) => {
      const input = screen.getByLabel('Robot MOI', { exact: true });
      assert.ok((await input.locator('..').textContent()).includes(unit));
      const shown = await input.inputValue();
      const converted = baseline.inertia / factor;
      assert.match(shown, /^-?\d+(?:\.\d{1,3})?$/);
      assert.ok(shown.replace(/\D/g, '').replace(/^0+|0+$/g, '').length <= 6);
      assert.ok(Math.abs(Number(shown) - converted) <= 0.0005 + Math.abs(converted) * 5e-6);
      await input.focus();
      const tooltip = page.getByRole('tooltip');
      await tooltip.waitFor();
      assert.ok((await tooltip.locator('math').first().getAttribute('aria-label')).includes(unit.replace('²', '^2')));
      await page.keyboard.press('Escape');
      await input.blur();
    };
    await readInertia('lb·in²', 0.45359237 * 0.0254 ** 2);
    await screen.getByLabel('Robot MOI', { exact: true }).scrollIntoViewIfNeeded();
    await screenshot('after-robot-screen');
    assert.equal(await screen.getByRole('combobox', { name: 'Robot Configuration units', exact: true }).count(), 0);
    assert.deepEqual(await page.evaluate(async () => {
      const { useRobotStore } = await import('/src/features/robot/robotStore.ts');
      return useRobotStore.getState().config;
    }), baseline.config);
    const saved = await page.evaluate(() => JSON.parse(localStorage.getItem('tempo.settings.v2')));
    assert.equal(saved.units, 'in');
    assert.equal(saved.robotUnits.inertiaUnit, 'lb·in²');
    await page.reload();
    await page.getByTestId('robot-config').waitFor().catch(async (error) => {
      console.error({ width, errors, body: await page.locator('body').innerText() });
      if (pictures) await page.screenshot({ path: `${pictures}/failure-reload-${width}.png` });
      throw error;
    });
    await page.locator('[data-nav="home"]').click();
    await page.getByTestId('home-screen').waitFor();
    await page.getByRole('button', { name: 'Settings', exact: true }).click();
    await page.getByRole('tab', { name: 'Units', exact: true }).click();
    assert.equal(await robot.getByRole('radio', { name: 'lb·in²', exact: true }).getAttribute('aria-checked'), 'true');
    await page.close();
    console.log(`Units, storage and reload passed at ${width}px.`);
  }
  assert.deepEqual(errors, []);
  console.log('Units layout passed at 1440, 700, 560, 559 and 320px, linked and independent; MOI readouts, storage and reload passed.');
} finally {
  await browser.close();
}
