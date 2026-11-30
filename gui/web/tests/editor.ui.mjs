import assert from 'node:assert/strict';
import { mkdir } from 'node:fs/promises';
import { chromium } from 'playwright-core';

const browser = await chromium.launch({ executablePath: process.env.TEMPO_EDITOR_CHROMIUM_PATH, headless: true });
const page = await browser.newPage({ viewport: { width: 1440, height: 960 } });
const errors = [];
page.on('pageerror', (error) => errors.push(error.message));
const pictures = process.env.TEMPO_EDITOR_SCREENSHOTS;
const screenshot = async (name) => {
  if (!pictures) return;
  await mkdir(pictures, { recursive: true });
  await page.screenshot({ path: `${pictures}/${name}.png` });
};
const settle = () => page.evaluate(async () => {
  await document.fonts.ready;
  await new Promise((resolve) => requestAnimationFrame(() => requestAnimationFrame(resolve)));
});

const seed = () => page.evaluate(async () => {
  const { useProjectStore: projects } = await import('/src/workspace/projectStore.ts');
  const { useBindingsStore: bindings } = await import('/src/features/bindings/bindingsStore.ts');
  const { useSettingsStore: settings } = await import('/src/features/settings/settingsStore.ts');
  settings.getState().update({ units: 'm', homeLayout: 'together', showLearn: true });
  bindings.setState({ bindings: { version: 1, commands: [{ id: 'intake', label: 'Intake', name: 'Intake',
    effect: { kind: 'none' }, driveOwnership: 'none', codeRefs: { java: 'intakeCommand', python: 'intake_command', cpp: 'makeIntake' } }], sensors: [] } });
  projects.setState({ paths: { route: { id: 'route', name: 'Center run', createdAt: 0, updatedAt: 0,
    fieldLen: 16.541, fieldWid: 8.0693, maxV: 4, maxA: 3, maxC: 8,
    waypoints: [{ id: 'a', x: 1, y: 1, heading: { fixedRad: 0 } }, { id: 'b', x: 3, y: 2, heading: 'hold',
      events: [{ id: 'event', phase: 'during', name: 'Intake' }] }] } },
    autos: { demo: { id: 'demo', name: 'Center auto', createdAt: 0, updatedAt: 0,
      root: { id: 'root', kind: 'group', type: 'sequence', children: [
        { id: 'drive', kind: 'composer', composerId: 'route' },
        { id: 'command', kind: 'command', commandId: 'intake', estDurationS: 1 },
        { id: 'wait', kind: 'wait', seconds: 1 },
      ] } } } });
});

try {
  await page.goto(process.env.TEMPO_EDITOR_URL ?? 'http://127.0.0.1:1432');
  await page.getByTestId('home-screen').waitFor();
  for (const populated of [false, true]) {
    if (populated) await seed();
    for (const width of [640, 960, 1440]) {
      await page.setViewportSize({ width, height: 960 });
      for (const homeLayout of ['together', 'tabs']) for (const showLearn of [true, false]) {
        await page.evaluate(async ({ homeLayout, showLearn }) => {
          const { useSettingsStore } = await import('/src/features/settings/settingsStore.ts');
          useSettingsStore.getState().update({ homeLayout, showLearn, showDonate: false });
        }, { homeLayout, showLearn });
        await settle();
        const { changed, link } = await page.evaluate(async () => {
          const { useSettingsStore } = await import('/src/features/settings/settingsStore.ts');
          const boxes = [...document.querySelectorAll('[data-testid="home-screen"], [data-testid="home-screen"] *')]
            .map((element) => ({ element, box: element.getBoundingClientRect().toJSON() }));
          const changed = [];
          let link;
          for (const showDonate of [true, false]) {
            useSettingsStore.getState().update({ showDonate });
            await new Promise((resolve) => requestAnimationFrame(() => requestAnimationFrame(resolve)));
            changed.push(...boxes.filter(({ element, box }) => JSON.stringify(element.getBoundingClientRect().toJSON()) !== JSON.stringify(box))
              .map(({ element }) => `${showDonate}: ${element.tagName}.${element.className}`));
            if (showDonate) link = document.querySelector('.app-footer__donate')?.getBoundingClientRect().toJSON();
          }
          return { changed, link };
        });
        assert.deepEqual(changed, [], `Donate changed layout at ${width}px, ${homeLayout}, Learn=${showLearn}, populated=${populated}`);
        // the link sits in the footer's left cell, which collapses under 900px.
        assert.ok(link && (width < 900 || (link.x <= 24 && 960 - link.y - link.height <= 16)));
      }
    }
    await page.evaluate(async () => {
      const { useSettingsStore } = await import('/src/features/settings/settingsStore.ts');
      useSettingsStore.getState().update({ homeLayout: 'together', showLearn: true, showDonate: true });
    });
    await settle();
    await screenshot(populated ? 'after-home-populated' : 'after-home');
  }
  await page.evaluate(async () => {
    const { useEditorStore } = await import('/src/features/paths/pathEditorStore.ts');
    useEditorStore.getState().setScreen({ view: 'auto', id: 'demo' });
  });
  await page.getByTestId('auto-builder').waitFor();
  const step = page.getByTestId('step-graph').getByRole('button', { name: /^Step 1/ });
  await step.click();
  await page.getByRole('button', { name: 'Edit path here', exact: true }).click();
  await page.getByTestId('auto-path-field').waitFor();
  await page.getByRole('option', { name: 'Waypoint 1', exact: true }).click();
  await page.getByLabel('waypoint x', { exact: true }).fill('3.2');
  await page.getByRole('button', { name: 'Done', exact: true }).click();
  assert.equal(await page.getByTestId('auto-path-field').count(), 0);
  assert.equal(await step.getAttribute('aria-pressed'), 'true');
  await page.getByRole('button', { name: 'Edit path here', exact: true }).click();
  await page.getByRole('option', { name: 'Waypoint 1', exact: true }).click();
  assert.equal(Number(await page.getByLabel('waypoint x', { exact: true }).inputValue()), 3.2);
  await page.getByLabel('waypoint x', { exact: true }).fill('3');
  await page.keyboard.press('Escape');
  assert.equal(await page.getByTestId('auto-path-field').count(), 0);
  await page.getByRole('button', { name: 'Play auto', exact: true }).click();
  await page.getByRole('button', { name: 'Pause auto', exact: true }).click();
  assert.equal(await page.getByTestId('auto-canvas').count(), 1);
  assert.equal(await page.getByTestId('field-canvas').count(), 0);
  await page.getByRole('button', { name: 'Edit path here', exact: true }).click();
  await page.getByRole('option', { name: 'Waypoint 1', exact: true }).click();
  await settle();
  await screenshot('after-auto-edit');
  await page.getByRole('button', { name: 'Done', exact: true }).click();
  await page.getByRole('button', { name: 'Play auto', exact: true }).click();
  await page.waitForTimeout(80);
  await screenshot('after-auto-flash');
  await page.getByRole('button', { name: 'Pause auto', exact: true }).click();
  await page.getByRole('button', { name: 'Open path', exact: true }).click();
  await page.getByTestId('path-canvas').waitFor();
  await page.getByRole('button', { name: 'play', exact: true }).click();
  await page.waitForTimeout(80);
  await screenshot('after-path-flash');
  await page.getByRole('button', { name: 'pause', exact: true }).click();
  await page.locator('[data-nav="autos"]').click();
  await page.getByTestId('auto-canvas').waitFor();
  assert.equal(await page.getByTestId('auto-canvas').count(), 1);
  assert.equal(await step.getAttribute('aria-pressed'), 'true');
  assert.deepEqual(errors, []);
  console.log('Editor browser checks passed: 24 donation layout combinations in both toggle directions and edit/play/exit round trips.');
} finally {
  await browser.close();
}
