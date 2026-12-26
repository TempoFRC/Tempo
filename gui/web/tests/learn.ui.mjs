import { chromium } from 'playwright-core';

const browser = await chromium.launch({ executablePath: process.env.TEMPO_EDITOR_CHROMIUM_PATH });
const origin = process.env.TEMPO_EDITOR_URL ?? 'http://127.0.0.1:1432';
const practiceFrame = (page) => page.frameLocator('iframe[title="Tempo practice lessons"]');
const practiceStep = (frame, step) => frame.locator(`[data-step="${step}"]`).waitFor();
const focused = (locator) => locator.and(locator.page().locator(':focus')).waitFor();

try {
  for (const width of [390, 1280]) {
    const page = await browser.newPage({ viewport: { width, height: 844 } });
    page.setDefaultTimeout(9000);
    await page.goto(origin);
    const learn = page.getByRole('button', { name: 'Learn', exact: true });
    await learn.click();
    const frame = practiceFrame(page);
    const start = frame.getByRole('button', { name: 'Start here: First motion' });
    await start.waitFor();
    await frame.getByRole('button', { name: 'Download practice' }).click({ trial: true });
    await frame.getByRole('button', { name: 'Restore practice' }).click({ trial: true });
    await frame.getByRole('button', { name: 'Back to Tempo' }).click();
    await learn.waitFor();
    await focused(learn);
    await page.getByRole('button', { name: 'new path', exact: true }).click();
    await page.locator('input:focus').press('Enter');
    await page.getByRole('button', { name: 'Open New Path', exact: true }).click();

    const help = page.getByRole('button', { name: 'Help', exact: true });
    const openHelp = () => help.press('Enter');
    await openHelp();
    await page.getByRole('menuitem', { name: 'Keyboard shortcuts' }).click();
    await page.getByRole('tab', { name: 'Shortcuts' }).waitFor();
    await page.keyboard.press('Escape');
    await openHelp();
    await page.getByRole('menuitem', { name: 'Docs', exact: true }).waitFor();
    await page.getByRole('menuitem', { name: 'Interactive lessons' }).press('Enter');

    await start.waitFor();
    await frame.locator(':focus').filter({ hasText: 'Start here: First motion' }).waitFor();
    await start.press('Enter');
    await practiceStep(frame, 'open-tutorial-route');
    await frame.getByRole('button', { name: 'Open Across field', exact: true }).click();
    await practiceStep(frame, 'play-route');
    await frame.getByRole('button', { name: 'Reset lesson', exact: true }).click();
    await frame.getByRole('dialog', { name: 'Reset lesson?' }).getByRole('button', { name: 'Cancel' }).click();
    await practiceStep(frame, 'play-route');
    await frame.getByRole('button', { name: 'Lessons', exact: true }).click();
    await frame.getByRole('button', { name: 'Resume: First motion', exact: true }).click();
    await practiceStep(frame, 'play-route');
    if (await frame.getByRole('button', { name: 'Open Across field', exact: true }).isVisible()) {
      await frame.getByRole('button', { name: 'Open Across field', exact: true }).click();
    }
    await frame.getByRole('button', { name: 'play', exact: true }).click();
    await practiceStep(frame, 'pause');
    await frame.getByRole('button', { name: 'pause', exact: true }).click();
    await practiceStep(frame, 'select-leg');
    await frame.getByTestId('leg-bar-1').click();
    await frame.getByRole('button', { name: 'Finish lesson', exact: true }).click();
    await frame.getByRole('heading', { name: 'Lesson complete' }).waitFor();
    if (width === 1280) {
      await frame.getByRole('button', { name: 'Next lesson', exact: true }).click();
      await frame.locator('[data-lesson="draw-route"]').waitFor();
      await frame.getByRole('button', { name: 'Exit lesson', exact: true }).click();
    } else {
      await frame.getByRole('button', { name: 'Back to your project', exact: true }).click();
    }
    await help.waitFor();
    await page.getByRole('heading', { name: 'New Path', exact: true }).waitFor();
    await focused(help);
    await page.close();
  }

  const page = await browser.newPage();
  const practiceUrl = (url) => url.searchParams.get('practice') === '1';
  const abortPractice = (route) => route.abort();
  await page.route(practiceUrl, abortPractice);
  await page.goto(origin);
  await page.getByRole('button', { name: 'Learn', exact: true }).click();
  await page.getByRole('alert').filter({ hasText: 'The practice editor could not load.' }).waitFor({ timeout: 14000 });
  await page.unroute(practiceUrl, abortPractice);
  await page.getByRole('button', { name: 'Retry', exact: true }).click();
  await practiceFrame(page).getByRole('button', { name: 'Start here: First motion' }).waitFor();
  console.log('Learn browser checks passed: narrow and wide navigation, progress, project and focus return, and iframe Retry.');
} finally {
  await browser.close();
}
