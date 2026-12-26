import assert from 'node:assert/strict';
import { before, after, describe, test as subtest } from 'node:test';
import { createServer } from 'node:http';
import { readFile, readdir, stat } from 'node:fs/promises';
import { availableParallelism } from 'node:os';
import { resolve, extname, sep } from 'node:path';
import { fileURLToPath } from 'node:url';
import { chromium } from 'playwright';

// Every test owns a browser context, so the suite at the end of the file runs
// them concurrently; test() here only records them.
const registered = [];
const test = (...args) => registered.push(args);

const dist = fileURLToPath(new URL('../dist/', import.meta.url));
const mime = {
  '.html': 'text/html; charset=utf-8', '.js': 'text/javascript', '.css': 'text/css',
  '.json': 'application/json', '.svg': 'image/svg+xml', '.wasm': 'application/wasm',
  '.woff2': 'font/woff2', '.png': 'image/png', '.jpg': 'image/jpeg',
};
let browser;
let server;
let origin;

before(async () => {
  await stat(resolve(dist, 'index.html'));
  server = createServer(async (request, response) => {
    try {
      const pathname = decodeURIComponent(new URL(request.url, 'http://localhost').pathname);
      let path = resolve(dist, `.${pathname}`);
      if (path !== resolve(dist) && !path.startsWith(resolve(dist) + sep)) {
        response.writeHead(403).end();
        return;
      }
      if ((await stat(path)).isDirectory()) path = resolve(path, 'index.html');
      const body = await readFile(path);
      response.writeHead(200, { 'Content-Type': mime[extname(path)] ?? 'application/octet-stream' });
      response.end(body);
    } catch { response.writeHead(404).end(); }
  });
  await new Promise((resolve) => server.listen(0, '127.0.0.1', resolve));
  origin = `http://127.0.0.1:${server.address().port}`;
  browser = await chromium.launch({
    headless: true,
    executablePath: process.env.TEMPO_DOCS_CHROMIUM_PATH || undefined,
  });
});

after(async () => {
  await browser?.close();
  if (server) await new Promise((resolve) => server.close(resolve));
});

async function pageFor(t, path, options = {}) {
  const context = await browser.newContext(options);
  context.setDefaultTimeout(10000);
  t.after(() => context.close());
  const page = await context.newPage();
  const errors = [];
  page.on('pageerror', (error) => errors.push(error.message));
  t.after(() => assert.deepEqual(errors, [], 'no uncaught browser errors'));
  await page.goto(origin + path);
  await page.evaluate(() => document.fonts.ready);
  return page;
}

// Every language group shows one pane: the chosen language's, or its first
// pane when it has none. Its selected tab and focus target agree with it.
async function checkTabs(page, language) {
  const groups = await page.locator('.tabs[data-kind="lang"]').evaluateAll((elements, language) =>
    elements.filter((element) => element.offsetParent !== null).map((element) => {
      const tabs = [...element.querySelectorAll(':scope > .tabs-row > .tabs-list > .tab')];
      const expected = tabs.find((tab) => tab.dataset.tab === language) ?? tabs[0];
      const selected = tabs.filter((tab) => tab.getAttribute('aria-selected') === 'true');
      const focusable = tabs.filter((tab) => tab.tabIndex === 0);
      const visible = [...element.querySelectorAll(':scope > .tab-pane')].filter((pane) => pane.offsetParent !== null);
      return selected.length === 1 && selected[0] === expected && focusable.length === 1 && focusable[0] === expected
        && visible.length === 1 && visible[0].dataset.pane === expected.dataset.tab;
    }), language);
  assert.ok(groups.length > 0, 'page contains language groups');
  assert.ok(groups.every(Boolean), 'selected tab, focus target and visible pane agree');
}

const chapters = ['Getting started', 'Robot code', "Tempo's GUI", 'Robot and field', 'Test and tune', 'Reference', 'Troubleshooting', 'Common error messages'];

test('the header carries the wordmark, a centered search button, the language switch, the year and GitHub', async (t) => {
  const page = await pageFor(t, '/getting-started/installation/', { viewport: { width: 1440, height: 900 } });
  const logo = page.locator('.wordmark');
  assert.deepEqual(await logo.evaluate((element) => [...element.children].map((child) => child.getAttribute('class') ?? child.tagName)),
    ['wordmark-name', 'svg', 'wordmark-docs']);
  assert.equal(await logo.locator('svg rect').count(), 3, 'the icon is the three bars, with no tile');
  assert.equal(await logo.locator('.wordmark-docs').evaluate((element) => getComputedStyle(element).textTransform), 'uppercase');
  const search = await page.locator('.search-trigger').boundingBox();
  assert.ok(Math.abs(search.x + search.width / 2 - 720) < 40, 'search sits in the middle of the header');
  assert.ok(search.width <= 561);
  assert.equal(await page.locator('.search-trigger').evaluate((element) => getComputedStyle(element).borderRadius), '5px');
  assert.deepEqual(await page.locator('.hdr .lang-switch button').allTextContents(), ['Java', 'Python', 'C++']);
  assert.deepEqual(await page.locator('.hdr .year-select option').allTextContents(), ['WPILib 2026', 'WPILib 2027']);
  const link = page.getByRole('link', { name: 'Tempo on GitHub (opens in a new tab)', exact: true });
  assert.equal(await link.getAttribute('href'), 'https://github.com/TempoFRC');
  const repoLinks = await page.locator('a[href*="github.com/TempoFRC/" i]')
    .evaluateAll((links) => links.map((anchor) => anchor.getAttribute('href')));
  assert.ok(repoLinks.every((href) => /^https:\/\/github\.com\/TempoFRC\/Tempo(?:[/#?]|$)/.test(href)),
    `only the public repository is linked: ${repoLinks.join(', ')}`);
  assert.equal(await page.locator('header a[href="https://gui.tempofrc.com"]').count(), 0, 'the header carries no GUI link');
});

test('the book lists every chapter numbered, marks the current page and brings it into view', async (t) => {
  const page = await pageFor(t, '/reference/api/replanner/', { viewport: { width: 1440, height: 700 } });
  const book = page.locator('[data-book]');
  assert.deepEqual(await book.locator('.book-ch .book-label').allTextContents(), chapters);
  assert.deepEqual(await book.locator('.book-ch-num').allTextContents(), ['1.', '2.', '3.', '4.', '5.', '6.', '7.', '8.']);
  assert.equal((await book.locator('.book-intro').textContent()).trim(), 'Introduction');
  assert.deepEqual(await book.locator('.book-intro + .book-front').evaluateAll((rows) => rows.map((row) => [row.textContent.trim(), row.getAttribute('href')])),
    [['Why Tempo?', '/why-tempo/']], 'the front page sits under the Introduction with no number');
  assert.deepEqual(await book.locator('.book-chapter').first().locator('.book-group').allTextContents(), ['Write an auto in code']);
  assert.equal(await book.locator('.book-group').first().evaluate((element) => getComputedStyle(element).textAlign), 'right');
  assert.deepEqual(await book.locator('.book-chapter').first().locator('.book-num').allTextContents(), ['1.1', '1.2', '1.3', '1.4']);
  const current = book.locator('[aria-current="page"]');
  assert.equal(await current.count(), 1);
  assert.equal(await current.getAttribute('href'), '/reference/api/replanner/');
  assert.equal(await current.locator('svg rect').count(), 3, 'the current row ends with the Tempo icon');
  assert.ok(await current.evaluate((element) => {
    const row = element.getBoundingClientRect();
    const box = element.closest('.shell-sidebar').getBoundingClientRect();
    return row.top >= box.top && row.bottom <= box.bottom;
  }), 'the current row is scrolled into view');
  assert.equal(await page.evaluate(() => window.scrollY), 0);
  const cross = book.locator('.book-cross');
  assert.equal(await cross.getAttribute('href'), '/contributing/', 'the book ends with the way into the Contributing book');
  assert.equal(await book.locator('a[href^="/contributing/"]').count(), 1, 'contributor guides are not listed in the user book');
  await page.goto(origin + '/troubleshooting/');
  assert.equal(await page.locator('.book-ch[aria-current="page"] .book-label').textContent(), 'Troubleshooting', 'a one-page chapter is its own row');
});

test('the book keeps its scroll position from page to page', async (t) => {
  const page = await pageFor(t, '/getting-started/installation/', { viewport: { width: 1280, height: 600 } });
  const sidebar = page.locator('.shell-sidebar');
  await sidebar.evaluate((element) => { element.scrollTop = 600; });
  const position = await sidebar.evaluate((element) => element.scrollTop);
  await page.locator('[data-book] a', { hasText: 'Mecanum drive' }).click();
  await page.waitForURL(/\/robot-code\/mecanum-drive\/$/);
  assert.equal(await sidebar.evaluate((element) => element.scrollTop), position, 'a click lower in the list does not move it');
});

test('the filter narrows page titles, opens the first match and hands off to search', async (t) => {
  const page = await pageFor(t, '/getting-started/installation/', { viewport: { width: 1280, height: 900 } });
  await page.keyboard.press('/');
  const filter = page.locator('[data-book-filter]');
  assert.ok(await filter.evaluate((element) => document.activeElement === element), '/ focuses the filter');
  await page.keyboard.type('rot');
  const visible = () => page.locator('.book-page:visible .book-label').allTextContents();
  assert.deepEqual(await visible(), ['Rotation', 'Rotation targeting']);
  assert.deepEqual(await page.locator('.book-page:visible mark').allTextContents(), ['Rot', 'Rot']);
  assert.deepEqual(await page.locator('.book-group:visible').allTextContents(), ['Plan a route', 'Routes']);
  await page.keyboard.press('Enter');
  await page.waitForURL(/\/robot-code\/headings\/$/);
  await filter.fill('game packs');
  assert.deepEqual(await visible(), ['Game packs in the GUI', 'Game packs on the robot']);
  await filter.fill('replanning');
  assert.deepEqual(await visible(), ['Replanning on a route', 'Replanning settings']);
  await filter.fill('zzzz');
  assert.ok(await page.locator('[data-book-empty]').isVisible());
  await page.getByRole('button', { name: 'Search the full text' }).click();
  const input = page.locator('[data-search-input]');
  await page.waitForFunction(() => document.querySelector('[data-search-input]').value === 'zzzz');
  await page.keyboard.press('Escape');
  await filter.fill('rot');
  await filter.press('Escape');
  assert.equal(await filter.inputValue(), '');
  assert.ok((await visible()).length > 50);
});

test('the phone menu opens the book, carries the language controls, and closes', async (t) => {
  const page = await pageFor(t, '/getting-started/installation/', { viewport: { width: 390, height: 844 }, isMobile: true, hasTouch: true });
  const menu = page.locator('.menu-btn');
  assert.equal(await page.locator('.shell-sidebar').isVisible(), false);
  assert.equal(await page.locator('.hdr .lang-switch').isVisible(), false);
  await menu.click();
  assert.equal(await menu.getAttribute('aria-expanded'), 'true');
  assert.ok(await page.locator('.book-menu-controls .lang-switch').isVisible());
  await page.locator('.book-menu-controls').getByRole('button', { name: 'C++', exact: true }).click();
  assert.equal(await page.evaluate(() => document.documentElement.dataset.lang), 'cpp');
  await page.keyboard.press('Escape');
  assert.equal(await menu.getAttribute('aria-expanded'), 'false');
  assert.ok(await menu.evaluate((button) => document.activeElement === button));
  await menu.click();
  await page.locator('[data-book] a', { hasText: 'Replanner' }).click();
  await page.waitForURL(/\/reference\/api\/replanner\/$/);
  assert.equal((await page.locator('main h1').textContent()).replace(/\s+/g, ' ').trim(), '6.30 Replanner');
  assert.equal(await page.locator('.shell-sidebar').isVisible(), false);
  await page.locator('.search-trigger').click();
  await page.locator('[data-search-input]').waitFor({ state: 'visible' });
  const layout = await page.locator('#search-palette').evaluate((element) => ({ width: element.clientWidth, scroll: element.scrollWidth }));
  assert.ok(layout.scroll <= layout.width + 1, 'the palette fits a phone');
});

test('a swipe on a phone opens and closes the menu, and a code block keeps its own swipe', async (t) => {
  const page = await pageFor(t, '/getting-started/installation/', { viewport: { width: 390, height: 844 }, isMobile: true, hasTouch: true });
  const menu = page.locator('.menu-btn');
  const swipe = (selector, dx, dy = 0) => page.evaluate(([selector, dx, dy]) => {
    const target = document.querySelector(selector);
    const touch = (x, y) => new Touch({ identifier: 1, target, clientX: x, clientY: y });
    const fire = (type, x, y, down) => target.dispatchEvent(new TouchEvent(type, {
      bubbles: true, touches: down ? [touch(x, y)] : [], changedTouches: [touch(x, y)],
    }));
    const x = dx > 0 ? 40 : 340;
    fire('touchstart', x, 300, true);
    fire('touchmove', x + dx / 2, 300 + dy / 2, true);
    fire('touchend', x + dx, 300 + dy, false);
  }, [selector, dx, dy]);
  await swipe('main h1', 120, 200);
  assert.equal(await menu.getAttribute('aria-expanded'), 'false', 'a mostly vertical drag is a scroll');
  await swipe('main h1', 30);
  assert.equal(await menu.getAttribute('aria-expanded'), 'false', 'a short drag is not a swipe');
  await swipe('main h1', -120);
  assert.equal(await menu.getAttribute('aria-expanded'), 'false', 'a swipe left on the page does nothing');
  await page.locator('main pre').first().evaluate((pre) => { pre.style.overflowX = 'auto'; pre.style.width = '100px'; pre.style.whiteSpace = 'pre'; });
  await swipe('main pre', 120);
  assert.equal(await menu.getAttribute('aria-expanded'), 'false', 'a block that scrolls sideways keeps the swipe');
  await swipe('main h1', 120);
  assert.equal(await menu.getAttribute('aria-expanded'), 'true');
  assert.ok(await page.locator('.shell-sidebar').isVisible());
  await swipe('.shell-sidebar', -120);
  assert.equal(await menu.getAttribute('aria-expanded'), 'false');
});

test('a phone reads pages at body-text size with nothing wider than the screen', async (t) => {
  const width = 360;
  const page = await pageFor(t, '/getting-started/installation/', { viewport: { width, height: 740 }, isMobile: true, hasTouch: true });
  const fits = () => page.evaluate(() => document.documentElement.scrollWidth);
  assert.ok(await fits() <= width, 'the installation page, with two tab groups in one row, fits');
  const drawn = await page.locator('main .doc-body p').first().evaluate((p) => parseFloat(getComputedStyle(p).fontSize) * Number(getComputedStyle(p.closest('main')).zoom));
  assert.ok(drawn >= 15, `body text is drawn at ${drawn}px`);
  await page.locator('.menu-btn').click();
  assert.equal(await page.locator('.book-filter input').evaluate((input) => getComputedStyle(input).fontSize), '16px', 'focusing the filter does not zoom the page on iOS');
  await page.goto(new URL('/reference/api/tempo-config/', page.url()).href);
  assert.ok(await fits() <= width, 'a page of four-column tables fits');
  const cell = page.locator('.table-wrap td code', { hasText: 'obstacle_margin(m)' }).first();
  const lines = await cell.evaluate((code) => code.getClientRects().length);
  assert.equal(lines, 1, 'a name in a narrow column stays on one line');
  const frame = await cell.evaluate((code) => { const wrap = code.closest('.table-wrap'); return wrap.scrollWidth > wrap.clientWidth; });
  assert.ok(frame, 'the table scrolls in its frame');
});

test('a page shows breadcrumbs, its numbered title, no description and the zoom control', async (t) => {
  const page = await pageFor(t, '/getting-started/first-auto/', { viewport: { width: 1440, height: 900 } });
  assert.deepEqual(await page.locator('.crumbs a').allTextContents(), ['Docs', '1 Getting started', 'Write an auto in code']);
  assert.equal((await page.locator('main h1').textContent()).replace(/\s+/g, ' ').trim(), '1.4 Write the first auto');
  const [num, title] = await page.locator('main h1 > span').evaluateAll((spans) => spans.map((span) => {
    const style = getComputedStyle(span);
    return `${style.fontSize} ${style.fontWeight}`;
  }));
  assert.equal(num, title, 'the number reads in the title\'s type');
  assert.deepEqual(await page.locator('.badge').allTextContents(), ['WPILib 2026 and 2027', 'Teaching field: REEFSCAPE 2025']);
  const description = (await readFile(new URL('../src/content/docs/getting-started/first-auto.mdx', import.meta.url), 'utf8')).match(/^description: (.+)$/m)[1];
  assert.ok(!(await page.locator('main').innerText()).includes(description), 'the description stays out of the page');
  const zoom = page.locator('[data-zoom-select]');
  const top = await page.locator('.crumbs').boundingBox();
  await zoom.selectOption('125');
  assert.equal(await page.locator('.doc-column > main').evaluate((element) => getComputedStyle(element).zoom), '1.375');
  await page.reload();
  assert.equal(await zoom.inputValue(), '125');
  assert.equal(await page.locator('.doc-column > main').evaluate((element) => getComputedStyle(element).zoom), '1.375');
  await zoom.selectOption('100');
  assert.deepEqual(await page.locator('.crumbs').boundingBox(), top, 'the zoom control takes no height');
});

test('the right rail lists the sections with a number column, follows the scroll and shows the first-auto path', async (t) => {
  const page = await pageFor(t, '/getting-started/installation/', { viewport: { width: 1440, height: 900 } });
  const toc = page.locator('.toc');
  assert.deepEqual(await toc.locator('.rail-n').allTextContents(), ['1.', '2.', '2b.', '3.', '', '']);
  assert.deepEqual(await toc.locator('.rail-item > span:last-child').allTextContents(),
    ['Requirements', 'Install Tempo', 'Offline install', 'Verify', 'GUI downloads', 'If it fails\u2026'],
    'markdown typography turns the three periods into an ellipsis');
  await page.evaluate(() => window.scrollBy(0, document.getElementById('2-install-tempo').getBoundingClientRect().top - 100));
  await page.waitForFunction(() => document.querySelector('.toc .rail-item.active')?.hash === '#2-install-tempo');
  await page.evaluate(() => window.scrollTo(0, document.documentElement.scrollHeight));
  await page.waitForFunction(() => document.querySelector('.toc .rail-item.active')?.hash === '#if-it-fails');
  const path = page.locator('.path');
  assert.equal(await path.locator('.rail-title').textContent(), 'Write an auto in code');
  assert.equal(await path.locator('.path-pos').textContent(), '1 of 4');
  assert.equal(await path.locator('[aria-current="step"]').textContent(), '1.Installation');
  assert.ok((await path.boundingBox()).y > (await toc.boundingBox()).y, 'the path sits below On this page');
  await page.setViewportSize({ width: 1100, height: 900 });
  assert.equal(await page.locator('.rail').isVisible(), false, 'the rail leaves narrow windows');
  await page.goto(origin + '/reference/api/composer/');
  await page.setViewportSize({ width: 1440, height: 900 });
  assert.equal(await page.locator('.path').count(), 0);
});

test('step headings set their number apart in the heading\'s type', async (t) => {
  const page = await pageFor(t, '/getting-started/installation/');
  const heading = page.locator('h2[id="2-install-tempo"]');
  assert.equal(await heading.locator('.h-num').textContent(), '2.');
  assert.equal(await heading.locator('.h-num').evaluate((element) => getComputedStyle(element).fontSize), '17.5px');
});

test('previous and next follow the book, with arrow keys', async (t) => {
  const page = await pageFor(t, '/getting-started/installation/', { viewport: { width: 1280, height: 900 } });
  assert.equal(await page.locator('.pn a[rel="prev"]').getAttribute('href'), '/why-tempo/');
  const next = page.locator('.pn a[rel="next"]');
  assert.equal(await next.getAttribute('href'), '/getting-started/robot-setup/');
  assert.match(await next.innerText(), /1\.2\s+Configure the robot/);
  assert.equal(await next.locator('.pn-key').getAttribute('title'), 'Press → for the next page');
  const row = await page.locator('.pn').boundingBox();
  const link = await next.boundingBox();
  assert.ok(link.width < row.width / 2, 'a link is only as wide as its text');
  await page.keyboard.press('ArrowRight');
  await page.waitForURL(/\/getting-started\/robot-setup\/$/);
  await page.keyboard.press('ArrowLeft');
  await page.waitForURL(/\/getting-started\/installation\/$/);
  await page.goto(origin + '/reference/api/replanner/');
  assert.equal(await page.locator('.pn a[rel="prev"]').getAttribute('href'), '/reference/api/path-follower/');
  assert.equal(await page.locator('.pn a[rel="next"]').getAttribute('href'), '/reference/api/tempo-auto/');
  await page.goto(origin + '/');
  assert.equal(await page.locator('.pn a[rel="next"]').getAttribute('href'), '/why-tempo/', 'the Introduction leads to the front page');
  await page.goto(origin + '/why-tempo/');
  assert.equal(await page.locator('.pn a[rel="prev"]').getAttribute('href'), '/');
  assert.equal(await page.locator('.pn a[rel="next"]').getAttribute('href'), '/getting-started/installation/', 'the front page leads to the first chapter');
  await page.goto(origin + '/getting-started/first-auto/');
  await page.locator('.pn a[rel="next"]').click();
  await page.waitForURL(origin + '/robot-code/writing-routines/');
  assert.equal(await page.locator('.pn a[rel="prev"]').getAttribute('href'), '/getting-started/first-auto/');
});

test('the Introduction opens with the hero, the example and the topic index', async (t) => {
  const viewport = { width: 1440, height: 900 };
  const page = await pageFor(t, '/', { viewport });
  assert.equal(await page.title(), 'Tempo documentation');
  assert.equal(await page.locator('.crumbs, .rail').count(), 0, 'no breadcrumbs and no rail');
  assert.equal(await page.locator('.book-intro').getAttribute('aria-current'), 'page');
  const hero = page.locator('.hero');
  assert.equal((await hero.locator('h1').innerText()).trim(), 'Tempo');
  assert.equal((await hero.locator('.hero-summary').textContent()).replace(/\s+/g, ' ').trim(), 'Path planning for FRC, built on replanning. Java · Python · C++');
  const actions = hero.locator('.hero-actions a');
  assert.deepEqual(await actions.evaluateAll((links) => links.map((link) => [link.textContent.trim(), link.getAttribute('href')])),
    [['Install the robot library', '/getting-started/installation/'], ["Build an auto in Tempo's GUI", '/gui/build-an-auto/'], ["Open Tempo's GUI ↗", 'https://gui.tempofrc.com']]);
  for (const action of await actions.all()) assert.ok((await action.boundingBox()).y < viewport.height * 0.67, 'actions appear before scrolling');
  const shot = hero.locator('img');
  assert.equal(await shot.getAttribute('fetchpriority'), 'high');
  assert.equal(await shot.getAttribute('loading'), 'eager');
  await hero.getByRole('button', { name: 'Python', exact: true }).click();
  assert.equal(await page.evaluate(() => document.documentElement.dataset.lang), 'python');
  await page.mouse.move(0, 0);
  await page.waitForFunction(() => getComputedStyle(document.querySelector('.hero-langs [data-set-lang="python"]')).color === 'rgb(255, 197, 68)');
  const intro = page.locator('.home-example-steps');
  assert.equal(await intro.locator('a[href*="reefscape-2025-pack"]').count(), 1, 'the example links its teaching field');
  assert.equal(await intro.locator('a[href="/getting-started/first-auto/"]').count(), 1, 'the example links the runnable guide');
  const example = page.locator('.home-example .tabs-code');
  const introBox = await intro.boundingBox();
  const exampleBox = await example.boundingBox();
  assert.ok(exampleBox.x >= introBox.x + introBox.width, 'wide screens set the code beside its description');
  const calls = {
    java: ['Composer', '.startAt(', '.resetOdometry(', '.originAlliance(', '.speed(', '.to(', '.runAfter('],
    python: ['Composer', '.start_at(', '.reset_odometry(', '.origin_alliance(', '.speed(', '.to(', '.run_after('],
    cpp: ['Composer', '::start_at(', '.reset_odometry(', '.origin_alliance(', '.speed(', '.to(', '.run_after('],
  };
  for (const [lang, label] of [['java', 'Java'], ['python', 'Python'], ['cpp', 'C++']]) {
    await example.getByRole('tab', { name: label, exact: true }).click();
    const pre = example.locator(`.tab-pane[data-pane="${lang}"] pre`);
    const code = await pre.textContent();
    let from = code.indexOf(' = ');
    for (const call of calls[lang]) {
      const at = code.indexOf(call, from);
      assert.ok(at > from, `${lang}: ${call} follows the step before it`);
      from = at;
    }
    const { scrollWidth, clientWidth } = await pre.evaluate((element) => ({ scrollWidth: element.scrollWidth, clientWidth: element.clientWidth }));
    assert.ok(scrollWidth <= clientWidth, `${lang}: every line of the example fits the panel`);
  }
  assert.deepEqual(await page.locator('.topic-title').allTextContents(), ['Plan a route', 'Run commands', 'Run an auto', 'Test and fix']);
  const topics = page.locator('.topic-row');
  assert.deepEqual(await topics.evaluateAll((rows) => rows.map((row) => row.getAttribute('href'))), [
    '/robot-code/writing-routines/', '/robot-code/headings/', '/robot-code/stay-within/', '/robot-code/terrain/',
    '/robot-code/hooks-and-triggers/', '/robot-code/conditions/', '/robot-code/arrive-with/',
    '/robot-code/setlists/', '/robot-code/auto-chooser/', '/concepts/alliance-flip/', '/concepts/replanning/',
    '/robot-code/testing-autos/', '/reference/api/composer/', '/error-messages/', '/troubleshooting/',
  ]);
  assert.match(await topics.first().innerText(), /Add waypoints\s+Routes & waypoints →/);
  assert.equal(await topics.filter({ hasText: 'console error' }).getAttribute('href'), '/error-messages/');
});

test('language tabs follow the header, use roving focus, keep the clicked block in place and persist', async (t) => {
  const page = await pageFor(t, '/reference/api/tempo-config/', { viewport: { width: 1280, height: 900 } });
  await checkTabs(page, 'java');
  await page.locator('.hdr').getByRole('button', { name: 'C++', exact: true }).click();
  await checkTabs(page, 'cpp');
  assert.equal(await page.locator('.hdr [data-set-lang="cpp"]').getAttribute('aria-pressed'), 'true');
  await page.locator('.hdr').getByRole('button', { name: 'Java', exact: true }).click();
  const group = page.locator('.tabs[data-kind="lang"]').nth(3);
  await group.scrollIntoViewIfNeeded();
  const before = (await group.boundingBox()).y;
  await group.getByRole('tab', { name: 'Java', exact: true }).focus();
  await page.keyboard.press('ArrowRight');
  await checkTabs(page, 'python');
  assert.ok(Math.abs((await group.boundingBox()).y - before) < 2, 'the clicked group stays where it was');
  assert.equal(await page.evaluate(() => document.activeElement?.textContent), 'Python');
  await page.keyboard.press('End');
  await checkTabs(page, 'cpp');
  await page.keyboard.press('ArrowRight');
  await checkTabs(page, 'java');
  await page.keyboard.press('Home');
  await checkTabs(page, 'java');
  await group.getByRole('tab', { name: 'Python', exact: true }).click();
  assert.equal(await page.evaluate(() => localStorage.getItem('tempo-docs-lang')), 'python');
  await page.goto(origin + '/getting-started/first-auto/');
  await checkTabs(page, 'python');
  await page.reload();
  await checkTabs(page, 'python');
});

test('the stored choices apply without the page script, so nothing shifts after it loads', async (t) => {
  const context = await browser.newContext();
  t.after(() => context.close());
  await context.addInitScript(() => {
    localStorage.setItem('tempo-docs-lang', 'cpp');
    localStorage.setItem('tempo-docs-year', '2027');
    localStorage.setItem('tempo-docs-zoom', '90');
  });
  const page = await context.newPage();
  await page.route(/\/_astro\/.*\.js$/, (route) => route.abort());
  await page.goto(origin + '/getting-started/installation/');
  const install = page.locator('h2[id="2-install-tempo"] ~ .tabs[data-kind="lang"]').first();
  assert.equal(await install.locator(':scope > .tab-pane:visible').getAttribute('data-pane'), 'cpp');
  assert.ok((await install.locator(':scope > .tab-pane:visible').innerText()).includes('Tempo-wpilib2027-beta1.json'));
  assert.equal(await page.locator('.hdr .year-select').inputValue(), '2027');
  assert.equal(await page.locator('[data-zoom-select]').inputValue(), '90');
  assert.equal(await page.locator('.hdr [data-set-lang="cpp"]').evaluate((element) => getComputedStyle(element).backgroundColor), 'rgb(255, 197, 68)');
});

test('year tabs follow the header select under their own key, and lift into a language row', async (t) => {
  const page = await pageFor(t, '/getting-started/installation/', { viewport: { width: 1280, height: 900 } });
  const install = page.locator('h2[id="2-install-tempo"] ~ .tabs[data-kind="lang"]').first();
  const row = install.locator(':scope > .tabs-row');
  assert.deepEqual(await row.locator('.tab:visible').allInnerTexts(), ['Java', 'Python', 'C++', 'WPILib 2026', 'WPILib 2027'],
    'the year tabs sit at the end of the language row');
  const nestedRows = await install.locator('.tabs[data-kind="year"] > .tabs-row').evaluateAll((rows) => rows.filter((r) => r.offsetParent !== null).length);
  assert.equal(nestedRows, 0, 'the nested year group draws no row of its own');
  const paneText = () => install.locator(':scope > .tab-pane:visible').innerText();
  for (const language of ['Java', 'C++']) {
    await row.getByRole('tab', { name: language, exact: true }).click();
    for (const [year, descriptors] of [['2026', ['Tempo.json']], ['2027', ['Tempo-wpilib2027-alpha6.json', 'Tempo-wpilib2027-alpha7.json', 'Tempo-wpilib2027-alpha8.json', 'Tempo-wpilib2027-beta1.json']]]) {
      await row.getByRole('tab', { name: `WPILib ${year}`, exact: true }).click();
      const text = await paneText();
      for (const descriptor of descriptors) assert.ok(text.includes(descriptor), `${language} ${year} names ${descriptor}`);
      assert.ok(text.includes('https://maven.tempofrc.com/'));
      assert.equal(await page.locator('.hdr .year-select').inputValue(), year, 'the header follows the tab');
    }
  }
  assert.equal(await page.evaluate(() => localStorage.getItem('tempo-docs-year')), '2027');
  await page.locator('.hdr .year-select').selectOption('2026');
  assert.equal(await page.evaluate(() => document.documentElement.dataset.year), '2026');
  await row.getByRole('tab', { name: 'Python', exact: true }).click();
  assert.ok(!(await paneText()).includes('Manage Vendor Libraries'), 'Python readers see only the RobotPy steps');
  assert.deepEqual(await row.locator('.tab:visible').allInnerTexts(), ['Java', 'Python', 'C++'],
    'one robotpy-tempo version serves both years, so the Python pane has no year group');
  assert.deepEqual(await page.locator('.hdr .year-select option').allTextContents(), ['RobotPy 2026', 'RobotPy 2027']);
  await page.reload();
  assert.deepEqual(await page.locator('.hdr .year-select option').allTextContents(), ['RobotPy 2026', 'RobotPy 2027'],
    'the header names RobotPy before any module script runs');
  await page.goto(origin + '/getting-started/wpilib-wiring/');
  assert.equal(await page.locator('.hdr .year-select').inputValue(), '2026');
});

test('a heading link puts the section address in the address bar and on the clipboard', async (t) => {
  const page = await pageFor(t, '/getting-started/installation/', { viewport: { width: 1280, height: 900 } });
  await page.context().grantPermissions(['clipboard-read', 'clipboard-write'], { origin });
  const heading = page.locator('h2[id="3-verify"]');
  const link = heading.locator('.h-anchor');
  assert.equal(await link.getAttribute('href'), '#3-verify');
  assert.equal(await link.evaluate((element) => getComputedStyle(element).opacity), '0', 'hidden until hover on a pointer screen');
  await heading.hover();
  await page.waitForFunction(() => getComputedStyle(document.querySelector('h2[id="3-verify"] .h-anchor')).opacity === '1');
  const scroll = await page.evaluate(() => scrollY);
  await link.click();
  assert.equal(new URL(page.url()).hash, '#3-verify');
  assert.equal(await page.evaluate(() => navigator.clipboard.readText()), origin + '/getting-started/installation/#3-verify');
  assert.equal(await link.getAttribute('data-flash'), 'Link copied');
  assert.equal(await page.evaluate(() => scrollY), scroll, 'the page stays where it is');
  const headings = await page.locator('.doc-body :is(h2, h3, h4)[id]').evaluateAll((elements) =>
    elements.filter((element) => element.querySelector(':scope > .h-anchor')?.getAttribute('href') !== `#${element.id}`).length);
  assert.equal(headings, 0, 'every heading with an id links to itself');
  assert.deepEqual(await page.locator('.toc .rail-item > span:last-child').first().allInnerTexts(), ['Requirements']);
});

test('heading links stay visible on a touch screen', async (t) => {
  const page = await pageFor(t, '/getting-started/installation/', { viewport: { width: 390, height: 844 }, isMobile: true, hasTouch: true });
  assert.equal(await page.locator('h2[id="3-verify"] .h-anchor').evaluate((element) => getComputedStyle(element).opacity), '1');
});

test('content for one language hides for the others, with its contents entries and symptoms', async (t) => {
  const page = await pageFor(t, '/troubleshooting/', { viewport: { width: 1440, height: 900 } });
  const pip = page.locator('h3#pip-cant-find-robotpy-tempo');
  const tocPip = page.locator('.toc a[href="#pip-cant-find-robotpy-tempo"]');
  const indexPip = page.locator('.symptom-row[href="#pip-cant-find-robotpy-tempo"]');
  assert.equal(await pip.isVisible(), false);
  assert.equal(await tocPip.isVisible(), false);
  assert.equal(await indexPip.isVisible(), false);
  assert.equal(await page.locator('h4#python').isVisible(), false);
  assert.ok(await page.locator('h4#java-and-c').isVisible());
  await page.locator('.hdr').getByRole('button', { name: 'Python', exact: true }).click();
  assert.ok(await pip.isVisible());
  assert.ok(await tocPip.isVisible());
  assert.ok(await indexPip.isVisible());
  assert.equal(await page.locator('h4#java-and-c').isVisible(), false);
  assert.deepEqual(await page.locator('.symptom-title').allTextContents(), ['Install and startup', 'Autos and planning', 'Motion', 'Robot loop']);
  await page.goto(origin + '/getting-started/installation/');
  const fails = () => page.locator('.fail:visible .fail-symptom').allTextContents();
  assert.ok((await fails()).includes('robotpy deploy stops before it uploads'));
  assert.ok(!(await fails()).includes('Simulate Robot Code fails in a C++ project'));
  await page.locator('.hdr').getByRole('button', { name: 'C++', exact: true }).click();
  assert.ok((await fails()).includes('Simulate Robot Code fails in a C++ project'));
  assert.ok(!(await fails()).includes('robotpy deploy stops before it uploads'));
  const fail = page.locator('.fail', { hasText: 'Startup stops with UnsatisfiedLinkError' });
  assert.equal(await fail.locator('.fail-link').innerText(), 'Troubleshooting →');
  await page.goto(origin + '/getting-started/robot-setup/');
  const languages = () => page.locator('tr[data-lang-only]:visible td:first-child').allTextContents();
  assert.ok((await languages()).every((cell) => /C\+\+/.test(cell)), 'a Language table keeps the selected language\'s rows');
});

test('a symptom row shows a console line only where the selected language\'s section shows it', async (t) => {
  const page = await pageFor(t, '/troubleshooting/', { viewport: { width: 1440, height: 900 } });
  // the index lines on screen that no visible code on the rest of the page holds
  const stray = () => page.evaluate(() => {
    const shown = [...document.querySelectorAll('.doc-body pre, .doc-body code')]
      .filter((element) => !element.closest('.symptoms') && element.checkVisibility()).map((element) => element.innerText);
    return [...document.querySelectorAll('.symptom-sig')].filter((element) => element.checkVisibility())
      .map((element) => element.innerText).filter((line) => !shown.some((text) => text.includes(line)));
  });
  const compile = page.locator('.symptom-row[href="#a-robot-project-wont-compile-against-tempo"]');
  const native = page.locator('.symptom-row[href="#the-native-library-wont-load"] .symptom-sig:visible');
  assert.deepEqual(await compile.locator('.symptom-sig:visible').allInnerTexts(), ['error: package com.tempo does not exist']);
  assert.deepEqual(await stray(), []);
  await page.locator('.hdr').getByRole('button', { name: 'C++', exact: true }).click();
  assert.ok(await compile.isVisible());
  assert.deepEqual(await compile.locator('.symptom-sig:visible').allInnerTexts(), [], 'the javac line is not in the C++ view');
  assert.deepEqual(await stray(), []);
  const javaAndCpp = await native.allInnerTexts();
  await page.locator('.hdr').getByRole('button', { name: 'Python', exact: true }).click();
  assert.equal((await native.allInnerTexts()).length, 1);
  assert.notDeepEqual(await native.allInnerTexts(), javaAndCpp);
  assert.deepEqual(await stray(), []);
});

test('single-language code blocks show for their language unless the page turns the filter off', async (t) => {
  const page = await pageFor(t, '/reference/api/tempo/');
  const warmup = page.locator('.cb', { hasText: 'Tempo.warmup();' });
  assert.ok(await warmup.isVisible());
  await page.locator('.hdr').getByRole('button', { name: 'Python', exact: true }).click();
  assert.equal(await warmup.isVisible(), false);
  await page.goto(origin + '/getting-started/commands-v3/');
  assert.ok(await page.locator('.cb[data-code-lang="java"]').first().isVisible(), 'a Java-only page keeps its code');
});

test('every language is readable without JavaScript', async (t) => {
  const page = await pageFor(t, '/reference/api/tempo-config/', { javaScriptEnabled: false });
  const panes = page.locator('.tab-pane');
  assert.ok(await panes.count() >= 3);
  for (const pane of await panes.all()) {
    assert.ok(await pane.isVisible(), 'every pane is shown');
    assert.equal(await pane.evaluate((element) => getComputedStyle(element, '::before').content), `"${await pane.getAttribute('data-label')}"`);
  }
  assert.equal(await page.locator('.tabs-row:visible, .lang-switch:visible, .cb-copy:visible').count(), 0, 'inert controls are hidden');
  assert.ok(await page.locator('[data-book] a[aria-current="page"]').isVisible());
});

test('choices still work when browser storage is unavailable', async (t) => {
  const context = await browser.newContext();
  t.after(() => context.close());
  await context.addInitScript(() => {
    Object.defineProperty(window, 'localStorage', { get() { throw new Error('storage unavailable'); } });
    Object.defineProperty(window, 'sessionStorage', { get() { throw new Error('storage unavailable'); } });
  });
  const page = await context.newPage();
  const errors = [];
  page.on('pageerror', (error) => errors.push(error.message));
  await page.goto(origin + '/reference/api/tempo-config/');
  await checkTabs(page, 'java');
  await page.locator('.tabs[data-kind="lang"]').first().getByRole('tab', { name: 'C++', exact: true }).click();
  await checkTabs(page, 'cpp');
  await page.locator('[data-book] a', { hasText: 'Replanner' }).click();
  await page.waitForURL(/\/reference\/api\/replanner\/$/);
  assert.deepEqual(errors, []);
});

test('a language chosen in another window applies here', async (t) => {
  const page = await pageFor(t, '/reference/api/tempo-config/');
  const other = await page.context().newPage();
  await other.goto(origin + '/');
  await other.locator('.hdr').getByRole('button', { name: 'C++', exact: true }).click();
  await page.waitForFunction(() => document.documentElement.dataset.lang === 'cpp');
  await checkTabs(page, 'cpp');
});

test('copy waits for the clipboard before reporting success', async (t) => {
  const page = await pageFor(t, '/');
  await page.evaluate(() => {
    Object.defineProperty(navigator, 'clipboard', { value: {
      writeText: () => new Promise((resolve) => { window.finishCopy = resolve; }),
    } });
  });
  const copy = page.locator('.home-example .tabs-code > .tabs-row > .cb-copy');
  await copy.click();
  assert.equal(await copy.textContent(), 'Copy');
  await page.evaluate(() => window.finishCopy());
  assert.equal(await copy.textContent(), 'Copied');
});

test('Java examples display and copy the selected WPILib year', async (t) => {
  const page = await pageFor(t, '/');
  for (const [path, count] of [['/getting-started/first-auto/', 2], ['/gui/export/', 1],
    ['/robot-code/followers/', 2], ['/robot-code/testing-autos/', 3]]) {
    await page.goto(origin + path);
    await page.evaluate(() => {
      Object.defineProperty(navigator, 'clipboard', { value: { async writeText(text) { window.copied = text; } } });
    });
    for (const year of ['2027', '2026']) {
      await page.locator('.hdr .year-select').selectOption(year);
      const snippets = page.locator('.tabs[data-kind="year"] .cb[data-code-lang="java"]:visible');
      assert.equal(await snippets.count(), count, path);
      for (const block of await snippets.all()) {
        const code = await block.locator('pre').textContent();
        assert.ok(code.includes(year === '2027' ? 'org.wpilib.' : 'edu.wpi.first.'), path);
        assert.ok(!code.includes(year === '2027' ? 'edu.wpi.first.' : 'org.wpilib.'), path);
        await block.locator('.cb-copy').click();
        assert.equal(await page.evaluate(() => window.copied), code, path);
      }
    }
  }
});

test('copy selects the visible snippet when the clipboard is missing or denied', async (t) => {
  const page = await pageFor(t, '/');
  const block = page.locator('.home-example .tabs-code');
  for (const [language, denied] of [['Python', false], ['C++', true]]) {
    await block.getByRole('tab', { name: language, exact: true }).click();
    await page.evaluate((denied) => {
      Object.defineProperty(navigator, 'clipboard', { configurable: true,
        value: denied ? { writeText: () => Promise.reject(new DOMException('Denied', 'NotAllowedError')) } : undefined });
    }, denied);
    const copy = block.locator(':scope > .tabs-row > .cb-copy');
    await copy.click();
    await block.getByRole('button', { name: 'Copy manually' }).waitFor();
    assert.equal(await page.evaluate(() => window.getSelection().toString()), await block.locator('pre:visible').textContent());
    await block.getByRole('button', { name: 'Copy', exact: true }).waitFor();
  }
});

test('copy buttons copy the selected language without markup', async (t) => {
  const page = await pageFor(t, '/');
  await page.evaluate(() => {
    Object.defineProperty(navigator, 'clipboard', { value: { async writeText(text) { window.copied = text; } } });
  });
  const example = page.locator('.home-example .tabs-code');
  const source = await readFile(new URL('../src/content/docs/index.mdx', import.meta.url), 'utf8');
  const sources = Object.fromEntries([...source.matchAll(/```(java|python|cpp)\n([\s\S]*?)```/g)].map((match) => [match[1], match[2].trim()]));
  for (const [language, key] of [['Java', 'java'], ['Python', 'python'], ['C++', 'cpp']]) {
    await example.getByRole('tab', { name: language, exact: true }).click();
    const copy = example.locator(':scope > .tabs-row > .cb-copy');
    await copy.click();
    assert.equal((await page.evaluate(() => window.copied)).trim(), sources[key]);
    assert.equal(await copy.textContent(), 'Copied');
  }
  await page.goto(origin + '/getting-started/installation/');
  await page.evaluate(() => {
    Object.defineProperty(navigator, 'clipboard', { value: { async writeText(text) { window.copied = text; } } });
  });
  await page.locator('.hdr').getByRole('button', { name: 'Java', exact: true }).click();
  await page.locator('.cb[data-code-lang="groovy"]:visible .cb-copy').click();
  assert.match(await page.evaluate(() => window.copied), /^def tempoJson.*vendordeps\/Tempo\.json/);
});

test('language groups fall back to their first pane when the chosen language is absent', async (t) => {
  const page = await pageFor(t, '/');
  await page.evaluate(() => {
    const copy = document.querySelector('.tabs[data-kind="lang"]').cloneNode(true);
    copy.querySelector('.tab[data-tab="java"]').remove();
    copy.querySelector('.tab-pane[data-pane="java"]').remove();
    document.querySelector('.doc-body').appendChild(copy);
  });
  await page.locator('.hdr').getByRole('button', { name: 'Java', exact: true }).click();
  await checkTabs(page, 'java');
  const last = page.locator('.tabs[data-kind="lang"]').last();
  assert.equal(await last.locator('.tab-pane:visible').getAttribute('data-pane'), 'python');
});

test('search loads its index on first open and finds pages, methods in either case, and console lines', async (t) => {
  const page = await pageFor(t, '/getting-started/installation/', { viewport: { width: 1440, height: 900 } });
  const requests = [];
  page.on('request', (request) => requests.push(new URL(request.url()).pathname));
  await page.waitForTimeout(300);
  assert.ok(!requests.some((path) => path.includes('search')), 'nothing loads before search opens');
  await page.keyboard.press('Control+k');
  const dialog = page.locator('#search-palette');
  const input = dialog.locator('[data-search-input]');
  await input.waitFor({ state: 'visible' });
  assert.ok(await input.evaluate((element) => document.activeElement === element));
  await dialog.locator('.pal-try').first().waitFor();
  assert.deepEqual(await dialog.locator('.pal-try').allTextContents(),
    ['rotationLock', 'replanFailed', 'No matching distribution found', '[Tempo] background planning is off']);
  assert.ok(await dialog.locator('.pal-group', { hasText: 'Recent' }).isVisible(), 'the page just read is recent');
  assert.ok(requests.includes('/search-index.json'));
  await input.fill('origin_alliance');
  await dialog.locator('.pal-group', { hasText: 'API' }).waitFor();
  assert.match(await dialog.locator('.pal-row[aria-selected="true"]').innerText(), /originAlliance/);
  await input.fill('No matching distribution found');
  const top = dialog.locator('.pal-row').first();
  assert.match(await top.innerText(), /CONSOLE\s+No matching distribution found for robotpy-tempo/i);
  assert.match(await dialog.locator('.pal-preview').innerText(), /Open at this section/);
  await input.fill('[Tempo] background planning is off');
  await dialog.locator('.pal-preview', { hasText: 'Remove inBackground(false)' }).waitFor();
  await input.fill('composer');
  await dialog.locator('.pal-group', { hasText: 'Pages' }).waitFor();
  await page.keyboard.press('ArrowDown');
  await page.keyboard.press('ArrowUp');
  assert.match(await dialog.locator('.pal-row[aria-selected="true"]').innerText(), /Composer/);
  await page.keyboard.press('Enter');
  await page.waitForURL(/\/reference\/api\/composer\/$/);
});

test('search closes on Escape and a backdrop click, and the 404 page opens it', async (t) => {
  const page = await pageFor(t, '/404.html', { viewport: { width: 1280, height: 900 } });
  assert.equal(await page.getByRole('heading', { level: 1 }).innerText(), 'Page not found');
  assert.ok(await page.locator('[data-book]').isVisible());
  await page.getByRole('button', { name: 'Search the docs' }).click();
  const dialog = page.locator('#search-palette');
  await dialog.locator('[data-search-input]').waitFor({ state: 'visible' });
  await page.keyboard.press('Escape');
  assert.equal(await dialog.isVisible(), false);
  await page.locator('.search-trigger').click();
  await dialog.locator('[data-search-input]').waitFor({ state: 'visible' });
  await page.mouse.click(10, 880);
  assert.equal(await dialog.isVisible(), false);
  await page.keyboard.press('Meta+k');
  await dialog.locator('[data-search-input]').fill('BumperConfigs');
  await dialog.locator('.pal-row').first().click();
  await page.waitForURL(/\/reference\/api\/footprint\//);
});

test('search reports a failed index download', async (t) => {
  const page = await pageFor(t, '/');
  await page.route('**/search-index.json', (route) => route.abort());
  await page.keyboard.press('Control+k');
  const note = page.locator('#search-palette .pal-note');
  await note.filter({ hasText: 'Search could not load' }).waitFor();
  await page.unroute('**/search-index.json');
  await page.keyboard.press('Escape');
  await page.keyboard.press('Control+k');
  await page.locator('#search-palette .pal-try').first().waitFor();
});

test('search keeps what was typed while its code loads', async (t) => {
  const page = await pageFor(t, '/getting-started/installation/', { viewport: { width: 1280, height: 900 } });
  let release;
  const held = new Promise((resolve) => { release = resolve; });
  await page.route(/\/_astro\/search\.[^/]+\.js$/, async (route) => { await held; await route.continue(); });
  await page.keyboard.press('Control+k');
  const input = page.locator('[data-search-input]');
  await input.waitFor({ state: 'visible' });
  await page.keyboard.type('Composer');
  release();
  await page.locator('#search-palette .pal-row').first().waitFor();
  assert.equal(await input.inputValue(), 'Composer');
  assert.match(await page.locator('#search-palette .pal-row').first().innerText(), /Composer/i);
});

test('a link to another language\'s section switches to that language', async (t) => {
  const page = await pageFor(t, '/troubleshooting/#pip-cant-find-robotpy-tempo', { viewport: { width: 1280, height: 900 } });
  await page.waitForFunction(() => document.documentElement.dataset.lang === 'python');
  assert.ok(await page.locator('h3#pip-cant-find-robotpy-tempo').isVisible());
});

test('arrow keys in a focused code block scroll it instead of changing pages', async (t) => {
  const page = await pageFor(t, '/getting-started/installation/', { viewport: { width: 1280, height: 900 } });
  await page.locator('.cb[data-code-lang="groovy"]:visible pre').focus();
  await page.keyboard.press('ArrowRight');
  await page.waitForTimeout(200);
  assert.equal(new URL(page.url()).pathname, '/getting-started/installation/');
});

test('the phone menu makes the page behind it inert, and the filter opens one-page chapters', async (t) => {
  const page = await pageFor(t, '/getting-started/installation/', { viewport: { width: 390, height: 844 } });
  await page.keyboard.press('/');
  assert.equal(await page.locator('.menu-btn').getAttribute('aria-expanded'), 'true', '/ opens the menu on a phone');
  assert.ok(await page.locator('.shell-main').evaluate((element) => element.inert));
  await page.keyboard.type('troublesh');
  await page.keyboard.press('Enter');
  await page.waitForURL(/\/troubleshooting\/$/);
});

test('the favicon is served from the shared Tempo SVG', async (t) => {
  const page = await pageFor(t, '/');
  const href = await page.locator('link[rel~="icon"]').getAttribute('href');
  const response = await page.request.get(new URL(href, origin).href);
  assert.equal(response.status(), 200);
  assert.match(response.headers()['content-type'], /^image\/svg\+xml/);
  assert.deepEqual(await response.body(), await readFile(new URL('../../assets/brand/tempoIcon.svg', import.meta.url)));
});

test('pages use system fonts and code keeps its build-time colors in every language', async (t) => {
  const page = await pageFor(t, '/');
  const resources = await page.evaluate(() => performance.getEntriesByType('resource').map((entry) => entry.name));
  assert.deepEqual(resources.filter((url) => /\.(woff2?|ttf|otf)(\?|$)/.test(url)), [], 'no font downloads');
  assert.equal(await page.evaluate(() => document.fonts.size), 0);
  for (const language of ['Java', 'Python', 'C++']) {
    const example = page.locator('.home-example .tabs-code');
    await example.getByRole('tab', { name: language, exact: true }).click();
    const colors = await example.locator('.tab-pane:visible pre span').evaluateAll((spans) => [...new Set(spans.map((span) => getComputedStyle(span).color))]);
    assert.ok(colors.length >= 3, `${language} has highlighted tokens`);
  }
});

async function routesIn(directory = dist) {
  const routes = [];
  for (const entry of await readdir(directory, { withFileTypes: true })) {
    const path = resolve(directory, entry.name);
    if (entry.isDirectory()) routes.push(...await routesIn(path));
    else if (entry.name === 'index.html' && !(await readFile(path, 'utf8')).includes('http-equiv="refresh"')) {
      routes.push('/' + path.slice(dist.length).replace(/index\.html$/, ''));
    }
  }
  return routes;
}

test('every built page fits desktop and phone widths, marks one book row and has a body', { timeout: 180000 }, async (t) => {
  const page = await pageFor(t, '/');
  const routes = await routesIn();
  assert.ok(routes.includes('/getting-started/first-auto/') && !routes.includes('/gui/first-auto/'), 'redirect stubs are not pages');
  for (const route of routes) {
    await page.goto(origin + route);
    const shape = await page.evaluate(() => {
      const ids = [...document.querySelectorAll('[id]')].map((element) => element.id);
      return {
        duplicateIds: ids.filter((id, index) => ids.indexOf(id) !== index),
        current: document.querySelectorAll('[data-book] [aria-current="page"]').length,
        body: document.querySelector('.doc-body')?.textContent.trim().length ?? 0,
      };
    });
    assert.deepEqual(shape.duplicateIds, [], `${route} has unique IDs`);
    assert.equal(shape.current, 1, `${route} marks one book row`);
    assert.ok(shape.body > 40, `${route} renders its content`);
    for (const width of [390, 800, 1024, 1280, 1920]) {
      await page.setViewportSize({ width, height: 900 });
      const layout = await page.evaluate(() => new Promise((resolve) => requestAnimationFrame(() => resolve({
        width: document.documentElement.clientWidth,
        scroll: document.documentElement.scrollWidth,
      }))));
      assert.ok(layout.scroll <= layout.width + 1, `${width}px ${route} overflows by ${layout.scroll - layout.width}px`);
    }
  }
});

const red = 'rgb(255, 95, 87)';
const gold = 'rgb(255, 197, 68)';
const barColors = (locator) => locator.locator('svg rect').evaluateAll((rects) => rects.map((rect) => getComputedStyle(rect).fill));

test('the Contributing header reads Tempo, the red mark, Contributing, and leads home and back', async (t) => {
  const page = await pageFor(t, '/contributing/ffi-contract/', { viewport: { width: 1440, height: 900 } });
  const logo = page.locator('.hdr .wordmark');
  assert.equal(await logo.getAttribute('href'), '/contributing/');
  assert.deepEqual(await logo.evaluate((element) => [...element.children].map((child) => child.textContent.trim() || child.tagName)),
    ['Tempo', 'svg', 'Contributing']);
  assert.deepEqual(await barColors(logo), [red, red, red]);
  assert.equal(await logo.locator('.wordmark-name').evaluate((element) => getComputedStyle(element).color), red);
  assert.equal(await page.locator('.hdr .lang-switch').count(), 0, 'the guides carry no code-language switch');
  const back = page.locator('.hdr .hdr-back');
  assert.equal(await back.getAttribute('href'), '/');
  assert.equal((await back.innerText()).trim(), 'User docs');
  assert.equal(await page.locator('.book-cross').getAttribute('href'), '/', 'the book ends with the way back');
  await logo.click();
  await page.waitForURL(/\/contributing\/$/);
  assert.equal((await page.locator('[data-book] [aria-current="page"]').textContent()).trim(), 'Contributing home');
  await page.locator('.hdr .hdr-back').click();
  await page.waitForURL((url) => url.pathname === '/');
  assert.equal(await page.locator('.hdr .wordmark-docs').textContent(), 'Docs');
});

test('the Contributing book numbers its own chapters and follows its own order', async (t) => {
  const page = await pageFor(t, '/contributing/replanning/', { viewport: { width: 1280, height: 900 } });
  const book = page.locator('[data-book]');
  assert.deepEqual(await book.locator('.book-ch .book-label').allTextContents(),
    ['Start here', 'Rust core', 'FFI and bindings', 'Build and test', 'Editor', 'Docs and websites', 'Versions and licenses']);
  assert.equal(await book.locator('a[href="/getting-started/installation/"]').count(), 0, 'user pages are not listed');
  const current = book.locator('[aria-current="page"]');
  assert.equal(await current.getAttribute('href'), '/contributing/replanning/');
  assert.equal(await current.locator('.book-num').textContent(), '2.6');
  assert.deepEqual(await page.locator('.crumbs a').allTextContents(), ['Docs', 'Contributing', '2 Rust core']);
  assert.equal(await page.locator('main h1 .title-num').textContent(), '2.6');
  assert.equal(await page.locator('.doc-body h1').count(), 0, 'the guide title is not repeated in the body');
  assert.ok(await page.locator('.doc-body h2').count() > 2);
  assert.equal(await page.locator('.pn-prev').getAttribute('href'), '/contributing/architecture-runtime/');
  assert.equal(await page.locator('.pn-next').getAttribute('href'), '/contributing/sequencing/');
});

test('the first Contributing guide links back to its book home', async (t) => {
  const page = await pageFor(t, '/contributing/');
  assert.equal(await page.locator('.pn-next').getAttribute('href'), '/contributing/working-on-tempo/');
  await page.locator('.pn-next').click();
  await page.waitForURL((url) => url.pathname === '/contributing/working-on-tempo/');
  assert.equal(await page.locator('.pn-prev').getAttribute('href'), '/contributing/');
  assert.equal((await page.locator('.pn-prev .pn-title').innerText()).trim(), 'Contributing home');
});

test('old /internals/ addresses forward to the Contributing book', async (t) => {
  const context = await browser.newContext();
  t.after(() => context.close());
  const page = await context.newPage();
  for (const [from, to] of [['/internals/ffi-contract/', /\/contributing\/ffi-contract\/$/], ['/internals/', /\/contributing\/$/]]) {
    await page.goto(origin + from);
    await page.waitForURL(to);
  }
});

test('search on a Contributing page searches the contributor guides only', async (t) => {
  const page = await pageFor(t, '/contributing/', { viewport: { width: 1280, height: 900 } });
  await page.locator('.search-trigger').click();
  await page.locator('[data-search-input]').fill('plan_rejoin');
  const rows = page.locator('[data-search-list] .pal-row');
  await rows.first().waitFor();
  const hrefs = await rows.evaluateAll((elements) => elements.map((element) => element.getAttribute('href')));
  assert.ok(hrefs.length > 0 && hrefs.every((href) => href.startsWith('/contributing/')), hrefs.join(' '));
  const user = await pageFor(t, '/getting-started/installation/', { viewport: { width: 1280, height: 900 } });
  await user.locator('.search-trigger').click();
  await user.locator('[data-search-input]').fill('FFI contract');
  await user.locator('[data-search-list] .pal-row, [data-search-list] .pal-note').first().waitFor();
  assert.equal(await user.locator('[data-search-list] a[href^="/contributing/"]').count(), 0, 'user search leaves the guides out');
});

test('on a phone the Contributing header keeps the mark and the way back, and the menu crosses books', async (t) => {
  const page = await pageFor(t, '/contributing/testing/', { viewport: { width: 390, height: 800 } });
  assert.ok(await page.locator('.hdr .wordmark svg').isVisible());
  assert.ok(await page.locator('.hdr .wordmark-docs').isVisible());
  assert.ok(await page.locator('.hdr .hdr-back').isVisible());
  assert.equal((await page.locator('.hdr .hdr-back').innerText()).trim(), 'Docs');
  // The visible header parts sit side by side without overlapping.
  const boxes = await page.locator('.hdr').evaluate((header) =>
    [...header.querySelectorAll('.menu-btn, .wordmark-name, .wordmark svg, .wordmark-docs, .search-trigger, .hdr-right > *')]
      .filter((element) => element.offsetParent !== null)
      .map((element) => element.getBoundingClientRect()).map(({ left, right }) => [left, right]));
  for (let i = 1; i < boxes.length; i++) assert.ok(boxes[i][0] >= boxes[i - 1][1] - 0.5, `header parts ${i - 1} and ${i} overlap`);
  assert.ok(boxes.at(-1)[1] <= 390, 'the header fits');
  await page.locator('.menu-btn').click();
  assert.ok(await page.locator('.book-cross').isVisible());
  const user = await pageFor(t, '/getting-started/installation/', { viewport: { width: 390, height: 800 } });
  await user.locator('.menu-btn').click();
  await user.locator('.book-cross').scrollIntoViewIfNeeded();
  assert.ok(await user.locator('.book-cross').isVisible(), 'the phone menu carries the way into the Contributing book');
});

test('the REEFSCAPE 2025 pack downloads as game.toml without leaving the first auto', async (t) => {
  const page = await pageFor(t, '/getting-started/first-auto/');
  const downloadEvent = page.waitForEvent('download');
  await page.getByRole('link', { name: 'game.toml', exact: true }).click();
  const download = await downloadEvent;
  assert.equal(download.suggestedFilename(), 'game.toml');
  assert.equal(await download.failure(), null);
  assert.equal(new URL(page.url()).pathname, '/getting-started/first-auto/');
});

describe('docs ui', { concurrency: Math.min(4, Math.max(2, availableParallelism() - 1)) }, () => {
  for (const args of registered) subtest(...args);
});
