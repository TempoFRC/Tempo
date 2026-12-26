import assert from 'node:assert/strict';
import { readFile, readdir } from 'node:fs/promises';
import { test } from 'node:test';
import { execFileSync } from 'node:child_process';
import { sections, frontPages, linkFor, normalizePath, sectionForPath, pageLinks, contributingPages, contributingHref, contributingSections, contributingBookPages, isGroup } from '../src/nav.ts';
import { vendordep } from '../src/installLinks.ts';

const docs = new URL('../src/content/docs/', import.meta.url);
const examples = new URL('../public/examples/', import.meta.url);
const readExample = (name) => readFile(new URL(name, examples), 'utf8');

test('the Commands v3 guide documents neutral coroutine calls', async () => {
  const guide = await readFile(new URL('getting-started/commands-v3.mdx', docs), 'utf8');
  assert.match(guide, /Tempo\.coroutine\(\(Coroutine co\)/);
  assert.doesNotMatch(guide, /runAfter\(\(Coroutine co\)/);
  assert.match(guide, /Command c = route\.command\(\);/);
  assert.match(guide, /route\.<Command>command\(\)\.withTimeout\(3\)/);
});

test('the downloadable REEFSCAPE 2025 pack has the same TOML as the game pack guide', async () => {
  const guide = await readFile(new URL('robot-code/game-pack.mdx', docs), 'utf8');
  const teaching = (await readExample('reefscape-2025.toml')).trim();
  assert.equal(teaching, guide.match(/```toml\n([\s\S]*?)```/)[1].trim());
  const firstAuto = await readFile(new URL('getting-started/first-auto.mdx', docs), 'utf8');
  assert.match(firstAuto, /download="game.toml"/);
  assert.match(firstAuto, /src\/main\/deploy\/tempo\/game.toml/);
  assert.match(firstAuto, /deploy\/tempo\/game.toml/);
});

test('the downloadable REEFSCAPE 2025 pack is byte for byte the bundled pack', async () => {
  const bundled = await readFile(new URL('../../assets/fields/reefscape-2025.toml', import.meta.url));
  assert.deepEqual(await readFile(new URL('reefscape-2025.toml', examples)), bundled);
});

test('robot configuration names the deploy folder and the pack load order without teaching TOML', async () => {
  const setup = await readFile(new URL('getting-started/robot-setup.mdx', docs), 'utf8');
  assert.doesNotMatch(setup, /```toml|download=/);
  assert.match(setup, /src\/main\/deploy\/tempo\/game.toml/);
  assert.match(setup, /deploy\/tempo\/game.toml/);
  assert.match(setup, /1\. A pack picked in robot code[\s\S]*2\. `tempo\/game.toml` in the deploy folder[\s\S]*3\. The pack that comes with Tempo/);
});

test('physical setup describes the robot and the next step makes the one setup call', async () => {
  const fencesOf = (page) => [...page.matchAll(/```(java|python|cpp)\n([\s\S]*?)```/g)];
  const setup = await readFile(new URL('getting-started/robot-setup.mdx', docs), 'utf8');
  const fences = fencesOf(setup);
  assert.deepEqual(fences.map((match) => match[1]), ['java', 'python', 'cpp']);
  for (const [, language, source] of fences) {
    assert.match(source, /\b(?:CONFIG|kConfig) = [\s\S]*with_?[mM]odule[\s\S]*with_?[fF]rame/, language + ' defines the config the setup call takes');
    assert.doesNotMatch(source, /useGamePack\(|use_game_pack\(|fromToml\(|from_toml\(/, language + ' uses deploy discovery');
    assert.doesNotMatch(source, /\bconfigure\(/, language + ' leaves the setup call to the next step');
  }
  const wiring = await readFile(new URL('getting-started/wpilib-wiring.mdx', docs), 'utf8');
  const calls = fencesOf(wiring).slice(0, 3);
  assert.deepEqual(calls.map((match) => match[1]), ['java', 'python', 'cpp']);
  for (const [, language, source] of calls) {
    assert.equal([...source.matchAll(/\bconfigure\(/g)].length, 1, language);
    assert.match(source, /^\s*(?:CONFIG|kConfig),$/m, language + ' passes the config from the step before');
    assert.match(source, /[gG]et_?[rR]obot_?[rR]elative_?[sS]peeds/, language + ' passes the measured speeds');
  }
});

async function pageRoutes(directory = docs, prefix = '') {
  const routes = [];
  for (const entry of await readdir(directory, { withFileTypes: true })) {
    if (entry.isDirectory()) routes.push(...await pageRoutes(new URL(entry.name + '/', directory), prefix + entry.name + '/'));
    else if (/\.mdx?$/.test(entry.name)) {
      const slug = (prefix + entry.name).replace(/\.mdx?$/, '').replace(/(^|\/)index$/, '');
      routes.push(normalizePath('/' + slug));
    }
  }
  return routes;
}

const docSections = sections;

test('every public page has exactly one navigation entry', async () => {
  const entries = [
    ...frontPages.map(linkFor),
    ...docSections.flatMap((section) => section.items.flatMap(pageLinks).map(linkFor)),
  ].map(normalizePath);
  assert.equal(new Set(entries).size, entries.length, 'no duplicated sidebar entries');
  // The home page is reached from the header logo, outside every section.
  const routes = (await pageRoutes()).filter((route) => route !== '/');
  assert.deepEqual(entries.sort(), routes.sort(), 'no orphan pages or stale routes');
});

test('every tracked contributor guide has one page and one row in the Contributing book', () => {
  const tracked = execFileSync('git', ['ls-files', 'docs/contributing/*.md'], { cwd: new URL('../../', import.meta.url), encoding: 'utf8' })
    .split('\n').filter((path) => /^docs\/contributing\/[^/]+\.md$/.test(path))
    .map((path) => path.slice('docs/contributing/'.length, -'.md'.length));
  assert.deepEqual(contributingPages.map((page) => page.file).sort(), tracked.sort(), 'nav.ts lists exactly the tracked guides');
  // README is the book's home, reached from its logo and its first row.
  const links = contributingSections.flatMap((section) => section.items.flatMap(pageLinks)).map(linkFor);
  assert.deepEqual([...links].sort(), contributingPages.filter((page) => page.file !== 'README')
    .map((page) => contributingHref(page.file)).sort(), 'each guide has one book row');
  assert.equal(contributingHref('README'), '/contributing/');
  assert.ok(links.every((link) => link.startsWith('/contributing/')));
  assert.deepEqual(contributingBookPages.slice(0, 2).map((page) => page.num), ['1.1', '1.2']);
  assert.equal(sections.some((section) => section.id.startsWith('m-')), false, 'contributor chapters stay out of the user book');
});

test('section selection resolves both canonical and trailing-slash-free URLs', () => {
  for (const section of sections) {
    assert.equal(sectionForPath(section.href)?.id, section.id, section.href + ' opens its own section');
    for (const link of section.items.flatMap(pageLinks)) {
      const href = linkFor(link);
      assert.equal(sectionForPath(href)?.id, section.id, href);
      assert.equal(sectionForPath(normalizePath(href))?.id, section.id, href);
    }
  }
  for (const section of contributingSections) {
    for (const link of section.items.flatMap(pageLinks)) assert.equal(sectionForPath(linkFor(link))?.id, section.id, linkFor(link));
  }
  assert.equal(sectionForPath('/unknown-page/'), undefined);
});

test('group labels are unique within a section', () => {
  for (const section of sections) {
    const labels = section.items.map((group) => group.label);
    assert.equal(new Set(labels).size, labels.length, section.id);
  }
});

function frontmatter(source) {
  const block = source.match(/^---\n([\s\S]*?)\n---/)?.[1] ?? '';
  const fields = {};
  for (const m of block.matchAll(/^(prev|next):(?:\s*(\S+)$|\n(?:  .*\n?)*?  link: (\S+))/gm)) {
    fields[m[1]] = m[2] ?? m[3];
  }
  return fields;
}

// A step made of several pages would have no single predecessor, so its pages
// and the step after it carry no prev link.
test('the ordered first-auto steps chain through prev and next links', async () => {
  const steps = sections.flatMap((section) => section.items).find((entry) => isGroup(entry) && entry.ordered).items;
  const after = '/robot-code/writing-routines/';
  for (const [index, step] of steps.entries()) {
    const next = steps[index + 1] ? linkFor(pageLinks(steps[index + 1])[0]) : after;
    const previous = steps[index - 1];
    const prev = index === 0 ? linkFor(frontPages.at(-1)) : previous.items ? 'false' : linkFor(previous);
    for (const page of pageLinks(step)) {
      const href = linkFor(page);
      const source = await readFile(new URL(href.slice(1).replace(/\/$/, '') + '.mdx', docs), 'utf8');
      const links = frontmatter(source);
      assert.equal(links.prev, step.items ? 'false' : prev, href + ' prev');
      assert.equal(links.next, next, href + ' next');
    }
  }
});

test('every year tab group offers both years', async () => {
  const pages = await docPages();
  const tabbed = pages.filter(({ source }) => source.includes('<YearTabs'));
  assert.ok(tabbed.length >= 7, 'year differences are tabbed');
  for (const { path, source } of tabbed) {
    for (const m of source.matchAll(/<YearTabs[^>]*>([\s\S]*?)<\/YearTabs>/g)) {
      assert.match(m[1], /slot="y2026"/, path + ' has a 2026 tab');
      assert.match(m[1], /slot="y2027"/, path + ' has a 2027 tab');
    }
  }
});

// The install steps are one synced language group; the Java and C++ panes hold
// a year group that names the vendordep file and its vendor URL per WPILib
// version, and the file names come from the shared release-address module.
// The offline install is its own step after the group, and only a line above the
// group points to it.
test('Java and C++ install year tabs match each vendor URL to its WPILib version', async () => {
  const page = await readFile(new URL('getting-started/installation.mdx', docs), 'utf8');
  const [install, offline] = page.split('## 2. Install Tempo')[1].split('## 3. Verify')[0].split('## 2b. Offline install');
  assert.doesNotMatch(install.split('<CodeTabs prose>')[1], /offline|maven folder/, 'the online steps install from the URL only');
  for (const key of ['y2026', 'alpha6', 'alpha7', 'alpha8', 'beta1']) {
    assert.ok(offline.includes(`{offlineBundle.${key}}`), `the offline install links the ${key} bundle`);
  }
  const panes = {
    java: install.split('<Fragment slot="java">')[1].split('<Fragment slot="python">')[0],
    cpp: install.split('<Fragment slot="cpp">')[1],
  };
  for (const [language, pane] of Object.entries(panes)) {
    const years = pane.split('<YearTabs>')[1].split('</YearTabs>')[0];
    const y2026 = years.split('<Fragment slot="y2026">')[1].split('<Fragment slot="y2027">')[0];
    const y2027 = years.split('<Fragment slot="y2027">')[1];
    assert.ok(y2026.includes('`Tempo.json`') && y2026.includes('{vendordep.y2026}'), `${language}: 2026 URL`);
    for (const [version, key] of [['2027.0.0-alpha-6', 'alpha6'], ['2027.0.0-alpha-7', 'alpha7'], ['2027.0.0-alpha-8', 'alpha8'], ['2027.1-1.0-beta', 'beta1']]) {
      const row = y2027.split('\n').find((line) => line.startsWith('| `' + version + '`')) ?? '';
      assert.ok(row.includes('`' + vendordep[key].label + '`') && row.includes(`{vendordep.${key}}`), `${language}: ${version} URL`);
    }
  }
  // The annotation processor reads the file the GUI's build.gradle setup names:
  // Tempo.json on 2026 and the default 2027 bundle's file on 2027.
  const processor = panes.java.split('java-annotation-processor')[1];
  const processorYears = processor.split('<YearTabs>')[1].split('</YearTabs>')[0];
  assert.ok(processorYears.split('<Fragment slot="y2027">')[0].includes('file("vendordeps/Tempo.json")'), 'processor reads Tempo.json on 2026');
  assert.ok(processorYears.split('<Fragment slot="y2027">')[1].includes(`file("vendordeps/${vendordep.beta1.label}")`), 'processor reads the beta 1 file on 2027');
  for (const [key, file] of [['y2026', 'Tempo.json'], ['alpha6', 'Tempo-wpilib2027-alpha6.json'], ['alpha7', 'Tempo-wpilib2027-alpha7.json'], ['alpha8', 'Tempo-wpilib2027-alpha8.json'], ['beta1', 'Tempo-wpilib2027-beta1.json']]) {
    assert.equal(vendordep[key].label, file);
    assert.ok(vendordep[key].url === '' || vendordep[key].url.endsWith('/' + file), `${file} is served under its own name`);
  }
});

async function docPages() {
  const pages = [];
  for (const route of await pageRoutes()) {
    const slug = route === '/' ? 'index' : route.slice(1);
    for (const extension of ['.mdx', '.md']) {
      try {
        pages.push({ route, path: slug + extension, source: await readFile(new URL(slug + extension, docs), 'utf8') });
        break;
      } catch {}
    }
  }
  return pages;
}

test('callout types name a component variant that has an accent rule', async () => {
  const component = await readFile(new URL('../src/components/Callout.astro', import.meta.url), 'utf8');
  const union = [...component.match(/type: ([^;]+);/)[1].matchAll(/'(\w+)'/g)].map((m) => m[1]);
  assert.deepEqual(union.sort(), ['danger', 'info', 'math', 'tip', 'warn']);
  const css = await readFile(new URL('../src/styles/custom.css', import.meta.url), 'utf8');
  for (const type of union) assert.match(css, new RegExp(`\\.callout-${type}\\b`), type + ' has an accent rule');
  for (const { path, source } of await docPages()) {
    for (const m of source.matchAll(/<Callout\b([^>]*)>/g)) {
      const type = m[1].match(/type="(\w+)"/)?.[1];
      assert.ok(type && union.includes(type), `${path}: <Callout ${m[1].trim()}>`);
    }
  }
});

const packFiles = {
  teaching: new URL('../public/examples/reefscape-2025.toml', import.meta.url),
  bundled: new URL('../../assets/fields/rebuilt-2026.toml', import.meta.url),
};

function tomlIds(toml) {
  const ids = new Set();
  for (const m of toml.matchAll(/^\s*(?:id|mirrorH|mirrorV)\s*=\s*"([^"]+)"/gm)) ids.add(m[1]);
  return ids;
}

// The pack elements a page may cite: the packs it names in prose plus every TOML
// fence on the page. A page that names no pack may cite any shipped pack.
async function declaredIds(source) {
  const named = [];
  if (/REEFSCAPE 2025|reefscape-2025\.toml/.test(source)) named.push('teaching');
  if (/REBUILT[ _]2026|bundled pack/.test(source)) named.push('bundled');
  const ids = new Set();
  for (const key of named.length ? named : Object.keys(packFiles)) {
    for (const id of tomlIds(await readFile(packFiles[key], 'utf8'))) ids.add(id);
  }
  for (const m of source.matchAll(/```toml\n([\s\S]*?)```/g)) for (const id of tomlIds(m[1])) ids.add(id);
  return ids;
}

// composer.mdx crosses the terrain that the sample pack on game-pack-toml.mdx
// declares; neither shipped pack declares it.
const placeholderIds = { 'reference/api/composer.mdx': ['practiceRamp'] };

function balanced(code, from) {
  let depth = 0;
  for (let index = from; index < code.length; index++) {
    if (code[index] === '(') depth++;
    else if (code[index] === ')' && --depth === 0) return code.slice(from + 1, index);
  }
  return code.slice(from + 1);
}

test('code fences cite pack element ids that the named pack declares', async () => {
  const idCalls = /\b(?:hasElement|has_element|HasElement|pointInZone|point_in_zone|PointInZone|(?:Zone|Terrain)(?:\.|::)named|Condition(?:\.|::)(?:entered|exited))\s*\(/g;
  let checked = 0;
  for (const { path, source } of await docPages()) {
    const declared = await declaredIds(source);
    const allowed = placeholderIds[path] ?? [];
    for (const fence of source.matchAll(/```(?:java|python|cpp)\n([\s\S]*?)```/g)) {
      for (const call of fence[1].matchAll(idCalls)) {
        const args = balanced(fence[1], call.index + call[0].length - 1);
        const id = [...args.matchAll(/"([^"]*)"/g)].pop()?.[1];
        if (id === undefined) continue;
        checked++;
        assert.ok(declared.has(id) || allowed.includes(id), `${path}: ${call[0]}... "${id}" is not declared by the pack this page names`);
      }
    }
  }
  assert.ok(checked >= 10, 'fences cite pack ids');
});

test('no page ships a screenshot placeholder', async () => {
  const offenders = [];
  const scan = async (directory, prefix) => {
    for (const entry of await readdir(directory, { withFileTypes: true })) {
      if (entry.isDirectory()) await scan(new URL(entry.name + '/', directory), prefix + entry.name + '/');
      else if (/\.mdx?$/.test(entry.name) && /ScreenshotPlaceholder|data-screenshot-placeholder/.test(await readFile(new URL(entry.name, directory), 'utf8'))) offenders.push(prefix + entry.name);
    }
  };
  await scan(docs, '');
  assert.deepEqual(offenders, [], 'a page shows a real screenshot through GuideFigure, or none');
});

test('the guide screenshot table gives every image one row of its own', async () => {
  const guides = new URL('../src/assets/guides/', import.meta.url);
  const readme = await readFile(new URL('README.md', guides), 'utf8');
  const rows = readme.split('\n').filter((line) => line.startsWith('|')).slice(2);
  const listed = rows.map((row) => {
    const cells = row.split('|').slice(1, -1);
    assert.equal(cells.length, 2, `a row names one image and what it shows: ${row}`);
    const name = cells[0].trim().match(/^`([^`]+\.png)`$/)?.[1];
    assert.ok(name, `a row starts with one image name: ${row}`);
    return name;
  });
  const images = (await readdir(guides)).filter((name) => name.endsWith('.png'));
  assert.deepEqual([...listed].sort(), images.sort());
});

test('the swerve preset tables list every SwerveModules factory, gear and ratio', async () => {
  const page = await readFile(new URL('robot-code/swerve-drive.mdx', docs), 'utf8');
  const table = JSON.parse(await readFile(new URL('../../tests/fixtures/api/swerveModules.json', import.meta.url), 'utf8'));
  const rows = (header) => {
    const start = page.indexOf(header);
    assert.notEqual(start, -1, `swerve-drive.mdx has no table headed ${header}`);
    const lines = page.slice(start).split('\n').slice(2);
    return lines.slice(0, lines.findIndex((line) => !line.startsWith('|')))
      .map((line) => line.split('|').slice(1, -1).map((cell) => cell.trim()));
  };
  const inches = { 0.0508: '4 in', 0.04445: '3.5 in', 0.0381: '3 in' };
  const treadName = { COLSON: 'Colson', SPIKE_GRIP: 'Spike Grip' };
  const presets = rows('| Product | Call | Gear enum | Wheel | Default COF |');
  assert.deepEqual(presets.map((row) => row.slice(1)), table.modules.map((module) => [
    `\`${module.vendor}.${module.factory}(...)\``,
    `\`${module.gearEnum}\``,
    inches[module.wheelRadiusM],
    module.defaultTread ? `${module.defaultCof} (${treadName[module.defaultTread]})` : '1.0, assumed',
  ]));
  const gears = new Map();
  for (const module of table.modules) {
    gears.set(module.gearEnum, module.gears.map((gear) => `\`${gear.java}\` ${gear.ratio.toFixed(2)}:1`).join(', '));
  }
  assert.deepEqual(rows('| Gear enum | Gears, with the ratio |'), [...gears].map(([name, list]) => [`\`${name}\``, list]));
});
