// The website gate. Checks that read only the sources run while Astro builds;
// the checks that read dist/ follow the build. Any failure fails the gate.
import { spawn } from 'node:child_process';
import { fileURLToPath } from 'node:url';

const website = fileURLToPath(new URL('../', import.meta.url));
const astro = fileURLToPath(new URL('../node_modules/astro/astro.js', import.meta.url));

function runNode(label, args, { stream = false } = {}) {
  return new Promise((resolve) => {
    const child = spawn(process.execPath, args, { cwd: website, stdio: stream ? 'inherit' : ['ignore', 'pipe', 'pipe'] });
    let output = '';
    child.stdout?.on('data', (chunk) => { output += chunk; });
    child.stderr?.on('data', (chunk) => { output += chunk; });
    child.on('close', (code) => resolve({ label, code: code ?? 1, output }));
  });
}

function print(result) {
  if (result.output) process.stdout.write(`\n[${result.label}]\n${result.output}`);
  if (result.code !== 0) process.stdout.write(`[${result.label}] failed with exit code ${result.code}\n`);
}

const sourceChecks = Promise.all([
  runNode('check-api', ['scripts/check-api.mjs']),
  runNode('check-glyphs', ['scripts/check-glyphs.mjs']),
  runNode('check-cpp-snippets', ['scripts/check-cpp-snippets.mjs']),
  runNode('test:content', ['--test', 'scripts/content.test.mjs', 'scripts/checks.test.mjs']),
]);
const build = await runNode('astro build', [astro, 'build'], { stream: true });
const results = [build, ...await sourceChecks];
if (build.code === 0) {
  results.push(await runNode('check-links', ['scripts/check-links.mjs']));
  results.push(await runNode('test:budget', ['--test', 'scripts/budget.test.mjs']));
  results.push(await runNode('test:text', ['--test', 'scripts/docs-text.test.mjs']));
}
for (const result of results) print(result);
process.exitCode = results.some((result) => result.code !== 0) ? 1 : 0;
