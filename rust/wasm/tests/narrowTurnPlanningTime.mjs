// Paired planning costs for the deterministic clearance corpus.
import assert from "node:assert/strict";
import { execFileSync } from "node:child_process";
import { readFile, writeFile } from "node:fs/promises";
import { resolve } from "node:path";
import { pathToFileURL } from "node:url";
import { performance } from "node:perf_hooks";

const batches = 24;
const count = 64;
let cases;
if (process.env.TEMPO_CORE_BASELINE) {
  const binaries = [
    ["original", process.env.TEMPO_CORE_BASELINE],
    ["fixed", process.env.TEMPO_CORE_CANDIDATE],
  ];
  cases = Array.from({ length: 512 }, (_, index) => ({ index, original: [], fixed: [], drive: {} }));
  for (let batch = 0; batch < batches; batch++) {
    for (const [name, binary] of batch % 2 ? [...binaries].reverse() : binaries) {
      assert.ok(binary, `${name} core test binary`);
      const output = execFileSync(binary, [
        "--ignored", "--nocapture", "--exact", "clear_short_leg_planning_time",
      ], { encoding: "utf8" });
      const rows = [...output.matchAll(/case=(\d+) ns=(\d+) plans=(\d+) drive_s=(\S+)/g)];
      assert.equal(rows.length, cases.length);
      for (const [, index, ns, plans, drive] of rows) {
        assert.equal(Number(plans), count);
        cases[Number(index)][name].push(Number(ns) / count / 1000);
        cases[Number(index)].drive[name] = Number(drive);
      }
    }
    for (const entry of cases) {
      assert.equal(entry.drive.fixed, entry.drive.original, `case ${entry.index}: drive time`);
    }
  }
} else {
  const dump = JSON.parse(await readFile(process.env.TEMPO_PREVIEW_DUMP, "utf8"));
  const modules = [];
  for (const [name, directory] of [
    ["original", process.env.TEMPO_WASM_BASELINE],
    ["fixed", process.env.TEMPO_WASM_PKG],
  ]) {
    assert.ok(directory, `${name} package directory`);
    const wasm = await import(pathToFileURL(resolve(directory, "wasm.js")));
    if (typeof wasm.default === "function") {
      await wasm.default({ module_or_path: await readFile(resolve(directory, "wasm_bg.wasm")) });
    }
    modules.push({ name, wasm });
  }
  cases = dump.clear_short_legs.map((entry, index) => ({
    index, pack: entry.pack_toml, radius: entry.radius, request: entry.request,
    original: [], fixed: [], drive: {},
  }));
  assert.equal(cases.length, 512);
  for (let batch = 0; batch < batches; batch++) {
    for (const entry of cases) {
      for (const { name, wasm } of batch % 2 ? [...modules].reverse() : modules) {
        const request = JSON.stringify(entry.request);
        const handle = () => new wasm.PackHandle(entry.pack, entry.radius);
        const run = (handle) => {
          const plan = wasm.plan_preview_routed_with_waypoints(handle, request);
          const times = plan.take_waypoint_times();
          entry.drive[name] = times[times.length - 1];
          plan.free();
        };
        for (let i = 0; i < 8; i++) {
          const warm = handle();
          run(warm);
          warm.free();
        }
        const handles = Array.from({ length: count }, handle);
        const start = performance.now();
        for (const handle of handles) run(handle);
        entry[name].push((performance.now() - start) * 1000 / count);
        for (const handle of handles) handle.free();
      }
      assert.equal(entry.drive.fixed, entry.drive.original, `case ${entry.index}: drive time`);
    }
  }
}

const median = (values) => {
  const sorted = [...values].sort((a, b) => a - b);
  const middle = Math.floor(sorted.length / 2);
  return sorted.length % 2 ? sorted[middle] : (sorted[middle - 1] + sorted[middle]) / 2;
};
let seed = 174;
const randomIndex = () => {
  seed ^= seed << 13;
  seed ^= seed >>> 17;
  seed ^= seed << 5;
  return (seed >>> 0) % batches;
};
for (const entry of cases) {
  const changes = entry.fixed.map((time, i) => (time / entry.original[i] - 1) * 100);
  const bootstrap = Array.from({ length: 4000 }, () =>
    median(Array.from({ length: batches }, () => changes[randomIndex()]))).sort((a, b) => a - b);
  entry.summary = {
    original_us: median(entry.original), fixed_us: median(entry.fixed),
    paired_change_percent: median(changes), interval_95_percent: [bootstrap[100], bootstrap[3899]],
  };
}
await writeFile(process.env.TEMPO_TIMING_OUTPUT, JSON.stringify({
  batches, count, bootstrap_resamples: 4000, bootstrap_seed: 174, cases,
}));
const slower = cases.filter((entry) => entry.summary.interval_95_percent[0] > 0);
assert.deepEqual(slower.map(({ index, summary }) => ({ index, ...summary })), [],
  "per-leg planning growth outside the paired 95% interval");
console.log(`512 drive-time and paired planning-time checks passed; case 0: ${JSON.stringify(cases[0].summary)}`);
