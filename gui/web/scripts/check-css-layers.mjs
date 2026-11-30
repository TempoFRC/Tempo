// fail the build if a shared primitive could outrank a screen's own styles.
//
// tokens.css and primitives.css put the global base and the shared primitives in
// the tempo-base and tempo-primitives cascade layers; every screen stylesheet is
// unlayered. An unlayered rule beats a layered one whatever the bundle order, so
// a screen's override of a primitive holds in the production bundle only while
// (1) the layer order is declared before any layered rule, (2) every primitive
// rule is inside its layer and (3) no screen rule is. This reads the built CSS.
//
//   node scripts/check-css-layers.mjs [dist directory]
import { readdirSync, readFileSync } from "node:fs";
import { join, resolve } from "node:path";
import { fileURLToPath } from "node:url";

/** a primitive's class at the start of a selector. */
export const PRIMITIVE = /^\.tempo-(page-header|group|setting|section-label|section|empty|tag|issue-text|h3|display|code|kbd|input)(?:__[a-z-]+|--[a-z-]+)?(?![\w-])/;

/** every style rule in `css` with its selector and the at-rule preludes around it. */
export function rules(css) {
  const out = [];
  const stack = [];
  let prelude = "";
  let quote = null;
  for (let i = 0; i < css.length; i++) {
    const ch = css[i];
    if (quote) { prelude += ch; if (ch === quote && css[i - 1] !== "\\") quote = null; continue; }
    if (ch === "/" && css[i + 1] === "*") { const end = css.indexOf("*/", i + 2); i = end < 0 ? css.length : end + 1; continue; }
    if (ch === '"' || ch === "'") { quote = ch; prelude += ch; continue; }
    if (ch === "{") {
      const head = prelude.trim();
      if (!head.startsWith("@")) out.push({ selector: head, context: stack.filter((entry) => entry.startsWith("@")) });
      stack.push(head); prelude = "";
    } else if (ch === "}") { stack.pop(); prelude = ""; }
    else if (ch === ";" && !stack.some((entry) => !entry.startsWith("@"))) {
      const statement = prelude.trim();
      if (statement.startsWith("@layer")) out.push({ statement, context: [...stack] });
      prelude = "";
    } else prelude += ch;
  }
  return out;
}

const layerOf = (context) => context.find((entry) => entry.startsWith("@layer"))?.replace(/^@layer\s*/, "").trim();

/** what breaks the rule that screen styles outrank the shared layers, one line each. */
export function layerProblems(css) {
  const problems = [];
  const all = rules(css);
  const order = all.findIndex((rule) => rule.statement && /^@layer\s*tempo-base\s*,\s*tempo-primitives$/.test(rule.statement));
  const firstLayered = all.findIndex((rule) => rule.selector !== undefined && layerOf(rule.context));
  if (order < 0) problems.push("the layer order @layer tempo-base, tempo-primitives is not declared");
  else if (firstLayered >= 0 && firstLayered < order) problems.push("a layered rule comes before the layer order is declared");
  let primitives = 0;
  for (const rule of all) {
    if (rule.selector === undefined) continue;
    const layer = layerOf(rule.context);
    const primitive = rule.selector.split(",").some((part) => PRIMITIVE.test(part.trim()));
    if (primitive && layer === "tempo-primitives") primitives++;
    else if (primitive) problems.push(`primitive rule outside tempo-primitives: ${rule.selector}`);
    else if (layer && layer !== "tempo-base") problems.push(`rule in unexpected layer ${layer}: ${rule.selector}`);
    else if (layer === "tempo-base" && /^\.(?!selectable)/.test(rule.selector)) problems.push(`class rule in tempo-base: ${rule.selector}`);
  }
  if (primitives === 0) problems.push("no primitive rules found in tempo-primitives");
  return problems;
}

if (process.argv[1] && resolve(process.argv[1]) === fileURLToPath(import.meta.url)) {
  const dist = resolve(process.argv[2] ?? "dist");
  const assets = join(dist, "assets");
  const sheets = readdirSync(assets).filter((name) => name.endsWith(".css"));
  const problems = sheets.flatMap((name) => layerProblems(readFileSync(join(assets, name), "utf8")).map((problem) => `${name}: ${problem}`));
  if (sheets.length === 0) problems.push(`no stylesheets in ${assets}`);
  const css = sheets.map((name) => readFileSync(join(assets, name), "utf8")).join("\n");
  // App Settings stacks its rows in a narrow dialog by overriding the shared row's columns.
  const stacked = rules(css).some((rule) => rule.selector === ".app-settings-row" && rule.context.some((entry) => entry.startsWith("@container")) && !layerOf(rule.context));
  if (!stacked) problems.push("App Settings' narrow-dialog row override is missing or layered");
  if (problems.length) {
    console.error(`CSS layers:\n  ${problems.join("\n  ")}`);
    process.exit(1);
  }
  console.log(`CSS layers: screen styles outrank the shared layers in ${sheets.length} stylesheet(s)`);
}
