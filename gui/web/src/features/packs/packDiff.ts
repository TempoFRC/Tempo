// What the active game pack changed since the copy in the robot project, in
// the Field screen's words: "2 avoid zones added, 1 obstacle changed in Field."
// Shapes are matched by their category, id and alliance; two shapes with the
// same id in one category pair up in the order they are written.
import { packView } from "./packDoc";
import type { GamePack, PackShape } from "./packStore";

const CATEGORIES = [
  { key: "obstacle", one: "obstacle", many: "obstacles" },
  { key: "terrain", one: "terrain shape", many: "terrain shapes" },
  { key: "region", one: "region", many: "regions" },
  { key: "avoid", one: "avoid zone", many: "avoid zones" },
] as const;
type Category = (typeof CATEGORIES)[number]["key"];

const categoryOf = (shape: PackShape): Category =>
  shape.bucket === "region" && shape.region?.effect === "avoid" ? "avoid" : shape.bucket;

/** what a shape is on the field: its outline, mirroring and region rules, without how the TOML spells it. */
function shapeBody(shape: PackShape): string {
  const { authored: _authored, ...geom } = shape.geom as PackShape["geom"] & { authored?: unknown };
  // a shape is mirrored unless it says `mirror = false`.
  return JSON.stringify([geom, shape.mirror !== false, shape.mirrorH ?? null, shape.region ?? null]);
}

function grouped(pack: GamePack): Map<string, { category: Category; bodies: string[] }> {
  const groups = new Map<string, { category: Category; bodies: string[] }>();
  for (const shape of pack.shapes) {
    const category = categoryOf(shape);
    const key = `${category}\u0000${shape.id}\u0000${shape.alliance}`;
    const group = groups.get(key) ?? { category, bodies: [] };
    group.bodies.push(shapeBody(shape));
    groups.set(key, group);
  }
  return groups;
}

/** each change from `before` to `after` as a short clause, field-wide changes first, then shapes by category. */
export function packChanges(before: GamePack, after: GamePack): string[] {
  const clauses: string[] = [];
  if (before.name !== after.name) clauses.push(`renamed to ${after.name}`);
  if (before.fieldLen !== after.fieldLen || before.fieldWid !== after.fieldWid) clauses.push("field size changed");
  // a field center that is not set follows the size, so it moves on its own only at the same size.
  const sameSize = before.fieldLen === after.fieldLen && before.fieldWid === after.fieldWid;
  if (before.origin !== after.origin || before.symmetry !== after.symmetry
    || sameSize && JSON.stringify(before.fieldCenter ?? null) !== JSON.stringify(after.fieldCenter ?? null)
    || JSON.stringify(before.paint ?? null) !== JSON.stringify(after.paint ?? null)) clauses.push("field settings changed");
  const counts = new Map<Category, { added: number; changed: number; removed: number }>();
  const count = (category: Category) => counts.get(category) ?? counts.set(category, { added: 0, changed: 0, removed: 0 }).get(category)!;
  const was = grouped(before), now = grouped(after);
  for (const key of new Set([...was.keys(), ...now.keys()])) {
    const old = was.get(key), next = now.get(key);
    const category = (next ?? old)!.category;
    const a = old?.bodies ?? [], b = next?.bodies ?? [];
    const paired = Math.min(a.length, b.length);
    for (let index = 0; index < paired; index++) if (a[index] !== b[index]) count(category).changed++;
    if (b.length > paired) count(category).added += b.length - paired;
    if (a.length > paired) count(category).removed += a.length - paired;
  }
  for (const { key, one, many } of CATEGORIES) {
    const entry = counts.get(key);
    if (!entry) continue;
    for (const verb of ["added", "changed", "removed"] as const) {
      if (entry[verb]) clauses.push(`${entry[verb]} ${entry[verb] === 1 ? one : many} ${verb}`);
    }
  }
  return clauses;
}

/**
 * The robot's copy behind the active pack, as one sentence, or null when there
 * is nothing to say: no copy yet, either side does not parse, or the two differ
 * only in comments or spelling.
 */
export function packBehindSummary(robot: string | null, editor: string): string | null {
  if (robot === null) return null;
  const before = packView(robot), after = packView(editor);
  if (!before || !after) return null;
  const clauses = packChanges(before, after);
  if (!clauses.length) return null;
  const sentence = `${clauses.join(", ")} in Field.`;
  return sentence[0].toUpperCase() + sentence.slice(1);
}
