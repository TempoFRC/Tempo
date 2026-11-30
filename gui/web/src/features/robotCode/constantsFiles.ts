// The connected constants files as the Code screen's "Tempo reads" list shows
// them: one entry per file, with its text, the bindings that read it and the
// constants it declares.
import type { RobotConstantReference } from "../robot/constantBindings";
import { constantsBase, type ConstantsConnection, type RobotConstantsCatalog } from "../robot/constantStore";
import { readCodeFile } from "../sync/sourceFiles";
import type { ConstantsState } from "./codeFiles";

/** a constants file's row: `constants` for the first connected file, `constants:<path>` for the others. */
export const constantsFileId = (index: number, path: string) => index === 0 ? "constants" as const : `constants:${path}` as const;
export const isConstantsFile = (id: string) => id === "constants" || id.startsWith("constants:");

/** one file's text as read now, or why it couldn't be read. */
export interface ConstantSource { path: string; source: string | null; error?: string }

/** reads each connected file; one that can't be read keeps its error and leaves the others. */
export function readConstantSources(connection: ConstantsConnection): Promise<ConstantSource[]> {
  const base = constantsBase(connection.root);
  return Promise.all(connection.paths.map((path) => readCodeFile(base, path).then(
    (source): ConstantSource => ({ path, source }),
    (error: unknown): ConstantSource => ({ path, source: null, error: error instanceof Error ? error.message : String(error) }))));
}

/** whether `expression` reads the constant `reference`, as a whole name. */
const reads = (expression: string, reference: string) => {
  const at = expression.indexOf(reference);
  return at >= 0 && !/[\w.]/.test(expression[at - 1] ?? "") && !/\w/.test(expression[at + reference.length] ?? "");
};

/**
 * Each connected file's state. A binding counts for the file whose constant
 * it reads; `error` is the file's read error, else the connection's error
 * when it concerns this file.
 */
export function constantsStates(connection: ConstantsConnection, sources: readonly ConstantSource[],
  bindings: Readonly<Record<string, RobotConstantReference>> | undefined, catalog: RobotConstantsCatalog | null,
  error: string | null): ConstantsState[] {
  const root = constantsBase(connection.root);
  const expressions = Object.values(bindings ?? {}).map((entry) => entry.expression);
  const nameOf = (path: string) => path.split("/").at(-1)!;
  // a read error names its file when several are connected; any other error shows on the first file.
  const owner = !error ? null : connection.paths.find((path) => connection.paths.length > 1 && error.startsWith(`${nameOf(path)}: `)) ?? connection.paths[0];
  return connection.paths.map((path) => {
    const read = sources.find((entry) => entry.path === path);
    const file = catalog?.files.find((entry) => entry.path === path);
    const names = file ? expressions.filter((expression) => file.catalog.constants.some((entry) => reads(expression, entry.expression))) : [];
    const resolved = file?.catalog.constants.filter((entry) => entry.value !== undefined);
    // one constant can feed several properties (a bumper thickness feeds all four); it counts once.
    const bound = resolved ? resolved.filter((entry) => names.some((expression) => reads(expression, entry.expression))).length : names.length;
    return { root, path, source: read?.source ?? null, bound, names, count: resolved?.length, error: read?.error ?? (owner === path ? error : null) };
  });
}
