// The Tempo vendordep descriptors a GUI build carries, so the Code screen can
// add one to a robot project that has none. Each descriptor is read at build
// time from this checkout's own `gradlew vendordep` output
// (java/dist/vendordep*/); the file names, uuids and versions it must carry
// come from java/build.gradle. A descriptor that disagrees with build.gradle
// (an older build's output, another version) is left out, so a build without
// fresh vendordep output carries none and the offer explains that. The
// robotpy-tempo version comes from python/: the version a wheel built from
// this checkout carries.
import { existsSync, readdirSync, readFileSync } from "node:fs";
import { join, resolve } from "node:path";
import type { Plugin } from "vite";

export const VENDORDEPS_MODULE = "virtual:tempo-vendordeps";
const RESOLVED = `\0${VENDORDEPS_MODULE}`;

export interface BundledVendordeps {
  /** the 2026 artifact version, `tempoBaseVersion` in java/build.gradle. */
  version: string;
  /** the robotpy-tempo version a RobotPy project pins; see `wheelVersion`. */
  pythonVersion: string;
  /** the stable WPILib version Tempo.json builds against. */
  wpilib2026Version: string;
  /** the 2027 bundle a build makes when none is named. */
  defaultBundle: string;
  /** each 2027 bundle: the WPILib version it is built against and its descriptor's file name. */
  bundles: { id: string; wpilibVersion: string; fileName: string }[];
  /** descriptor text by file name: Tempo.json, Tempo-wpilib2027-<bundle>.json. */
  descriptors: Record<string, string>;
  /** why descriptors were left out, for the build log. */
  skipped: string[];
}

const required = (text: string, pattern: RegExp, what: string) => {
  const match = pattern.exec(text);
  if (!match) throw new Error(`java/build.gradle: cannot find ${what}`);
  return match[1];
};

/** The vendordep lines java/build.gradle defines, and the descriptors `dist` holds for them. */
export function readVendordeps(gradle: string, dist: string): Omit<BundledVendordeps, "pythonVersion"> {
  const version = required(gradle, /def tempoBaseVersion = .*?\?: '([^']+)'/, "tempoBaseVersion");
  const wpilib2026Version = required(gradle, /def wpilib2026Version = '([^']+)'/, "wpilib2026Version");
  const defaultBundle = required(gradle, /def wpilib2027BundleId = .*?\?: '([^']+)'/, "wpilib2027BundleId");
  const uuid2026 = required(gradle, /def tempoVendordepUuid = '([^']+)'/, "tempoVendordepUuid");
  const table = required(gradle, /def wpilib2027Bundles = \[([\s\S]*?)\n\]/, "wpilib2027Bundles");
  const rows = [...table.matchAll(/^ {4}(\w+): \[([\s\S]*?)^ {4}\]/gm)].map((row) => ({
    id: row[1],
    wpilibVersion: required(row[2], /wpilibVersion\s*: '([^']+)'/, `${row[1]} wpilibVersion`),
    uuid: required(row[2], /vendordepUuid\s*: '([^']+)'/, `${row[1]} vendordepUuid`),
    fileName: `Tempo-wpilib2027-${row[1]}.json`,
  }));
  if (!rows.length) throw new Error("java/build.gradle: wpilib2027Bundles has no rows");
  const lines = [{ dir: "vendordep", fileName: "Tempo.json", uuid: uuid2026, version },
    ...rows.map((row) => ({ dir: `vendordep-wpilib2027-${row.id}`, fileName: row.fileName, uuid: row.uuid, version: `${version}-wpilib2027-${row.id}` }))];
  const descriptors: Record<string, string> = {};
  const skipped: string[] = [];
  for (const line of lines) {
    const path = join(dist, line.dir, line.fileName);
    if (!existsSync(path)) continue;
    const text = readFileSync(path, "utf8");
    let json: { fileName?: unknown; uuid?: unknown; version?: unknown };
    try { json = JSON.parse(text); } catch { skipped.push(`${line.fileName}: not JSON`); continue; }
    if (json.fileName !== line.fileName || json.uuid !== line.uuid || json.version !== line.version) {
      skipped.push(`${line.fileName}: names ${String(json.version)}, build.gradle builds ${line.version}`);
      continue;
    }
    descriptors[line.fileName] = text;
  }
  // folders of bundles build.gradle no longer lists are reported, never carried.
  if (existsSync(dist)) {
    for (const entry of readdirSync(dist)) {
      if (entry.startsWith("vendordep") && !lines.some((line) => line.dir === entry)) skipped.push(`${entry}: not a line in build.gradle`);
    }
  }
  return { version, wpilib2026Version, defaultBundle,
    bundles: rows.map(({ id, wpilibVersion, fileName }) => ({ id, wpilibVersion, fileName })), descriptors, skipped };
}

/** the release python/pyproject.toml names, which every plain semver wheel of this checkout matches. */
export function pythonRelease(pyproject: string): string {
  const header = /^\[tool\.hatch\.metadata\.hooks\.custom\][ \t]*$/m.exec(pyproject);
  if (!header) throw new Error("python/pyproject.toml: cannot find [tool.hatch.metadata.hooks.custom]");
  const body = pyproject.slice(header.index + header[0].length).split(/^\[/m)[0];
  const match = /^version\s*=\s*"([^"]+)"/m.exec(body);
  if (!match) throw new Error("python/pyproject.toml: cannot find the release version");
  return match[1];
}

const escaped = (text: string) => text.replace(/[.*+?^${}()|[\]\\]/g, "\\$&");

/**
 * The robotpy-tempo version a wheel built from this checkout carries, by the
 * rule `wheel_version` in python/hatch_build.py applies: TEMPO_WHEEL_VERSION
 * when set, which must match the release, else the release. Legacy rc
 * releases also accept a post-release. Without the variable, the drop
 * python/build-wheels.sh last built (python/dist-wheels/VERSION) stands in
 * for it when it belongs to the same
 * release; one from another release is reported in `skipped` and left out.
 */
export function wheelVersion(release: string, env: string | undefined, lastDrop: string | null, skipped: string[] = []): string {
  const legacy = /^[0-9]+\.[0-9]+\.[0-9]+rc[0-9]+$/.test(release);
  const ofRelease = (version: string) => legacy
    ? new RegExp(`^${escaped(release)}(\\.post\\d+)?$`).test(version)
    : version === release;
  if (env) {
    if (!ofRelease(env)) throw new Error(`TEMPO_WHEEL_VERSION=${env} does not match release ${release}`);
    return env;
  }
  const drop = lastDrop?.trim();
  if (drop && ofRelease(drop)) return drop;
  if (drop) skipped.push(`python/dist-wheels/VERSION: ${drop} does not match release ${release}`);
  return release;
}

/** Serves `virtual:tempo-vendordeps` from java/build.gradle, java/dist and python/. */
export function tempoVendordeps(repo: string): Plugin {
  const gradlePath = resolve(repo, "java/build.gradle");
  const dist = resolve(process.env.TEMPO_VENDORDEP_DIST ?? resolve(repo, "java/dist"));
  const pyprojectPath = resolve(repo, "python/pyproject.toml");
  const lastDropPath = resolve(repo, "python/dist-wheels/VERSION");
  let building = false;
  return {
    name: "tempo-vendordeps",
    configResolved: (config) => { building = config.command === "build"; },
    resolveId: (id) => id === VENDORDEPS_MODULE ? RESOLVED : null,
    load(id) {
      if (id !== RESOLVED) return null;
      this.addWatchFile(gradlePath);
      this.addWatchFile(pyprojectPath);
      const data = readVendordeps(readFileSync(gradlePath, "utf8"), dist);
      for (const reason of data.skipped) this.warn(`vendordep left out of the GUI build: ${reason}`);
      for (const line of [{ fileName: "Tempo.json" }, ...data.bundles]) {
        if (building && !data.descriptors[line.fileName]) this.warn(`no ${line.fileName} in ${dist}: run gradlew vendordep for its line before a release build`);
      }
      const ignored: string[] = [];
      const pythonVersion = wheelVersion(pythonRelease(readFileSync(pyprojectPath, "utf8")), process.env.TEMPO_WHEEL_VERSION,
        existsSync(lastDropPath) ? readFileSync(lastDropPath, "utf8") : null, ignored);
      for (const reason of ignored) this.warn(`robotpy-tempo version left out of the GUI build: ${reason}`);
      const carried = { version: data.version, pythonVersion, wpilib2026Version: data.wpilib2026Version, defaultBundle: data.defaultBundle,
        bundles: data.bundles, descriptors: data.descriptors };
      return `export default ${JSON.stringify(carried)};`;
    },
  };
}
