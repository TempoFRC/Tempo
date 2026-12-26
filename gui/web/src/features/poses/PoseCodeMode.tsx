// the Waypoints screen's Code tab: the library as constants the robot code
// can refer to, with the selected entry's line marked.
import { quantizeDocument } from "../../units/documentPrecision";
import { storedNumber } from "../../units/measurements";
import { useMemo } from "react";
import { create } from "zustand";
import { usePoseStore, sortedPoses, type NamedPose } from "./poseStore";
import { cppConstant, screamingSnake, uniqueNames } from "./poseConstantNames";
import { useSettingsStore } from "../settings/settingsStore";
import { javaImport, javaWpilibName, pythonMember, pythonWpimathImport, type WpilibYear } from "../../code/wpilibNames";
import type { Lang } from "../../planner/types";
import { CodeEditor } from "../../components/code/CodeEditor";
import { downloadTextFile, safeFilename } from "../../platform/saveFile";
import { useWorkspaceActivity, workspaceGeneration } from "../../workspace/activity";
import { useProjectStore } from "../../workspace/projectStore";
import { useCopyText } from "../../components/code/useCopyText";
import { renderTokens, syntaxLines } from "../../components/code/SyntaxCode";
import { SegmentedControl } from "../../components/form/SegmentedControl";
import { Button } from "../../components/Button";
import { placement, type Placement } from "../robotCode/where";
import type { CodeDestinations } from "../robotCode/destinations";
import { selectActivePack, usePackStore } from "../packs/packStore";
import { angleSource, degreesNumber, type SourceFormat } from "../../code/sourceFormat";

/** What a poses file declares for the library: its imports, the comment above the constants and one declaration per entry. */
function poseDeclarations(poses: readonly NamedPose[], lang: Lang, year: WpilibYear, format: SourceFormat): { imports: string[]; comment: string; lines: string[] } {
  poses = quantizeDocument(poses);
  const landmarks = poses.some((p) => p.kind === "landmark");
  const xy = (p: NamedPose) => `${storedNumber(p.x, 3)}, ${storedNumber(p.y, 3)}`;
  const measured = `Field poses in meters, ${format.origin === "fieldCenter" ? "field-center" : "blue-alliance"} origin.`;
  if (lang === "java") {
    const names = uniqueNames(poses, screamingSnake);
    const pose2d = javaWpilibName("edu.wpi.first.math.geometry.Pose2d", year).split(".").pop();
    return {
      imports: [javaImport("edu.wpi.first.math.geometry.Pose2d", year), javaImport("edu.wpi.first.math.geometry.Rotation2d", year),
        ...(landmarks ? [javaImport("edu.wpi.first.math.geometry.Translation2d", year)] : [])],
      comment: `/** ${measured} */`,
      lines: poses.map((p) => p.kind === "landmark"
        ? `public static final Translation2d ${names.get(p.id)} = new Translation2d(${xy(p)});`
        : `public static final ${pose2d} ${names.get(p.id)} = new Pose2d(${xy(p)}, ${angleSource(p.headingRad, lang, format, "rotation")});`),
    };
  }
  if (lang === "python") {
    const names = uniqueNames(poses, screamingSnake);
    return {
      imports: [pythonWpimathImport("wpimath.geometry", ["Pose2d", "Rotation2d", ...(landmarks ? ["Translation2d"] : [])], year)],
      comment: `# ${measured}`,
      lines: poses.map((p) => p.kind === "landmark" ? `${names.get(p.id)} = Translation2d(${xy(p)})`
        : `${names.get(p.id)} = Pose2d(${xy(p)}, ${format.angleUnit === "deg" ? `Rotation2d.${pythonMember("fromDegrees", year)}(${degreesNumber(p.headingRad)})` : `Rotation2d(${storedNumber(p.headingRad)})`})`),
    };
  }
  const names = uniqueNames(poses, cppConstant);
  // 2027 moved the geometry to `wpi::math` and the units to `wpi::units`, in `.hpp` headers.
  const modern = year === "2027";
  const geometry = modern ? "wpi::math" : "frc", units = modern ? "wpi::units" : "units";
  const header = (path: string) => modern ? `#include <wpi/${path}.hpp>` : `#include <${path.replace(/^math\//, "frc/")}.h>`;
  const meters = (p: NamedPose) => `${units}::meter_t{${storedNumber(p.x, 3)}}, ${units}::meter_t{${storedNumber(p.y, 3)}}`;
  return {
    imports: [header("math/geometry/Pose2d"), ...(landmarks ? [header("math/geometry/Translation2d")] : []), header("units/angle"), header("units/length")],
    comment: `// ${measured}`,
    lines: poses.map((p) => p.kind === "landmark" ? `inline const ${geometry}::Translation2d ${names.get(p.id)}{${meters(p)}};`
      : `inline const ${geometry}::Pose2d ${names.get(p.id)}{${meters(p)}, ${units}::${format.angleUnit === "deg" ? `degree_t{${degreesNumber(p.headingRad)}` : `radian_t{${storedNumber(p.headingRad)}`}}};`),
  };
}

/**
 * the library as constants in a file of their own: a waypoint is a Pose2d, a
 * landmark a Translation2d. Java declares them in the class the file is
 * named for, C++ in a namespace of that name, and Python at module level.
 * The text ends with one newline, as every file Tempo writes whole does.
 * `readPoseConstants` reads this text back.
 */
export function poseConstants(poses: readonly NamedPose[], lang: Lang, year: WpilibYear,
  format: SourceFormat & { className: string; packageName?: string }): string {
  const { imports, comment, lines } = poseDeclarations(poses, lang, year, format);
  if (lang === "java") {
    return [...(format.packageName ? [`package ${format.packageName};`, ""] : []), ...imports, "", comment,
      `public final class ${format.className} {`, ...lines.map((line) => `    ${line}`), "}", ""].join("\n");
  }
  if (lang === "python") return [...imports, "", comment, ...lines, ""].join("\n");
  return ["#pragma once", "", ...imports, "", comment,
    `namespace ${[format.packageName?.replaceAll(".", "::"), format.className].filter(Boolean).join("::")} {`, ...lines, "}", ""].join("\n");
}

/**
 * the library as members of a class of the team's, with the imports they
 * need: Java `public static final` fields, C++ static members in a `public:`
 * section, and Python constants of the class's module. Code names them
 * through that class, and `readPoseConstants` reads them back.
 */
export function poseMembers(poses: readonly NamedPose[], lang: Lang, year: WpilibYear, format: SourceFormat = {}): { imports: string; body: string } {
  const { imports, comment, lines } = poseDeclarations(poses, lang, year, format);
  const body = lang === "cpp" ? [comment, "public:", ...lines.map((line) => `static ${line}`)] : [comment.replace(/^\/\*\* (.*) \*\/$/, "// $1"), ...lines];
  return { imports: imports.join("\n"), body: body.join("\n") };
}

/** a constant read from a poses file: a Pose2d carries a heading, a Translation2d is a landmark. */
export type PoseConstant = { name: string; x: number; y: number } & ({ kind: "waypoint"; headingRad: number } | { kind: "landmark" });

const NUMBER = String.raw`[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?`;
const JAVA_POSE = new RegExp(String.raw`static\s+final\s+(?:[\w.]+\.)?(Pose2d|Translation2d)\s+(\w+)\s*=\s*new\s+(?:[\w.]+\.)?(?:Pose2d|Translation2d)\s*\(\s*(${NUMBER})\s*,\s*(${NUMBER})\s*(?:,\s*([^;]*?))?\)\s*;`, "g");
const PYTHON_POSE = new RegExp(String.raw`^(\w+)\s*=\s*(Pose2d|Translation2d)\(\s*(${NUMBER})\s*,\s*(${NUMBER})\s*(?:,\s*(.*?))?\)\s*$`, "gm");
const CPP_UNITS = String.raw`(?:wpi::)?units::`;
const CPP_POSE = new RegExp(String.raw`inline\s+const\s+(?:frc|wpi::math)::(Pose2d|Translation2d)\s+(\w+)\s*\{\s*${CPP_UNITS}meter_t\{(${NUMBER})\}\s*,\s*${CPP_UNITS}meter_t\{(${NUMBER})\}\s*(?:,\s*${CPP_UNITS}(radian_t|degree_t)\{(${NUMBER})\}\s*)?\}\s*;`, "g");

function rotationRad(source: string): number {
  const call = new RegExp(String.raw`^(?:new\s+)?Rotation2d(?:\.(fromDegrees|fromRadians|from_degrees))?\(\s*(${NUMBER})\s*\)$`).exec(source.trim());
  if (!call) throw new Error(`Unreadable rotation: ${source.trim()}`);
  return call[1] === "fromDegrees" || call[1] === "from_degrees" ? Number(call[2]) * Math.PI / 180 : Number(call[2]);
}

/**
 * the constants of a poses file `poseConstants` wrote, in file order. Names are
 * the constants' own; the library's display names do not survive the round
 * trip.
 */
export function readPoseConstants(source: string, lang: Lang): PoseConstant[] {
  return poseConstantSpans(source, lang).map((span) => span.constant);
}

/** each constant of a poses file with where its declaration starts and ends in `source`. */
export function poseConstantSpans(source: string, lang: Lang): { constant: PoseConstant; start: number; end: number }[] {
  const out: { constant: PoseConstant; start: number; end: number }[] = [];
  const push = (m: RegExpMatchArray, constant: PoseConstant) => out.push({ constant, start: m.index!, end: m.index! + m[0].length });
  if (lang === "java") {
    for (const m of source.matchAll(JAVA_POSE)) {
      const [, type, name, x, y, rotation] = m;
      push(m, type === "Translation2d" ? { name, kind: "landmark", x: Number(x), y: Number(y) }
        : { name, kind: "waypoint", x: Number(x), y: Number(y), headingRad: rotationRad(rotation ?? "") });
    }
  } else if (lang === "python") {
    for (const m of source.matchAll(PYTHON_POSE)) {
      const [, name, type, x, y, rotation] = m;
      push(m, type === "Translation2d" ? { name, kind: "landmark", x: Number(x), y: Number(y) }
        : { name, kind: "waypoint", x: Number(x), y: Number(y), headingRad: rotationRad(rotation ?? "") });
    }
  } else {
    for (const m of source.matchAll(CPP_POSE)) {
      const [, type, name, x, y, unit, angle] = m;
      if (type === "Pose2d" && !unit) throw new Error(`Unreadable rotation: ${name} has none`);
      push(m, type === "Translation2d" ? { name, kind: "landmark", x: Number(x), y: Number(y) }
        : { name, kind: "waypoint", x: Number(x), y: Number(y), headingRad: unit === "degree_t" ? Number(angle) * Math.PI / 180 : Number(angle) });
    }
  }
  return out;
}

/**
 * the waypoints as their home takes them: a whole file named for its class,
 * or a block of members in a class of the team's. Null while the waypoints
 * have no file.
 */
export function posesFile(poses: readonly NamedPose[], lang: Lang, year: WpilibYear, destinations: CodeDestinations,
  format: SourceFormat = {}): { destination: Placement; name: string; text: string; imports: string; body: string } | null {
  const destination = placement("poses", lang, destinations);
  if (!destination) return null;
  if (destination.connected) {
    const members = poseMembers(poses, lang, year, format);
    return { destination, name: destination.file, text: `${members.imports}\n\n${members.body}`, ...members };
  }
  const text = poseConstants(poses, lang, year, { ...format, className: destination.className!, packageName: destination.packageName });
  return { destination, name: destination.file, text, imports: "", body: text };
}

/** the constant `poseConstants` declares for entry `id` in `lang`, such as `HUB_SHOT` or `kHubShot`. */
export function poseConstantName(poses: readonly NamedPose[], id: string, lang: Lang): string | null {
  return uniqueNames(poses, lang === "cpp" ? cppConstant : screamingSnake).get(id) ?? null;
}

/** the index of the line in `text` that declares `name`, or -1. */
export function declarationLine(text: string, name: string): number {
  const declares = new RegExp(String.raw`(?:^|\s)${name}\s*(?:=|\{)`);
  return text.split("\n").findIndex((line) => declares.test(line));
}

interface PoseCodeDraft {
  text: string;
  generated: string;
}

const usePoseCodeDrafts = create<{
  drafts: Readonly<Record<string, PoseCodeDraft>>;
  setDraft: (scope: string, draft?: PoseCodeDraft) => void;
}>((set) => ({
  drafts: {},
  setDraft: (scope, draft) => set(({ drafts }) => {
    const other = { ...drafts };
    if (draft) other[scope] = draft;
    else delete other[scope];
    return { drafts: other };
  }),
}));

const LANGUAGES = [{ value: "java", label: "Java" }, { value: "python", label: "Python" }, { value: "cpp", label: "C++" }];

/**
 * the waypoints code on the panel's Code tab: the language, the numbered
 * lines with the selected entry's declaration marked, then Copy. It shows
 * what the waypoints' file holds once they have one, and before that the
 * constants as members to paste into a class.
 */
export function PoseCodeView({ lang, onLang, selectedId }: { lang: Lang; onLang: (lang: Lang) => void; selectedId: string | null }) {
  const poses = usePoseStore((s) => s.poses);
  const wpilibYear = useSettingsStore((s) => s.wpilibYear);
  const destinations = useSettingsStore((s) => s.robotCode[lang]);
  const angleUnit = useSettingsStore((s) => s.angularUnit);
  const origin = usePackStore((s) => selectActivePack(s)?.origin);
  const codebaseDir = useSettingsStore((s) => s.codebaseDir);
  const activity = useWorkspaceActivity();
  const revision = useProjectStore((s) => s.generation);
  const scope = JSON.stringify([activity, workspaceGeneration(), revision, codebaseDir, lang, wpilibYear, destinations.homes.poses]);
  const draft = usePoseCodeDrafts((state) => state.drafts[scope]);
  const setDraft = usePoseCodeDrafts((state) => state.setDraft);
  const list = useMemo(() => sortedPoses(poses), [poses]);
  const file = useMemo(() => posesFile(list, lang, wpilibYear, destinations, { angleUnit, origin }), [list, lang, wpilibYear, destinations, angleUnit, origin]);
  const text = useMemo(() => {
    if (file) return file.text;
    const members = poseMembers(list, lang, wpilibYear, { angleUnit, origin });
    return `${members.imports}\n\n${members.body}`;
  }, [file, list, lang, wpilibYear, angleUnit, origin]);
  // a whole file's last line ends with a newline, which is no line of its own to number.
  const lines = useMemo(() => syntaxLines(text.replace(/\n$/, ""), lang), [text, lang]);
  const name = selectedId ? poseConstantName(list, selectedId, lang) : null;
  const marked = name ? declarationLine(text, name) : -1;
  const empty = list.length === 0;
  const visibleText = draft?.text ?? (empty ? "" : text);
  const copy = useCopyText(visibleText.trim() ? visibleText : null);
  const exportName = safeFilename(file?.name ?? (lang === "java" ? "FieldPoses.java" : lang === "python" ? "field_poses.py" : "FieldPoses.h"));

  return (
    <section className="pose-code" aria-label="Generated waypoints code" data-testid="pose-code" data-pose-code>
      <div className="pose-code__bar">
        <span className="pose-code__spacer" />
        <SegmentedControl size="sm" ariaLabel="Language" options={LANGUAGES} value={lang} onChange={(value) => onLang(value as Lang)} />
      </div>
      {draft ? <div className="pose-code__draft">
        <p className="pose-code__status">Draft for copy or download. Saved waypoints are unchanged.</p>
        {draft.generated !== text && <p className="pose-code__status">Generated code changed. Reset to use the latest version.</p>}
        <CodeEditor key={scope} ariaLabel="Edit waypoints code" value={draft.text}
          onChange={(next) => setDraft(scope, { ...draft, text: next })} language={lang} />
      </div> : empty ? <p className="pose-code__empty">No saved waypoints yet. Add one on the field and its constant appears here.</p>
        : <div className="pose-code__source" role="region" aria-label="Code" tabIndex={0}>
          {lines.map((line, index) => <div key={index} className="pose-code__line" data-marked={index === marked || undefined}>
            <span className="pose-code__number" aria-hidden="true">{index + 1}</span>
            <span className="pose-code__text">{renderTokens(line.text, line.tokens)}</span>
          </div>)}
        </div>}
      <div className="pose-code__foot">
        <span className="pose-code__status" role="status">{copy.copied ? "Copied" : ""}</span>
        {draft ? <>
          <Button size="sm" onClick={() => setDraft(scope)}>Reset to generated</Button>
          <Button size="sm" disabled={!visibleText.trim()} onClick={() => downloadTextFile(exportName, visibleText)}>Download draft</Button>
        </> : <Button size="sm" disabled={empty} onClick={() => setDraft(scope, { text, generated: text })}>Edit code</Button>}
        <Button size="sm" variant="primary" disabled={!visibleText.trim()} onClick={() => { void copy.copy(); }}>Copy</Button>
      </div>
      {copy.error && <p className="pose-code__error" role="alert">{copy.error}</p>}
    </section>
  );
}
