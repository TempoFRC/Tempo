import type { Lang } from "../../planner/types";
import type { WpilibYear } from "../../code/wpilibNames";
import type { SourceFormat } from "../../code/sourceFormat";
import type { RobotConfig } from "../robot/robotStore";
import { robotSetupCode, type CodeSpelling } from "../robot/code/robotSetupCode";
import { canonicalDeclaration } from "../robot/code/chainSyntax";
import type { ConfigEdit } from "../robot/code/robotCodegen";
import type { RobotPathLimits } from "../robot/code/robotCodegen";
import { poseMembers, posesFile } from "../poses/PoseCodeMode";
import { poseConstantNames } from "../poses/poseConstantNames";
import type { NamedPose } from "../poses/poseStore";
import type { SyncPayload } from "../sync/syncPayload";
import { destinationIssue, PIECES, type CodeDestinations, type Piece } from "./destinations";
import { autosClassSource } from "./autosClass";
import { placement, type Placement } from "./where";

/**
 * which document each definition the autos file carries stands for: every path,
 * and every auto's own Setlist, which read-back needs to know an unnamed one by.
 */
const definitionLinks = (autos: SyncPayload) => [...autos.pathLinks ?? [], ...autos.autoLinks ?? []];

/** A piece of generated code that has a file, as Tempo writes it there. */
export interface RobotCodeFile {
  id: Piece;
  destination: Placement;
  imports: string;
  body: string;
  text: string;
  wholeFile: boolean;
  ready: boolean;
  /** the robot config the setup file carries, as the workspace generates it; read-back compares it to tell whether Tempo changed it. */
  setup?: string;
  /** how `setup` was edited from the statement in the team's file. */
  setupEdit?: ConfigEdit | null;
  /** why the edit of the team's statement could not be made. */
  saveError?: string | null;
  /** what the setup was generated from, which a save has to read back as. */
  setupIntent?: { config: RobotConfig; limits: RobotPathLimits; year: WpilibYear; respell: boolean };
  /** the autos file's path definitions: which path each symbol stands for. */
  pathLinks?: readonly { id: string; symbol: string }[];
  /** the waypoints' constants: which waypoint each name stands for. */
  poseLinks?: readonly { id: string; name: string }[];
}

/** A piece of generated code as it is shown to copy: what its file holds once it has one, else code to paste into a class. */
export interface CodePiece { id: Piece; text: string; ready: boolean }

export const indentSource = (text: string, indent = "    ") => text.split("\n").map((line) => line ? indent + line : line).join("\n");
const packageLine = (name: string) => name ? `package ${name};\n\n` : "";

function namespace(text: string, name: string): string {
  return name ? `namespace ${name.replaceAll(".", "::")} {\n${text}\n}` : text;
}

/** The setup file's first line: who writes the file and what happens to an edit made in it. */
export const SETUP_FILE_NOTE = "Tempo's GUI writes this file and reads your edits back.";

/**
 * The setup file: the robot config and nothing else. Java declares
 * `public static final TempoConfig CONFIG` in a class, Python a module-level
 * `CONFIG`, and C++ a header with an inline `kConfig` in a namespace named for
 * the file's class. Robot code passes the constant to the call that configures
 * Tempo. The file is two-way: an edit made in it is read back into Robot, and
 * its first line says so.
 */
export function setupFileSource(config: RobotConfig, lang: Lang, year: WpilibYear, setup: Placement, limits?: RobotPathLimits, spelling?: CodeSpelling) {
  const generated = robotSetupCode(config, lang, year, limits, spelling);
  // a file of Tempo's declares the constant itself, whatever the class it was read from called it.
  const body = canonicalDeclaration(generated.config, lang);
  const note = `${lang === "python" ? "#" : "//"} ${SETUP_FILE_NOTE}\n`;
  if (lang === "java") {
    return { ...generated, text: `${note}${packageLine(setup.packageName!)}${generated.imports}\n\npublic final class ${setup.className} {\n    private ${setup.className}() {}\n\n${indentSource(body)}\n}\n` };
  }
  if (lang === "python") return { ...generated, text: `${note}${generated.imports}\n\n\n${body}\n` };
  const scope = [...(setup.packageName ?? "").split(".").filter(Boolean), setup.className].join(".");
  return { ...generated, text: `${note}#pragma once\n\n${generated.imports}\n\n${namespace(body, scope)}\n` };
}

/** The config block's first line: who writes the block and what happens to an edit made in it. */
export const SETUP_BLOCK_NOTE = "Tempo's GUI writes this block and reads your edits back.";

/**
 * The robot config as a member of a class of the team's: Java a public static
 * final field, C++ a public inline static member of the class, and Python a
 * constant of the class's module, which is what the setup file holds too. It
 * is written between Tempo's block markers.
 */
export function configBlock(config: string, lang: Lang): string {
  if (lang === "cpp") return `// ${SETUP_BLOCK_NOTE}\npublic:\n${configMember(config, lang)}`;
  return `${lang === "python" ? "#" : "//"} ${SETUP_BLOCK_NOTE}\n${configMember(config, lang)}`;
}

/** The member a config block declares, on its own: what is shown to copy while the config has no file. A C++ class member is `inline static`. */
export function configMember(config: string, lang: Lang): string {
  return lang === "cpp" ? config.replace(/^inline const /, "inline static const ") : config;
}

/**
 * The pieces that have a file, each as a complete file or as the block
 * written into a class of the team's. A piece with no file is left out: it is
 * shown to copy (`copyPieces`) and never written.
 */
export function robotProjectFiles(config: RobotConfig, lang: Lang, year: WpilibYear, destinations: CodeDestinations,
  autos: SyncPayload, poses: readonly NamedPose[], limits: RobotPathLimits, format: SourceFormat = {}, spelling?: CodeSpelling): RobotCodeFile[] {
  const issue = destinationIssue(destinations, lang);
  if (issue) throw new Error(issue);
  const files: RobotCodeFile[] = [];
  const setupAt = placement("setup", lang, destinations);
  if (setupAt) {
    const setup = setupFileSource(config, lang, year, setupAt, limits, spelling);
    const block = setupAt.connected ? configBlock(canonicalDeclaration(setup.config, lang), lang) : null;
    const held = { setup: setup.config, setupEdit: setup.edit, saveError: setup.saveError, setupIntent: { config, limits, year, respell: !!spelling?.respell } };
    files.push(block === null
      ? { id: "setup", destination: setupAt, imports: setup.imports, body: setup.config, text: setup.text, wholeFile: true, ready: setup.ready, ...held }
      : { id: "setup", destination: setupAt, imports: setup.imports, body: block, text: `${setup.imports}\n\n${block}`, wholeFile: false, ready: setup.ready, ...held });
  }
  const target = placement("autos", lang, destinations);
  if (target && !target.connected) {
    const text = autosClassSource(autos.imports, autos.body, lang, year, target, autos.typedNames);
    files.push({ id: "autos", destination: target, imports: autos.imports, body: autos.body, text, wholeFile: true, ready: true, pathLinks: definitionLinks(autos) });
  } else if (target) {
    files.push({ id: "autos", destination: target, imports: autos.imports, body: autos.body,
      text: [autos.imports, autos.body].filter(Boolean).join("\n\n"), wholeFile: false, ready: true, pathLinks: definitionLinks(autos) });
  }
  const poseFile = posesFile(poses, lang, year, destinations, format);
  if (poseFile) {
    files.push({ id: "poses", destination: poseFile.destination, imports: poseFile.imports, body: poseFile.body, text: poseFile.text,
      wholeFile: !poseFile.destination.connected, ready: true,
      poseLinks: [...poseConstantNames(poses, lang)].map(([name, pose]) => ({ id: pose.id, name })) });
  }
  return files;
}

/**
 * Every piece as it is shown to copy. A piece with a file shows what the file
 * holds. One without shows code to paste into a class: the config as a
 * constant, the autos as their definitions, and the waypoints as
 * constants, each under the imports it needs.
 */
export function copyPieces(files: readonly RobotCodeFile[], config: RobotConfig, lang: Lang, year: WpilibYear,
  autos: SyncPayload, poses: readonly NamedPose[], limits: RobotPathLimits, format: SourceFormat = {}): CodePiece[] {
  return PIECES.map((id): CodePiece => {
    const file = files.find((entry) => entry.id === id);
    if (file) return { id, text: file.text, ready: file.ready };
    if (id === "setup") {
      const setup = robotSetupCode(config, lang, year, limits);
      return { id, text: `${setup.imports}\n\n${configMember(setup.config, lang)}`, ready: setup.ready };
    }
    if (id === "autos") return { id, text: [autos.imports, autos.body].filter(Boolean).join("\n\n"), ready: true };
    const members = poseMembers(poses, lang, year, format);
    return { id, text: `${members.imports}\n\n${members.body}`, ready: true };
  });
}
