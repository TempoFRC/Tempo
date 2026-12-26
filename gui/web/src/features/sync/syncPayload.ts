import { joinQuantityText, QuantityError, type QuantityText } from "../../units/measurements";
import { buildAutoCodegenIr, type AutoCodegenLookup } from "../../code/autoIr";
import { emitAutoCodegenIr } from "../../code/codegen";
import { blocksLanguage } from "../../code/exportIssues";
import { useProjectStore, type AutoProject, type PathProject } from "../../workspace/projectStore";
import { buildNamedCommandLookup } from "../bindings/commandLookup";
import { buildSensorLookup } from "../bindings/sensorLookup";
import { buildEffectMap, resolveSegmentExtensions } from "../bindings/extensionResolve";
import { useBindingsStore } from "../bindings/bindingsStore";
import { useAutoEditorStore } from "../autos/autoEditorStore";
import { codeOnlyOf, type SetlistNode } from "../autos/tree";
import { validateAuto } from "../autos/validate";
import { pathRoute } from "../autos/pathRoute";
import { selectActivePack, usePackStore } from "../packs/packStore";
import { isPathOpen, useEditorStore } from "../paths/pathEditorStore";
import { useRobotStore } from "../robot/robotStore";
import { useSettingsStore } from "../settings/settingsStore";
import { sourceMask } from "../../code/existing";
import type { Lang } from "../../planner/types";
import { autosRegister } from "../robotCode/destinations";
import { commandAlias } from "../bindings/cppNames";

/** the source symbol Tempo generated for a path. */
export interface PathSourceLink { id: string; symbol: string }

/** the names `body` writes that Library lists no command or sensor for, as the documents spell them. */
export interface TypedNames {
  /** each typed End when, and each condition a waypoint command starts on: a plain name, or a method's name(). */
  conditions: string[];
  /** each waypoint command, fallback and arrive-with command no Library command is named by. */
  commands: string[];
}

/** `autoLinks`: each auto's own Setlist symbol, which read-back needs for an unnamed one. */
export interface SyncPayload { imports: string; body: string; pathLinks?: PathSourceLink[]; autoLinks?: PathSourceLink[]; typedNames?: TypedNames }

/** what the paths and autos name in code besides Library's commands and sensors. */
function typedNames(paths: Record<string, PathProject>, autos: Record<string, AutoProject>, aliases: ReadonlySet<string>): TypedNames {
  const conditions = new Set<string>(), commands = new Set<string>();
  const command = (alias: string | undefined) => { if (alias?.trim() && !aliases.has(alias.trim())) commands.add(alias.trim()); };
  for (const path of Object.values(paths)) {
    for (const waypoint of path.waypoints.slice(1)) {
      if (!waypoint.untilSensor?.trim() && waypoint.until?.trim()) conditions.add(waypoint.until.trim());
      for (const event of waypoint.events ?? []) {
        command(event.name);
        if (event.condition?.kind === "when" && event.condition.name?.trim()) conditions.add(event.condition.name.trim());
      }
      command(waypoint.failCase?.command);
      command(waypoint.arriveWith?.command);
    }
  }
  const visit = (node: SetlistNode): void => {
    if (node.kind === "composer" || node.kind === "to") {
      for (const entry of node.commands ?? []) {
        if (entry.phase === "endWhen" && !entry.untilSensor?.trim() && entry.until?.trim()) conditions.add(entry.until.trim());
      }
    }
    if (node.kind === "group") node.children.forEach(visit);
    if (node.kind === "check") [node.yes, node.no].forEach((side) => { if (side) visit(side); });
  };
  Object.values(autos).forEach((auto) => visit(auto.root));
  return { conditions: [...conditions], commands: [...commands] };
}

function withoutGeneratedComments(source: string, language: Lang): string {
  let result = source;
  for (const start of [...sourceMask(source, language).lineComments].reverse()) {
    const end = source.indexOf("\n", start);
    result = result.slice(0, start) + result.slice(end < 0 ? source.length : end);
  }
  return result.split("\n").map((line) => line.trimEnd()).join("\n").replace(/\n{3,}/g, "\n\n").trim();
}

/** the sync root runs every auto, so one problem can reach it through several steps. */
function distinctMessages(issues: readonly { message: QuantityText }[]): QuantityText {
  return joinQuantityText([...new Map(issues.map(({ message }) => [JSON.stringify(message), message])).values()], "\n");
}

/**
 * what stops each auto's export, each message after the auto's name. The robot
 * builds every auto on its own, so each is validated as the Autos screen
 * validates it, never as part of the root that runs them all, where paths of
 * unrelated autos would meet. An issue moved onto a step from the auto it runs
 * is that auto's own, and the checks of a path's own data (`key`) are the
 * emitter's, for every path the file writes.
 */
function autoExportIssues(autos: Record<string, AutoProject>, paths: Record<string, PathProject>, lookup: AutoCodegenLookup,
  language: Lang, chooser: boolean): QuantityText[] {
  const messages: QuantityText[] = [];
  for (const auto of Object.values(autos)) {
    const issues = validateAuto(auto.root, {
      hostSetlistId: auto.id, allianceGeometry: lookup.allianceGeometry, namedCommands: lookup.namedCommands, sensors: lookup.sensors, effects: lookup.effects,
      composerRoute: (id) => pathRoute(paths[id]), composerPath: (id) => paths[id],
      setlistRoot: (id) => autos[id]?.root, setlistName: (id) => autos[id]?.name, language,
      ...(chooser ? { registeredAutos: Object.values(autos) } : {}),
    });
    for (const issue of issues) {
      if (!blocksLanguage(issue, language) || issue.sources || issue.key != null) continue;
      // the shared name's message names every auto that has it.
      messages.push(issue.code === "duplicate_auto_name" ? issue.message : joinQuantityText([auto.name, issue.message], ": "));
    }
  }
  return messages;
}

function checkFiniteNumbers(value: unknown, name: string): void {
  if (typeof value === "number" && !Number.isFinite(value)) {
    throw new Error(`${name} contains an invalid number. Correct it before syncing.`);
  }
  if (Array.isArray(value)) value.forEach((child) => checkFiniteNumbers(child, name));
  else if (value && typeof value === "object") Object.values(value).forEach((child) => checkFiniteNumbers(child, name));
}

function autosPayload(language: Lang): SyncPayload {
  const projects = useProjectStore.getState();
  const pathEditor = useEditorStore.getState();
  const autoEditor = useAutoEditorStore.getState();
  const screen = pathEditor.screen;
  const activePath = isPathOpen(pathEditor);
  const activeAuto = screen.view === "auto" && screen.id === autoEditor.auto?.id;
  if (activePath && pathEditor.codeBlocked || activeAuto && autoEditor.codeBlocked) {
    throw new Error("An open code editor has incomplete or invalid code. Correct it before syncing.");
  }
  const paths = { ...projects.paths };
  const autos = { ...projects.autos };
  const currentPath = activePath && pathEditor.dirty ? pathEditor.currentProject() : null;
  if (currentPath) paths[currentPath.id] = currentPath;
  if (activeAuto && autoEditor.dirty && autoEditor.auto && autos[autoEditor.auto.id]) autos[autoEditor.auto.id] = autoEditor.auto;
  // a path with no waypoints has no Composer to write; an auto that drives one is refused by name as each auto is validated.
  const written = Object.values(paths).filter((path) => path.waypoints.length > 0).map((path) => path.id);
  if (!written.length && !Object.keys(autos).length) return { imports: "", body: "", pathLinks: [] };

  const robot = useRobotStore.getState().config;
  const bindings = useBindingsStore.getState().bindings;
  const effects = buildEffectMap(bindings.commands, robot.extensions ?? []);
  Object.values(autos).forEach((auto) => checkFiniteNumbers(auto, auto.name));
  for (const [id, path] of Object.entries(paths)) {
    checkFiniteNumbers(path, path.name);
    const extensions = resolveSegmentExtensions(path.waypoints, effects);
    paths[id] = { ...path, waypoints: path.waypoints.map((waypoint, index) => index === 0 ? waypoint : {
      ...waypoint,
      extensionMode: extensions[index] ? "custom" : "none",
      extension: extensions[index],
    }) };
  }
  const namedCommands = buildNamedCommandLookup(bindings.commands);
  const lookup: AutoCodegenLookup = {
    allianceGeometry: selectActivePack(usePackStore.getState()) ?? undefined,
    composer: (id) => paths[id], setlist: (id) => autos[id], namedCommands,
    sensors: buildSensorLookup(bindings.sensors), effects,
  };
  let rootId = "tempo-sync-root";
  while (paths[rootId] || autos[rootId]) rootId += "-root";
  const root: AutoProject = {
    id: rootId, name: "Tempo source sync", createdAt: 0, updatedAt: 0,
    root: {
      kind: "group", type: "sequence", id: `${rootId}-nodes`, children: [
        ...written.map((id) => ({ kind: "composer" as const, id: `${rootId}-path-${id}`, composerId: id })),
        ...Object.values(autos).map((auto) => ({ kind: "setlist" as const, id: `${rootId}-auto-${auto.id}`, setlistId: auto.id })),
      ],
    },
  };
  const { wpilibYear, angularUnit, robotCode, commandsVersion } = useSettingsStore.getState();
  // a whole autos file takes its commands as constructor arguments, which Library lists;
  // code only Library lacks has nothing there to name.
  const destinations = robotCode[language];
  if (destinations.homes.autos?.kind === "file") {
    const library = bindings.commands;
    const code = Object.values(autos).flatMap((auto) => codeOnlySteps(auto.root, library).map((text) => ({ auto, text })))[0];
    if (code) throw new Error(`${code.auto.name} runs ${code.text}, which Library doesn't have, and a whole autos file takes its commands from Library. Add ${code.text.replace(/\(\)$/, "")} to Library in the auto.`);
  }
  const lang = language;
  // robot projects build each auto's command at startup, so any issue that stops
  // one auto's export stops the robot code.
  const blockers = autoExportIssues(autos, paths, lookup, lang, autosFormat(robotCode[lang], lang).chooser !== false);
  if (blockers.length > 0) throw new QuantityError(distinctMessages(blockers.map((message) => ({ message }))));
  const ir = buildAutoCodegenIr(root, lookup, lang);
  if (!ir.ok) throw new QuantityError(distinctMessages(ir.issues));
  const generated = emitAutoCodegenIr(ir.value, lang, wpilibYear, { angleUnit: angularUnit, commands: commandsVersion, ...autosFormat(robotCode[lang], lang) });
  if (!generated.ok) throw new QuantityError(distinctMessages(generated.issues));
  const scaffold = generated.value.regions.filter((region) => region.kind === "scaffold").map((region) => region.text).join("").trimEnd();
  const rootComment = `${lang === "python" ? "#" : "//"} Setlist: "${root.name}"`;
  if (!scaffold.endsWith(rootComment)) throw new Error("The generated auto definitions could not be separated from their container.");
  const definitions = scaffold.slice(0, -rootComment.length).trimEnd();
  const split = definitions.indexOf("\n\n");
  if (split < 0) throw new Error("The generated imports could not be separated from the auto definitions.");
  return {
    imports: definitions.slice(0, split), body: withoutGeneratedComments(definitions.slice(split + 2), lang),
    typedNames: typedNames(paths, autos, new Set(bindings.commands.map(commandAlias).filter(Boolean))),
    pathLinks: ir.value.definitions.filter((definition) => definition.kind === "composer")
      .map((definition) => ({ id: definition.id, symbol: definition.symbol })),
    autoLinks: ir.value.definitions.flatMap((definition) => definition.kind === "setlist" && !definition.intermediate
      && definition.projectId != null && definition.projectId !== rootId ? [{ id: definition.projectId, symbol: definition.symbol }] : []),
  };
}

/** how the robot project writes autos: unnamed when they stay out of the auto chooser, else as today. */
export function autosFormat(destinations: Parameters<typeof autosRegister>[0], lang: Lang): { chooser?: false } {
  return autosRegister(destinations, lang) ? {} : { chooser: false };
}

/** the code each code-only step of a tree runs. */
function codeOnlySteps(node: SetlistNode, library: Parameters<typeof codeOnlyOf>[1]): string[] {
  if (node.kind === "command") return codeOnlyOf(node, library)?.text ? [node.code!.text] : [];
  if (node.kind === "group") return node.children.flatMap((child) => codeOnlySteps(child, library));
  if (node.kind === "check") return [node.yes, node.no].flatMap((side) => side ? codeOnlySteps(side, library) : []);
  return [];
}

/** every path and auto as the autos sync writes them, in `language`, for copying by hand. */
export function autosFileCode(language: Lang): SyncPayload {
  return autosPayload(language);
}
