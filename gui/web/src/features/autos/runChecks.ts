// what the Setlist bindings refuse in a run's commands and in a Check, as the
// auto editor lists it: each call-time rule of tests/fixtures/api/
// setlistMessages.json the stored data can break, a waypoint the path no
// longer has, a name code cannot write, and a kind this version cannot write. Every
// issue stops export, so the editor never writes code the robot refuses.
import { nameOf } from "../../vocabulary/names";
import { capital } from "../../vocabulary/text";
import { languageLabel, type CommandCodeLanguage, type NamedCommandLookup } from "../bindings/commandLookup";
import { isTypedCondition, sensorCodeNameIssue, sensorName, type SensorLookup } from "../bindings/sensorLookup";
import { SOURCE_KEYWORDS } from "../../code/codeName";
import { codeReferenceName } from "../robot/robotStore";
import { COMMAND_PHASES, SINGLE_PHASES, legNumber, type RunPath } from "./runCommands";
import { CONDITION_KINDS, RUN_PHASES, isKnownRunCommand, type CheckNode, type RunCommand, type RunCondition, type RunStep } from "./tree";

export interface RunIssue {
  readonly code: string;
  readonly message: string;
  /** `nodes.<step>.commands.<command>` for a run's command; the step itself for a Check; a binding's own path for its code name. */
  readonly path: string;
  readonly language?: CommandCodeLanguage;
  /** the id of the run command the issue is about. */
  readonly runCommand?: string;
}

export interface RunCheckContext {
  readonly namedCommands: NamedCommandLookup;
  readonly language: CommandCodeLanguage;
  /** the sensors conditions name; without them sensors are left to export. */
  readonly sensors?: SensorLookup;
  /** the legs the step drives, its path's; without them legs are left to export. */
  readonly path?: RunPath;
}

/** the path to one run command. */
export function runCommandPath(stepId: string, commandId: string): string {
  return `nodes.${stepId}.commands.${commandId}`;
}

/** the id of the run command a validation path names, or null. */
export function runCommandOfPath(path: string | undefined): string | null {
  const match = path == null ? null : /^nodes\.[^.]+\.commands\.(.+)$/.exec(path);
  return match ? match[1] : null;
}

/** a count of seconds as code writes it, to the millisecond (codegen `r`). */
const writtenMillis = (seconds: number) => Math.round(seconds * 1000);

/** the whole drive, or the way to waypoint 2, as a sentence names it. */
function scopeWords(entry: RunCommand, path: RunPath | undefined): string {
  if (entry.leg == null) return "the whole drive";
  const leg = legNumber(path, entry.leg);
  return leg == null ? "the way to a missing waypoint" : `the way to waypoint ${leg}`;
}

/**
 * when a command of the run runs, as a sentence names it: "before leaving
 * waypoint 1", "on the way to waypoint 2", "if the whole drive fails".
 */
function runsWords(entry: RunCommand, path: RunPath | undefined): string {
  const leg = entry.leg == null ? null : legNumber(path, entry.leg);
  const scope = scopeWords(entry, path);
  const whole = entry.leg == null;
  switch (entry.phase) {
    case "before": return whole ? "before the whole drive" : leg == null ? "before leaving for a missing waypoint"
      : leg === 1 ? "before leaving the start" : `before leaving waypoint ${leg - 1}`;
    case "during": return whole ? "while driving" : `on ${scope}`;
    case "after": return whole ? "after the whole drive" : leg == null ? "after arriving at a missing waypoint" : `after arriving at waypoint ${leg}`;
    case "at": return `partway along ${scope}`;
    default: return `if ${scope} fails`;
  }
}

/** a run's command as the subject of a sentence: its command's name, or what it is. */
function subjectOf(entry: RunCommand, ctx: RunCheckContext): string {
  if (entry.phase === "endWhen") return "The end condition";
  if (entry.phase === "giveUpAfter") return "The time limit";
  const command = entry.commandId ? ctx.namedCommands.byId[entry.commandId] : undefined;
  return command ? command.label : entry.commandId ? "A command no longer in Commands" : "An unassigned command";
}

/** what one scope holds at most one of, as a sentence names it. */
const SINGLE_NOUN: Readonly<Record<string, string>> = { endWhen: "end condition", giveUpAfter: "time limit", onFailure: "fallback command" };

/** every issue with the commands of one run of a path. */
export function runCommandIssues(step: RunStep, ctx: RunCheckContext): RunIssue[] {
  const issues: RunIssue[] = [];
  const seen = new Set<string>();
  for (const entry of step.commands ?? []) {
    const path = runCommandPath(step.id, entry.id);
    const add = (code: string, message: string, extra: Partial<RunIssue> = {}) =>
      issues.push({ code, message, path, runCommand: entry.id, ...extra });
    if (!isKnownRunCommand(entry)) {
      add("unknown_run_command", RUN_PHASES.has(entry.phase)
        ? "This command starts on a kind of condition this version of Tempo doesn't know, so it can't edit or export it. Update Tempo, or pick another start."
        : "This command is of a kind this version of Tempo doesn't know, so it can't edit or export it. Update Tempo, or delete the command.");
      continue;
    }
    const scope = scopeWords(entry, ctx.path);
    if (entry.leg != null && ctx.path && legNumber(ctx.path, entry.leg) == null) {
      add("missing_leg", `${subjectOf(entry, ctx)} is at a waypoint that ${ctx.path.name} no longer has. Pick another waypoint for it, or the whole drive.`);
    }
    if (SINGLE_PHASES.has(entry.phase)) {
      const key = `${entry.leg ?? ""}\u0000${entry.phase}`;
      if (seen.has(key)) {
        add("duplicate_run_command", `${capital(scope)} has more than one ${SINGLE_NOUN[entry.phase]}, and the robot keeps only the last. Delete the extra one.`);
      }
      seen.add(key);
    }
    if (COMMAND_PHASES.has(entry.phase)) issues.push(...commandIssues(entry, path, ctx));
    if (entry.phase === "at") issues.push(...atIssues(entry, path, ctx));
    if (entry.phase === "during") issues.push(...windowIssues(entry, path, ctx));
    if (entry.phase === "endWhen") issues.push(...endWhenIssues(entry, path, ctx));
    if (entry.phase === "giveUpAfter" && !(typeof entry.seconds === "number" && Number.isFinite(entry.seconds) && writtenMillis(entry.seconds) >= 1)) {
      add("invalid_give_up", `The time limit of ${scope} must be at least 0.001 s, the smallest time code writes.`);
    }
  }
  return issues;
}

function commandIssues(entry: RunCommand, path: string, ctx: RunCheckContext): RunIssue[] {
  const id = entry.commandId ?? "";
  const command = ctx.namedCommands.byId[id];
  const runs = runsWords(entry, ctx.path);
  if (!command) {
    return [{ code: "missing_run_command", path, runCommand: entry.id, message: id
      ? `The command that runs ${runs} is no longer in Commands. Pick another one, or delete it.`
      : `Pick the command that runs ${runs}.` }];
  }
  const issues: RunIssue[] = [];
  // the path drives the robot, so a command of its run that drives it too is refused when the auto is built.
  if (command.driveOwnership === "drivetrain") {
    issues.push({ code: "run_command_drives", path, runCommand: entry.id,
      message: `${command.label} drives the robot, and the path drives it while this command runs. Pick a command that doesn't, or switch its Drive command setting off in Commands.` });
  }
  if (!command.codeRefs[ctx.language]) {
    issues.push({
      code: "invalid_command_ref", language: ctx.language, path: `commands.${command.id}.codeRefs.${ctx.language}`, runCommand: entry.id,
      message: `${command.label} has no ${languageLabel(ctx.language)} code name, or its name has characters code can't use. Set it in Commands.`,
    });
  }
  return issues;
}

function atIssues(entry: RunCommand, path: string, ctx: RunCheckContext): RunIssue[] {
  const at = entry.at;
  const runs = runsWords(entry, ctx.path);
  if (!at) return [{ code: "invalid_run_condition", path, runCommand: entry.id, message: `Pick when the command that runs ${runs} starts.` }];
  const issues = conditionIssues(at, path, ctx, `the command that runs ${runs}`).map((issue) => ({ ...issue, runCommand: entry.id }));
  return issues;
}

/** a while-driving command's window: from and to inside the drive, in order, and its end command known. */
function windowIssues(entry: RunCommand, path: string, ctx: RunCheckContext): RunIssue[] {
  const runs = runsWords(entry, ctx.path);
  const from = entry.from ?? 0, to = entry.to ?? 1;
  const issues: RunIssue[] = [];
  const inside = (value: number) => Number.isFinite(value) && value >= 0 && value <= 1;
  if (!inside(from) || !inside(to)) {
    issues.push({ code: "invalid_run_window", path, runCommand: entry.id,
      message: `The command that runs ${runs} must start and stop between 0% and 100% of the way.` });
  } else if (from > to) {
    issues.push({ code: "invalid_run_window", path, runCommand: entry.id,
      message: `The command that runs ${runs} stops before it starts. Set From at or before To.` });
  }
  if (entry.onEnd != null) {
    const command = ctx.namedCommands.byId[entry.onEnd];
    if (!command) {
      issues.push({ code: "missing_run_command", path, runCommand: entry.id, message: entry.onEnd
        ? `The command that runs as ${runs} ends is no longer in Commands. Pick another one, or clear it.`
        : `Pick the command that runs as ${runs} ends, or clear it.` });
    } else if (!command.codeRefs[ctx.language]) {
      issues.push({ code: "invalid_command_ref", language: ctx.language, path: `commands.${command.id}.codeRefs.${ctx.language}`, runCommand: entry.id,
        message: `${command.label} has no ${languageLabel(ctx.language)} code name, or its name has characters code can't use. Set it in Commands.` });
    }
  }
  return issues;
}

function endWhenIssues(entry: RunCommand, path: string, ctx: RunCheckContext): RunIssue[] {
  const scope = scopeWords(entry, ctx.path);
  const tag = (issue: RunIssue): RunIssue => ({ ...issue, runCommand: entry.id });
  const sensorId = entry.untilSensor?.trim();
  if (sensorId) return sensorIssues(sensorId, path, ctx, `ends ${scope} early`).map(tag);
  const typed = entry.until?.trim() ?? "";
  if (!typed) {
    return [tag({ code: "invalid_end_when", path, message: `Pick the sensor, or type the code name of the condition, that ends ${scope} early.` })];
  }
  if (!isTypedCondition(typed)) {
    return [tag({ code: "invalid_end_when", path, message: `'${typed}' can't be written in code as a condition. Use a plain name, or a Java method name followed by ().` })];
  }
  return SOURCE_KEYWORDS[ctx.language].has(codeReferenceName(typed))
    ? [tag({ code: "invalid_end_when", path, language: ctx.language, message: `'${typed}' is a reserved word in ${languageLabel(ctx.language)}, so it can't name a condition.` })]
    : [];
}

/**
 * the issues with a condition that starts `subject` ("the command that runs
 * partway along the way to waypoint 2") or that a check tests (`subject` "this check").
 */
function conditionIssues(condition: RunCondition, path: string, ctx: RunCheckContext, subject: string): RunIssue[] {
  if (!CONDITION_KINDS.has(condition.kind)) {
    return [{ code: "unknown_condition", path,
      message: `${capital(subject)} uses a kind of condition this version of Tempo doesn't know, so it can't edit or export it. Update Tempo, or pick a sensor or a match time.` }];
  }
  switch (condition.kind) {
    case "progress":
      return Number.isFinite(condition.fraction) && condition.fraction >= 0 && condition.fraction <= 1 ? []
        : [{ code: "invalid_run_condition", path, message: "A point part of the way to a waypoint is between 0% and 100% of the way there." }];
    case "matchTime":
      return Number.isFinite(condition.seconds) && condition.seconds >= 0 ? []
        : [{ code: "invalid_run_condition", path, message: "A match time can't be negative." }];
    case "sensor":
      return sensorIssues(condition.sensorId.trim(), path, ctx, subject === "this check" ? "this check tests" : `starts ${subject}`);
  }
}

/** the issues with the sensor that `role` names ("this check tests", "ends the way to waypoint 2 early"). */
function sensorIssues(sensorId: string, path: string, ctx: RunCheckContext, role: string): RunIssue[] {
  const noun = role === "this check tests" ? "the sensor this check tests" : `the sensor that ${role}`;
  if (!sensorId) return [{ code: "missing_sensor", path, message: `Pick ${noun} from Sensors.` }];
  if (!ctx.sensors) return [];
  const sensor = ctx.sensors.get(sensorId);
  if (!sensor) return [{ code: "missing_sensor", path, message: `${capital(noun)} is no longer in Sensors. Pick another one.` }];
  const issue = sensorCodeNameIssue(sensor, ctx.language);
  return issue ? [{ code: "sensor-reference", path: `sensors.${sensor.id}.codeRefs.${ctx.language}`, language: ctx.language, message: `${sensorName(sensor)}: ${issue}` }] : [];
}

/** every issue with a Check's own settings; its sides are checked as steps of their own. */
export function checkIssues(check: CheckNode, ctx: Omit<RunCheckContext, "path">): RunIssue[] {
  const path = `nodes.${check.id}`;
  const issues = conditionIssues(check.condition, path, ctx, "this check");
  for (const lane of ["yes", "no"] as const) {
    if (!check.keptSides?.[lane]) continue;
    issues.push({ code: "unknown_check_side", path: `${path}.${lane}`,
      message: `The ${nameOf(lane === "yes" ? "check.yes" : "check.no")} side holds a step of a kind this version of Tempo doesn't know, so it can't edit or export it. Update Tempo, or delete the step.` });
  }
  if (!check.yes && !check.keptSides?.yes) {
    issues.push({ code: "missing_check_step", path, message: "Pick what runs when the check passes: a drive, a command or another auto." });
  }
  return issues;
}

