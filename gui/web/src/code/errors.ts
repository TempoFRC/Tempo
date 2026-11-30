import { QuantityError, type QuantityText } from "../units/measurements";
// the one error the parser and the lowerers throw. Lines are 0-based and
// relative to the text being parsed; messages speak to the person typing.

export class CodeError extends QuantityError {
  constructor(
    readonly line: number,
    message: QuantityText,
    /** the text is well formed but names something the editor cannot model. */
    readonly unsupported = false,
  ) {
    super(message, "Invalid source code.");
    this.name = "CodeError";
  }
}

/** "The editor doesn't understand `.foo(` here. It knows: .drive, .run, .parallel, ..." */
export function unsupportedCall(line: number, name: string, known: readonly string[]): CodeError {
  if (["runAt", "run_at", "runDuring", "run_during", "required"].includes(name)) return retiredRunCall(line, name);
  const list = known.map((entry) => `.${entry}`).join(", ");
  return new CodeError(line, `The editor doesn't understand \`.${name}(\` here. It knows: ${list}.`, true);
}

/**
 * "`.driveToClosest(...)` is not supported: closest spot was removed from Tempo. ...":
 * a closest spot call, `written` as the code spells it, read as an error that
 * leaves the code editable, so the call can be taken out.
 */
export function closestSpotRemoved(line: number, written: string, fix: string): CodeError {
  return new CodeError(line, `\`${written}(...)\` is not supported: closest spot was removed from Tempo. ${fix}`);
}

/**
 * "Speed.FAST was renamed to Speed.FULL." or "Speed.PRECISE was removed. Use ...":
 * a `Speed` name the enum no longer has, with the level that replaced it.
 */
export function retiredSpeedLevel(line: number, name: string, replacement: string | null): CodeError {
  return new CodeError(line, replacement
    ? `Speed.${name} was renamed to Speed.${replacement}.`
    : `Speed.${name} was removed. Use FULL, CAREFUL, HALF or CRAWL.`);
}

/**
 * "`.waitSeconds(` was renamed to `.wait(`; write `.wait(Seconds.of(0.5))`.":
 * a Setlist call spelled with a name the bindings no longer have, `written`
 * as the code spells it, with the call that replaced it written out.
 */
export function renamedCall(line: number, written: string, replacement: string, example: string): CodeError {
  return new CodeError(line, `\`.${written}(\` was renamed to \`.${replacement}(\`; write \`${example}\`.`);
}

/** Refuse retired hook calls with their replacement. */
export function retiredRunCall(line: number, name: string): CodeError {
  const replacement = name === "required"
    ? "A position trigger always fires before its waypoint counts as reached; write `.run(fraction, command)`."
    : name === "runDuring" || name === "run_during"
      ? "Write `.run(0, 1, command)`." : "Write `.run(condition, command)` or `.run(fraction, command)`.";
  return new CodeError(line, `\`.${name}(...)\` was removed. ${replacement}`);
}

/** "No path is named depotRunn. Paths in this project: depotRun, collectBalls." */
export function unknownName(line: number, noun: string, plural: string, name: string, known: readonly string[], scope = "in this project"): CodeError {
  const listing = known.length === 0
    ? `There are no ${plural} ${scope} yet.`
    : `${plural[0].toUpperCase()}${plural.slice(1)} ${scope}: ${known.join(", ")}.`;
  return new CodeError(line, `No ${noun} is named ${name}. ${listing}`);
}

/** 1-based line number for a message. */
export function lineLabel(line: number): string {
  return `line ${line + 1}`;
}
