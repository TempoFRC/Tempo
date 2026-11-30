// A Run step's preview length: the step's own estimate, else its command's
// Preview estimate from Library. Only the editor's preview uses either.
import type { NamedCommand } from "../robot/robotStore";
import type { CodeOnlyRef } from "./tree";

/**
 * a command's Preview estimate in seconds by its id, or for a code-only step
 * (`code`) the estimate of the command that names its code; undefined when it has none.
 */
export type CommandEstimates = (commandId: string, code?: CodeOnlyRef) => number | undefined;

export function commandEstimates(commands: readonly NamedCommand[]): CommandEstimates {
  const timed = commands.filter((command) => command.previewEstimateS !== undefined);
  const byId = new Map(timed.map((command) => [command.id, command.previewEstimateS!] as const));
  const byCode = new Map(timed.flatMap((command) => Object.entries(command.codeRefs ?? {})
    .flatMap(([lang, ref]) => ref ? [[`${lang}:${ref}`, command.previewEstimateS!] as const] : [])));
  return (commandId, code) => code ? byCode.get(`${code.lang}:${code.text}`) : byId.get(commandId);
}

/** the seconds the preview gives a Run step, or undefined when neither the step nor its command has an estimate. */
export function stepEstimate(estDurationS: number | undefined, commandId: string, estimates?: CommandEstimates, code?: CodeOnlyRef): number | undefined {
  return estDurationS ?? estimates?.(commandId, code);
}
