import { activeTheme } from "../colors/colorStore";
import type { NamedCommand } from "../robot/robotStore";

export interface CommandPalette { readonly steps: readonly string[]; readonly commandMark?: string }

/** Command identity fixes its color independently of step order and repetitions. */
export function commandColor(id: string, palette: CommandPalette = activeTheme()): string {
  let hash = 2166136261;
  for (let i = 0; i < id.length; i++) hash = Math.imul(hash ^ id.charCodeAt(i), 16777619);
  const index = (hash >>> 0) % (palette.steps.length + 1);
  return index === palette.steps.length ? palette.commandMark ?? "#9b72cf" : palette.steps[index];
}

/** Path events store command names; auto steps store command ids. */
export function commandIdentity(name: string, commands: readonly NamedCommand[]): string {
  const trimmed = name.trim();
  for (let i = 0; i < commands.length; i++) {
    const command = commands[i];
    if (command.name === trimmed || command.label === trimmed || command.id === trimmed) return command.id;
  }
  return trimmed;
}
