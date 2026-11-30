import type { RobotConfig } from "../robot/robotStore";
import { assertBindingsPlainData, parseWorkspaceBindings, type WorkspaceBindings } from "./bindingsModel";
import { noteClosestRemoval, savedSpotSets } from "../../workspace/closestRemoval";
import { quantizeDocument } from "../../units/documentPrecision";

/**
 * Stored bindings retain their registry identities. Legacy robot commands become
 * registry entries. Removed spot sets and quantized quantities require a durable rewrite.
 */
export function migrateWorkspaceBindings(
  rawBindings: unknown | undefined,
  legacyRobot: RobotConfig,
): { bindings: WorkspaceBindings; changed: boolean } {
  if (rawBindings !== undefined) {
    const bindings = parseWorkspaceBindings(rawBindings);
    for (const set of savedSpotSets(rawBindings)) noteClosestRemoval({ kind: "spotSet", ...set });
    const spotSets = typeof rawBindings === "object" && rawBindings !== null && Object.hasOwn(rawBindings, "spotSets");
    return { bindings, changed: spotSets || quantizeDocument(rawBindings) !== rawBindings };
  }
  const commands = legacyRobot.commands ?? [];
  assertBindingsPlainData(commands);
  const bindings = parseWorkspaceBindings({ version: 1, sensors: [], commands: commands.map(command => ({
    id: command.id, label: command.label ?? command.name ?? command.id,
    ...(command.name === undefined ? {} : { name: command.name }),
    effect: command.effect,
    codeRefs: command.codeRefs ?? { java: command.name ?? "", python: command.name ?? "", cpp: "" },
    driveOwnership: command.driveOwnership ?? "unknown",
  })) });
  return { bindings, changed: true };
}
