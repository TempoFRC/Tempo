import { formatNumber } from "../../units/measurements";
// group kinds' names and descriptions, the alliance options, and how seconds read.
// The names come from vocabulary/names.ts, so Simple names switches them with
// every other name.
import type { SetlistGroupType } from "./tree";
import { nameOf, useNames, type NameKey } from "../../vocabulary/names";
import { DEFAULT_THEME, type Theme } from "../colors/theme";

/** each group kind's entry in the editor's names (vocabulary/names.ts). */
export const GROUP_NAME: Record<SetlistGroupType, NameKey> = {
  sequence: "group.sequence", parallel: "group.parallel", race: "group.race", deadline: "group.deadline",
};

/** a group kind's name as the editor shows it now, for messages written outside React. */
export const groupLabel = (type: SetlistGroupType): string => nameOf(GROUP_NAME[type]);

/** a reader of group kinds' names that follows Simple names. */
export function useGroupLabel(): (type: SetlistGroupType) => string {
  const name = useNames();
  return (type) => name(GROUP_NAME[type]);
}

export const GROUP_DESC: Record<SetlistGroupType, string> = {
  sequence: "Steps run one after another.",
  parallel: "All steps start together. The group ends when the last one finishes.",
  race: "All steps start together. The group ends when the first one finishes; the rest are stopped.",
  deadline: "All steps start together. The group ends when the leader finishes; the rest are stopped.",
};

/** the alliance toggle's options, each pressed in a dark shade of its alliance's colour in `theme`. */
export function allianceOptions(theme: Theme = DEFAULT_THEME) {
  return [
    { value: "blue", label: "Blue", selectedColor: theme.allianceBlueOn },
    { value: "red", label: "Red", selectedColor: theme.allianceRedOn },
    { value: "neutral", label: "Neutral", selectedColor: "var(--tempo-panel-3)" },
  ];
}

export const ALLIANCE_OPTIONS = allianceOptions();

/** the row a command picker shows while Library has no commands. */
export const NO_COMMANDS_OPTION = { value: "__no-commands", label: "No commands yet", disabled: true };

export const fmtSeconds = (s: number): string => `${formatNumber(s, s < 10 ? 1 : 0)} s`;

/** "13.1 s": one decimal at any length, as the timeline and the auto's length read. */
export const secondsReadout = (s: number): string => `${formatNumber(s, 1)} s`;

