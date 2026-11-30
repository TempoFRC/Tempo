import { useBindingsStore } from "../bindings/bindingsStore";
// paths retain command aliases for effect resolution and source generation.
// unresolved aliases remain visible as disabled choices.
import type { CSSProperties } from "react";
import { type NamedCommand } from "../robot/robotStore";
import { Select } from "../../components/form/Select";

/** the persisted alias a path uses for a linked command. */
export function commandNameOf(c: NamedCommand): string {
  return (c.name ?? c.label ?? c.id).trim();
}

export function CommandPicker({ value, onChange, ariaLabel, none, style }: {
  value: string;
  onChange: (name: string) => void;
  ariaLabel: string;
  /** label for the empty choice when empty is a valid answer (e.g. "No fallback"). */
  none?: string;
  style?: CSSProperties;
}) {
  const commands = useBindingsStore((s) => s.bindings.commands);
  const names = commands.map(commandNameOf).filter(Boolean);
  const known = value === "" || names.includes(value.trim());
  const options = [
    none != null ? { value: "", label: none } : { value: "", label: "Pick a command", disabled: true },
    ...(known ? [] : [{ value, label: `Missing command: ${value.trim()}`, disabled: true }]),
    ...commands.filter((c) => commandNameOf(c)).map((c) => ({ value: commandNameOf(c), label: c.label ?? commandNameOf(c) })),
  ];
  return <Select aria-label={ariaLabel} value={value} options={options} onChange={onChange} style={{ width: "100%", ...style }} />;
}
