// A step read from robot code can run a command Library does not have, which
// the auto keeps as code only. The step keeps that code and runs whichever
// Library command names it (codeCommand), so it needs no change when Library
// gains the command, from the step's "Add {name} to Library", Library's Found
// list or auto-add, and turns back into code only when Undo takes the command
// out again.
import { useBindingsStore } from "../bindings/bindingsStore";
import { addFoundToLibrary, foundIssue } from "../bindings/foundInCode";
import type { DiscoveredBinding } from "../bindings/codeDiscovery";
import type { CodeOnlyRef } from "./tree";

/** what a code-only step's code names in robot code: a method, a C++ factory, or a field. */
export function codeOnlyWhat(code: CodeOnlyRef): string {
  return code.text.endsWith("()") ? "method" : code.lang === "cpp" ? "factory" : "field";
}

/**
 * Adds `code` to Library as a command whose code name in its language is that
 * code, the way Library adds a command found in Tempo's code (logged with
 * Undo), unless Library already names it. Returns the command's id.
 */
export function addCodeToLibrary(code: CodeOnlyRef): string {
  const entry: DiscoveredBinding = { kind: "command", name: code.text.replace(/\(\)$/, ""), call: code.text.endsWith("()"), where: "", spotted: true };
  const named = () => useBindingsStore.getState().bindings.commands.find((item) => item.codeRefs[code.lang] === code.text);
  if (!named()) {
    const issue = foundIssue(entry, useBindingsStore.getState().bindings, code.lang);
    if (issue) throw new Error(`Library can't take ${code.text}: ${issue}.`);
    addFoundToLibrary([entry], code.lang, false);
  }
  const command = named();
  if (!command) throw new Error(`Library can't take ${code.text}.`);
  return command.id;
}
