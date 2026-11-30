import type { Lang } from "../../planner/types";
import type { WpilibYear } from "../../code/wpilibNames";
import { javaWpilibName } from "../../code/wpilibNames";
import { sourceMask } from "../../code/existing";
import { useBindingsStore } from "../bindings/bindingsStore";
import { cppCommandHandles, cppSensorNames } from "../bindings/cppNames";
import type { Placement } from "./where";
import type { TypedNames } from "../sync/syncPayload";
import { codeReferenceName } from "../robot/robotStore";

const indent = (text: string, spaces: string) => text.split("\n").map((line) => line ? spaces + line : line).join("\n");

/**
 * New files receive real commands and predicates as constructor or factory arguments: each
 * Library command and sensor the body names, then each name in `typed`, which the body
 * writes for a condition or a waypoint command Library does not list. The class declares
 * every robot-code name its body uses.
 */
export function autosClassSource(imports: string, body: string, lang: Lang, year: WpilibYear, target: Placement, typed?: TypedNames): string {
  const { commands, sensors } = useBindingsStore.getState().bindings;
  const mask = sourceMask(body, lang).code;
  const parameters: string[] = [];
  const parameterNames = new Set<string>();
  const extraImports = new Set<string>();
  let implementation = body;
  // a typed condition is one spelling for every language; Python and C++ write it without its ().
  const typedRefs = (names: readonly string[] | undefined, java: boolean) =>
    (names ?? []).map((name) => ({ codeRefs: { [lang]: java && lang === "java" ? name : codeReferenceName(name) } as Record<Lang, string> }));
  const typedCommands = typedRefs(typed?.commands, false);
  for (const [kind, bindings] of [["command", commands], ["sensor", sensors],
    ["sensor", typedRefs(typed?.conditions, true)], ["command", typedCommands]] as const) {
    for (const binding of bindings) {
      const ref = binding.codeRefs[lang];
      if (!ref) continue;
      const name = ref.replace(/\(\)$/, "");
      if (!new RegExp(`\\b${name}\\b`).test(mask) || parameterNames.has(name)) continue;
      parameterNames.add(name);
      if (lang === "java") {
        const type = kind === "sensor" ? "java.util.function.BooleanSupplier"
          : ref.endsWith("()") ? `java.util.function.Supplier<${javaWpilibName("edu.wpi.first.wpilibj2.command.Command", year)}>`
            : javaWpilibName("edu.wpi.first.wpilibj2.command.Command", year);
        parameters.push(`${type} ${name}`);
        if (ref.endsWith("()")) {
          const matches = [...sourceMask(implementation, lang).code.matchAll(new RegExp(`\\b${name}\\(\\)`, "g"))];
          for (const match of matches.reverse()) implementation = implementation.slice(0, match.index)
            + `${name}.${kind === "sensor" ? "getAsBoolean" : "get"}()` + implementation.slice(match.index + match[0].length);
        }
      } else if (lang === "python") parameters.push(name);
      // C++ passes a waypoint command by the handle robot code owns, a typed one by the name typed.
      else if (bindings === typedCommands) parameters.push(`::tempo::CommandHandle ${name}`);
      else {
        extraImports.add("#include <functional>");
        parameters.push(`std::function<${kind === "sensor" ? "bool" : "tempo::wpilib::commands::CommandPtr"}()> ${name}`);
      }
    }
  }
  if (lang === "cpp") {
    for (const name of cppCommandHandles(commands, cppSensorNames(sensors)).values()) {
      if (new RegExp(`\\b${name}\\b`).test(mask) && !parameterNames.has(name)) {
        parameters.push(`::tempo::CommandHandle ${name}`);
      }
    }
  }
  if (lang === "java") {
    const definitions = [...body.matchAll(/^\s*(Composer|Setlist)\s+(\w+)\s*=/gm)];
    const fields = definitions.map(([, type, name]) => `    public final ${type} ${name};`).join("\n");
    const assignments = definitions.map(([, , name]) => `        this.${name} = ${name};`).join("\n");
    return `${target.packageName ? `package ${target.packageName};\n\n` : ""}${imports}\n\npublic final class ${target.className} {\n${fields}\n\n    public ${target.className}(${parameters.join(", ")}) {\n${indent(implementation, "        ")}\n${assignments}\n    }\n}\n`;
  }
  if (lang === "python") {
    const names = [...body.matchAll(/^\s*(\w+)\s*=\s*\(?(?:Composer|Setlist)\b/gm)].map((match) => match[1]);
    const assignments = names.map((name) => `        self.${name} = ${name}`).join("\n");
    return `${imports}\n\n\nclass ${target.className}:\n    def __init__(self${parameters.length ? ", " + parameters.join(", ") : ""}):\n${indent(implementation || "pass", "        ")}\n${assignments}\n`;
  }
  extraImports.add("#include <tuple>");
  extraImports.add("#include <utility>");
  const names = [...body.matchAll(/^\s*auto\s+(\w+)\s*=\s*tempo::(?:Composer|Setlist)\b/gm)].map((match) => match[1]);
  const code = `struct ${target.className} {\n    static auto create(${parameters.join(", ")}) {\n${indent(implementation, "        ")}\n        return std::make_tuple(${names.map((name) => `std::move(${name})`).join(", ")});\n    }\n};`;
  return `#pragma once\n\n${imports}\n${[...extraImports].join("\n")}\n\n${target.packageName ? `namespace ${target.packageName.replaceAll(".", "::")} {\n${code}\n}` : code}\n`;
}
