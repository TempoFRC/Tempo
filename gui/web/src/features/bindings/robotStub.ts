// the declaration a team pastes into robot code for a command or sensor, so
// generated autos find a name in scope. Each one compiles as written and does
// nothing yet: a command that ends at once, a condition that is never true.
// C++ also passes a command to path hooks and fallbacks by a handle
// (cppCommandHandles), a pointer to one command robot code owns for as long as
// the autos run, so a C++ command's stub declares the factory, the member that
// owns the command it makes (cppCommandOwners), and the handle to it, in that
// order: a member initializer reads only the members declared above it. The
// owner is declared with CommandPtr itself, not TEMPO_COMMAND, which marks only
// the factory the editor imports.
import { codeReferenceName, isCodeCall, type CodeReferenceKind } from "../robot/robotStore";
import type { CommandCodeLanguage } from "./commandLookup";

/** a C++ command's handle and the member that owns its command. */
export interface CppCommandHold {
  readonly handle: string;
  readonly owner: string;
}

/** the marked declaration for `ref` in `language`, or "" when there is no code name yet.
 *  `hold` names a C++ command's handle and owner, declared after its factory. */
export function robotCodeStub(ref: string, language: CommandCodeLanguage, kind: CodeReferenceKind, hold?: CppCommandHold): string {
  const value = ref.trim();
  if (!value) return "";
  const name = codeReferenceName(value);
  const method = isCodeCall(value);
  if (language === "java") {
    if (kind === "command") {
      return method
        ? `@TempoCommand Command ${name}() { return Commands.none(); }`
        : `@TempoCommand Command ${name} = Commands.none();`;
    }
    return method
      ? `@TempoSensor boolean ${name}() { return false; }`
      : `@TempoSensor BooleanSupplier ${name} = () -> false;`;
  }
  if (language === "python") {
    if (kind === "command") {
      return method
        ? `@tempo_command\ndef ${name}():\n    return commands2.cmd.none()`
        : `${name} = tempo_command(commands2.cmd.none())`;
    }
    return method
      ? `@tempo_sensor\ndef ${name}():\n    return False`
      : `${name} = tempo_sensor(lambda: False)`;
  }
  if (kind !== "command") return `TEMPO_SENSOR ${name} = [] { return false; };`;
  const factory = `TEMPO_COMMAND ${name}() { return ::tempo::wpilib::cmd::None(); }`;
  if (!hold) return factory;
  return `${factory}\n::tempo::wpilib::commands::CommandPtr ${hold.owner} = ${name}();\n::tempo::CommandHandle ${hold.handle} = ${hold.owner}.get();`;
}

