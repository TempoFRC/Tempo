// Commands and sensors as a team declares them in robot code: annotated
// members with working bodies, in each language's own form. The build tests
// compile generated autos against these, so the names come from the robot
// project and not from anything Tempo generates.
import type { Lang } from "../planner/types";
import type { WorkspaceBindings } from "../features/bindings/bindingsModel";
import { cppCommandHandles, cppCommandOwners, cppSensorNames } from "../features/bindings/cppNames";
import { codeReferenceName, isCodeCall } from "../features/robot/robotStore";
import { javaImport, type WpilibYear } from "../code/wpilibNames";

export interface TeamDeclarations { imports: string; declarations: string }

export function teamDeclarations(bindings: WorkspaceBindings, lang: Lang, year: WpilibYear = "2026"): TeamDeclarations {
  const commands = bindings.commands.filter((command) => command.codeRefs[lang]);
  const sensors = bindings.sensors.filter((sensor) => sensor.codeRefs[lang]);
  if (lang === "java") {
    return {
      imports: ["import com.tempo.TempoCommand;", "import com.tempo.TempoSensor;", javaImport("edu.wpi.first.wpilibj2.command.Command", year),
        javaImport("edu.wpi.first.wpilibj2.command.Commands", year), "import java.util.function.BooleanSupplier;"].join("\n"),
      declarations: [
        ...commands.map(({ codeRefs: { java } }) => isCodeCall(java)
          ? `@TempoCommand public Command ${codeReferenceName(java)}() {\n  return Commands.print("${codeReferenceName(java)}");\n}`
          : `@TempoCommand public final Command ${java} = Commands.print("${java}");`),
        ...sensors.map(({ codeRefs: { java } }) => isCodeCall(java)
          ? `@TempoSensor public boolean ${codeReferenceName(java)}() {\n  return true;\n}`
          : `@TempoSensor public final BooleanSupplier ${java} = () -> true;`),
      ].join("\n\n"),
    };
  }
  if (lang === "python") {
    return {
      imports: "import commands2\nfrom tempo import tempo_command, tempo_sensor",
      declarations: [
        ...commands.map(({ codeRefs: { python } }) => isCodeCall(python)
          ? `@tempo_command\ndef ${codeReferenceName(python)}():\n    return commands2.InstantCommand(lambda: print("${codeReferenceName(python)}"))`
          : `${python} = tempo_command(commands2.InstantCommand(lambda: print("${python}")))`),
        ...sensors.map(({ codeRefs: { python } }) => isCodeCall(python)
          ? `@tempo_sensor\ndef ${codeReferenceName(python)}():\n    return True`
          : `${python} = tempo_sensor(lambda: True)`),
      ].join("\n\n\n"),
    };
  }
  const sensorNames = cppSensorNames(bindings.sensors);
  const handles = cppCommandHandles(bindings.commands, sensorNames), owners = cppCommandOwners(bindings.commands, sensorNames);
  return {
    imports: "#include <tempo/wpi/Bindings.h>\n#include <tempo/Composer.h>",
    declarations: [
      ...commands.flatMap((command) => {
        const name = command.codeRefs.cpp, handle = handles.get(command.id), owner = owners.get(command.id);
        return [`TEMPO_COMMAND ${name}() { return ::tempo::wpilib::cmd::Print("${name}"); }`,
          ...(handle && owner ? [`::tempo::wpilib::commands::CommandPtr ${owner} = ${name}();`, `::tempo::CommandHandle ${handle} = ${owner}.get();`] : [])];
      }),
      ...sensors.map((sensor) => `TEMPO_SENSOR ${sensor.codeRefs.cpp} = [] { return true; };`),
    ].join("\n"),
  };
}
