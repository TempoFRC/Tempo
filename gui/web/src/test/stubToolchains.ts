// builds the declarations Commands & Sensors hands out, the way robot code
// would, with each language's own toolchain when the machine has it: g++ or
// clang++ for C++, python3 for Python, javac for Java. Each returns "" when the
// stubs build and run, or what the toolchain said. The WPILib and Tempo names
// the stubs use are stand-ins; the C and C++ headers, the macros a Windows
// simulation build defines, and the imports a robot module makes are real or
// close to it, so a stub that takes one of their names fails as it would on a
// robot.
import { execFileSync } from "node:child_process";
import { mkdirSync, mkdtempSync, rmSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { dirname, join } from "node:path";

function found(...names: string[]): string | null {
  for (const name of names) {
    try { execFileSync(name, ["--version"], { stdio: "ignore" }); return name; } catch { /* next */ }
  }
  return null;
}

export const CPP_COMPILER = found("g++", "clang++");
export const PYTHON = found("python3");
export const JAVAC = (() => {
  try { execFileSync("javac", ["-version"], { stdio: "ignore" }); return "javac"; } catch { return null; }
})();

function run(files: Record<string, string>, command: (dir: string) => [string, string[]]): string {
  return runAll(files, (dir) => [command(dir)]);
}

/** writes `files`, paths relative to a fresh directory, then runs each command there in order;
 *  "" when every one succeeds, or what the first failure printed. */
export function runAll(files: Record<string, string>, commands: (dir: string) => [string, string[]][]): string {
  const dir = mkdtempSync(join(tmpdir(), "tempo-stub-"));
  try {
    for (const [name, text] of Object.entries(files)) {
      mkdirSync(dirname(join(dir, name)), { recursive: true });
      writeFileSync(join(dir, name), text);
    }
    for (const [program, args] of commands(dir)) execFileSync(program, args, { stdio: "pipe", cwd: dir });
    return "";
  } catch (error) {
    const failure = error as { stderr?: Buffer; stdout?: Buffer };
    return `${failure.stderr ?? ""}${failure.stdout ?? ""}` || String(error);
  } finally {
    rmSync(dir, { recursive: true, force: true });
  }
}

/** the C++ stubs pasted into one robot class whose method passes every handle in `passed`,
 *  then runs `body` and calls the library functions and namespaces a robot class uses. */
export function cppStubErrors(stubs: readonly string[], passed: readonly string[], body = ""): string {
  const source = `#include <algorithm>
#include <cassert>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <utility>
// what windows.h defines in a desktop simulation build.
#define min(a, b) (((a) < (b)) ? (a) : (b))
#define max(a, b) (((a) > (b)) ? (a) : (b))
#define near
#define far
#define interface struct
namespace units { using second_t = double; }
namespace frc { inline double GetTime() { return 0; } }
namespace frc2 { struct Subsystem {}; }
namespace tempo {
using CommandHandle = void*;
namespace wpilib {
namespace commands { struct Command {}; struct CommandPtr { Command* get() const { return nullptr; } }; }
namespace cmd { inline commands::CommandPtr None() { return {}; } }
}
}
#define TEMPO_COMMAND ::tempo::wpilib::commands::CommandPtr
#define TEMPO_SENSOR ::std::function<bool()>
struct RobotContainer {
${stubs.join("\n")}
  void Autos() {
    ::tempo::CommandHandle passed[] = { ${passed.length ? passed.join(", ") : "nullptr"} };
    (void)passed;
    ${body}
    units::second_t t = frc::GetTime();
    double x = sqrt(fabs(t)) + atan2(t, 1.0) + floor(t) + abs(1) + (min(1, 2)) + (max(1, 2));
    (void)x;
    assert(errno >= 0);
    std::printf("%d\\n", EOF);
  }
};
int main() { RobotContainer robot; robot.Autos(); }
`;
  return run({ "stub.cpp": source }, (dir) => [CPP_COMPILER!, ["-std=c++20", "-fsyntax-only", "-Wall", "-Werror", "-Wno-unused-macros", join(dir, "stub.cpp")]]);
}

/** the Python stubs run as a robot module would hold them, after its imports, then the
 *  builtins and Tempo markers a later stub or robot code calls. */
export function pythonStubErrors(stubs: readonly string[]): string {
  const script = `import sys, types
commands2 = types.ModuleType("commands2")
commands2.cmd = types.SimpleNamespace(none=lambda: object())
sys.modules["commands2"] = commands2
tempo = types.ModuleType("tempo")
def _marker(value):
    if not (callable(value) or value is not None):
        raise TypeError("a Tempo marker takes a command, a function or a supplier")
    return value
tempo.tempo_command = _marker
tempo.tempo_sensor = _marker
sys.modules["tempo"] = tempo
source = open(sys.argv[1]).read()
exec(compile(source, "stubs.py", "exec"), {"__name__": "robot"})
`;
  const module = `import commands2
from tempo import tempo_command, tempo_sensor
${stubs.join("\n")}
tempo_command(commands2.cmd.none())
tempo_sensor(lambda: False)
print(len([isinstance(1, int), max(1, 2), min(1, 2), abs(-1)]), file=open("/dev/null", "w"))
`;
  return run({ "run.py": script, "stubs.py": module }, (dir) => [PYTHON!, [join(dir, "run.py"), join(dir, "stubs.py")]]);
}

/** the Java stubs as fields of one robot class, compiled with javac. */
export function javaStubErrors(stubs: readonly string[]): string {
  const source = `import java.util.function.BooleanSupplier;
@interface TempoCommand {}
@interface TempoSensor {}
interface Command {}
final class Commands { static Command none() { return new Command() {}; } }
public class Robot {
${stubs.map((stub) => `  ${stub.replace(/\n/g, "\n  ")}`).join("\n")}
  public static void main(String[] args) { new Robot(); }
}
`;
  return run({ "Robot.java": source }, (dir) => [JAVAC!, ["-d", dir, join(dir, "Robot.java")]]);
}
