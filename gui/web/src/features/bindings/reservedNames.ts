// the names a code name Tempo spells must not take, by language, because robot
// code that pastes the stubs already has them in scope. Keywords and Tempo's
// own public names come from their sources (SOURCE_KEYWORDS, the API surface
// read by scripts/reserved-names.mjs); C and C++ macros from cppMacros. The
// lists here hold what no source in this repository declares: the names the
// stubs themselves use, the libraries a robot project imports, and the
// identifiers a robot class is likely to call unqualified.
import { SOURCE_KEYWORDS } from "../../code/codeName";
import type { CommandCodeLanguage } from "./commandLookup";
import { CPP_MACRO_NAMES } from "./cppMacros";
import { PYTHON_BUILTIN_NAMES, TEMPO_CPP_NAMES, TEMPO_JAVA_NAMES, TEMPO_PYTHON_NAMES } from "./reservedNames.generated";

/** Java: the types the stubs use, Tempo's markers, and the package roots a field would
 *  obscure in a qualified name such as edu.wpi.first. */
const JAVA_IN_SCOPE = [
  "Command", "Commands", "BooleanSupplier", "Supplier", "TempoCommand", "TempoSensor",
  "edu", "java", "javax", "com", "org", "frc", "wpilib", "ctre", "rev", "photonvision",
];

/** Python: the modules a robot module imports, the names the stubs call, and the
 *  framework's own parameters. */
const PYTHON_IN_SCOPE = [
  "commands2", "cmd", "wpilib", "wpimath", "wpiutil", "wpinet", "ntcore", "hal", "cscore", "robotpy", "robotpy_apriltag",
  "magicbot", "phoenix5", "phoenix6", "rev", "navx", "photonlibpy", "pathplannerlib", "typing", "math", "dataclasses",
  "enum", "functools", "self", "cls",
];

/** C++: the namespaces a robot class names unqualified, the macros windows.h defines in a
 *  desktop simulation build, and the C library functions robot code calls unqualified. */
const CPP_IN_SCOPE = [
  "std", "frc", "frc2", "wpi", "units", "hal", "nt", "cs", "tempo", "ctre", "rev", "photon", "pathplanner",
  "min", "max", "near", "far", "small", "interface", "pascal", "cdecl", "CALLBACK", "ERROR", "DELETE", "IN", "OUT",
  "OPTIONAL", "TRUE", "FALSE", "BOOL", "VOID",
  "abs", "fabs", "sqrt", "pow", "exp", "log", "sin", "cos", "tan", "asin", "acos", "atan", "atan2", "hypot", "floor",
  "ceil", "round", "trunc", "fmod", "remainder", "copysign", "isnan", "isinf", "signbit", "clamp", "lerp",
  "printf", "puts", "exit", "abort", "malloc", "free", "memcpy", "memset", "strlen", "time", "clock", "sleep",
];

/** each language's reserved names. */
export const RESERVED_NAMES: Readonly<Record<CommandCodeLanguage, ReadonlySet<string>>> = {
  java: new Set([...SOURCE_KEYWORDS.java, ...TEMPO_JAVA_NAMES, ...JAVA_IN_SCOPE]),
  python: new Set([...SOURCE_KEYWORDS.python, ...PYTHON_BUILTIN_NAMES, ...TEMPO_PYTHON_NAMES, ...PYTHON_IN_SCOPE]),
  cpp: new Set([...SOURCE_KEYWORDS.cpp, ...CPP_MACRO_NAMES, ...TEMPO_CPP_NAMES, ...CPP_IN_SCOPE]),
};
