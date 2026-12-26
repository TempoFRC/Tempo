import type { PathProject } from "../workspace/projectStore";

export const CODE_NAME_LIMIT = 128;

export type SourceLanguage = "java" | "python" | "cpp";

/** the words each robot language refuses as a name. */
export const SOURCE_KEYWORDS: Readonly<Record<SourceLanguage, ReadonlySet<string>>> = {
  java: new Set([
    "abstract", "assert", "boolean", "break", "byte", "case", "catch", "char", "class", "const",
    "continue", "default", "do", "double", "else", "enum", "extends", "final", "finally", "float",
    "for", "goto", "if", "implements", "import", "instanceof", "int", "interface", "long", "native",
    "new", "package", "private", "protected", "public", "return", "short", "static", "strictfp", "super",
    "switch", "synchronized", "this", "throw", "throws", "transient", "try", "void", "volatile", "while",
    "true", "false", "null", "record", "sealed", "permits", "var", "yield",
  ]),
  python: new Set([
    "False", "None", "True", "and", "as", "assert", "async", "await", "break", "class", "continue",
    "def", "del", "elif", "else", "except", "finally", "for", "from", "global", "if", "import", "in",
    "is", "lambda", "nonlocal", "not", "or", "pass", "raise", "return", "try", "while", "with", "yield",
    "match", "case", "_",
  ]),
  cpp: new Set([
    "alignas", "alignof", "and", "and_eq", "asm", "auto", "bitand", "bitor", "bool", "break", "case",
    "catch", "char", "char8_t", "char16_t", "char32_t", "class", "compl", "concept", "const", "consteval",
    "constexpr", "constinit", "const_cast", "continue", "co_await", "co_return", "co_yield", "decltype",
    "default", "delete", "do", "double", "dynamic_cast", "else", "enum", "explicit", "export", "extern",
    "false", "float", "for", "friend", "goto", "if", "inline", "int", "long", "mutable", "namespace",
    "new", "noexcept", "not", "not_eq", "nullptr", "operator", "or", "or_eq", "private", "protected",
    "public", "register", "reinterpret_cast", "requires", "return", "short", "signed", "sizeof", "static",
    "static_assert", "static_cast", "struct", "switch", "template", "this", "thread_local", "throw", "true",
    "try", "typedef", "typeid", "typename", "union", "unsigned", "using", "virtual", "void", "volatile",
    "wchar_t", "while", "xor", "xor_eq",
  ]),
};

/** every reserved word, in any of the three languages. */
export const CODE_RESERVED_WORDS = [...new Set([
  ...SOURCE_KEYWORDS.java, ...SOURCE_KEYWORDS.python, ...SOURCE_KEYWORDS.cpp,
])];

/**
 * the names generated code takes from elsewhere, by language: the modules,
 * classes and namespaces it imports or calls through (`math.radians`,
 * `Degrees.of`, `tempo::Setlist`), and `self`, the receiver of the generated
 * Python class. A path or auto with one of these names would shadow it in
 * the code that needs it. autosClass.test.ts reads every name a generated
 * autos class uses without defining it and fails on one missing here.
 */
export const SOURCE_NAMES: Readonly<Record<SourceLanguage, readonly string[]>> = {
  java: [
    "Tempo", "Composer", "Setlist", "Step", "Condition", "Control", "Alliance", "Pose2d", "Point2d", "Translation2d", "Rotation2d",
    "RobotExtension", "TrajectoryConstraints", "Seconds", "Meters", "Radians", "Degrees", "DegreesPerSecond", "Command", "Speed",
    "Terrain", "Zone", "Arrival", "CurveStyle", "Region", "List", "Bias", "CommandEffect",
  ],
  python: [
    "Composer", "Setlist", "Step", "Condition", "Alliance", "Pose2d", "Translation2d", "Rotation2d", "RobotExtension",
    "TrajectoryConstraints", "Speed", "Terrain", "Zone", "Arrival", "CurveStyle", "Region", "Bias", "math", "self",
    "Tempo", "CommandEffect",
  ],
  cpp: ["tempo", "std", "frc"],
};

/** every reserved word and every name generated code takes from elsewhere, in any of the three languages. */
export const CODE_RESERVED_NAMES = [...new Set([...CODE_RESERVED_WORDS, ...SOURCE_NAMES.java, ...SOURCE_NAMES.python, ...SOURCE_NAMES.cpp])];

const RESERVED_NAMES = new Set(CODE_RESERVED_NAMES);

/**
 * the words of an authored name as every emitter spells them: accents folded
 * to their base letters, camelCase split, anything else a separator.
 */
export function symbolWords(value: string): string[] {
  return value
    .normalize("NFKD")
    .replace(/[\u0300-\u036f]/g, "")
    .replace(/([a-z0-9])([A-Z])/g, "$1 $2")
    .replace(/[^A-Za-z0-9]+/g, " ")
    .trim()
    .split(/\s+/)
    .filter(Boolean);
}

/** bare robot identifiers emitted by a path's segment options. */
export function pathCodeReferences(path: Pick<PathProject, "waypoints">): string[] {
  return path.waypoints.slice(1).flatMap(waypoint => [
    ...(waypoint.events ?? []).map(event => event.name), waypoint.failCase?.command, waypoint.arriveWith?.command,
    // a typed End when may be a Java method's name(); the name is what code refers to.
    waypoint.until?.trim().replace(/\(\)$/, ""),
  ]).filter((value): value is string => typeof value === "string" && value.trim().length > 0)
    .map(value => value.trim());
}

export function codeNameIssue(value: unknown): string | null {
  if (value === undefined || value === "") return null;
  if (typeof value !== "string" || !/^[A-Za-z][A-Za-z0-9_]*$/.test(value) || value.includes("__")) {
    return "Code name must start with a letter and contain only letters, numbers, or single underscores.";
  }
  if (value.length > CODE_NAME_LIMIT) return `Code name must be ${CODE_NAME_LIMIT} characters or fewer.`;
  if (RESERVED_NAMES.has(value)) return `Code name '${value}' is reserved. Choose another name.`;
  return null;
}

export function checkedCodeName(value: unknown): string | undefined {
  const message = codeNameIssue(value);
  if (message != null) throw new Error(message);
  return value ? value as string : undefined;
}

export function codeNameConflict(value: string): string {
  return `Code name '${value}' is already used in this export. Choose another name.`;
}
