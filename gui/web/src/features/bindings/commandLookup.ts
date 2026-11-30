import {
  isCodeReference,
  type CodeReferenceKind,
  type DriveOwnership,
  type FreshCommandPtrFactoryIdentifier,
  type NamedCommand,
  type RobotConfig,
} from "../robot/robotStore";

export type CommandCodeLanguage = "java" | "python" | "cpp";

/** on-screen name of an export language, for user-facing messages. */
export function languageLabel(language: CommandCodeLanguage): string {
  return language === "java" ? "Java" : language === "python" ? "Python" : "C++";
}

/** what a usable code name looks like, in plain words, for user-facing messages. */
export const PLAIN_NAME_RULE =
  "Use only letters, digits, and underscores, and don't start with a digit (no dots, parentheses, or spaces).";

/** the naming rule for a command or sensor's code name in one language. */
export function codeReferenceRule(language: CommandCodeLanguage, kind: CodeReferenceKind = "command"): string {
  const calls = kind === "command" ? language !== "cpp" : language === "java";
  const callable = language === "python" ? "function" : "method";
  return calls
    ? `Use a name of letters, digits, and underscores that doesn't start with a digit, or a ${callable}'s name followed by () (no dots or spaces).`
    : PLAIN_NAME_RULE;
}

export interface NamedCommandLookupEntry {
  readonly id: string;
  readonly label: string;
  /** the stored command name, when it differs from the label path events were written with. */
  readonly name?: string;
  readonly effect: NamedCommand["effect"];
  readonly codeRefs: Readonly<{
    java: string;
    python: string;
    cpp: FreshCommandPtrFactoryIdentifier;
  }>;
  readonly driveOwnership: DriveOwnership;
  /** the C++ identifier must be invoked once per occurrence and return a fresh CommandPtr. */
  readonly cppFactoryContract: "fresh-frc2-command-ptr-per-occurrence";
}

export interface NamedCommandLookupIssue {
  readonly code: "duplicate_id" | "missing_identifier" | "invalid_identifier";
  readonly commandId: string;
  readonly language?: CommandCodeLanguage;
  readonly path: string;
  readonly message: string;
}

export interface NamedCommandLookup {
  readonly byId: Readonly<Record<string, NamedCommandLookupEntry>>;
  readonly issues: readonly NamedCommandLookupIssue[];
}

export function buildNamedCommandLookup(source: RobotConfig | readonly NamedCommand[]): NamedCommandLookup {
  const byId: Record<string, NamedCommandLookupEntry> = Object.create(null);
  const issues: NamedCommandLookupIssue[] = [];
  const commands = Array.isArray(source) ? source : (source as RobotConfig).commands ?? [];
  for (const command of commands) {
    if (Object.hasOwn(byId, command.id)) {
      issues.push(Object.freeze({
        code: "duplicate_id", commandId: command.id,
        path: `commands.${command.id}.id`,
        message: `Two linked commands share the ID '${command.id}'. Resolve the duplicate in Commands.`,
      }));
      continue;
    }
    const refs = Object.freeze({
      java: trustedRef(command, "java", issues),
      python: trustedRef(command, "python", issues),
      cpp: trustedRef(command, "cpp", issues) as FreshCommandPtrFactoryIdentifier,
    });
    byId[command.id] = Object.freeze({
      id: command.id,
      label: command.label ?? command.name ?? command.id,
      // path events name a command by `name ?? label`; keep the stored name for them.
      ...(command.name ? { name: command.name } : {}),
      effect: Object.freeze(structuredClone(command.effect)),
      codeRefs: refs,
      driveOwnership: command.driveOwnership ?? "unknown",
      cppFactoryContract: "fresh-frc2-command-ptr-per-occurrence",
    });
  }
  return Object.freeze({ byId: Object.freeze(byId), issues: Object.freeze(issues) });
}

function trustedRef(
  command: NamedCommand,
  language: CommandCodeLanguage,
  issues: NamedCommandLookupIssue[],
): string {
  const value = command.codeRefs?.[language] ?? "";
  if (value === "") {
    issues.push(Object.freeze({
      code: "missing_identifier", commandId: command.id, language,
      path: `commands.${command.id}.codeRefs.${language}`,
      message: `This command has no ${languageLabel(language)} code name. Set it in Commands to export ${languageLabel(language)} code.`,
    }));
    return "";
  }
  if (!isCodeReference(value, language)) {
    issues.push(Object.freeze({
      code: "invalid_identifier", commandId: command.id, language,
      path: `commands.${command.id}.codeRefs.${language}`,
      message: `This command's ${languageLabel(language)} code name isn't usable. ${codeReferenceRule(language)} Fix it in Commands.`,
    }));
    return "";
  }
  return value;
}
