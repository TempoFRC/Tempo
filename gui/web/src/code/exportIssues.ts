// language-specific issues block only that language's output. Incompatible
// route frames, topology, and missing references block every language and the
// Export tab.
import type { AutoError } from "../features/autos/validate";
import type { CommandCodeLanguage } from "../features/bindings/commandLookup";

/**
 * true when this issue only affects one language's generated source: a
 * per-language command reference or any other language-scoped problem.
 */
export function isCodeBindingIssue(issue: AutoError): boolean {
  return issue.language != null || (issue.path != null && issue.path.startsWith("commands."));
}

/** true when the issue stops `language`'s output: it names that language, or no language. A notice stops none. */
export function blocksLanguage(issue: AutoError, language: CommandCodeLanguage): boolean {
  return !issue.notice && (issue.language == null || issue.language === language);
}

/** the subset of issues that breaks code generation in every language. */
export function exportBlockers(issues: readonly AutoError[]): AutoError[] {
  return issues.filter((issue) => !issue.notice && !isCodeBindingIssue(issue));
}
