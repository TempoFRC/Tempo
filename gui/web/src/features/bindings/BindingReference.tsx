import { codeReferenceRule, languageLabel, type CommandCodeLanguage } from "./commandLookup";
import { Field } from "../../components/form/Field";
import { InfoHint } from "../../components/InfoHint";
import { SOURCE_KEYWORDS, codeNameIssue } from "../../code/codeName";
import { codeReferenceName, isCodeReference } from "../robot/robotStore";
import { useSettingsStore } from "../settings/settingsStore";

/** what a binding's code name names: a command or a sensor. */
type ReferenceKind = "command" | "sensor";

export function bindingReferenceIssue(value: string, language: CommandCodeLanguage, kind: ReferenceKind = "command"): string | null {
  if (!value) return null;
  if (!isCodeReference(value, language, kind)) return codeReferenceRule(language, kind);
  const name = codeReferenceName(value);
  return SOURCE_KEYWORDS[language].has(name) ? codeNameIssue(name) : null;
}

export function referenceLabel(language: CommandCodeLanguage, kind: ReferenceKind = "command"): string {
  return kind === "sensor" ? `${languageLabel(language)} boolean supplier`
    : language === "cpp" ? "C++ CommandPtr factory" : `${languageLabel(language)} command value`;
}

function referenceHint(language: CommandCodeLanguage, kind: ReferenceKind): string {
  const spelled = "Tempo derives it from the label. Change it to match an existing name in robot code.";
  if (kind === "sensor") {
    return `The name generated code checks: a boolean supplier${language === "java" ? ", or a boolean method's name followed by ()" : ""}. ${spelled}`;
  }
  return language === "cpp"
    ? `The name generated code calls: a factory returning a fresh command each time. ${spelled}`
    : `The name generated code uses: a command value, or a ${language === "python" ? "function" : "method"}'s name followed by () for one that returns a command. ${spelled}`;
}

/** A command or sensor's code name in `language`, as a row of the details
 *  panel. Blank fields, including new drafts, show `spelled`, the code name
 *  derived from the label. `missing` marks a blank name generated code needs. */
export function BindingReference({ language, value, onChange, kind = "command", spelled = "", missing = false }: {
  language: CommandCodeLanguage; value: string; onChange: (value: string) => void; kind?: ReferenceKind; spelled?: string; missing?: boolean;
}) {
  const issue = bindingReferenceIssue(value, language, kind);
  const invalid = issue !== null;
  const example = spelled || (kind === "sensor" ? (language === "python" ? "hopper_full" : "hopperFull")
    : language === "cpp" ? "makeScore" : language === "python" ? "score_command" : "scoreCommand");
  const label = referenceLabel(language, kind);
  const lang = languageLabel(language);
  const project = useSettingsStore((state) => state.defaultLang) === language;
  return <div className="binding-library__reference" data-code-name={language} data-project-language={project || undefined}>
    <div className="binding-detail__row">
      <span className="binding-detail__label">{lang}<InfoHint text={`${label}. ${referenceHint(language, kind)}`} /></span>
      <div className="binding-detail__control">
        <Field layout="stack" style={{ margin: 0 }} syntaxLanguage={language} label={undefined}
          value={value} onChange={onChange} placeholder={missing ? "missing" : example} bad={invalid || (missing && !value)}
          inputProps={{ "aria-label": `${lang} code name`, "aria-invalid": invalid, maxLength: 16_384, spellCheck: false, autoCapitalize: "none", style: { fontFamily: "var(--font-mono)" } }} />
      </div>
    </div>
    {invalid && <div role="status" className="binding-library__issues">{issue}</div>}
  </div>;
}
