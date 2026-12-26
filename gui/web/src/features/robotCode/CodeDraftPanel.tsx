import { useMemo, useRef, useState } from "react";
import { Button } from "../../components/Button";
import { SourceEditor } from "../../components/code/SourceEditor";
import { downloadTextFile, safeFilename } from "../../platform/saveFile";
import { useSettingsStore } from "../settings/settingsStore";
import { liveOn, useCodeSyncStore } from "../sync/syncStore";
import type { CodeFile } from "./codeFiles";
import { applySetupDraft, useCodeDrafts, type CodeDraft } from "./codeDrafts";
import { fileDiff } from "./codeDiff";

export function draftFilename(file: CodeFile): string {
  const name = file.generated?.destination.file ?? file.name;
  return /\.(?:java|py|cpp|h|hpp|toml)$/i.test(name) ? safeFilename(name)
    : file.language === "toml" ? "tempo-game-pack.toml" : safeFilename(`${name}-draft.txt`);
}

export function CodeDraftPanel({ file, generated, available, scope, draft, onClose, onApplied }: {
  file: CodeFile; generated: string; available: boolean; scope: string; draft?: CodeDraft; onClose: () => void; onApplied: () => void;
}) {
  const [review, setReview] = useState(false);
  const [applying, setApplying] = useState(false);
  const [error, setError] = useState<string | null>(null);
  const [resetting, setResetting] = useState(false);
  const liveSetup = useCodeSyncStore((state) => liveOn(state, "setup"));
  const currentGenerated = useRef(generated);
  currentGenerated.current = generated;
  const text = draft?.text ?? generated;
  const changed = text !== generated;
  const stale = !!draft && draft.base !== generated && changed;
  const diff = useMemo(() => review ? fileDiff(generated, text) : undefined, [review, generated, text]);
  const setup = file.id === "setup";
  const lang = useSettingsStore((state) => state.defaultLang);
  const apply = async () => {
    if (!setup || !available || !draft || !changed || stale || liveSetup) return;
    setApplying(true); setError(null);
    try {
      await applySetupDraft(scope, file, draft, () => currentGenerated.current === generated);
      useCodeDrafts.getState().reset(scope);
      onApplied();
    } catch (cause) { setError(cause instanceof Error ? cause.message : String(cause)); }
    finally { setApplying(false); }
  };
  return <>
    <div className="rcode-draft__bar" role="group" aria-label="Code draft actions">
      <span className="rcode-heading">Editor draft</span>
      {draft && <Button size="sm" onClick={() => setReview(!review)}>{review ? "Keep editing" : "Review draft"}</Button>}
      <Button size="sm" disabled={!text.trim()} onClick={() => downloadTextFile(draftFilename(file), text)}>Download draft</Button>
      {draft && <Button size="sm" disabled={applying} onClick={() => setResetting(!resetting)}>Reset to generated…</Button>}
      {setup && <Button size="sm" variant="primary" disabled={!available || !review || !changed || stale || applying || liveSetup}
        onClick={() => void apply()}>Apply to Robot</Button>}
      <Button size="sm" disabled={applying} onClick={onClose}>Back to generated</Button>
    </div>
    {resetting && <div className="rcode-draft__notice" role="group" aria-label="Confirm draft reset">
      Discard this draft?
      <Button size="sm" onClick={() => { useCodeDrafts.getState().reset(scope); setResetting(false); setReview(false); setError(null); }}>Discard draft</Button>
      <Button size="sm" onClick={() => setResetting(false)}>Keep draft</Button>
    </div>}
    {stale && <div className="rcode-draft__notice" role="status">Generated code changed. The draft is unchanged.
      {setup && review && <Button size="sm" onClick={() => useCodeDrafts.getState().useCurrentBase(scope, generated)}>Keep draft against new code</Button>}
    </div>}
    <div className="rcode-draft__notice rcode-muted">
      {setup ? liveSetup ? "Turn off Robot config Live update to apply a draft."
        : "Apply updates the Robot settings. It does not write into the robot project."
        : "Copy or download this draft. The robot project still uses generated code."}
    </div>
    {error && <p className="rcode-draft__notice rcode-error" role="alert">{error}</p>}
    <div className="rcode-file__code">
      <SourceEditor key={`${scope}:${lang}:${review}`} value={text} readOnly={review || applying} softWrap autoHeight
        onChange={(next) => { if (!review && !applying) { useCodeDrafts.getState().edit(scope, generated, next); setError(null); } }}
        ariaLabel={review ? `${file.name} draft review` : `${file.name} draft editor`} language={file.language}
        diff={diff && { added: diff.added, removed: diff.removed }} />
    </div>
  </>;
}
