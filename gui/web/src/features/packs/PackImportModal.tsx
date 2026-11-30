import { useRef, useState } from "react";
import { usePackStore } from "./packStore";
import { parsePackToml } from "./toml/parseToml";
import { Modal } from "../../components/layout/Modal";
import { Button } from "../../components/Button";
import { CodeEditor } from "../../components/code/CodeEditor";
import { SyntaxText } from "../../components/code/SyntaxText";
import "./packCreator.css";

/** pastes or loads a pack's TOML and adds it as a new pack, which `onImported` receives. */
export function PackImportModal({ onClose, onImported }: { onClose: () => void; onImported: (id: string) => void }) {
  const addPackToml = usePackStore((s) => s.addPackToml);
  const [importText, setImportText] = useState("");
  const [importError, setImportError] = useState<string | null>(null);
  const fileRef = useRef<HTMLInputElement>(null);
  const runImport = () => {
    try {
      // parsed only to reject a broken paste before it becomes a pack; the
      // text itself is what gets stored.
      parsePackToml(importText);
      const p = addPackToml(importText);
      onImported(p.id);
    } catch (err) {
      setImportError(err instanceof Error ? err.message : String(err));
    }
  };
  const onImportFile = (file: File | undefined) => {
    if (!file) return;
    const reader = new FileReader();
    reader.onload = () => { setImportText(String(reader.result ?? "")); setImportError(null); };
    reader.readAsText(file);
  };
  return (
    <Modal title="Import game pack" onClose={onClose} width={560}
      footer={<>
        <Button onClick={onClose}>Cancel</Button>
        <Button variant="primary" onClick={runImport}>Import</Button>
      </>}>
      <div className="pack-import">
        <div className="pack-import__row">
          <span>TOML document</span>
          <Button size="sm" onClick={() => fileRef.current?.click()}>Choose file…</Button>
          <input ref={fileRef} type="file" accept=".toml,text/plain" aria-label="pack toml file" hidden
            onChange={(e) => { onImportFile(e.target.files?.[0]); e.target.value = ""; }} />
        </div>
        <span className="pack-import__label">Or paste TOML</span>
        <div className="pack-import__editor">
          <CodeEditor ariaLabel="pack toml text" value={importText} language="toml"
            onChange={(value) => { setImportText(value); setImportError(null); }}
            placeholder={'[meta]\nname = "My Field"\n…'} />
        </div>
        {importError && (
          <div role="alert" className="pack-import__error">
            <SyntaxText text={importError} language="toml" />
          </div>
        )}
      </div>
    </Modal>
  );
}
