import { useEffect, useState } from "react";
import { plural } from "../../vocabulary/text";
import { Button } from "../../components/Button";
import { Modal } from "../../components/layout/Modal";
import { Toggle } from "../../components/form/Toggle";
import { pickProjectPath } from "../../platform/projectPicker";
import { useSettingsStore } from "../settings/settingsStore";
import { connectRobotConstants, constantsBase, findConstantsFiles, useConstantStore, type FoundConstantsFile } from "./constantStore";
import "./robotConstants.css";


/**
 * Picks the constants files Tempo reads: the files it finds in the robot
 * project, the files connected now, and any added by hand. Using the found
 * files keeps them found again when the project opens; any other choice is
 * kept as chosen.
 */
export function ConstantsFilesDialog({ onClose }: { onClose: () => void }) {
  const root = useSettingsStore((state) => state.codebaseDir);
  const lang = useSettingsStore((state) => state.defaultLang);
  const connection = useConstantStore((state) => state.connection);
  const current = connection?.root === root ? connection.paths : [];
  const [found, setFound] = useState<FoundConstantsFile[] | null>(null);
  const [added, setAdded] = useState<string[]>([]);
  const [chosen, setChosen] = useState<Set<string>>(() => new Set(current));
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState<string | null>(null);
  useEffect(() => {
    let live = true;
    findConstantsFiles(root, lang).then((files) => {
      if (!live) return;
      setFound(files);
      if (!current.length) setChosen(new Set(files.map((file) => file.path)));
    }, (reason: unknown) => { if (live) { setFound([]); setError(reason instanceof Error ? reason.message : String(reason)); } });
    return () => { live = false; };
    // the search runs once per project and language the dialog opens for.
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, [root, lang]);
  const listed = [...new Set([...(found ?? []).map((file) => file.path), ...current, ...added])];
  const counts = new Map((found ?? []).map((file) => [file.path, file]));
  const paths = listed.filter((path) => chosen.has(path));
  const foundPaths = (found ?? []).map((file) => file.path);
  const same = (a: readonly string[], b: readonly string[]) => a.length === b.length && a.every((path, index) => path === b[index]);

  const connect = async (next: string[], auto: boolean) => {
    setBusy(true); setError(null);
    try {
      await connectRobotConstants({ root, paths: next, auto });
      onClose();
    } catch (reason) { setError(reason instanceof Error ? reason.message : String(reason)); }
    finally { setBusy(false); }
  };
  const add = async () => {
    setError(null);
    try {
      const path = await pickProjectPath(false, constantsBase(root));
      if (!path) return;
      const relative = path.replace(/\\/g, "/");
      setAdded((list) => list.includes(relative) ? list : [...list, relative]);
      setChosen((set) => new Set(set).add(relative));
    } catch (reason) { setError(reason instanceof Error ? reason.message : String(reason)); }
  };

  return <Modal title="Constants files" width={520} onClose={busy ? undefined : onClose} footer={<>
    <Button disabled={busy} onClick={onClose}>Cancel</Button>
    <Button variant="primary" disabled={busy || !paths.length} onClick={() => void connect(paths, same(paths, foundPaths))}>
      {paths.length > 1 ? `Use ${paths.length} files` : "Use file"}
    </Button>
  </>}>
    <div className="robot-constants-files">
      <p className="robot-constants-files__status" role="status">
        {found === null ? "Looking for constants files…" : found.length ? `Found ${plural(found.length, "file")} in the robot project` : "No constants files found"}
      </p>
      {listed.length > 0 && <ul className="robot-constants-files__list" aria-label="Constants files">
        {listed.map((path) => {
          const file = counts.get(path);
          return <li key={path}>
            <Toggle checked={chosen.has(path)} ariaLabel={path} onChange={(on) => setChosen((set) => {
              const next = new Set(set);
              if (on) next.add(path); else next.delete(path);
              return next;
            })} label={<span className="robot-constants-files__path">{path}</span>}
            description={file ? `${plural(file.public, "constant")}${file.resolved > file.public ? `, ${file.resolved - file.public} private` : ""}` : undefined} />
          </li>;
        })}
      </ul>}
      <Button size="sm" disabled={busy} onClick={() => void add()}>Add file…</Button>
      {error && <div className="robot-constants-error" role="alert">{error}</div>}
    </div>
  </Modal>;
}

/** "Change files…" (or "Choose files…" before any file is connected), opening the dialog. */
export function ChangeConstantsFiles({ disabled }: { disabled?: boolean }) {
  const root = useSettingsStore((state) => state.codebaseDir);
  const connected = useConstantStore((state) => state.connection?.root === root && !!state.connection.paths.length);
  const [open, setOpen] = useState(false);
  return <>
    <Button size="sm" disabled={disabled || !root} title={!root ? "Choose the robot project on the Code screen first" : undefined}
      onClick={() => setOpen(true)}>{connected ? "Change files…" : "Choose files…"}</Button>
    {open && <ConstantsFilesDialog onClose={() => setOpen(false)} />}
  </>;
}
