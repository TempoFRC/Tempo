import { usePracticeView } from "../../tutorial/controlState";
import { readPracticeForm, usePracticeForm } from "../../tutorial/formDrafts";
import { readPreference, writePreference } from "../../workspace/preferences";
import { useEffect, useMemo, useRef, useState } from "react";
import { migrateFolders, useProjectStore, type PathProject, type AutoProject, type FolderSection } from "../../workspace/projectStore";
import { namesOf, uniqueName } from "../../workspace/names";
import { innerNodes, type SetlistNode } from "../autos/tree";
import { MAX_SETLIST_STRING_LENGTH } from "../autos/tree";
import { usePackStore, selectActivePackDoc, packDocView } from "../packs/packStore";
import { useSettingsStore } from "../settings/settingsStore";
import { navigate } from "../../app/router";
import { useAppUiStore } from "../../app/appUiStore";
import { usePracticeStage } from "../../app/shellMain";
import { ProjectCard, type CardRename } from "../../components/layout/ProjectCard";
import { Modal } from "../../components/layout/Modal";
import { Field } from "../../components/form/Field";
import { InfoHint } from "../../components/InfoHint";
import { Button } from "../../components/Button";
import { SearchInput } from "../../components/form/SearchInput";
import { SegmentedControl } from "../../components/form/SegmentedControl";
import { FieldThumb, type FieldThumbRoute } from "./FieldThumb";
import { autoDuration, autoMeta, countOf, formatDuration, pathDuration } from "./documentSummary";
import { collectHomePreview, type HomePreview } from "./homePreview";
import { useBindingsStore } from "../bindings/bindingsStore";
import { buildNamedCommandLookup } from "../bindings/commandLookup";
import { useHomePreviewPlans } from "./useHomePreviewPlans";
import "./homeScreen.css";
import { Icon } from "../../components/Icon";
import { Wordmark } from "../../components/Wordmark";

const TAB_KEY = "tempo-home-tab";

/** the list Home last showed in its separate-tabs layout. */
function readHomeTab(): FolderSection {
  try { return readPreference(TAB_KEY) === "autos" ? "autos" : "paths"; } catch { return "paths"; }
}

type Entity = "path" | "auto";
type Pending =
  | { kind: "new-folder"; section: FolderSection }
  | { kind: "rename-folder"; section: FolderSection; name: string }
  | { kind: "delete-folder"; section: FolderSection; name: string }
  | { kind: "rename"; entity: Entity; id: string; name: string }
  | { kind: "delete"; entity: Entity; id: string; name: string }
  | { kind: "delete-many"; section: FolderSection; ids: string[] }
  | null;

/** a just-created card whose name is being typed on the card itself. */
interface InlineName { entity: Entity; id: string; fallback: string; draft: string }

/** dataTransfer payload for dragging a card into/out of a folder. */
interface DragItem { section: FolderSection; id: string }

export function HomeScreen({ onLearn }: { onLearn?: () => void } = {}) {
  const containerRef = useRef<HTMLDivElement>(null);
  const store = useProjectStore();
  const showSettings = useAppUiStore((state) => state.settingsOpen);
  const showLearn = useSettingsStore((state) => state.showLearn);
  const practice = usePracticeStage();
  const separate = useSettingsStore((state) => state.homeLayout === "tabs");
  const [tab, setTab] = useState<FolderSection>(readHomeTab);
  const [pending, setPending] = useState<Pending>(() => {
    const folder = readPracticeForm("folder");
    return folder ? { kind: "new-folder", section: folder.section } : null;
  });
  const [draftName, setDraftName] = useState(() => readPracticeForm("folder")?.name ?? "");
  usePracticeForm("folder", pending?.kind === "new-folder" ? { section: pending.section, name: draftName } : undefined);
  const [inlineName, setInlineName] = useState<InlineName | null>(null);
  const [pathQuery, setPathQuery] = useState("");
  const [autoQuery, setAutoQuery] = useState("");
  usePracticeView("home", { settings: showSettings, pending: pending?.kind, draftName });
  const [openFolder, setOpenFolder] = useState<Record<FolderSection, string | null>>({ paths: null, autos: null });
  // the checked cards of a section in select mode; null while the section is not selecting.
  const [selection, setSelection] = useState<Record<FolderSection, ReadonlySet<string> | null>>({ paths: null, autos: null });
  const folders = useMemo(() => migrateFolders(store.folders, {
    paths: Object.values(store.paths), autos: Object.values(store.autos),
  }), [store.folders, store.paths, store.autos]);

  const matches = (name: string, q: string) => name.toLowerCase().includes(q.toLowerCase());
  const inFolder = (f: string | null | undefined, open: string | null) => (f ?? null) === open;
  const paths = Object.values(store.paths).filter((p) => inFolder(p.folder, openFolder.paths) && matches(p.name, pathQuery));
  const autos = Object.values(store.autos).filter((a) => inFolder(a.folder, openFolder.autos) && matches(a.name, autoQuery));
  // a preview depends on the project and the field, never on the search text
  // or the open folder, so the filters pick from a map that survives typing.
  // a drive-to step's leg starts where the step before it leaves the robot, which Library's commands and the field decide.
  const bindingCommands = useBindingsStore((state) => state.bindings.commands);
  const previewPack = usePackStore(selectActivePackDoc);
  const allPreviews = useMemo(() => {
    const sources = { paths: store.paths, autos: store.autos, commands: buildNamedCommandLookup(bindingCommands),
      geometry: (previewPack && packDocView(previewPack)) ?? undefined };
    return new Map<string, HomePreview>([
      ...Object.values(store.paths).map((path): [string, HomePreview] => [`path:${path.id}`, { routes: [{ path }] }]),
      ...Object.values(store.autos).map((auto): [string, HomePreview] => [`auto:${auto.id}`, collectHomePreview(auto, sources)]),
    ]);
  }, [store.paths, store.autos, bindingCommands, previewPack]);
  const previews = useMemo(() => new Map<string, HomePreview>([
    ...paths.map((path) => [`path:${path.id}`, allPreviews.get(`path:${path.id}`)!] as const),
    ...autos.map((auto) => [`auto:${auto.id}`, allPreviews.get(`auto:${auto.id}`)!] as const),
  ]), [allPreviews, pathQuery, autoQuery, openFolder]); // eslint-disable-line react-hooks/exhaustive-deps
  const previewRoutes = useHomePreviewPlans(previews);
  const folderNameTaken = pending != null && (pending.kind === "new-folder" || pending.kind === "rename-folder")
    && folders[pending.section].includes(draftName.trim())
    && (pending.kind !== "rename-folder" || pending.name !== draftName.trim());

  const showTab = (v: string) => {
    if (v !== "paths" && v !== "autos") return;
    setTab(v);
    try { writePreference(TAB_KEY, v); } catch { /* storage may be unavailable. */ }
  };

  /** saves the name typed on a new card; an empty field keeps the name it was created with. */
  const commitInlineName = (named: InlineName | null) => {
    if (!named) return;
    const name = named.draft.trim() || named.fallback;
    const projects = useProjectStore.getState();
    const current = named.entity === "path" ? projects.paths[named.id] : projects.autos[named.id];
    if (!current || current.name === name) return;
    if (named.entity === "path") projects.renamePath(named.id, name);
    else projects.renameAuto(named.id, name);
  };
  // New leaves Home where it is and puts the card's name in an inline field,
  // so several projects can be added and named in a row.
  const createProject = (entity: Entity) => {
    commitInlineName(inlineName);
    const section: FolderSection = entity === "path" ? "paths" : "autos";
    const projects = useProjectStore.getState();
    const taken = Object.values(projects[section]).map((item) => item.name);
    const name = uniqueName(entity === "path" ? "New Path" : "New Auto", taken);
    const created = entity === "path" ? projects.newPath(name) : projects.newAuto(name);
    if (openFolder[section]) projects.moveToFolder(section, created.id, openFolder[section]);
    (section === "paths" ? setPathQuery : setAutoQuery)("");
    stopSelecting(section);
    setInlineName({ entity, id: created.id, fallback: name, draft: name });
  };
  const cardRename = (entity: Entity, id: string): CardRename | undefined => {
    if (inlineName?.entity !== entity || inlineName.id !== id) return undefined;
    const section: FolderSection = entity === "path" ? "paths" : "autos";
    const close = (save: boolean, refocus: boolean) => {
      if (save) commitInlineName(inlineName);
      setInlineName((current) => current?.id === id ? null : current);
      if (refocus) focusAfterClose.current = () => column(section)?.querySelector<HTMLElement>(`[data-testid="card-${id}"] .project-card__open`);
    };
    return {
      value: inlineName.draft, label: `${entity === "path" ? "Path" : "Auto"} name`, maxLength: MAX_SETLIST_STRING_LENGTH,
      onChange: (draft) => setInlineName((current) => current?.id === id ? { ...current, draft } : current),
      onCommit: (via) => close(true, via === "enter"),
      onCancel: () => close(false, true),
    };
  };

  // a dialog hands focus back to the control that opened it. Where a confirm
  // removes or re-creates that control, focus goes to the one standing in its
  // place, once the dialog has closed.
  const focusAfterClose = useRef<(() => HTMLElement | null | undefined) | null>(null);
  useEffect(() => {
    const find = focusAfterClose.current;
    if (!find || pending) return;
    focusAfterClose.current = null;
    find()?.focus();
  });
  const column = (section: FolderSection) => containerRef.current?.querySelector<HTMLElement>(`[data-section="${section}"]`);
  const folderTile = (section: FolderSection, name: string) => [...column(section)?.querySelectorAll<HTMLElement>("[data-testid^='folder-']") ?? []]
    .find((tile) => tile.dataset.testid === `folder-${name}`);
  /** the item after `id` in `order`, else the one before it. */
  const neighbor = (order: readonly string[], id: string) => { const at = order.indexOf(id); return order[at + 1] ?? order[at - 1]; };
  /** the folder tiles a section shows: every folder whose name matches its search. */
  const shownFolders = (section: FolderSection) => folders[section]
    .filter((name) => matches(name, section === "paths" ? pathQuery : autoQuery));
  /** focus for a folder card that leaves the view: the next shown folder, the one before it, or New folder. */
  const folderFallback = (section: FolderSection, name: string) => {
    const next = neighbor(shownFolders(section), name);
    return () => (next && folderTile(section, next)?.querySelector<HTMLElement>(".tempo-home__folder-open"))
      || column(section)?.querySelector<HTMLElement>(`button[aria-label="new ${sectionNoun(section)} folder"]`);
  };

  function confirmModal() {
    if (!pending) return;
    if ((pending.kind === "new-folder" || pending.kind === "rename-folder" || pending.kind === "rename") && !draftName.trim()) return;
    if (folderNameTaken) return;
    if (pending.kind === "new-folder") {
      if (folders[pending.section].includes(draftName.trim())) return;
      store.createFolder(pending.section, draftName.trim());
    } else if (pending.kind === "rename-folder") {
      // a new name the search no longer matches takes the tile out of view.
      const { section } = pending, name = draftName.trim(), fallback = folderFallback(section, pending.name);
      focusAfterClose.current = () => folderTile(section, name)?.querySelector<HTMLElement>(".project-card__menu") ?? fallback();
      store.renameFolder(pending.section, pending.name, draftName.trim());
      setOpenFolder((state) => ({ ...state, [pending.section]: state[pending.section] === pending.name ? draftName.trim() : state[pending.section] }));
    } else if (pending.kind === "delete-folder") {
      focusAfterClose.current = folderFallback(pending.section, pending.name);
      store.deleteFolder(pending.section, pending.name);
      setOpenFolder((s) => ({ ...s, [pending.section]: s[pending.section] === pending.name ? null : s[pending.section] }));
    } else if (pending.kind === "rename") {
      if (pending.entity === "path") store.renamePath(pending.id, draftName.trim() || pending.name);
      else store.renameAuto(pending.id, draftName.trim() || pending.name);
    } else if (pending.kind === "delete") {
      const section: FolderSection = pending.entity === "path" ? "paths" : "autos";
      const next = neighbor((section === "paths" ? paths : autos).map((item) => item.id), pending.id);
      focusAfterClose.current = () => (next && column(section)?.querySelector<HTMLElement>(`[data-testid="card-${next}"] .project-card__menu`))
        || column(section)?.querySelector<HTMLElement>(`button[aria-label="new ${pending.entity}"]`);
      if (pending.entity === "path") store.deletePath(pending.id);
      else store.deleteAuto(pending.id);
    } else if (pending.kind === "delete-many") {
      store.deleteProjects(pending.section, pending.ids);
      stopSelecting(pending.section);
    }
    setPending(null);
    setDraftName("");
  }

  const folderCount = (section: FolderSection, name: string) =>
    Object.values(store[section]).filter((p) => p.folder === name).length;

  const onDrop = (section: FolderSection, folder: string | null) => (e: React.DragEvent) => {
    e.preventDefault();
    try {
      const d = JSON.parse(e.dataTransfer.getData("application/tempo")) as DragItem;
      if (d.section === section && typeof d.id === "string") store.moveToFolder(section, d.id, folder);
    } catch { /* not our payload */ }
  };

  // only checked cards on screen count: a search can hide a checked card, and
  // Delete N never reaches one that is not shown.
  const selectedIds = (section: FolderSection, visible: readonly { id: string }[]) => {
    const checked = selection[section];
    return checked ? visible.filter((item) => checked.has(item.id)).map((item) => item.id) : [];
  };
  const stopSelecting = (section: FolderSection) => setSelection((s) => ({ ...s, [section]: null }));
  const toggleSelected = (section: FolderSection, id: string) => setSelection((s) => {
    const current = s[section];
    if (!current) return s;
    const next = new Set(current);
    if (!next.delete(id)) next.add(id);
    return { ...s, [section]: next };
  });
  const selectionSpec = (section: FolderSection, visible: readonly { id: string }[]): SelectionSpec => {
    const checked = selection[section];
    const ids = selectedIds(section, visible);
    const count = ids.length;
    return {
      active: checked != null, count,
      allSelected: checked != null && visible.every((item) => checked.has(item.id)),
      onStart: () => setSelection((s) => ({ ...s, [section]: new Set() })),
      onCancel: () => stopSelecting(section),
      onSelectAll: () => setSelection((s) => ({ ...s, [section]: new Set([...s[section] ?? [], ...visible.map((item) => item.id)]) })),
      onDelete: () => { if (count > 0) setPending({ kind: "delete-many", section, ids }); },
    };
  };
  const cardSelection = (section: FolderSection, id: string) => selection[section]
    ? { selected: selection[section].has(id), onToggle: () => toggleSelected(section, id) } : undefined;

  // a folder opened or left starts its selection over.
  useEffect(() => setSelection((s) => s.paths ? { ...s, paths: new Set() } : s), [openFolder.paths]);
  useEffect(() => setSelection((s) => s.autos ? { ...s, autos: new Set() } : s), [openFolder.autos]);

  // Escape leaves select mode in the column holding focus. With focus
  // elsewhere it leaves both columns, or only the shown one when each list has
  // its own tab. An open dialog takes Escape first.
  const selectingAny = selection.paths != null || selection.autos != null;
  const shown = separate ? tab : null;
  useEffect(() => {
    if (!selectingAny || pending) return;
    const onKey = (event: KeyboardEvent) => {
      if (event.key !== "Escape" || event.defaultPrevented) return;
      const column = event.target instanceof Element ? event.target.closest<HTMLElement>("[data-section]") : null;
      const section = (column?.dataset.section as FolderSection | undefined) ?? shown;
      setSelection((s) => section ? { ...s, [section]: null } : { paths: null, autos: null });
    };
    document.addEventListener("keydown", onKey);
    return () => document.removeEventListener("keydown", onKey);
  }, [selectingAny, pending, shown]);

  const pathColumn = (
    <Column label="Paths" section="paths">
      <Section
        title="Paths" singularLabel="path" itemTotal={Object.values(store.paths).filter((p) => inFolder(p.folder, openFolder.paths)).length}
        collectionTotal={Object.keys(store.paths).length}
        visibleItems={paths.length} query={pathQuery} onQuery={setPathQuery}
        onAdd={() => createProject("path")}
        onAddFolder={openFolder.paths ? undefined : () => { setDraftName(""); setPending({ kind: "new-folder", section: "paths" }); }}
        empty="No paths" about="A path is one drive across the field. Press New path to draw one." selection={selectionSpec("paths", paths)}
        back={openFolder.paths ? { name: openFolder.paths, onBack: () => { setPathQuery(""); setOpenFolder((s) => ({ ...s, paths: null })); }, onDrop: onDrop("paths", null) } : null}
        folders={openFolder.paths ? [] : folders.paths.map((name) => ({
          name, count: folderCount("paths", name),
          onOpen: () => { setPathQuery(""); setOpenFolder((s) => ({ ...s, paths: name })); },
          onRename: () => { setDraftName(name); setPending({ kind: "rename-folder", section: "paths", name }); },
          onDelete: () => setPending({ kind: "delete-folder", section: "paths", name }),
          onDrop: onDrop("paths", name),
        }))}
      >
        {paths.map((p) => (
          <PathCard key={p.id} p={p} section="paths" selection={cardSelection("paths", p.id)} rename={cardRename("path", p.id)} autos={store.autos}
            preview={previews.get(`path:${p.id}`)!} routes={previewRoutes.get(`path:${p.id}`)!}
            onOpen={() => navigate({ view: "path", id: p.id })}
            onRename={() => { setDraftName(p.name); setPending({ kind: "rename", entity: "path", id: p.id, name: p.name }); }}
            onDuplicate={() => store.duplicatePath(p.id)}
            onDelete={() => setPending({ kind: "delete", entity: "path", id: p.id, name: p.name })}
          />
        ))}
      </Section>
    </Column>
  );

  const autoColumn = (
    <Column label="Autos" section="autos">
      <Section
        title="Autos" singularLabel="auto" itemTotal={Object.values(store.autos).filter((a) => inFolder(a.folder, openFolder.autos)).length}
        collectionTotal={Object.keys(store.autos).length}
        visibleItems={autos.length} query={autoQuery} onQuery={setAutoQuery}
        onAdd={() => createProject("auto")}
        onAddFolder={openFolder.autos ? undefined : () => { setDraftName(""); setPending({ kind: "new-folder", section: "autos" }); }}
        empty="No autos" about="An auto is the steps the robot runs in autonomous. Press New auto to build one." selection={selectionSpec("autos", autos)}
        back={openFolder.autos ? { name: openFolder.autos, onBack: () => { setAutoQuery(""); setOpenFolder((s) => ({ ...s, autos: null })); }, onDrop: onDrop("autos", null) } : null}
        folders={openFolder.autos ? [] : folders.autos.map((name) => ({
          name, count: folderCount("autos", name),
          onOpen: () => { setAutoQuery(""); setOpenFolder((s) => ({ ...s, autos: name })); },
          onRename: () => { setDraftName(name); setPending({ kind: "rename-folder", section: "autos", name }); },
          onDelete: () => setPending({ kind: "delete-folder", section: "autos", name }),
          onDrop: onDrop("autos", name),
        }))}
      >
        {autos.map((a) => (
          <AutoCard key={a.id} a={a} section="autos" selection={cardSelection("autos", a.id)} rename={cardRename("auto", a.id)} autos={store.autos}
            preview={previews.get(`auto:${a.id}`)!} routes={previewRoutes.get(`auto:${a.id}`)!}
            onOpen={() => navigate({ view: "auto", id: a.id })}
            onRename={() => { setDraftName(a.name); setPending({ kind: "rename", entity: "auto", id: a.id, name: a.name }); }}
            onDuplicate={() => store.duplicateAuto(a.id)}
            onDelete={() => setPending({ kind: "delete", entity: "auto", id: a.id, name: a.name })}
          />
        ))}
      </Section>
    </Column>
  );

  return (
    <div ref={containerRef} data-testid="home-screen" className="tempo-home">
      <header className="tempo-home__header tempo-page-header">
        {practice ? <><span className="practice-bar__label">Practice</span><span className="tempo-home__practice-title">Home</span></>
          : <span className="tempo-home__brand"><Wordmark /></span>}
        {separate && <SegmentedControl ariaLabel="Home list" value={tab} onChange={showTab}
          options={[{ value: "paths", label: "Paths" }, { value: "autos", label: "Autos" }]} />}
        <span className="tempo-home__spacer" />
        {onLearn && showLearn && !practice && <Button data-nav="learn" iconLeft={<Icon name="book" />} onClick={onLearn}>Learn</Button>}
      </header>
      <main className={separate ? "tempo-home__projects tempo-home__projects--single" : "tempo-home__projects"} aria-label="Projects">
        {(!separate || tab === "paths") && pathColumn}
        {(!separate || tab === "autos") && autoColumn}
      </main>

      {pending && (pending.kind === "new-folder" || pending.kind === "rename-folder" || pending.kind === "rename") && (
        <Modal
          title={pending.kind === "rename" ? `Rename ${entityLabel(pending.entity)}` : pending.kind === "rename-folder" ? "Rename folder" : `New ${sectionNoun(pending.section)} folder`}
          onClose={() => { setPending(null); setDraftName(""); }}
          footer={<>
            <Button onClick={() => { setPending(null); setDraftName(""); }}>Cancel</Button>
            <Button variant="primary" disabled={!draftName.trim() || folderNameTaken}
              data-tutorial="confirm-home" onClick={confirmModal}>{pending.kind === "new-folder" ? "Create folder" : "Save name"}</Button>
          </>}
        >
          <Field layout="stack" label="Name" value={draftName} onChange={setDraftName} placeholder="Name…"
            inputProps={{ "aria-label": pending.kind === "rename" ? "Project name" : "Folder name", autoFocus: true, maxLength: MAX_SETLIST_STRING_LENGTH, onKeyDown: (e) => {
              // the dialog closes and focus returns to the button that opened it, which the Enter would press again.
              if (e.key === "Enter") { e.preventDefault(); confirmModal(); }
            } }} />
          {folderNameTaken &&
            <p role="status" className="tempo-home__name-error">A folder with this name already exists.</p>}
        </Modal>
      )}

      {pending && pending.kind === "delete" && (
        <Modal
          title={`Delete ${entityLabel(pending.entity)}?`}
          message={`"${pending.name}" will be removed.${usedBy(store.autos, pending.entity === "path" ? "paths" : "autos", [pending.id])} This cannot be undone.`}
          onClose={() => setPending(null)}
          footer={<>
            <Button onClick={() => setPending(null)}>Cancel</Button>
            <Button variant="danger" onClick={confirmModal}>{`Delete ${entityLabel(pending.entity)}`}</Button>
          </>}
        />
      )}

      {pending && pending.kind === "delete-many" && (
        <Modal
          title={`Delete ${countOf(pending.ids.length, sectionNoun(pending.section))}?`}
          message={`${namesOf(pending.ids.map((id) => store[pending.section][id]?.name ?? id))} will be removed.${usedBy(store.autos, pending.section, pending.ids)} This cannot be undone.`}
          onClose={() => setPending(null)}
          footer={<>
            <Button onClick={() => setPending(null)}>Cancel</Button>
            <Button variant="danger" onClick={confirmModal}>{`Delete ${countOf(pending.ids.length, sectionNoun(pending.section))}`}</Button>
          </>}
        />
      )}

      {pending && pending.kind === "delete-folder" && (
        <Modal
          title="Delete folder?"
          message={`Folder "${pending.name}" and ${countOf(folderCount(pending.section, pending.name), sectionNoun(pending.section))} inside it will be removed.${usedBy(store.autos, pending.section,
            Object.values(store[pending.section]).filter((item) => item.folder === pending.name).map((item) => item.id))} This cannot be undone.`}
          onClose={() => setPending(null)}
          footer={<>
            <Button onClick={() => setPending(null)}>Cancel</Button>
            <Button variant="danger" onClick={confirmModal}>Delete folder</Button>
          </>}
        />
      )}
    </div>
  );
}

function Column({ label, section, children }: { label: string; section: FolderSection; children: React.ReactNode }) {
  return <section className="tempo-home__column" aria-label={label} data-section={section}>{children}</section>;
}

interface FolderSpec { name: string; count: number; onOpen: () => void; onRename: () => void; onDelete: () => void; onDrop: (e: React.DragEvent) => void }
interface BackSpec { name: string; onBack: () => void; onDrop: (e: React.DragEvent) => void }
interface SelectionSpec {
  active: boolean; count: number; allSelected: boolean;
  onStart: () => void; onCancel: () => void; onSelectAll: () => void; onDelete: () => void;
}

function entityLabel(entity: Entity) {
  return entity;
}

function sectionNoun(section: FolderSection) {
  return section === "paths" ? "path" : "auto";
}

/**
 * " Used by "X"." naming the autos outside `ids` that drive one of the paths
 * or run one of the autos being deleted, since those steps are left pointing
 * at nothing. Empty when no auto does.
 */
function usedBy(autos: Record<string, AutoProject>, section: FolderSection, ids: readonly string[]) {
  const doomed = new Set(ids);
  const uses = (node: SetlistNode): boolean => node.kind === "group" || node.kind === "check" ? innerNodes(node).some(uses)
    : section === "paths" ? node.kind === "composer" && doomed.has(node.composerId)
      : node.kind === "setlist" && doomed.has(node.setlistId);
  const users = Object.values(autos).filter((auto) => !(section === "autos" && doomed.has(auto.id)) && uses(auto.root)).map((auto) => auto.name);
  return users.length === 0 ? "" : ` Used by ${namesOf(users)}.`;
}

function Section({ title, singularLabel, itemTotal, collectionTotal = itemTotal, visibleItems, query, onQuery, onAdd, onAddFolder, empty, about, back, folders, selection, children }: {
  title: string; singularLabel: string; itemTotal: number; visibleItems: number; query: string; onQuery: (v: string) => void; onAdd: () => void;
  collectionTotal?: number; selection: SelectionSpec;
  onAddFolder?: () => void; empty: string;
  /** what the kind of item is and which button makes one, behind the empty list's "?". */
  about?: string;
  back?: BackSpec | null; folders?: FolderSpec[]; children: React.ReactNode;
}) {
  const folderTiles = folders ?? [];
  const matchingFolders = folderTiles.filter((folder) => folder.name.toLowerCase().includes(query.toLowerCase()));
  const showEmpty = itemTotal === 0 && folderTiles.length === 0;
  const header = useRef<HTMLElement>(null);
  const startButton = useRef<HTMLButtonElement>(null);
  const deleteButton = useRef<HTMLButtonElement>(null);
  const wasActive = useRef(selection.active);
  // entering or leaving select mode removes the button that had focus; focus
  // moves to the first card, or back to Select (New when nothing is left).
  useEffect(() => {
    if (wasActive.current === selection.active) return;
    wasActive.current = selection.active;
    if (document.activeElement && document.activeElement !== document.body) return;
    const column = header.current?.parentElement;
    if (selection.active) column?.querySelector<HTMLButtonElement>(".project-card__open")?.focus();
    else (startButton.current ?? column?.querySelector<HTMLButtonElement>(`button[aria-label="new ${singularLabel}"]`))?.focus();
  }, [selection.active, singularLabel]);
  return (
    <>
      <header ref={header} className="tempo-home__section-header">
        <div className="tempo-home__title-row">
          <h2>
            <span>{title}</span>
            <span className="tempo-home__count" title={countOf(collectionTotal, singularLabel)}>{collectionTotal}</span>
          </h2>
          <span className="tempo-home__spacer" />
          {selection.active
            ? <Button key="cancel" variant="ghost" aria-label={`Cancel selecting ${title.toLowerCase()}`} onClick={selection.onCancel}>Cancel</Button>
            : visibleItems > 0 && <Button key="select" ref={startButton} variant="ghost" aria-label={`select ${title.toLowerCase()}`}
              title={`Select ${title.toLowerCase()} to delete`} onClick={selection.onStart}>Select</Button>}
          {onAddFolder && <Button key="new-folder" variant="ghost" aria-label={`new ${singularLabel} folder`} title="New folder"
            iconLeft={<Icon name="folder" size={14} />} onClick={onAddFolder}>New folder</Button>}
        </div>
        <div className="tempo-home__search-row">
          <SearchInput value={query} onChange={onQuery} placeholder={back ? "Search this folder" : `Search ${title.toLowerCase()}`} aria-label={`Search ${title.toLowerCase()}`} />
          <Button variant="primary" aria-label={`new ${singularLabel}`} title={`new ${singularLabel}`} onClick={onAdd}>{`New ${singularLabel}`}</Button>
        </div>
        {selection.active && <div className="tempo-home__select-row">
          <span role="status">{`${selection.count} selected`}</span>
          <span className="tempo-home__spacer" />
          <Button key="select-all" disabled={visibleItems === 0 || selection.allSelected}
            onClick={() => { selection.onSelectAll(); requestAnimationFrame(() => deleteButton.current?.focus()); }}>Select all</Button>
          <Button key="delete" ref={deleteButton} variant="danger" disabled={selection.count === 0} onClick={selection.onDelete}
            title="Asks first and names the autos that use them. This cannot be undone."
            aria-label={selection.count > 0 ? `Delete ${countOf(selection.count, singularLabel)}` : undefined}>
            {selection.count > 0 ? `Delete ${selection.count}` : "Delete"}
          </Button>
        </div>}
      </header>
      <div className="tempo-home__scroll">
        {back && <div className="tempo-home__breadcrumb">
          <button type="button" onClick={back.onBack} onDragOver={(event) => event.preventDefault()} onDrop={back.onDrop}
            title={`All ${title.toLowerCase()}`}><Icon name="arrow-left" size={14} />All {title.toLowerCase()}</button>
          <span aria-hidden="true">/</span><span>{back.name}</span>
        </div>}
        {(matchingFolders.length > 0 || visibleItems > 0) && <div className="tempo-home__cards">
          {matchingFolders.map((folder) => <FolderCard key={folder.name} spec={folder} noun={singularLabel} />)}
          {visibleItems > 0 && children}
        </div>}
        {showEmpty ? <div className="tempo-home__empty">{back ? `${empty} in this folder` : empty}
          {!back && about && <InfoHint text={about} />}</div>
          : query && visibleItems === 0 && matchingFolders.length === 0
            ? <div className="tempo-home__empty">{`No matches for "${query}".`}</div> : null}
      </div>
    </>
  );
}

/** a folder, as a card before the items: a folder icon in place of the thumbnail, its name and count, and a menu. */
function FolderCard({ spec, noun }: { spec: FolderSpec; noun: string }) {
  const [over, setOver] = useState(false);
  const [menu, setMenu] = useState(false);
  const card = useRef<HTMLDivElement>(null);
  return (
    <div ref={card} data-testid={`folder-${spec.name}`} className={`tempo-home__card tempo-home__folder${over ? " tempo-home__folder--over" : ""}`}
      onDragOver={(e) => { e.preventDefault(); setOver(true); }} onDragLeave={() => setOver(false)}
      onDrop={(e) => { setOver(false); spec.onDrop(e); }}>
      <div className="project-card">
        <button type="button" className="project-card__open tempo-home__folder-open" aria-label={`Open folder ${spec.name}`} onClick={spec.onOpen}>
          <span className="project-card__thumbnail tempo-home__folder-box"><Icon name="folder" size={40} /></span>
          <span className="project-card__line"><span className="project-card__name">{spec.name}</span></span>
          <span className="project-card__meta">{countOf(spec.count, noun)}</span>
        </button>
        <button type="button" className="project-card__menu" aria-label={`More for ${spec.name}`} title="More" aria-haspopup="menu"
          onClick={(e) => { e.stopPropagation(); setMenu((m) => !m); }}><Icon name="more" /></button>
      </div>
      {menu && <CardMenuList card={card} name={spec.name} onClose={() => setMenu(false)} items={[
        { label: "Rename", onClick: spec.onRename },
        { label: "Delete folder", onClick: spec.onDelete, danger: true },
      ]} />}
    </div>
  );
}

interface CardActions { onOpen: () => void; onRename: () => void; onDuplicate: () => void; onDelete: () => void }

type CardSelection = { selected: boolean; onToggle: () => void } | undefined;

function CardMenu({ onRename, onDuplicate, onDelete, children, onOpen, id, name, meta, time, section, selection, rename }: CardActions & {
  children: React.ReactNode; id: string; name: string; meta: string; time?: string; section?: FolderSection; selection: CardSelection; rename?: CardRename;
}) {
  const [menu, setMenu] = useState(false);
  const card = useRef<HTMLDivElement>(null);
  return (
    <div ref={card} className="tempo-home__card" data-testid={`card-${id}`}
      draggable={!!section && !selection && !rename}
      onDragStart={(e) => { if (section) e.dataTransfer.setData("application/tempo", JSON.stringify({ section, id })); }}>
      <ProjectCard name={name} meta={meta} time={time} thumbnail={children} onOpen={onOpen} onMenu={() => setMenu((m) => !m)} selection={selection} rename={rename} />
      {menu && !selection && <CardMenuList card={card} name={name} onClose={() => setMenu(false)} items={[
        { label: "Rename", onClick: onRename },
        { label: "Duplicate", onClick: onDuplicate },
        { label: "Delete", onClick: onDelete, danger: true },
      ]} />}
    </div>
  );
}

/**
 * a card's menu under its More button. It takes focus on its first item,
 * closes on a press outside the card, Escape or leaving it, and hands focus
 * back to the More button before the chosen action runs.
 */
function CardMenuList({ card, name, items, onClose }: {
  card: React.RefObject<HTMLDivElement>; name: string; onClose: () => void;
  items: readonly { label: string; onClick: () => void; danger?: boolean }[];
}) {
  const menuItems = useRef<HTMLDivElement>(null);
  const trigger = () => card.current?.querySelector<HTMLButtonElement>(".project-card__menu");
  useEffect(() => {
    menuItems.current?.querySelector<HTMLButtonElement>("button")?.focus();
    const dismiss = (event: PointerEvent) => {
      if (event.target instanceof Node && !card.current?.contains(event.target)) onClose();
    };
    document.addEventListener("pointerdown", dismiss);
    return () => document.removeEventListener("pointerdown", dismiss);
  }, []); // eslint-disable-line react-hooks/exhaustive-deps
  const choose = (action: () => void) => {
    onClose();
    trigger()?.focus();
    action();
  };
  return (
    <div ref={menuItems} className="tempo-home__card-menu" role="menu" aria-label={`${name} actions`}
      onBlur={(event) => { if (event.relatedTarget instanceof Node && !event.currentTarget.contains(event.relatedTarget)) onClose(); }}
      onKeyDown={(event) => {
        if (event.key === "Escape") {
          event.stopPropagation(); onClose(); trigger()?.focus();
        }
        if (event.key === "ArrowDown" || event.key === "ArrowUp") {
          event.preventDefault();
          const rows = [...event.currentTarget.querySelectorAll<HTMLButtonElement>("button")];
          const current = rows.indexOf(document.activeElement as HTMLButtonElement);
          rows[(current + (event.key === "ArrowDown" ? 1 : rows.length - 1)) % rows.length]?.focus();
        }
      }}>
      {items.map((item) => <button key={item.label} type="button" role="menuitem" data-danger={item.danger || undefined}
        onClick={() => choose(item.onClick)}>{item.label}</button>)}
    </div>
  );
}

interface CardPreview {
  preview: HomePreview;
  routes: readonly FieldThumbRoute[];
}

function PathCard({ p, section, selection, rename, preview, routes, autos: _autos, ...actions }: CardPreview & CardActions & {
  p: PathProject; section: FolderSection; selection: CardSelection; rename?: CardRename; autos: Record<string, AutoProject>;
}) {
  const duration = pathDuration(routes);
  return (
    <CardMenu id={p.id} name={p.name} section={section} selection={selection} rename={rename} meta={countOf(p.waypoints.length, "waypoint")}
      time={duration == null ? undefined : formatDuration(duration)} {...actions}>
      <HomeFieldPreview preview={preview} routes={routes} label={`Path preview for ${p.name}`} />
    </CardMenu>
  );
}

function AutoCard({ a, section, selection, rename, preview, routes, autos, ...actions }: CardPreview & CardActions & {
  a: AutoProject; section: FolderSection; selection: CardSelection; rename?: CardRename; autos: Record<string, AutoProject>;
}) {
  const duration = autoDuration(a, routes, autos);
  return (
    <CardMenu id={a.id} name={a.name} section={section} selection={selection} rename={rename} meta={autoMeta(a)}
      time={duration == null ? undefined : formatDuration(duration)} {...actions}>
      <HomeFieldPreview preview={preview} routes={routes} label={`Paths in ${a.name}`} />
    </CardMenu>
  );
}

function HomeFieldPreview({ preview, routes, label }: CardPreview & { label: string }) {
  const packDoc = usePackStore(selectActivePackDoc);
  const pack = useMemo(() => packDoc ? packDocView(packDoc) : null, [packDoc]);
  const defaultFieldLen = useSettingsStore((state) => state.fieldLen);
  const defaultFieldWid = useSettingsStore((state) => state.fieldWid);
  const field = pack ?? preview.routes[0]?.path;
  return <FieldThumb routes={routes} pack={pack} label={label}
    fieldLen={field?.fieldLen ?? defaultFieldLen} fieldWid={field?.fieldWid ?? defaultFieldWid} />;
}
