import { formatNumber } from "../../units/measurements";
import { usePracticeView } from "../../tutorial/controlState";
import { useMeasurements } from "../../units/useMeasurements";
import { useEffect, useId, useRef, useState, type CSSProperties } from "react";
import { flushSync } from "react-dom";
import { navigate } from "../../app/router";
import { tabScreen } from "../../app/screenTabs";
import { useLeaveGuard } from "../../app/leaveGuard";
import { DocSwitch } from "../../app/QuickSwitch";
import { usePracticeStage } from "../../app/shellMain";
import { useProjectStore } from "../../workspace/projectStore";
import { uniqueName } from "../../workspace/names";
import { useEditorStore } from "../paths/pathEditorStore";
import { useSettingsStore } from "../settings/settingsStore";
import { usePackStore, packDocName, packDocView, bundledFieldImage, fieldImageSourceIssue, BUILTIN_FIELD_IMAGES, selectActivePackDoc } from "./packStore";
import { usePackEditorStore, blockLinesForShape, selectStale, samePackShape, selectDerivedOrigin, selectDerivedPack } from "./packEditorStore";
import { missingDefaultPacks, restoreDefaultPacks } from "./defaultPacks";
import { packTomlForCore } from "./toml/forCore";
import { renameToml } from "./packDoc";
import { PackCanvas, derivedShapes } from "../../canvas/PackCanvas";
import { derivedColors } from "./bucketColor";
import { useTheme } from "../colors/colorStore";
import { usePlanner } from "../../planner/plannerContext";
import { Button } from "../../components/Button";
import { IconButton } from "../../components/IconButton";
import { CodeEditor } from "../../components/code/CodeEditor";
import { SyntaxText } from "../../components/code/SyntaxText";
import { RightPanel, PanelSection, PanelTabs } from "../../components/panel/RightPanel";
import { PackReference } from "./PackReference";
import { PackImportModal } from "./PackImportModal";
import { NumberField } from "../../components/form/NumberField";
import { alignFromFieldCorners, fieldCornersFromAlign, calibrationScale } from "./images/fieldCalibration";
import type { FieldOrigin } from "../../canvas/view/transform";
import { parseTagLayout, fieldSizeGap, tagOrigin, fieldImageRef, fieldImageCorners } from "./images/tagLayout";
import { detectFieldBounds } from "./images/detectFieldBox";
import { readImagePixels } from "./images/readImagePixels";
import { formatLengthReadout } from "../../units/measurements";
import { shapeBounds } from "./geometry";
import type { FieldImage, PackDoc } from "./packStore";
import { CopyToRobot, DeployMatchText, useDeployPackMatch } from "./deployPack";
import "./packCreator.css";
import { Icon } from "../../components/Icon";
import { commandFor, keyLabel, useKeybindStore } from "../keybinds/keybindStore";

type PanelTab = "elements" | "toml" | "reference";

const FIELD_CATEGORIES = [
  { key: "obstacle", label: "Obstacles" },
  { key: "terrain", label: "Terrain" },
  { key: "region", label: "Regions" },
  { key: "avoid", label: "Avoid zones" },
];
const categoryKey = (cat: string) => cat === "zone" ? "region" : cat;
const shapeName = (kind: "rect" | "circle" | "poly") => kind === "rect" ? "rectangle" : kind === "circle" ? "circle" : "polygon";

/**
 * the history command a key press runs in the game pack editor: Undo or
 * Redo when it matches one of them more exactly than Comment lines. Their
 * default chords take Shift here, and not Alt.
 */
export function packHistoryCommand(event: KeyboardEvent): "undo" | "redo" | null {
  const command = commandFor(event, [{ id: "undo", tolerate: ["shift"] }, { id: "redo", tolerate: ["shift"] }, "code.comment"]);
  return command === "undo" || command === "redo" ? command : null;
}

function changeHistory(direction: "undo" | "redo") {
  const focused = document.activeElement;
  if (focused instanceof HTMLInputElement && focused.inputMode === "decimal") {
    flushSync(() => focused.blur());
  }
  usePackEditorStore.getState()[direction]();
}

function usePackOperation() {
  const sequence = useRef(0);
  useEffect(() => () => { sequence.current++; }, []);
  return () => {
    const request = ++sequence.current;
    const { id, revision } = usePackEditorStore.getState();
    return () => {
      const current = usePackEditorStore.getState();
      return request === sequence.current && current.id === id && current.revision === revision;
    };
  };
}

/** the file name a pack exports under: its name in lower case with dashes. */
export function packFilename(name: string): string {
  const slug = name.toLowerCase().replace(/[^a-z0-9]+/g, "-").replace(/^-+|-+$/g, "");
  return `${slug || "game-pack"}.toml`;
}

function downloadText(filename: string, text: string): void {
  const blob = new Blob([text], { type: "text/plain;charset=utf-8" });
  const url = URL.createObjectURL(blob);
  try {
    const anchor = document.createElement("a");
    anchor.href = url;
    anchor.download = filename;
    anchor.click();
  } finally {
    URL.revokeObjectURL(url);
  }
}

/** what the autosave compares: the pack's document and what lives beside it. */
type StoredPack = Pick<ReturnType<typeof usePackEditorStore.getState>, "id" | "toml" | "fieldImage" | "tags">;
const storedPack = ({ id, toml, fieldImage, tags }: StoredPack): StoredPack => ({ id, toml, fieldImage, tags });
const sameStoredPack = (a: StoredPack | null, b: StoredPack) => a != null
  && a.id === b.id && a.toml === b.toml && a.fieldImage === b.fieldImage && a.tags === b.tags;

/**
 * The Field screen: the open game pack's field in the middle with its tools
 * floating over it, and its definition (TOML, elements and the reference) in
 * the panel on the right. Packs are switched, made and imported from the
 * header's quick switch.
 */
export function PackCreator() {
  const screen = useEditorStore((s) => s.screen);
  const id = screen.view === "packs" ? screen.id : undefined;
  const stored = usePackStore((s) => (id ? s.packs[id] : undefined));
  const hydrated = usePackStore((s) => s.hydrated);
  const doc = stored ?? null;
  // the Field tab and a deleted pack land here without a pack: open the last
  // one, the active one or the first, and show the empty field with none.
  useEffect(() => {
    if (doc || (id && !hydrated)) return;
    const next = tabScreen("packs");
    if (next.view === "packs" && next.id && next.id !== id) navigate(next, { leave: false });
    else if (id) navigate({ view: "packs" }, { leave: false });
  }, [doc, id, hydrated]);
  if (!doc) return <NoPacks />;
  return <PackEditor key={doc.id} doc={doc} />;
}

/** the Field screen with no pack to open. */
function NoPacks() {
  const [importing, setImporting] = useState(false);
  const practice = usePracticeStage();
  const defaultsMissing = usePackStore((s) => missingDefaultPacks(s.packs).length > 0);
  const create = () => {
    const packs = usePackStore.getState();
    navigate({ view: "packs", id: packs.newPack(uniqueName("New Pack", Object.values(packs.packs).map(packDocName))).id });
  };
  return <main className="pack-editor" data-testid="pack-creator">
    <header className="pack-editor__header tempo-page-header">
      {practice && <span className="practice-bar__label">Practice</span>}
      <h1 className="pack-editor__title">Field</h1>
      <span className="pack-editor__spacer" />
      {defaultsMissing && <Button onClick={() => {
        const [first] = restoreDefaultPacks();
        if (first) navigate({ view: "packs", id: first });
      }}>Restore default packs</Button>}
      <Button onClick={() => setImporting(true)}>Import</Button>
      <Button variant="primary" iconLeft={<Icon name="plus" size={14} />} onClick={create}>New pack</Button>
    </header>
    <p className="pack-editor__empty">No game packs</p>
    {importing && <PackImportModal onClose={() => setImporting(false)} onImported={(next) => { setImporting(false); navigate({ view: "packs", id: next }); }} />}
  </main>;
}

function PackEditor({ doc }: { doc: PackDoc }) {
  const id = doc.id;
  const planner = usePlanner();
  const toml = usePackEditorStore((s) => s.toml);
  const editorId = usePackEditorStore((s) => s.id);
  const errorLine = usePackEditorStore((s) => s.errorLine);
  const errorExact = usePackEditorStore((s) => s.errorExact);
  const selectedShape = usePackEditorStore((s) => s.selectedShape);
  const parseRevision = usePackEditorStore((s) => s.parseRevision);
  const canUndo = usePackEditorStore((s) => s.past.length > 0);
  const canRedo = usePackEditorStore((s) => s.future.length > 0);
  const keybinds = useKeybindStore((s) => s.overrides);
  const practice = usePracticeStage();
  const [dirty, setDirty] = useState(false);
  const [tab, setTab] = useState<PanelTab>("toml");
  const [backdropOpen, setBackdropOpen] = useState(false);
  const [importing, setImporting] = useState(false);
  usePracticeView("packBackdrop", backdropOpen);
  const deploy = useDeployPackMatch();
  const tabIds = useId();
  // the pack as the workspace holds it: what the editor loaded or last saved.
  // The autosave writes a change from it, and a load or an undo back to it is none.
  const stored = useRef<StoredPack | null>(null);
  const insertRef = useRef<((text: string) => void) | null>(null);
  const viewRef = useRef<HTMLElement>(null);

  // a workspace import loads the pack again from the new workspace, and
  // closes it when that has none by its id.
  const generation = useProjectStore((s) => s.generation);
  useEffect(() => {
    const current = usePackStore.getState().packs[id];
    if (current) {
      usePackEditorStore.getState().load(current);
      stored.current = storedPack(usePackEditorStore.getState());
      setDirty(false);
    }
    else navigate({ view: "packs" }, { leave: false });
  }, [id, generation]);

  useEffect(() => {
    const isSearch = (target: EventTarget | null) => target instanceof HTMLInputElement
      && !!target.closest(".pack-reference__search");
    // a dialog over the pack, such as Settings, keeps its own keys.
    const inDialog = (target: EventTarget | null) => target instanceof Element && !!target.closest('[role="dialog"]:not(.pack-editor__popover)');
    const keydown = (event: KeyboardEvent) => {
      if (event.isComposing || isSearch(event.target) || inDialog(event.target)) return;
      const command = packHistoryCommand(event);
      if (!command) return;
      event.preventDefault();
      event.stopPropagation();
      changeHistory(command);
    };
    const beforeinput = (event: InputEvent) => {
      if (isSearch(event.target) || inDialog(event.target) || (event.inputType !== "historyUndo" && event.inputType !== "historyRedo")) return;
      event.preventDefault();
      event.stopPropagation();
      changeHistory(event.inputType === "historyUndo" ? "undo" : "redo");
    };
    window.addEventListener("keydown", keydown, true);
    window.addEventListener("beforeinput", beforeinput, true);
    return () => {
      window.removeEventListener("keydown", keydown, true);
      window.removeEventListener("beforeinput", beforeinput, true);
    };
  }, []);

  // the field retains the last valid parse while the document is mid-edit.
  useEffect(() => {
    if (!editorId) return;
    const token = { id: editorId, toml, revision: parseRevision };
    let live = true;
    const h = setTimeout(async () => {
      try {
        const res = await planner.parsePack(packTomlForCore(toml));
        if (live) usePackEditorStore.getState().setDerived(res, toml, token);
      } catch (err) {
        if (live) usePackEditorStore.getState().setParseError(err instanceof Error ? err.message : String(err), token);
      }
    }, 180);
    return () => { live = false; clearTimeout(h); };
  }, [toml, editorId, planner, parseRevision]);

  // debounced autosave, same reading as the path editor's. The backdrop and the
  // attached tag points live beside the document rather than in it, so they have
  // to trigger a save of their own or they are dropped on leaving the editor.
  const savedImage = usePackEditorStore((s) => s.fieldImage);
  const savedTags = usePackEditorStore((s) => s.tags);
  const persist = (commit = false) => {
    const editor = usePackEditorStore.getState();
    editor.save(commit);
    stored.current = storedPack(usePackEditorStore.getState());
    setDirty(false);
  };
  useEffect(() => {
    if (!editorId) return;
    if (sameStoredPack(stored.current, { id: editorId, toml, fieldImage: savedImage, tags: savedTags })) { setDirty(false); return; }
    setDirty(true);
    const h = setTimeout(persist, 600);
    return () => clearTimeout(h);
  }, [toml, editorId, savedImage, savedTags]);

  // leaving the pack saves it first.
  useLeaveGuard(() => { persist(true); return true; });
  // the active pack is the one paths and autos plan against, and the one Copy to robot copies.
  const activeDoc = usePackStore(selectActivePackDoc);
  const activeOpen = activeDoc?.id === id;
  const name = packDocName(editorId === id ? { ...doc, toml } : doc);

  const activeLines = blockLinesForShape(toml, selectedShape);

  const editToml = (apply: () => void) => {
    const gesture = usePackEditorStore.getState().beginGesture();
    try { apply(); }
    finally { usePackEditorStore.getState().endGesture(gesture); }
  };
  // the native editor must be visible before focus and undoable insertion.
  const insertSnippet = (text: string) => {
    flushSync(() => setTab("toml"));
    editToml(() => insertRef.current?.(text));
  };
  const rename = (next: string) => editToml(() => usePackEditorStore.getState().setToml(renameToml(usePackEditorStore.getState().toml, next)));
  const useThisPack = () => usePackStore.getState().setActivePack(id);

  const panelId = (value: PanelTab) => `${tabIds}-panel-${value}`;
  return (
    <main className="pack-editor" data-testid="pack-creator">
      <header className="pack-editor__header tempo-page-header">
        {practice && <span className="practice-bar__label">Practice</span>}
        <h1 className="pack-editor__document" aria-label={name}>
          <DocSwitch kind="pack" id={id} name={name} onRename={rename} />
        </h1>
        {activeOpen
          ? <span className="pack-editor__active" title="Paths and autos use the active game pack"><Icon name="check" size={14} />Active field</span>
          : <Button size="sm" title="Plan paths and autos against this pack" onClick={useThisPack}>Use this pack</Button>}
        <span className="pack-editor__saved" role="status">{dirty ? "Saving…" : "Saved"}</span>
        <span className="pack-editor__spacer" />
        <Button onClick={() => setImporting(true)}>Import</Button>
        <Button title="Download this pack's TOML as the robot reads it"
          onClick={() => downloadText(packFilename(name), packTomlForCore(toml))}>Export TOML</Button>
        <CopyToRobot deploy={deploy} blocked={activeOpen ? null : "Copies the active field. Click Use this pack to copy this one."} />
      </header>
      <div className="pack-editor__body">
        <section ref={viewRef} className="pack-editor__view" aria-label="Field preview" data-fullscreen-root>
          <div className="pack-editor__canvas"><PackCanvas /></div>
          <div className="pack-editor__float pack-editor__tools" role="toolbar" aria-label="Field tools">
            <Button variant="ghost" active={false} aria-expanded={backdropOpen} aria-controls="pack-backdrop-settings"
              className="pack-editor__tool" data-pressed={backdropOpen || undefined}
              iconLeft={<Icon name="image" />} onClick={() => setBackdropOpen((open) => !open)}>Image &amp; calibration</Button>
            <span className="pack-editor__sep" aria-hidden="true" />
            <IconButton aria-label="Undo" title={`Undo${keyLabel("undo", keybinds) ? ` (${keyLabel("undo", keybinds)})` : ""}`} disabled={!canUndo}
              onClick={() => changeHistory("undo")}><Icon name="undo" /></IconButton>
            <IconButton aria-label="Redo" title={`Redo${keyLabel("redo", keybinds) ? ` (${keyLabel("redo", keybinds)})` : ""}`} disabled={!canRedo}
              onClick={() => changeHistory("redo")}><Icon name="redo" /></IconButton>
          </div>
          {backdropOpen && <ImageCalibration id={id} onClose={() => setBackdropOpen(false)} />}
          <FieldLegend />
          <MetaLinks key={editorId} />
        </section>
        <RightPanel label="Field definition">
          <div className="pack-editor__panel">
            <PanelTabs idBase={tabIds} align="start" tabs={[
              { value: "toml", label: "TOML" },
              { value: "elements", label: "Elements" },
              { value: "reference", label: "Reference" },
            ]} value={tab} onChange={(next) => setTab(next)} />
            {tab === "elements" && <div id={panelId("elements")} role="tabpanel" className="pack-editor__tab pack-editor__tab--scroll">
              <ElementIndex />
            </div>}
            {/* keeping the editor mounted preserves the insertion caret across tabs. */}
            <div id={panelId("toml")} role="tabpanel" className="pack-editor__tab pack-editor__code" hidden={tab !== "toml"}>
              <CodeEditor
                  ariaLabel="pack toml"
                  value={toml}
                  onChange={(next) => usePackEditorStore.getState().setToml(next)}
                  onBlur={() => persist(true)}
                  onEditAction={editToml}
                  errorLine={errorLine}
                  errorExact={errorExact}
                  activeLines={activeLines}
                  revealLine={activeLines?.from ?? null}
                  onCursorLine={(line) => usePackEditorStore.getState().setCursorLine(line)}
                  insertRef={insertRef}
                />
            </div>
            <div id={panelId("reference")} role="tabpanel" className="pack-editor__tab pack-editor__tab--scroll" hidden={tab !== "reference"}>
              <PackReference onInsert={insertSnippet} />
            </div>
            <footer className="pack-editor__status"><PackStatusBar /><DeployMatchText deploy={deploy} /></footer>
          </div>
        </RightPanel>
      </div>
      {importing && <PackImportModal onClose={() => setImporting(false)} onImported={(next) => { setImporting(false); navigate({ view: "packs", id: next }); }} />}
    </main>
  );
}

/** what the core read, grouped by category: click an element to select it on the field and in the TOML. */
function ElementIndex() {
  const derived = usePackEditorStore((s) => s.derived);
  const selected = usePackEditorStore((s) => s.selectedShape);
  const shapes = derivedShapes(derived);
  return <>
    {shapes.length === 0 && <p className="pack-editor__none">No field elements</p>}
    {FIELD_CATEGORIES.map(({ key, label }) => {
      const group = shapes.filter((shape) => categoryKey(shape.cat) === key);
      if (!group.length) return null;
      return <PanelSection key={key} title={label} count={group.length}>
        <div className="pack-editor__elements">
          {group.map((sh, n) => <button key={`${sh.id}-${n}`} type="button"
            className="pack-editor__element" aria-current={samePackShape(sh, selected) ? "true" : undefined}
            onClick={() => usePackEditorStore.getState().selectShape(sh)}
            onMouseEnter={() => usePackEditorStore.getState().hoverShape(sh.id)}
            onMouseLeave={() => usePackEditorStore.getState().hoverShape(null)}>
            <CategorySwatch category={key} />
            <span className="pack-editor__element-name">{sh.id}</span>
            <span className="pack-editor__element-shape">
              {shapeName(sh.geom.kind)}{sh.alliance && sh.alliance.toLowerCase() !== "neutral" ? ` · ${sh.alliance[0].toUpperCase()}${sh.alliance.slice(1).toLowerCase()}` : ""}
            </span>
          </button>)}
        </div>
      </PanelSection>;
    })}
    <ShapeDimensions />
  </>;
}

function CategorySwatch({ category }: { category: string }) {
  const theme = useTheme();
  return <span aria-hidden="true" className="pack-editor__swatch" data-category={category}
    style={{ "--element-color": derivedColors(theme)[category] ?? "var(--text-muted)" } as CSSProperties} />;
}

/** the selected element's size and extents, in the length unit. */
function ShapeDimensions() {
  const selected = usePackEditorStore((s) => s.selectedShape);
  const derived = usePackEditorStore((s) => s.derived);
  const stale = usePackEditorStore((s) => s.derivedToml !== s.toml);
  const parseError = usePackEditorStore((s) => s.parseError);
  const unit = useSettingsStore((s) => s.units);
  if (!selected) return null;
  const shape = !stale ? derivedShapes(derived).find((s) => samePackShape(s, selected)) : undefined;
  const bounds = shape ? shapeBounds(shape.geom) : null;
  const format = (value: number) => {
    const text = formatLengthReadout(value, unit);
    return Number(text) === 0 ? text.replace(/^-/, "") : text;
  };
  const alliance = selected.alliance?.toLowerCase() ?? "neutral";
  const allianceLabel = alliance === "blue" ? "Blue" : alliance === "red" ? "Red" : alliance === "neutral" ? "" : "Unknown alliance";
  const row = (label: string, value: string) => <div className="pack-editor__row"><dt>{label}</dt><dd>{value}</dd></div>;
  return <section className="pack-editor__selection" aria-label="Selected field element" aria-live="polite">
    <h2 className="pack-editor__selection-title">Selection</h2>
    <div className="pack-editor__row pack-editor__selection-head">
      <span className="pack-editor__selection-id">{selected.id}</span>
      <span>{[shape ? shapeName(shape.geom.kind) : "", allianceLabel].filter(Boolean).join(" · ")}</span>
    </div>
    {shape && bounds ? <dl>
      {row(`Width (${unit})`, format(bounds.max[0] - bounds.min[0]))}
      {row(`Height (${unit})`, format(bounds.max[1] - bounds.min[1]))}
      {row("Min X", format(bounds.min[0]))}
      {row("Min Y", format(bounds.min[1]))}
      {row("Max X", format(bounds.max[0]))}
      {row("Max Y", format(bounds.max[1]))}
      {shape.geom.kind === "circle" && row(`Radius (${unit})`, format(shape.geom.radiusM))}
    </dl> : <p className="pack-editor__none">{parseError ? "Fix the TOML to show dimensions." : stale ? "Updating dimensions…" : "Element not found."}</p>}
  </section>;
}

/** the categories on the field, and its size; hovering a dimension marks it on the field. */
function FieldLegend() {
  const derived = usePackEditorStore((s) => s.derived);
  const unit = useSettingsStore((s) => s.units);
  if (!derived) return null;
  const categories = new Set(derivedShapes(derived).map((shape) => categoryKey(shape.cat)));
  const dimension = (which: "length" | "width") => <span tabIndex={0}
    aria-label={`Field ${which}: ${formatLengthReadout(derived[which], unit)} ${unit}`}
    onMouseEnter={() => usePackEditorStore.getState().hoverDimension(which)}
    onMouseLeave={() => usePackEditorStore.getState().hoverDimension(null)}
    onFocus={() => usePackEditorStore.getState().hoverDimension(which)}
    onBlur={() => usePackEditorStore.getState().hoverDimension(null)}>{formatLengthReadout(derived[which], unit)}</span>;
  return <div className="pack-editor__float pack-editor__legend">
    <ul role="list" aria-label="Field legend">{FIELD_CATEGORIES.filter(({ key }) => categories.has(key)).map(({ key, label }) =>
      <li key={key}><CategorySwatch category={key} />{label}</li>)}</ul>
    <span className="pack-editor__sep" aria-hidden="true" />
    <span className="pack-editor__dimensions">{dimension("length")} × {dimension("width")} {unit}</span>
  </div>;
}

/** the tracing backdrop's popover: editor state beside the document, outside the pack TOML. */
function ImageCalibration({ id, onClose }: { id: string; onClose: () => void }) {
  const dialog = useRef<HTMLDivElement>(null);
  useEffect(() => { dialog.current?.querySelector<HTMLElement>("button")?.focus(); }, []);
  return <div ref={dialog} id="pack-backdrop-settings" className="pack-editor__popover" role="dialog" aria-label="Image and calibration"
    onKeyDown={(event) => {
      if (event.key !== "Escape") return;
      event.preventDefault(); event.stopPropagation();
      onClose();
      document.querySelector<HTMLElement>('[aria-controls="pack-backdrop-settings"]')?.focus();
    }}>
    <div className="pack-editor__popover-head">
      <span>Image &amp; calibration</span>
      <IconButton aria-label="Close" title="Close" onClick={onClose}><Icon name="close" /></IconButton>
    </div>
    <BackdropPanel key={id} id={id} />
  </div>;
}

function BackdropPanel({ id }: { id: string }) {
  const image = usePackEditorStore((s) => s.fieldImage);
  const derived = usePackEditorStore((s) => s.derived);
  const derivedLen = derived?.length ?? 16.541, derivedWid = derived?.width ?? 8.0693;
  const derivedOrigin = usePackEditorStore(selectDerivedOrigin);
  const derivedPack = usePackEditorStore(selectDerivedPack);
  const bundled = bundledFieldImage({ ...derivedPack, fieldLen: derivedLen, fieldWid: derivedWid, origin: derivedOrigin }, derivedPack?.year);
  const [error, setError] = useState<string | null>(null);
  const fileRef = useRef<HTMLInputElement | null>(null);
  const startOperation = usePackOperation();
  void id;
  const set = usePackEditorStore.getState().setFieldImage;
  const source = !image ? "None" : BUILTIN_FIELD_IMAGES.includes(image.dataUrl) ? "Bundled field" : "Chosen image";
  return (
    <div className="pack-editor__popover-body">
      <div className="pack-editor__row"><span>Reference image</span><span className="pack-editor__muted">{source}</span></div>
      <div className="pack-editor__buttons">
        <Button size="sm" onClick={() => fileRef.current?.click()}>Choose image…</Button>
        <Button size="sm" disabled={!bundled || image?.dataUrl === bundled.dataUrl}
          onClick={() => set(bundled)}>Use the bundled field</Button>
        <Button size="sm" disabled={!image} onClick={() => set(null)}>Remove</Button>
        <input ref={fileRef} type="file" accept="image/*" aria-label="backdrop image" style={{ display: "none" }}
          onChange={(e) => {
            const file = e.target.files?.[0];
            e.target.value = "";
            if (!file) return;
            usePackEditorStore.getState().beginImageEdit();
            const current = startOperation();
            const reader = new FileReader();
            reader.onload = () => {
              if (!current()) return;
              const dataUrl = String(reader.result ?? "");
              const issue = fieldImageSourceIssue(dataUrl);
              if (issue) { setError(issue); return; }
              setError(null);
              const img = new Image();
              img.onload = () => {
                if (!current()) return;
                set({
                  dataUrl, opacity: 0.6, locked: false,
                  align: alignFromFieldCorners(
                    { imgW: img.naturalWidth, imgH: img.naturalHeight, left: 0, top: 0, right: img.naturalWidth, bottom: img.naturalHeight },
                    derivedLen, derivedWid, derivedOrigin),
                });
              };
              img.onerror = () => { if (current()) setError("Could not load this image."); };
              img.src = dataUrl;
            };
            reader.onerror = () => { if (current()) setError("Could not read this file."); };
            reader.readAsDataURL(file);
          }} />
      </div>
      {error && <p role="alert" className="pack-editor__error">{error}</p>}
      {image && <BackdropCalibration image={image} fieldLen={derivedLen} fieldWid={derivedWid} origin={derivedOrigin} />}
      <TagCheck fieldLen={derivedLen} fieldWid={derivedWid} origin={derivedOrigin} />
    </div>
  );
}

/** the pack's optional [meta] links: a field image and its corner pixels. */
function MetaLinks() {
  const toml = usePackEditorStore((st) => st.toml);
  const restoreRevision = usePackEditorStore((st) => st.restoreRevision);
  const revision = usePackEditorStore((st) => st.revision);
  const imageRevision = usePackEditorStore((st) => st.imageRevision);
  const imageRef = fieldImageRef(toml);
  const corners = fieldImageCorners(toml);
  const cornerKey = corners ? corners.join(",") : "";
  const previous = useRef<{ imageRef: string | null; cornerKey: string; restoreRevision: number; imageRevision: number } | null>(null);
  const pending = useRef(false);
  // image links are resolved when their TOML changes. Calibration and undo do
  // not reload the link or overwrite a restored image.
  useEffect(() => {
    const before = previous.current;
    previous.current = { imageRef, cornerKey, restoreRevision, imageRevision };
    if (before && (before.restoreRevision !== restoreRevision || before.imageRevision !== imageRevision)) {
      pending.current = false;
      return;
    }
    const state = usePackEditorStore.getState();
    const changed = before && (before.imageRef !== imageRef || before.cornerKey !== cornerKey);
    if (changed || (!before && state.fieldImage === null)) pending.current = true;
    if (!pending.current || !imageRef || !state.id) return;
    const field = packDocView({ id: state.id, toml, createdAt: 0, updatedAt: 0 });
    if (!field) return;
    const token = { id: state.id, revision: state.revision };
    let live = true;
    const img = new Image();
    img.onload = () => {
      if (!live) return;
      pending.current = false;
      const box = corners
        ? { imgW: img.naturalWidth, imgH: img.naturalHeight, left: corners[0], top: corners[1], right: corners[2], bottom: corners[3] }
        : { imgW: img.naturalWidth, imgH: img.naturalHeight, left: 0, top: 0, right: img.naturalWidth, bottom: img.naturalHeight };
      usePackEditorStore.getState().applyMetadataImage({
        dataUrl: imageRef, align: alignFromFieldCorners(box, field.fieldLen, field.fieldWid, field.origin), opacity: 0.6, locked: false,
      }, token);
    };
    img.src = imageRef;
    return () => { live = false; };
  }, [imageRef, cornerKey, restoreRevision, revision, imageRevision]);
  return null;
}

/** surveyed AprilTag positions from a WPILib layout file. */
function TagCheck({ fieldLen, fieldWid, origin }: { fieldLen: number; fieldWid: number; origin: FieldOrigin }) {
  const measure = useMeasurements();
  const tags = usePackEditorStore((st) => st.tags);
  const [error, setError] = useState<string | null>(null);
  const fileRef = useRef<HTMLInputElement | null>(null);
  const startOperation = usePackOperation();
  const gap = tags ? fieldSizeGap({ tags: [], fieldLen: tags.fieldLen, fieldWid: tags.fieldWid }, fieldLen, fieldWid) : null;
  const layoutOrigin = tags ? tagOrigin(tags.points) : origin;
  const wrong = gap && (gap.len > 25 || gap.wid > 25);
  return (
    <div className="pack-editor__tags">
      <div className="pack-editor__row">
        <span title="Overlays surveyed tag positions from a WPILib layout JSON file to check image alignment.">AprilTag layout</span>
        <span className="pack-editor__buttons">
          {tags && <span className="pack-editor__muted pack-editor__file" title={`${tags.points.length} tags from ${tags.source}`}>{tags.source}</span>}
          <Button size="sm" onClick={() => fileRef.current?.click()}>{tags ? "Replace layout…" : "Attach a layout…"}</Button>
          {tags && <Button size="sm" aria-label="Remove tag layout"
            onClick={() => { usePackEditorStore.getState().setTags(null); setError(null); }}>Remove</Button>}
        </span>
      </div>
      <input ref={fileRef} type="file" accept="application/json,.json" aria-label="tag layout file" style={{ display: "none" }}
        onChange={(e) => {
          const file = e.target.files?.[0];
          e.target.value = "";
          if (!file) return;
          const current = startOperation();
          file.text().then(
            (text) => {
              if (!current()) return;
              try {
                const l = parseTagLayout(JSON.parse(text));
                usePackEditorStore.getState().setTags({
                  source: file.name, points: l.tags, fieldLen: l.fieldLen, fieldWid: l.fieldWid,
                });
                setError(null);
              } catch (err) {
                setError(err instanceof Error ? err.message : String(err));
              }
            },
            () => { if (current()) setError("Could not read this file."); },
          );
        }} />
      {error && <p role="alert" className="pack-editor__error">{error}</p>}
      {tags && wrong && <p className="pack-editor__warn">
        {tags.points.length} tags · the layout's field is {measure.format(gap!.len / 1000)} / {measure.format(gap!.wid / 1000)} from this pack's
      </p>}
      {tags && layoutOrigin !== origin && <p className="pack-editor__warn">
        This layout measures from {layoutOrigin === "fieldCenter" ? "the field center" : "the blue corner"}, and this pack from {origin === "fieldCenter" ? "the field center" : "the blue corner"}. Attach the layout from the pack's WPILib release.
      </p>}
    </div>
  );
}

/** field boundaries in image pixels, excluding driver stations and margins. */
function BackdropCalibration({ image, fieldLen, fieldWid, origin }: { image: FieldImage; fieldLen: number; fieldWid: number; origin: FieldOrigin }) {
  const measure = useMeasurements();
  const [size, setSize] = useState<[number, number] | null>(null);
  const [findNote, setFindNote] = useState<string | null>(null);
  const aligning = usePackEditorStore((st) => st.alignBackdrop);
  const revision = usePackEditorStore((st) => st.revision);
  const startOperation = usePackOperation();
  useEffect(() => { setFindNote(null); }, [revision]);
  useEffect(() => {
    let live = true;
    setSize(null);
    const img = new Image();
    img.onload = () => { if (live) setSize([img.naturalWidth, img.naturalHeight]); };
    img.src = image.dataUrl;
    return () => { live = false; };
  }, [image.dataUrl]);
  if (!size) return null;
  const corners = fieldCornersFromAlign(image.align, size[0], size[1], fieldLen, fieldWid, origin);
  const scale = calibrationScale(corners, fieldLen, fieldWid);
  const put = (patch: Partial<typeof corners>) => usePackEditorStore.getState().setFieldImage({
    ...image, align: alignFromFieldCorners({ ...corners, ...patch }, fieldLen, fieldWid, origin),
  });
  const EDGE_HELP: Record<string, string> = {
    left: "Pixels from the picture's left edge to the field's left edge",
    top: "Pixels from the picture's top edge to the field's top edge",
    right: "Pixels from the picture's left edge to the field's right edge",
    bottom: "Pixels from the picture's top edge to the field's bottom edge",
  };
  const edge = (k: "left" | "top" | "right" | "bottom", label: string) => (
    <label className="pack-editor__edge" title={EDGE_HELP[k]}>
      <span>{label}</span>
      <NumberField value={Math.round(corners[k])} step={1} ariaLabel={`field ${k} in image`} width={72}
        onChange={(n) => put({ [k]: n })} />
    </label>
  );
  return (
    <div className="pack-editor__calibration">
      <div className="pack-editor__bounds">{edge("left", "Left (px)")}{edge("top", "Top")}{edge("right", "Right")}{edge("bottom", "Bottom")}</div>
      <div className="pack-editor__buttons">
        <Button size="sm" title="Finds the field walls in the picture"
          onClick={() => {
            const current = startOperation();
            setFindNote("Reading the picture…");
            readImagePixels(image.dataUrl).then(
              (px) => {
                if (!current()) return;
                const bounds = detectFieldBounds(px, fieldLen, fieldWid);
                if (!bounds) {
                  setFindNote("Field walls could not be identified. Set the pixel bounds manually or drag the image into place.");
                  return;
                }
                put(bounds.box);
                setFindNote(null);
              },
              (e) => { if (current()) setFindNote(String(e?.message ?? e)); },
            );
          }}>Detect field bounds</Button>
        <Button size="sm" aria-pressed={aligning} data-pressed={aligning || undefined}
          title="Drag the image into place; Shift-drag resizes"
          onClick={() => usePackEditorStore.getState().setAlignBackdrop(!aligning)}>
          {aligning ? "Done dragging" : "Drag into place"}
        </Button>
        <Button size="sm" onClick={() => put({ left: 0, top: 0, right: size[0], bottom: size[1] })}>Use full image</Button>
      </div>
      {findNote && <p role="status" className="pack-editor__warn">{findNote}</p>}
      <div className="pack-editor__row"><span>Scale</span>
        <span className="pack-editor__mono">{measure.format(scale.x, "px/m", 2)} across, {measure.format(scale.y, "px/m", 2)} down</span></div>
      {scale.skewPct > 0.5 && <p className="pack-editor__warn">{formatNumber(scale.skewPct, 1)}% scale mismatch. Check the edges.</p>}
    </div>
  );
}

/** pack health: the parse error with its line, or the shape count the core read. */
function PackStatusBar() {
  const derived = usePackEditorStore((s) => s.derived);
  const parseError = usePackEditorStore((s) => s.parseError);
  const errorLine = usePackEditorStore((s) => s.errorLine);
  const errorExact = usePackEditorStore((s) => s.errorExact);
  const stale = usePackEditorStore(selectStale);

  if (parseError) {
    const where = errorLine === null ? "" : errorExact ? `Line ${errorLine + 1}: ` : `Near line ${errorLine + 1}: `;
    return (
      <span className="pack-editor__health">
        <span role="alert" data-testid="pack-error" className="pack-editor__parse-error">
          {where}<SyntaxText text={parseError} language="toml" />
        </span>
        <span className="pack-editor__muted">Showing the last field that parsed</span>
      </span>
    );
  }
  const shapes = derived ? `${derived.shapes.length} shape${derived.shapes.length === 1 ? "" : "s"}` : "Nothing parsed yet";
  return (
    <span className="pack-editor__health">
      {!stale && derived && <Icon name="check" size={14} className="pack-editor__ok-icon" />}
      <span role="status" data-testid="pack-status" data-stale={stale || undefined}>
        {stale ? "Parsing…" : derived ? `Pack OK · ${shapes}` : shapes}
      </span>
    </span>
  );
}
