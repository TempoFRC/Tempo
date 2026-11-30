// What Place does for a team file. With New code tracking on it saves the
// spot the next write moves Tempo's autos to, and, when Tempo can't find its
// block, where the block is now or a spot to place it again. A config or
// waypoints block between Tempo's markers moves at once, whatever New code
// tracking is set to.
import { useSettingsStore } from "../settings/settingsStore";
import { readCodeFile, writeCodeFile } from "../sync/sourceFiles";
import { withSourceLock } from "../sync/codeSync";
import { locatePlainSource, pointPlainSource, trackPlainSource, type BlockAnchor, type PlainSlice } from "../sync/plainSource";
import { sameSpot } from "../sync/sourceDestinations";
import { anchorSlices, rangeAnchor, withAnchors, withoutBlock } from "./blockPlacement";
import { readBlockHolder, refreshHolders, sameHolder } from "./blockHolders";
import { logActivity } from "./codeActivity";
import { setHome } from "./destinationEdits";
import { PIECE_NAME, sameFile } from "./destinations";
import type { Lang } from "../../planner/types";
import type { RobotCodeFile } from "./projectFiles";
import { blockRegions, blockSpots, blockText, withBlock, type MarkedBlock, type MemberSlot } from "./setupBlock";
import { guardSetup } from "./projectSync";
import { settleConfigForMove } from "./readBack";
import { destinationName, hasWritten, readTracking, saveTracking, trackedLocation, trackingInWorkspace, type WrittenFile } from "./writtenFiles";

function locate(file: RobotCodeFile) {
  if (!trackingInWorkspace()) throw new Error("Choosing a spot needs New code tracking on.");
  return { ...trackedLocation(file), className: file.destination.className };
}

/** New code tracking turned off while an action waited for the source lock leaves tracking as it is. */
function stillTracking(): void {
  if (!trackingInWorkspace()) throw new Error("New code tracking was turned off. Nothing was changed.");
}

/** an entry with a spot set, or without one; a record left with nothing in it is dropped. */
function withPlace(entry: WrittenFile | undefined, place: BlockAnchor | null): WrittenFile | undefined {
  const { place: _place, ...rest } = entry ?? {};
  if (place) return { ...rest, place };
  return rest.left || hasWritten(rest) ? rest : undefined;
}

/**
 * Saves the spot chosen for a file's block; the next write moves the block
 * there, keeping a backup. Choosing the spot the block is in now (`now`)
 * clears a move not yet written.
 */
export async function choosePlace(file: RobotCodeFile, anchor: BlockAnchor, now?: BlockAnchor): Promise<void> {
  const { key } = locate(file);
  await withSourceLock(async () => {
    stillTracking();
    const tracking = readTracking();
    const next = withPlace(tracking[key], now && sameSpot(now, anchor) ? null : anchor);
    if (next) tracking[key] = next;
    else delete tracking[key];
    saveTracking(tracking);
  });
}

/**
 * Takes the lines at `range` of the file as Tempo's block, which Tempo could
 * no longer find. The block keeps the text Tempo last wrote, so read-back
 * imports what changed there as an edit. `shown` is the file the range was
 * chosen in; a file changed since is refused.
 */
export async function pointToBlock(file: RobotCodeFile, range: { start: number; end: number }, shown: string): Promise<void> {
  const { root, path, lang, key, className } = locate(file);
  await withSourceLock(async () => {
    stillTracking();
    const source = await readCodeFile(root, path);
    if (source !== shown) throw new Error(`${destinationName(file)} changed since it was shown. Choose again.`);
    // the record is read after the file, so a workspace or setting changed meanwhile is the one saved to.
    stillTracking();
    const tracking = readTracking();
    const entry = tracking[key];
    if (!entry?.slices?.some((slice) => slice.id === "autos")) throw new Error(`Tempo doesn't track its autos in ${destinationName(file)}.`);
    const slices = withAnchors(source, lang, entry.slices, className);
    const pointed = pointPlainSource(source, lang, slices, "autos", range);
    const others = anchorSlices(source, lang, pointed.filter((slice) => slice.id !== "autos"), className);
    const block = pointed.find((slice) => slice.id === "autos")!;
    const anchor = rangeAnchor(source, lang, "autos", range.start, range.end, className);
    const { place: _place, ...rest } = entry;
    tracking[key] = { ...rest, slices: [...others, { ...block, anchor }] };
    saveTracking(tracking);
  });
  logActivity({ tone: "info", icon: "search", title: `Pointed Tempo to its autos in ${destinationName(file)}`,
    detail: "Tempo writes there from now on, and reads edits made there back as before.", actions: [] });
}

/**
 * Places Tempo's block again at a spot, when it can't be found: Tempo stops
 * tracking the old block, and the next write adds the block at `anchor`.
 * Code left where the old block was stays as it is.
 */
export async function placeAgain(file: RobotCodeFile, anchor: BlockAnchor, label: string): Promise<void> {
  const { key } = locate(file);
  await withSourceLock(async () => {
    stillTracking();
    const tracking = readTracking();
    const entry = tracking[key];
    const slices = entry?.slices ? withoutBlock(entry.slices) : undefined;
    const { slices: _slices, ...rest } = entry ?? {};
    tracking[key] = { ...rest, ...(slices?.length ? { slices } : {}), place: anchor };
    saveTracking(tracking);
  });
  logActivity({ tone: "accent", icon: "plus", title: `Placing Tempo's autos again in ${destinationName(file)}`,
    detail: `The next write adds it ${label.charAt(0).toLowerCase()}${label.slice(1)}. Code left where it was stays as it is.`, actions: [] });
}

/**
 * A record's autos blocks as `contents` holds them once a marked block moved
 * in the file. Blocks tracked by the code around them lose that code when
 * the marked block was beside them; they are found by their text, which the
 * move left as it was, and tracked where they are.
 */
function autosAfterMove(contents: string, lang: Lang, slices: PlainSlice[]): PlainSlice[] {
  try { locatePlainSource(contents, lang, slices); return slices; } catch { /* the code around a block changed with the move. */ }
  try {
    const byText = slices.map((slice): PlainSlice => slice.anchor ? slice : { ...slice, anchor: { region: slice.id.endsWith("imports") ? "imports" : "file" } });
    const regions = locatePlainSource(contents, lang, byText).regions;
    return trackPlainSource(contents, lang, regions.map(({ id, start, end, indent, newline }) => ({ id, start, end, indent, newline }))).slices;
  } catch { return slices; }
}

/**
 * Moves the config or waypoints block of a team file to `slot`, one of the
 * spots `blockSpots` lists for the file, at once. The block and its imports
 * block come out with their marker lines and go back in at the spot holding
 * the text they held; nothing else in the file changes, and the shell keeps
 * a backup. `shown` is the file the spot was chosen in; a file changed since
 * is refused. A block that lands in another class makes that class, with
 * what the file declares around it, the home's.
 */
export async function moveMarkedBlock(file: RobotCodeFile, slot: MemberSlot, shown: string): Promise<void> {
  if (file.id === "autos" || file.wholeFile) throw new Error("Only a config or waypoints block in a file of yours moves this way.");
  const piece = file.id;
  const id: MarkedBlock = piece === "setup" ? "config" : "poses";
  const field = piece === "setup" ? "block" : "poses";
  const { root, path, lang, key } = trackedLocation(file);
  const name = destinationName(file);
  await refreshHolders();
  // a config with edits nothing has taken stays where it is until they are resolved.
  if (piece === "setup") await settleConfigForMove();
  await withSourceLock(async () => {
    const source = await readCodeFile(root, path);
    if (source !== shown) throw new Error(`${name} changed since it was shown. Choose again.`);
    const spots = blockSpots(source, lang, id);
    const { block, imports } = blockRegions(source, lang, id);
    if (!spots || !block) throw new Error(`${name} holds no ${PIECE_NAME[piece].toLowerCase()} block between Tempo's markers.`);
    const target = spots.slots.find((entry) => entry.line === slot.line && entry.className === slot.className);
    if (!target) throw new Error("That spot is gone. Choose again.");
    const tracking = readTracking();
    // the autos' blocks in the same file are Tempo's too, and carry no markers to tell them by.
    const autos = tracking[key]?.slices?.map((entry) => entry.text) ?? [];
    const before = blockText(block);
    const contents = withBlock(spots.stripped, lang, id, imports ? blockText(imports) : "", before, target.className, target, autos, [], { verbatim: { imports: !!imports } });
    if (piece === "setup") guardSetup(file, source, contents, { block: true, keeps: true });
    await writeCodeFile(root, path, source, contents);
    // a block as Tempo last wrote it is tracked as it reads now; one edited since keeps its record, so the edit is still read back.
    const after = blockText(blockRegions(contents, lang, id).block!);
    const entry = tracking[key];
    const slices = entry?.slices && autosAfterMove(contents, lang, entry.slices);
    if (entry && (entry[field] === before && after !== before || slices !== entry.slices)) {
      tracking[key] = { ...entry, ...(entry[field] === before ? { [field]: after } : {}), ...(slices ? { slices } : {}) };
      saveTracking(tracking);
    }
    const holder = readBlockHolder(lang, { ...file.destination, className: target.className }, contents, id);
    const home = useSettingsStore.getState().robotCode[lang].homes[piece];
    if (home?.kind === "block" && sameFile(home, file.destination) && holder && !sameHolder(home.holder, holder)) setHome(piece, { ...home, holder });
  });
  logActivity({ tone: "success", icon: "check", title: `Moved the ${PIECE_NAME[piece].toLowerCase()} in ${name}`,
    detail: `${slot.label}. A backup of the file was kept.`, actions: [], file: piece });
}
