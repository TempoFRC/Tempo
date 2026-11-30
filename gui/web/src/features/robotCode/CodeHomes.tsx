// The two ways a piece of generated code gets a file, as the Code screen and
// the setup guide offer them: Create a file, and Add to a file with its
// dialog for choosing the spot.
import { useEffect, useMemo, useState, type ReactNode } from "react";
import { Button } from "../../components/Button";
import { Icon } from "../../components/Icon";
import { Modal } from "../../components/layout/Modal";
import type { Lang } from "../../planner/types";
import { useSettingsStore } from "../settings/settingsStore";
import { PIECE_NAME, PIECES, type Piece } from "./destinations";
import { addToFile, clashText, createFile, fileSpots, heldAutos, heldBlock, heldDifference, pickTeamFile, removeHome, type HeldDifference, type TakeOver, type TeamFile } from "./homes";
import { placeOutline } from "./placeOutline";
import { Outline } from "./PlaceSlots";
import { placement } from "./where";

const lower = (piece: Piece) => PIECE_NAME[piece].toLowerCase();

/** What a file must have for a piece's block to go in it: why a file with no usable spot is refused. */
const NEEDS: Record<Piece, (lang: Lang) => string> = {
  autos: (lang) => lang === "python" ? "The autos need a class with an __init__." : lang === "java" ? "The autos need a class with a constructor." : "The autos need a constructor defined in this file.",
  setup: (lang) => lang === "python" ? "The config goes at module level." : lang === "cpp" ? "The config needs a class declaration." : "The config needs a class.",
  poses: (lang) => lang === "python" ? "The waypoints go at module level." : lang === "cpp" ? "The waypoints need a class declaration." : "The waypoints need a class.",
};

/**
 * Add to a file, after the file is picked: the file's outline with each spot
 * the block can take, and the write once one is chosen. A file that already
 * holds the piece lists no spots: the dialog says what it holds and offers
 * to take that over, or says which definitions keep the piece out. Where
 * what the file holds differs from what Tempo would write, the dialog lists
 * the differences and asks which version stays.
 */
export function AddToFileDialog({ piece, file, lang, onClose }: { piece: Piece; file: TeamFile; lang: Lang; onClose: (added: boolean) => void }) {
  const [chosen, setChosen] = useState<string | null>(null);
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState<string | null>(null);
  const autos = useMemo(() => piece === "autos" ? heldAutos(lang, file) : null, [piece, lang, file]);
  const block = useMemo(() => heldBlock(piece, lang, file), [piece, lang, file]);
  const clash = autos?.kind === "clash" || block?.kind === "clash";
  const held = (!!block || !!autos) && !clash;
  // undefined while the file's version is compared with Tempo's, and when the two can't be compared.
  const [difference, setDifference] = useState<HeldDifference | null | undefined>(held ? undefined : null);
  useEffect(() => {
    if (!held) { setDifference(null); return; }
    let stale = false;
    setDifference(undefined);
    heldDifference(piece, lang, file).then((found) => { if (!stale) setDifference(found); },
      (cause: unknown) => { if (!stale) setError(cause instanceof Error ? cause.message : String(cause)); });
    return () => { stale = true; };
  }, [held, piece, lang, file]);
  const spots = useMemo(() => held || clash ? [] : fileSpots(piece, lang, file), [held, clash, piece, lang, file]);
  const rows = useMemo(() => placeOutline(file.source, lang, [], undefined, spots.map((spot) => ({ line: spot.line, depth: spot.depth, key: spot.key }))),
    [file, lang, spots]);
  const add = async (choice?: TakeOver) => {
    setBusy(true); setError(null);
    try { await addToFile(piece, file, chosen, choice); onClose(true); }
    catch (cause) { setError(cause instanceof Error ? cause.message : String(cause)); }
    finally { setBusy(false); }
  };
  const usable = spots.some((spot) => !spot.invalid);
  const taken = autos ?? block;
  const names = taken?.kind === "replace" ? taken.names : [];
  return <Modal title={`Add the ${lower(piece)} to ${file.name}`} width={720} onClose={busy ? undefined : () => onClose(false)}
    footer={<><Button disabled={busy} onClick={() => onClose(false)}>Cancel</Button>
      {difference ? <>
        <Button disabled={busy || !!difference.unreadable} onClick={() => void add("file")}>Keep the file's version</Button>
        <Button disabled={busy} onClick={() => void add("tempo")}>Write Tempo's version</Button>
      </> : <Button variant="primary" disabled={busy || clash || difference === undefined || !held && chosen === null} onClick={() => void add()}>
        {autos?.kind === "left" ? "Use those autos" : names.length ? "Use that code" : held ? "Use that block" : "Add it here"}</Button>}</>}>
    {autos?.kind === "clash" ? <p>{clashText(piece, file.name, autos.names)}</p>
      : block?.kind === "clash" ? <p>{clashText(piece, file.name, block.names)}</p>
      : held && difference === undefined ? !error && <p className="rcode-muted">Comparing…</p>
      : held && difference ? <>
        <p>{file.name} already has the {lower(piece)}, and {piece === "setup" ? "it differs" : "they differ"} from Tempo's.</p>
        <ul>{difference.lines.map((line) => <li key={line}>{line}</li>)}</ul>
        {difference.unreadable && <p>Tempo can't import the file's version. {difference.unreadable}</p>}
        <p className="rcode-muted">Keeping the file's version imports it into Tempo. Writing Tempo's version replaces that code and keeps a backup.
          {block?.kind === "replace" ? " Tempo adds its marker comments around the code either way." : ""}</p>
      </>
      : autos?.kind === "left" ? <p>{file.name} still has the autos Tempo wrote. Tempo keeps writing them there.</p>
      : autos?.kind === "replace" ? <p>{file.name} already defines {names.join(", ")} the way Tempo writes them. Tempo takes them over and the file doesn't change.</p>
      : block?.kind === "replace" ? <p>{file.name} already defines {names.join(", ")} the way Tempo writes {names.length === 1 ? "it" : "them"}. Tempo adds its marker comments around that code and keeps a backup.</p>
      : held ? <p>{file.name} already has Tempo's {lower(piece)} block. Tempo takes it over and the file doesn't change.</p>
      : !usable ? <p className="rcode-muted">No spot in {file.name} can take this block. {NEEDS[piece](lang)}</p>
        : <>
          <p className="rcode-muted">Click the spot for Tempo's block. A backup of the file is kept.</p>
          <div className="rcode-place rcode-place--dialog">
            <Outline name={file.name} rows={rows} render={(row) => {
              const spot = spots.find((entry) => entry.key === row.key);
              if (!spot) return null;
              return <button type="button" className="rcode-outline__slot" disabled={!!spot.invalid} title={spot.invalid ?? undefined} aria-pressed={chosen === spot.key}
                aria-label={spot.invalid ? `${spot.label}. ${spot.invalid}` : `Put it here · ${spot.label}`} onClick={() => setChosen(spot.key)}>
                {spot.invalid ? <><Icon name="close" size={13} /><span>{spot.invalid}</span></>
                  : <><Icon name={chosen === spot.key ? "check" : "plus"} size={13} /><b>{chosen === spot.key ? "Goes here" : "Put it here"}</b><span>· {spot.label}</span></>}
              </button>;
            }} />
          </div>
        </>}
    {error && <p className="rcode-error" role="alert">{error}</p>}
  </Modal>;
}

/**
 * Create a file and Add to a file for the Code screen and the setup guide:
 * the two actions, whether one is running, what went wrong, and the dialog
 * to render while a spot is being chosen. `onDone` runs after a piece got
 * its file.
 */
export function useHomeActions(onDone?: () => void) {
  const lang = useSettingsStore((state) => state.defaultLang);
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState<string | null>(null);
  const [adding, setAdding] = useState<{ piece: Piece; file: TeamFile } | null>(null);
  const run = (work: () => Promise<void>) => {
    setBusy(true); setError(null);
    void work().catch((cause: unknown) => setError(cause instanceof Error ? cause.message : String(cause))).finally(() => setBusy(false));
  };
  const dialog: ReactNode = adding && <AddToFileDialog piece={adding.piece} file={adding.file} lang={lang}
    onClose={(added) => { setAdding(null); if (added) onDone?.(); }} />;
  return {
    busy, error, dialog,
    create: (piece: Piece) => run(async () => { if (await createFile(piece)) onDone?.(); }),
    add: (piece: Piece) => run(async () => {
      const file = await pickTeamFile(piece);
      if (file) setAdding({ piece, file });
    }),
    stop: (piece: Piece) => run(async () => { await removeHome(piece); onDone?.(); }),
  };
}

/** Each piece with the file it has, or the two ways to give it one: the setup guide's files step. */
export function HomeRows({ onDone }: { onDone?: () => void }) {
  const lang = useSettingsStore((state) => state.defaultLang);
  const destinations = useSettingsStore((state) => state.robotCode[state.defaultLang]);
  const root = useSettingsStore((state) => state.codebaseDir);
  const homes = useHomeActions(onDone);
  return <>
    {PIECES.map((piece) => {
      const at = placement(piece, lang, destinations);
      return <div key={piece} className="rcode-guide__row">
        <span className="rcode-row__label"><span>{PIECE_NAME[piece]}</span>
          <span className="rcode-row__hint">{at ? <><span className="rcode-mono">{at.path}</span> · {at.connected ? "one block" : "whole file"}</> : "No file"}</span></span>
        {at ? <Button size="sm" disabled={homes.busy} onClick={() => homes.stop(piece)}>Stop writing</Button>
          : <span className="rcode-prefix">
            <Button size="sm" disabled={homes.busy || !root} data-tutorial={`code-create-${piece}`} onClick={() => homes.create(piece)}>Create a file…</Button>
            <Button size="sm" disabled={homes.busy || !root} data-tutorial={`code-add-${piece}`} onClick={() => homes.add(piece)}>Add to a file…</Button>
          </span>}
      </div>;
    })}
    {homes.error && <p className="rcode-error" role="alert">{homes.error}</p>}
    {homes.dialog}
  </>;
}
