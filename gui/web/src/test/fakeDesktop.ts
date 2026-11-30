// A stand-in for the desktop shell's file commands, backed by a real temp
// folder. It follows the shell's rules that lessons depend on: paths stay
// inside their root, a write must name the file's current contents, a create
// never replaces a file, and while a practice project exists every robot-file
// command works only inside it.
import { mkdtempSync, mkdirSync, readFileSync, readdirSync, rmSync, statSync, writeFileSync, existsSync, realpathSync } from "node:fs";
import { tmpdir } from "node:os";
import { isAbsolute, join, relative, resolve, sep } from "node:path";

type Args = Record<string, unknown>;
export interface FakeDesktop {
  invoke: (cmd: string, args?: Args) => Promise<unknown>;
  calls: { cmd: string; args?: Args }[];
  /** the practice folder the last create returned, if it still exists. */
  practice: () => string | null;
  /** what pick_practice_folder answers; the practice robot project unless set. */
  pick: { folder?: string | null };
  /** while set, create_practice_project waits for it before storing its folder. */
  hold: { create?: Promise<void> };
  /** whether the host page shows a lesson; the shell creates practice projects only then. */
  lessonOpen: () => boolean;
  opened: string[];
  dispose: () => void;
}

const inside = (base: string, path: string) => {
  const rel = relative(base, path);
  return rel === "" || !isAbsolute(rel) && rel.split(sep)[0] !== "..";
};

export function fakeDesktop(): FakeDesktop {
  const parent = mkdtempSync(join(tmpdir(), "tempo-fake-desktop-"));
  let practice: string | null = null;
  let lessonOpen = true;
  let session = 0;
  const hold: FakeDesktop["hold"] = {};
  const calls: FakeDesktop["calls"] = [];
  const pick: FakeDesktop["pick"] = {};
  const opened: string[] = [];
  /** the three newest backups per file the shell keeps, newest first, each with its id and when it was saved. */
  const backups = new Map<string, { id: string; contents: string; savedAt: number }[]>();
  let backupSequence = 0;
  const keepBackup = (full: string, contents: string) => {
    const savedAt = Date.now();
    const id = `${String(savedAt).padStart(13, "0")}-${backupSequence++}`;
    backups.set(full, [{ id, contents, savedAt }, ...backups.get(full) ?? []].slice(0, 3));
    return id;
  };
  const backupPath = (id: string) => practice ? join(practice, ".tempo-backups", `${id}.bak`) : null;
  const replace = (full: string, expected: unknown, contents: string) => {
    const current = readFileSync(full, "utf8");
    if (current !== expected) throw new Error("The source file changed outside Tempo. Review the changes before syncing.");
    if (current === contents) return { changed: false, backupPath: null, backupId: null };
    const id = keepBackup(full, current);
    writeFileSync(full, contents);
    return { changed: true, backupPath: backupPath(id), backupId: id };
  };
  const guard = (root: unknown) => {
    if (typeof root !== "string" || !root.startsWith("/")) throw new Error("Select an absolute codebase directory first.");
    if (practice && !inside(practice, resolve(root))) throw new Error("Robot files outside the practice project are locked during the lesson.");
    return resolve(root);
  };
  const file = (root: string, path: unknown) => {
    if (typeof path !== "string" || !path || path.split("/").some((part) => part === ".." || part === "")) {
      throw new Error("The source path must be relative to the codebase directory.");
    }
    const full = resolve(root, path);
    if (!inside(root, full)) throw new Error("The source file must be inside the codebase directory.");
    return full;
  };
  const list = (root: string, extensions: string[]) => {
    const found: string[] = [];
    const walk = (dir: string) => {
      for (const entry of readdirSync(dir, { withFileTypes: true })) {
        if (entry.isDirectory()) {
          if (!entry.name.startsWith(".") && !["build", "bin", "node_modules"].includes(entry.name)) walk(join(dir, entry.name));
        } else if (entry.isFile() && extensions.some((ext) => entry.name.endsWith(`.${ext}`))) {
          found.push(relative(root, join(dir, entry.name)).split(sep).join("/"));
        }
      }
    };
    walk(root);
    return found.sort();
  };
  /** files and folders at most `depth` levels down, folders ending in `/`, as list_folder_entries reports them. */
  const entries = (root: string, depth: number) => {
    const found: string[] = [];
    const walk = (dir: string, level: number) => {
      for (const entry of readdirSync(dir, { withFileTypes: true })) {
        const path = relative(root, join(dir, entry.name)).split(sep).join("/");
        if (entry.isDirectory()) {
          if (entry.name.startsWith(".") || ["build", "bin", "node_modules"].includes(entry.name)) continue;
          found.push(`${path}/`);
          if (level < depth) walk(join(dir, entry.name), level + 1);
        } else if (entry.isFile()) found.push(path);
      }
    };
    walk(root, 1);
    return found.sort();
  };
  const deployPath = (root: string, python: unknown) => python === true
    ? join(root, "deploy", "tempo", "game.toml") : join(root, "src", "main", "deploy", "tempo", "game.toml");
  const commands: Record<string, (args: Args) => unknown | Promise<unknown>> = {
    set_practice_lesson: ({ open }) => {
      lessonOpen = open === true;
      session++;
      if (practice) rmSync(practice, { recursive: true, force: true });
      practice = null;
    },
    create_practice_project: async ({ files }) => {
      if (!lessonOpen) throw new Error("Practice projects exist only while a lesson is open.");
      const started = session;
      if (practice) rmSync(practice, { recursive: true, force: true });
      practice = null;
      const folder = realpathSync(mkdtempSync(join(parent, "lesson-")));
      for (const entry of files as { path: string; contents: string }[]) {
        const full = file(folder, entry.path);
        mkdirSync(resolve(full, ".."), { recursive: true });
        if (existsSync(full)) throw new Error(`Cannot create ${entry.path}`);
        writeFileSync(full, entry.contents);
      }
      await hold.create;
      if (!lessonOpen || session !== started) {
        rmSync(folder, { recursive: true, force: true });
        throw new Error("The lesson closed before its practice project was ready.");
      }
      practice = folder;
      return practice;
    },
    remove_practice_project: () => {
      if (practice) rmSync(practice, { recursive: true, force: true });
      practice = null;
    },
    pick_practice_folder: () => {
      if (!practice) throw new Error("The practice project is not ready.");
      const chosen = pick.folder === undefined ? join(practice, "PracticeRobot") : pick.folder;
      if (chosen !== null && !inside(practice, chosen)) throw new Error("Choose PracticeRobot, the folder Tempo made for this lesson.");
      return chosen;
    },
    open_practice_file: ({ path }) => {
      if (!practice) throw new Error("The practice project is not ready.");
      opened.push(file(practice, path));
    },
    list_code_files: ({ root, extensions }) => list(guard(root), extensions as string[]),
    list_folder_entries: ({ root, depth }) => entries(guard(root), depth as number),
    read_code_file: ({ root, path }) => readFileSync(file(guard(root), path), "utf8"),
    write_code_file: ({ root, path, expectedContents, contents }) => replace(file(guard(root), path), expectedContents, contents as string),
    list_code_backups: ({ root, path }) => (backups.get(file(guard(root), path)) ?? [])
      .map(({ id, savedAt, contents }) => ({ id, savedAt, size: contents.length })),
    read_code_backup: ({ root, path, id }) => {
      const kept = backups.get(file(guard(root), path)) ?? [];
      return (id === undefined ? kept[0] : kept.find((entry) => entry.id === id)) ?? null;
    },
    restore_code_backup: ({ root, path, id, expectedContents }) => {
      const full = file(guard(root), path);
      const backup = (backups.get(full) ?? []).find((entry) => entry.id === id);
      if (!backup) throw new Error("That backup is no longer kept.");
      return replace(full, expectedContents, backup.contents);
    },
    create_code_file: ({ root, path, contents }) => {
      const full = file(guard(root), path);
      // the shell creates robot sources, and vendordep descriptors directly in vendordeps/.
      if (!/\.(?:java|py|cpp|cc|cxx|h|hpp|hh)$/.test(String(path)) && !/^vendordeps\/[^/]+\.json$/.test(String(path))) {
        throw new Error("Robot Code creates only Java, Python and C++ source files and vendordep descriptors.");
      }
      if (existsSync(full)) throw new Error("A new source file requires real directories and an unused file name.");
      mkdirSync(resolve(full, ".."), { recursive: true });
      writeFileSync(full, contents as string);
      return { changed: true, backupPath: null };
    },
    read_deploy_pack: ({ root, python }) => {
      const full = deployPath(guard(root), python);
      return existsSync(full) && statSync(full).isFile() ? readFileSync(full, "utf8") : null;
    },
    write_deploy_pack: ({ root, expectedContents, contents, python }) => {
      const full = deployPath(guard(root), python);
      const current = existsSync(full) ? readFileSync(full, "utf8") : null;
      if (current !== (expectedContents ?? null)) throw new Error("The deploy pack changed outside Tempo. Preview the pack again.");
      if (current !== null) return replace(full, current, contents as string);
      mkdirSync(resolve(full, ".."), { recursive: true });
      writeFileSync(full, contents as string);
      return { changed: true, backupPath: null, backupId: null };
    },
  };
  return {
    calls, pick, opened, hold,
    practice: () => practice,
    lessonOpen: () => lessonOpen,
    invoke: async (cmd, args) => {
      calls.push({ cmd, args });
      const command = commands[cmd];
      if (!command) throw new Error(`${cmd} is not a desktop command here.`);
      return command(args ?? {});
    },
    dispose: () => rmSync(parent, { recursive: true, force: true }),
  };
}
