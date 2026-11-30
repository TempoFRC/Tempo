// A save into a config the team's file already holds. What the settings read
// from the file generate is compared with what they generate now, and only
// the calls and arguments that differ are edited in the team's text. Every
// other byte of the statement stays: comments, order, layout, qualifiers,
// lines Tempo can't read, and calls repeated before the one that counts.
//
// Positions come from the parsed chain, and every change is one span of the
// original text, so a change can't shift another or land inside a comment.
import { sourceMask } from "../../../code/existing";
import type { Lang } from "../../../planner/types";
import { isComment, parseCalls, parseStatement, type ChainEntry, type ChainNode, type CommentNode, type ExprNode } from "./chainSyntax";
import type { KeptCall } from "../tuning";

/** One number of a generated chain: the setting it holds, its value, and how Tempo spells it. */
export interface SnapshotSlot { key: string; value: number; literal: string }

/**
 * The chain a robot's settings generate, with every value stated, even one
 * Tempo leaves out at its default. Each number in `calls` is a token for its
 * entry in `slots`. `stated` names the calls and builder members Tempo writes
 * for these settings, as `withLimits` and `withLimits.maxVelocity`.
 */
export interface ChainSnapshot {
  calls: Record<string, string>;
  stated: string[];
  slots: SnapshotSlot[];
}

export const slotToken = (index: number) => `__slot_${index}__`;
const TOKEN = /__slot_(\d+)__/g;

const fill = (text: string, snapshot: ChainSnapshot, write: (slot: SnapshotSlot) => string) =>
  text.replace(TOKEN, (_token, index: string) => write(snapshot.slots[Number(index)]));

/** Each call and builder member of generated `calls`, as the paths `ChainSnapshot.stated` lists. */
export function statedPaths(calls: Iterable<[string, string]>, language: Lang): string[] {
  const paths = new Set<string>();
  const visit = (node: ExprNode, path: string) => {
    for (const member of node.members) {
      paths.add(`${path}.${member.name}`);
      for (const arg of member.args) visit(arg, `${path}.${member.name}`);
    }
  };
  for (const [name, text] of calls) {
    paths.add(name);
    for (const arg of parseCalls(text, language)[0]?.args ?? []) visit(arg, name);
  }
  return [...paths];
}

/** One change to a statement: `start..end` of the original text becomes `text`. */
export interface StatementSpan { start: number; end: number; text: string }

/** Two changes claim the same text, so neither can be applied. The save stops. */
export class ChainEditConflict extends Error {
  constructor(detail: string) {
    super(`Overlapping config edits: ${detail}`);
    this.name = "ChainEditConflict";
  }
}

/** `text` with `spans` applied in one pass over the original, or a conflict when two overlap. */
export function applySpans(text: string, spans: readonly StatementSpan[]): string {
  const ordered = spans.map((span, order) => ({ ...span, order }))
    .sort((a, b) => a.start - b.start || (a.end - a.start) - (b.end - b.start) || a.order - b.order);
  let result = "", at = 0;
  for (const span of ordered) {
    if (span.start < at) throw new ChainEditConflict(`${JSON.stringify(text.slice(span.start, span.end))} at ${span.start}`);
    result += text.slice(at, span.start) + span.text;
    at = span.end;
  }
  return result + text.slice(at);
}

export interface ChainEditRequest {
  statement: string;
  language: Lang;
  base: ChainSnapshot;
  now: ChainSnapshot;
  /** the text of a number in the team's unit, or its held variable. */
  write: (key: string, value: number, literal: string) => string;
  /** whether the team's code owns this number. */
  held: (key: string) => boolean;
  /** chain calls the team's code owns, which no edit touches. */
  heldCalls: ReadonlySet<string>;
  /** the builder members the team's code owns, as `withBumpers.thickness`. */
  keptMembers: ReadonlySet<string>;
  /** the lines Tempo keeps as written. */
  kept: readonly KeptCall[];
  /** kept lines taken off the Robot screen, to remove from the text. */
  removed: readonly KeptCall[];
  /** calls this write has no settings for. */
  skip: ReadonlySet<string>;
  order: readonly string[];
}

/** A statement's edit: the text it leaves, the spans of the original it changed, and the code those spans add. */
export interface StatementEdit { text: string; spans: StatementSpan[]; inserted: string }

const SIDES = ["front", "back", "left", "right"] as const;
const CORNER_MEMBERS: readonly string[] = ["roundCorners", "chamferCorners", "roundCorner", "chamferCorner", "squareCorner"];
const compact = (text: string) => text.replace(/\s+/g, "");
const unitForm = (text: string) => /\.\s*of\s*\(|\d_[A-Za-z]/.test(text);
/** The setting a chain call states: the fixed and tunable PID forms state one, and the last of them counts. */
const settingOf = (name: string) => name === "withTunablePID" ? "withPID" : name;
/** Builder methods each call of which adds an entry instead of replacing the last. */
const ADDS_ENTRY: readonly string[] = ["accelerationAt", "turningAt", "cap", "roundCorner", "chamferCorner", "squareCorner"];

class ChainEditor {
  private readonly code: string;
  private readonly spans: StatementSpan[] = [];
  private readonly raw = new WeakMap<object, string>();
  private readonly owner = new WeakMap<object, ChainSnapshot>();
  private readonly nowStated: ReadonlySet<string>;
  private readonly baseStated: ReadonlySet<string>;
  /** calls and comments this edit takes out. */
  private readonly gone = new Set<ChainEntry>();
  /** kept members taken off the Robot screen, until a setting takes their place. */
  private readonly freed = new Set<ChainNode>();
  /** the calls of the team's text that kept lines stand for. */
  private readonly keptNodes = new Set<ChainEntry>();
  /** additions, placed once every removal is known so none lands beside a call that goes. */
  private readonly additions: (() => void)[] = [];
  private bracketed = true;
  private calls: ChainNode[] = [];
  private head = 0;

  constructor(private readonly request: ChainEditRequest) {
    this.code = sourceMask(request.statement, request.language).code;
    this.nowStated = new Set(request.now.stated);
    this.baseStated = new Set(request.base.stated);
  }

  private get text() { return this.request.statement; }

  private mark(node: ChainNode | ExprNode, text: string, snapshot: ChainSnapshot): void {
    this.raw.set(node, text.slice(node.start, node.end));
    this.owner.set(node, snapshot);
    for (const arg of "args" in node ? node.args : node.headArgs) this.mark(arg, text, snapshot);
    if (!("args" in node)) for (const member of node.members) this.mark(member, text, snapshot);
  }

  private generated(text: string, snapshot: ChainSnapshot): ChainNode | undefined {
    const call = parseCalls(text, this.request.language)[0];
    if (call) this.mark(call, text, snapshot);
    return call;
  }

  private sig(node: ChainNode | ExprNode): string {
    return fill(this.raw.get(node)!, this.owner.get(node)!, (slot) => `${slot.key}=${slot.value}=${slot.literal}`);
  }

  private render(node: ChainNode | ExprNode): string {
    return fill(this.raw.get(node)!, this.owner.get(node)!, (slot) => this.request.write(slot.key, slot.value, slot.literal));
  }

  private plain(node: ChainNode | ExprNode): string {
    return fill(this.raw.get(node)!, this.owner.get(node)!, (slot) => slot.literal);
  }

  /** The generated head of a construction: its callee and first bracket, without what is chained on it. */
  private headText(node: ExprNode): string {
    return fill(this.raw.get(node)!.slice(0, node.headClose + 1 - node.start), this.owner.get(node)!, (slot) => this.request.write(slot.key, slot.value, slot.literal));
  }

  private slotOf(node: ExprNode): SnapshotSlot | undefined {
    const index = /^__slot_(\d+)__$/.exec(this.raw.get(node) ?? "")?.[1];
    return index === undefined ? undefined : this.owner.get(node)!.slots[Number(index)];
  }

  private holdsHeld(node: ChainNode | ExprNode): boolean {
    const snapshot = this.owner.get(node)!;
    return [...this.raw.get(node)!.matchAll(TOKEN)].some((match) => this.request.held(snapshot.slots[Number(match[1])].key));
  }

  private edit(start: number, end: number, text: string): void {
    if (this.text.slice(start, end) === text) return;
    if (this.spans.some((span) => span.start === start && span.end === end && span.text === text)) return;
    this.spans.push({ start, end, text });
  }

  private replace(node: { start: number; end: number }, text: string): void { this.edit(node.start, node.end, text); }

  /** Where the gap before `start` begins, a Python line continuation included. */
  private gapStart(start: number): number {
    let from = start;
    for (;;) {
      if (from > 0 && /\s/.test(this.text[from - 1])) from--;
      else if (from > 0 && this.request.language === "python" && this.text[from - 1] === "\\" && /[\r\n]/.test(this.text[from] ?? "")) from--;
      else return from;
    }
  }

  /** Removes `start..end` and the space before it, unless a comment ends there and would take what follows. */
  private cut(start: number, end: number): void {
    // a comment after a call on its own line stays on that line, instead of moving onto the call before.
    const space = /^[\t ]*/.exec(this.text.slice(end))![0].length, next = end + space;
    if (this.startsLine(start) && next < this.text.length && !/[\r\n]/.test(this.text[next]) && this.code[next] === " ") {
      this.edit(start, next, "");
      return;
    }
    const from = this.gapStart(start);
    const afterComment = from > 0 && this.code[from - 1] === " " && !/\s/.test(this.text[from - 1]);
    this.edit(afterComment ? start : from, end, "");
  }

  /** A removal that leaves only indentation on its line takes the line with it. */
  private closeEmptyLines(): void {
    const ordered = [...this.spans].sort((a, b) => a.start - b.start || a.end - b.end);
    const runs: { start: number; end: number; spans: StatementSpan[] }[] = [];
    for (const span of ordered) {
      if (span.text !== "" || span.start === span.end) continue;
      const last = runs.at(-1);
      if (last && last.end === span.start) { last.end = span.end; last.spans.push(span); }
      else runs.push({ start: span.start, end: span.end, spans: [span] });
    }
    for (const run of runs) {
      const rest = /^[\t ]*\r?\n/.exec(this.text.slice(run.end));
      if (!rest || !this.startsLine(run.start)) continue;
      const start = this.text.lastIndexOf("\n", run.start - 1) + 1, end = run.end + rest[0].length;
      if (this.spans.some((span) => !run.spans.includes(span) && span.start < end && span.end > start)) continue;
      for (const span of run.spans) this.spans.splice(this.spans.indexOf(span), 1);
      this.spans.push({ start, end, text: "" });
    }
  }

  private cutNode(node: ChainNode, end = node.end): void {
    if (this.gone.has(node)) return;
    this.gone.add(node);
    this.freed.delete(node);
    for (const arg of node.args) for (const member of arg.members) this.freed.delete(member);
    this.cut(node.start, end);
  }

  private cutComment(comment: CommentNode): void {
    if (this.gone.has(comment)) return;
    this.gone.add(comment);
    if (!this.startsLine(comment.start)) { this.cut(comment.start, comment.end); return; }
    const lineStart = this.text.lastIndexOf("\n", comment.start - 1) + 1;
    const rest = /^[\t ]*(?:\r?\n)?/.exec(this.text.slice(comment.end))![0].length;
    this.edit(lineStart, comment.end + rest, "");
  }

  private startsLine(offset: number): boolean {
    return /^[\t ]*$/.test(this.text.slice(this.text.lastIndexOf("\n", offset - 1) + 1, offset));
  }

  private indentAt(offset: number): string {
    return /^[\t ]*/.exec(this.text.slice(this.text.lastIndexOf("\n", offset - 1) + 1))![0];
  }

  private insertAfter(node: ChainNode, text: string, bracketed: boolean): void {
    if (!bracketed) {
      const indent = this.startsLine(node.start) ? this.indentAt(node.start) : "    ";
      this.edit(node.end, node.end, ` \\\n${indent}${text.split("\n").join(`\n${indent}`)}`);
      return;
    }
    if (!this.startsLine(node.start)) { this.edit(node.end, node.end, text); return; }
    const indent = this.indentAt(node.start);
    this.edit(node.trailingEnd, node.trailingEnd, `\n${indent}${text.split("\n").join(`\n${indent}`)}`);
  }

  /** Adds a builder member at the end, or before the first live `before` call when one is named. */
  private addMember(target: ExprNode, text: string, before?: string): void {
    this.additions.push(() => {
      const live = target.members.filter((member) => !this.gone.has(member));
      const next = before ? live.find((member) => member.name === before) : undefined;
      if (next) {
        const indent = this.indentAt(next.start);
        this.edit(next.start, next.start, this.startsLine(next.start) ? `${text.split("\n").join(`\n${indent}`)}\n${indent}` : text);
        return;
      }
      const last = live.at(-1);
      if (last) this.insertAfter(last, text, true);
      else this.edit(target.headClose + 1, target.headClose + 1, text);
    });
  }

  private addCall(name: string, call: ChainNode): void {
    this.additions.push(() => {
      const { order } = this.request;
      const live = this.calls.filter((entry) => !this.gone.has(entry));
      const rank = order.indexOf(name);
      const before = live.filter((entry) => { const at = order.indexOf(entry.name); return at >= 0 && at < rank; }).at(-1);
      const text = this.render(call);
      if (before) { this.insertAfter(before, text, this.bracketed); return; }
      const first = live[0];
      if (first && this.startsLine(first.start)) {
        const indent = this.indentAt(first.start);
        this.edit(first.start, first.start, `${text.split("\n").join(`\n${indent}`)}${this.bracketed ? "" : " \\"}\n${indent}`);
      } else if (first) this.edit(first.start, first.start, text);
      else this.edit(this.head, this.head, `${this.bracketed ? "" : " \\"}\n    ${text.split("\n").join("\n    ")}`);
    });
  }

  private replaceArgs(target: ChainNode, source: ChainNode): void {
    this.edit(target.open + 1, target.close, source.args.map((arg) => this.render(arg)).join(", "));
  }

  private mergeArgs(target: ChainNode, base: ChainNode, now: ChainNode, path: string): void {
    if (target.args.length !== now.args.length || base.args.length !== now.args.length) { this.replaceArgs(target, now); return; }
    target.args.forEach((arg, index) => this.mergeExpr(arg, base.args[index], now.args[index], path));
  }

  private mergeExpr(target: ExprNode, base: ExprNode, now: ExprNode, path: string): void {
    if (this.sig(base) === this.sig(now)) return;
    if (now.callee && base.callee === now.callee && target.callee) {
      if (target.headArgs.length !== now.headArgs.length || base.headArgs.length !== now.headArgs.length) { this.replace(target, this.render(now)); return; }
      target.headArgs.forEach((arg, index) => this.mergeExpr(arg, base.headArgs[index], now.headArgs[index], path));
      this.mergeMembers(target, base, now, path);
      return;
    }
    this.replace(target, this.render(now));
  }

  /**
   * One setting of a builder: the members that state it in the team's text
   * (the last one counts), and what it generated then and generates now.
   */
  private pair(target: ExprNode, owns: readonly ChainNode[], base: ChainNode | undefined, now: ChainNode | undefined, path: string, before?: string): void {
    const own = owns.at(-1);
    if (base && now && this.sig(base) === this.sig(now)) {
      // a value the file left to a default that has moved away from it now has to be stated.
      if (!own && this.nowStated.has(path) && !this.baseStated.has(path)) this.addMember(target, this.render(now), before);
      return;
    }
    // an earlier call of a cleared setting would take effect, so all of them go.
    if (!now) { for (const entry of owns) this.cutNode(entry); return; }
    const stated = this.nowStated.has(path);
    if (!own) { if (stated) this.addMember(target, this.render(now), before); return; }
    if (!stated && !this.holdsHeld(now)) { for (const entry of owns) this.cutNode(entry); return; }
    this.freed.delete(own);
    if (!base) { this.replaceArgs(own, now); return; }
    if (now.name === "wheelOffsets") this.mergeOffsets(own.args, base.args, now.args);
    else this.mergeArgs(own, base, now, path);
  }

  private mergeMembers(target: ExprNode, base: ExprNode, now: ExprNode, path: string, skip: readonly string[] = []): void {
    const names = [...new Set([...base.members, ...now.members].map((member) => member.name))].filter((name) => !skip.includes(name));
    for (const name of names) {
      const own = target.members.filter((member) => member.name === name);
      const was = base.members.filter((member) => member.name === name), is = now.members.filter((member) => member.name === name);
      const memberPath = `${path}.${name}`;
      if (name === "cap") this.mergeCaps(target, own, was, is, memberPath);
      else if (name === "accelerationAt" || name === "turningAt") {
        for (let index = 0; index < Math.max(was.length, is.length); index++) this.pair(target, own[index] ? [own[index]] : [], was[index], is[index], memberPath);
      } else if (path === "withModule" && name === "cof") this.mergeCof(target, own, was.at(-1), is.at(-1), base, now, memberPath);
      // a tread sets the grip, so one added beside a grip goes before it and leaves that grip in force.
      else if (path === "withModule" && name === "tread") this.pair(target, own, was.at(-1), is.at(-1), memberPath, "cof");
      else this.pair(target, own, was.at(-1), is.at(-1), memberPath);
    }
  }

  /** The grip, where a `tread` called after a `cof` overrides it: a new value has to land after that tread. */
  private mergeCof(target: ExprNode, own: readonly ChainNode[], base: ChainNode | undefined, is: ChainNode | undefined, baseExpr: ExprNode, now: ExprNode, path: string): void {
    const tread = target.members.filter((member) => member.name === "tread").at(-1);
    if (!tread || !own.at(-1) || own.at(-1)!.start > tread.start) { this.pair(target, own, base, is, path); return; }
    const stated = !!is && this.nowStated.has(path);
    const treadOf = (expr: ExprNode) => expr.members.filter((member) => member.name === "tread").at(-1);
    const wasTread = treadOf(baseExpr), nowTread = treadOf(now);
    // the tread stays unless the edit below takes it out: it is cleared, or changed to a value the chain leaves unstated.
    const treadGoes = !this.keptNodes.has(tread) && (!nowTread || !this.nowStated.has("withModule.tread") && !(wasTread && this.sig(wasTread) === this.sig(nowTread)));
    if (!treadGoes) {
      if (!stated || (base && this.sig(base) === this.sig(is!))) return;
      for (const entry of own) this.cutNode(entry);
      this.addMember(target, this.render(is!));
      return;
    }
    // the tread that overrode this grip is going, so the grip takes effect: it states the value now, or goes too.
    if (stated) this.replaceArgs(own.at(-1)!, is!);
    else for (const entry of own) this.cutNode(entry);
  }

  /** Terrain caps, matched by id and then by their order among the calls for that id. */
  private mergeCaps(target: ExprNode, own: readonly ChainNode[], was: readonly ChainNode[], is: readonly ChainNode[], path: string): void {
    const team = (member: ChainNode) => member.args[0] ? this.text.slice(member.args[0].start, member.args[0].end) : "";
    const generated = (member: ChainNode) => member.args[0] ? this.raw.get(member.args[0])! : "";
    for (const id of new Set([...was, ...is].map(generated))) {
      const mine = own.filter((member) => team(member) === id && !this.keptNodes.has(member));
      const before = was.filter((member) => generated(member) === id), after = is.filter((member) => generated(member) === id);
      for (let index = 0; index < Math.max(before.length, after.length); index++) {
        this.pair(target, mine[index] ? [mine[index]] : [], before[index], after[index], path);
      }
    }
  }

  private mergeModule(target: ExprNode, base: ExprNode, now: ExprNode): void {
    const preset = (expr: ExprNode) => !!expr.callee && !/(?:^|\W)ModuleConfigs$/.test(expr.callee);
    if (preset(base) !== preset(now)) {
      // a module changing kind takes the new head and keeps every member of the team's that still applies.
      this.edit(target.start, target.headClose + 1, this.headText(now));
      this.mergeMembers(target, base, now, "withModule");
      return;
    }
    if (!preset(now) || !preset(target)) {
      if (!preset(now) && !preset(target)) this.mergeMembers(target, base, now, "withModule");
      else this.replace(target, this.render(now));
      return;
    }
    if (base.callee !== now.callee) this.edit(target.start, target.calleeEnd, now.callee!);
    if (this.sig(base.headArgs[0]) !== this.sig(now.headArgs[0]) && target.headArgs[0]) this.replace(target.headArgs[0], this.render(now.headArgs[0]));
    const members = (name: string) => target.members.filter((entry) => entry.name === name);
    for (const [index, name] of [[1, "motor"], [2, "statorCurrentLimit"]] as const) {
      if (this.sig(base.headArgs[index]) === this.sig(now.headArgs[index])) continue;
      const place = members(name).at(-1)?.args[0] ?? target.headArgs[index];
      if (place) this.replace(place, this.render(now.headArgs[index]));
    }
    const was = base.headArgs[3], is = now.headArgs[3], supply = members("supplyCurrentLimit"), arg = target.headArgs[3];
    if (is ? !was || this.sig(was) !== this.sig(is) : !!was) {
      if (!is) {
        // the preset's argument and a call after it state one limit, and clearing it clears both.
        for (const entry of supply) this.cutNode(entry);
        if (arg) this.edit(target.headArgs[2].end, arg.end, "");
      } else if (supply.at(-1)?.args[0]) this.replace(supply.at(-1)!.args[0], this.render(is));
      else if (arg) this.replace(arg, this.render(is));
      else if (target.headArgs[2]) {
        const stator = target.headArgs[2];
        const value = unitForm(this.text.slice(stator.start, stator.end)) ? this.render(is) : this.plain(is);
        this.edit(stator.end, stator.end, `, ${value}`);
      }
    }
    this.mergeMembers(target, base, now, "withModule", ["motor", "statorCurrentLimit", "supplyCurrentLimit"]);
  }

  /** Where each gain of a PID argument is written, by position, Python keyword or C++ designator. */
  private gains(expr: ExprNode): { nodes: ({ start: number; end: number } | undefined)[]; built: boolean } {
    if (!expr.callee || !/(?:PIDConstants|PidConstants)$/.test(expr.callee)) return { nodes: [expr, undefined, undefined], built: false };
    const nodes: ({ start: number; end: number } | undefined)[] = [undefined, undefined, undefined];
    const positional: ExprNode[] = [];
    for (const arg of expr.headArgs) {
      const named = /^\.?\s*k([pid])\s*=(?!=)\s*/.exec(this.text.slice(arg.start, arg.end));
      if (named) nodes["pid".indexOf(named[1])] = { start: arg.start + named[0].length, end: arg.end };
      else positional.push(arg);
    }
    const slots = positional.length === 2 && this.request.language === "java" ? [0, 2] : [0, 1, 2];
    positional.forEach((arg, index) => { nodes[slots[index]] = arg; });
    return { nodes, built: true };
  }

  private mergePid(target: ChainNode, base: ChainNode, now: ChainNode): void {
    if (target.args.length !== 2 || base.args.length !== 2 || now.args.length !== 2) { this.replaceArgs(target, now); return; }
    const found = target.args.map((arg) => this.gains(arg));
    const changed = (axis: number, gain: number) => this.sig(base.args[axis].headArgs[gain]) !== this.sig(now.args[axis].headArgs[gain]);
    const needs = [0, 1].map((axis) => [0, 1, 2].some((gain) => changed(axis, gain) && !found[axis].nodes[gain]));
    // two bare kP numbers are one overload, so a gain they can't carry makes both constructed.
    const bare = found.some((entry) => !entry.built);
    for (let axis = 0; axis < 2; axis++) {
      if (needs[axis] || needs[1 - axis] && bare && !found[axis].built) {
        const arg = target.args[axis];
        if (found[axis].built) this.edit(arg.headOpen + 1, arg.headClose, now.args[axis].headArgs.map((gain) => this.render(gain)).join(", "));
        else this.replace(arg, this.render(now.args[axis]));
        continue;
      }
      for (let gain = 0; gain < 3; gain++) {
        if (changed(axis, gain)) this.replace(found[axis].nodes[gain]!, this.render(now.args[axis].headArgs[gain]));
      }
    }
  }

  private mergeOffsets(target: readonly ExprNode[], base: readonly ExprNode[], now: readonly ExprNode[]): void {
    const positions = (args: readonly ExprNode[]) => args.length === 1 && args[0].callee === "" ? args[0].headArgs : args;
    const own = positions(target), was = positions(base), is = positions(now);
    for (let index = 0; index < Math.min(own.length, is.length); index++) {
      for (let axis = 0; axis < 2; axis++) {
        const place = own[index].headArgs[axis], before = was[index]?.headArgs[axis], after = is[index].headArgs[axis];
        if (place && before && after && this.sig(before) !== this.sig(after)) this.replace(place, this.render(after));
      }
    }
  }

  private mergeBumpers(target: ExprNode, base: ExprNode, now: ExprNode): void {
    const member = (expr: ExprNode, name: string) => expr.members.filter((entry) => entry.name === name).at(-1);
    const sideArg = (expr: ExprNode, side: string) => member(expr, `${side}Thickness`)?.args[0];
    const value = (expr: ExprNode, side: string) => { const arg = sideArg(expr, side); return arg ? this.slotOf(arg) : undefined; };
    // a side the team's code holds generates nothing, and is left to that line.
    const sides = SIDES.filter((side) => sideArg(base, side) && sideArg(now, side));
    for (const side of sides) {
      const own = member(target, `${side}Thickness`);
      if (own?.args[0] && this.sig(sideArg(base, side)!) !== this.sig(sideArg(now, side)!)) this.replace(own.args[0], this.render(sideArg(now, side)!));
    }
    const followers = sides.filter((side) => !member(target, `${side}Thickness`));
    const moved = followers.filter((side) => value(base, side)!.value !== value(now, side)!.value);
    if (moved.length) {
      const after = followers.map((side) => value(now, side)!);
      const shared = this.request.keptMembers.has("withBumpers.thickness") ? null : member(target, "thickness");
      if (shared !== null && moved.length === followers.length && followers.length === SIDES.filter((side) => !member(target, `${side}Thickness`)).length
        && after.every((slot) => slot.value === after[0].value)) {
        const text = this.request.write("bumper.thickness", after[0].value, after[0].literal);
        if (shared?.args[0]) this.replace(shared.args[0], text);
        else if (after[0].value !== 0) this.addMember(target, `.thickness(${text})`);
      } else for (const side of moved) this.addMember(target, this.render(member(now, `${side}Thickness`)!));
    }
    const shapes = (expr: ExprNode) => expr.members.filter((entry) => CORNER_MEMBERS.includes(entry.name));
    const shapeId = (entry: ChainNode, read: (node: ExprNode) => string) => `${entry.name}:${entry.args.length > 1 ? compact(read(entry.args[0])) : ""}`;
    const generated = (node: ExprNode) => this.raw.get(node)!;
    const team = (node: ExprNode) => this.text.slice(node.start, node.end);
    const was = shapes(base), is = shapes(now), own = shapes(target);
    if (was.length === is.length && was.every((entry, index) => shapeId(entry, generated) === shapeId(is[index], generated))
      && own.length === was.length && own.every((entry, index) => shapeId(entry, team) === shapeId(was[index], generated))) {
      own.forEach((entry, index) => {
        if (this.sig(was[index]) !== this.sig(is[index])) this.replace(entry.args.at(-1)!, this.render(is[index].args.at(-1)!));
      });
    } else if (was.map((entry) => this.sig(entry)).join() !== is.map((entry) => this.sig(entry)).join()) {
      for (const entry of own) this.cutNode(entry);
      for (const entry of is) this.addMember(target, this.render(entry));
    }
  }

  private mergeCall(name: string, target: ChainNode, base: ChainNode, now: ChainNode): void {
    const single = target.args.length === 1 && base.args.length === 1 && now.args.length === 1;
    if (name === "withModule" && single) this.mergeModule(target.args[0], base.args[0], now.args[0]);
    else if (name === "withBumpers" && single && target.args[0].callee) this.mergeBumpers(target.args[0], base.args[0], now.args[0]);
    else if (name === "withPID") this.mergePid(target, base, now);
    else if (name === "withModuleOffsets") this.mergeOffsets(target.args, base.args, now.args);
    else this.mergeArgs(target, base, now, name);
  }

  /** The members of the builder that holds `member`. */
  private siblings(member: ChainNode): readonly ChainNode[] {
    for (const call of this.calls) for (const arg of call.args) if (arg.members.includes(member)) return arg.members;
    return [];
  }

  /** The call or comment a kept line stands for, by where read-back found it, or by its text for a line with no recorded place. */
  private keptEntry(kept: KeptCall, entries: readonly ChainEntry[]): ChainEntry | undefined {
    const wanted = compact(kept.text);
    const matches = (entry: ChainEntry) => {
      const text = compact(this.text.slice(entry.start, entry.end));
      return isComment(entry) ? !kept.name && text === wanted : entry.name === kept.name && wanted.startsWith(text);
    };
    if (kept.at) {
      const first = entries[kept.at[0]];
      const entry = kept.at.length === 1 ? first : first && !isComment(first) ? first.args[0]?.entries[kept.at[1]] : undefined;
      if (entry && matches(entry)) return entry;
    }
    if (kept.group === null) return entries.find(matches);
    const group = entries.filter((entry): entry is ChainNode => !isComment(entry) && entry.name === kept.group).at(-1);
    return group?.args[0]?.entries.find(matches);
  }

  run(): StatementEdit {
    const { statement, language, base, now, order, heldCalls, removed, skip } = this.request;
    const parsed = parseStatement(statement, language);
    if (!parsed) return { text: statement, spans: [], inserted: "" };
    this.bracketed = parsed.bracketed;
    this.head = parsed.head;
    this.calls = parsed.calls;
    for (const kept of this.request.kept) {
      const entry = this.keptEntry(kept, parsed.entries);
      if (entry) this.keptNodes.add(entry);
    }
    const released = new Set<string>();
    for (const kept of removed) {
      const entry = this.keptEntry(kept, parsed.entries);
      if (!entry) continue;
      if (isComment(entry)) this.cutComment(entry);
      else if (kept.group !== null) this.freed.add(entry);
      else {
        // an earlier call of the same setting would take effect once this one goes.
        for (const call of parsed.calls.filter((other) => settingOf(other.name) === settingOf(entry.name) && other !== entry)) this.cutNode(call);
        this.cutNode(entry, compact(kept.text).length > compact(this.text.slice(entry.start, entry.end)).length ? entry.trailingEnd : entry.end);
        released.add(settingOf(kept.name));
      }
    }
    for (const name of order) {
      if (skip.has(name) || heldCalls.has(name) || !(name in base.calls || name in now.calls)) continue;
      const was = base.calls[name] === undefined ? undefined : this.generated(base.calls[name], base);
      const is = now.calls[name] === undefined ? undefined : this.generated(now.calls[name], now);
      const owns = this.calls.filter((call) => settingOf(call.name) === settingOf(name) && !this.gone.has(call));
      const own = owns.at(-1);
      const newlyStated = !own && this.nowStated.has(name) && !this.baseStated.has(name);
      if (was && is && this.sig(was) === this.sig(is) && !(released.has(name) && !own) && !newlyStated) continue;
      // an earlier call of a cleared setting would take effect, so all of them go.
      if (!is) { for (const call of owns) this.cutNode(call); continue; }
      const stated = this.nowStated.has(name);
      if (!own) { if (stated) this.addCall(name, is); continue; }
      if (!was) { this.replaceArgs(own, is); continue; }
      if (!stated && name !== "withMass" && !this.holdsHeld(is)) { for (const call of owns) this.cutNode(call); continue; }
      this.mergeCall(name, own, was, is);
    }
    for (const member of [...this.freed]) {
      // an earlier call of the member's setting would take effect once it goes.
      if (!ADDS_ENTRY.includes(member.name)) for (const other of this.siblings(member)) if (other.name === member.name && other !== member) this.cutNode(other);
      this.cutNode(member);
    }
    for (const add of this.additions) add();
    this.closeEmptyLines();
    return { text: applySpans(statement, this.spans), spans: this.spans, inserted: this.spans.map((span) => span.text).join("\n") };
  }
}

/** The team's statement with only what changed between `base` and `now` edited. */
export function editStatement(request: ChainEditRequest): StatementEdit {
  return new ChainEditor(request).run();
}
