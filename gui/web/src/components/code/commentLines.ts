interface LineEdit { at: number; remove: number; insert: string; }

/** toggle whole selected lines; an end at column zero excludes that final line. */
export function toggleLineComments(value: string, start: number, end: number, prefixes: readonly string[]) {
  const from = start === 0 ? 0 : value.lastIndexOf("\n", start - 1) + 1;
  const newline = value.indexOf("\n", end > start ? end - 1 : end);
  const to = newline < 0 ? value.length : newline;
  let offset = from;
  const lines = value.slice(from, to).split("\n").map(text => {
    const indent = /^[ \t]*/.exec(text)![0].length;
    const at = offset + indent;
    offset += text.length + 1;
    return { at, blank: text.trim() === "", prefix: prefixes.find(prefix => text.startsWith(prefix, indent)) };
  });
  const nonblank = lines.filter(line => !line.blank);
  const uncomment = nonblank.length > 0 && nonblank.every(line => line.prefix);
  const edits: LineEdit[] = lines.filter(line => !line.blank || nonblank.length === 0).map(line => ({
    at: line.at,
    remove: uncomment ? line.prefix!.length + (value[line.at + line.prefix!.length] === " " ? 1 : 0) : 0,
    insert: uncomment ? "" : `${prefixes[0]} `,
  }));
  let text = "", cursor = from;
  for (const edit of edits) {
    text += value.slice(cursor, edit.at) + edit.insert;
    cursor = edit.at + edit.remove;
  }
  text += value.slice(cursor, to);
  const mapPosition = (position: number) => {
    let delta = 0;
    for (const edit of edits) {
      if (position < edit.at) break;
      if (position <= edit.at + edit.remove) return edit.at + delta + edit.insert.length;
      delta += edit.insert.length - edit.remove;
    }
    return position + delta;
  };
  return { from, to, text, start: mapPosition(start), end: mapPosition(end) };
}
