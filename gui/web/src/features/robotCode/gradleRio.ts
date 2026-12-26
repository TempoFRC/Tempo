type Token = { text: string; quoted: boolean; lineBreak: boolean };
type Request = { kind: "none" | "versionless" | "unresolved" } | { kind: "pinned"; version: string };

const gradleRioId = /^(?:edu\.wpi\.first|org\.wpilib)\.GradleRIO$/;
const tokens = /(?:\$\/[\s\S]*?(?:\/\$|$))|\/\/[^\r\n]*|\/\*[\s\S]*?(?:\*\/|$)|"""[\s\S]*?(?:"""|$)|'''[\s\S]*?(?:'''|$)|"(?:\\[^\r\n]|[^"\\\r\n])*"|'(?:\\[^\r\n]|[^'\\\r\n])*'|\s+|[A-Za-z_$][\w$]*|[\s\S]/g;
const delimiters: Record<string, string> = { "{": "}", "(": ")", "[": "]" };

function lex(script: string, kotlin: boolean): Token[] {
  const result: Token[] = [];
  let lineBreak = true;
  const scanner = new RegExp(tokens);
  let token: RegExpExecArray | null;
  while ((token = scanner.exec(script))) {
    let [text] = token;
    if (!kotlin && text === "/" && /^(?:[=(:,\[]|return|id|version)$/.test(result.at(-1)?.text ?? "")) {
      const end = /(?:\\\/|[^/])*\//y;
      end.lastIndex = scanner.lastIndex;
      if (end.test(script)) {
        text = script.slice(token.index, end.lastIndex);
        scanner.lastIndex = end.lastIndex;
      }
    }
    if (kotlin && text.startsWith("/*")) {
      const comments = /\/\*|\*\//g;
      comments.lastIndex = token.index + 2;
      let depth = 1, part: RegExpExecArray | null;
      while (depth && (part = comments.exec(script))) depth += part[0] === "/*" ? 1 : -1;
      scanner.lastIndex = depth ? script.length : comments.lastIndex;
      text = script.slice(token.index, scanner.lastIndex);
    }
    if (/^\s|^\/[/*]/.test(text)) {
      lineBreak ||= /[\r\n]/.test(text);
      continue;
    }
    const quoted = /^(["'])(?!\1\1)[^\r\n]*\1$/.test(text) && text.length >= 2;
    result.push({ text: quoted ? text.slice(1, -1) : text, quoted, lineBreak });
    lineBreak = false;
  }
  return result;
}

function is(token: Token | undefined, text: string): boolean {
  return !!token && !token.quoted && token.text === text;
}

/** The close of a nested group, or the end of the token list if it is incomplete. */
function groupEnd(code: readonly Token[], start: number): number {
  const stack = [delimiters[code[start].text]];
  for (let i = start + 1; i < code.length; i++) {
    const { text, quoted } = code[i];
    if (quoted) continue;
    if (text === stack.at(-1)) {
      stack.pop();
      if (!stack.length) return i;
    } else if (Object.hasOwn(delimiters, text)) stack.push(delimiters[text]);
  }
  return code.length;
}

function* topLevel(code: readonly Token[]): Generator<number> {
  for (let i = 0; i < code.length; i++) {
    yield i;
    if (!code[i].quoted && Object.hasOwn(delimiters, code[i].text)) i = groupEnd(code, i);
  }
}

type Block = { body: Token[]; complete: boolean };

function blocks(code: readonly Token[], name: string): Block[] {
  const result: Block[] = [];
  for (const i of topLevel(code)) {
    if (!is(code[i], name) || !is(code[i + 1], "{") || is(code[i - 1], ".")) continue;
    const close = groupEnd(code, i + 1);
    result.push({ body: code.slice(i + 2, close), complete: close < code.length });
  }
  return result;
}

function endOfRequest(code: readonly Token[], at: number): boolean {
  if (is(code[at], ".") && is(code[at + 1], "apply")) at++;
  if (is(code[at], "apply")) {
    const wrapped = is(code[++at], "(");
    if (wrapped) at++;
    if (!is(code[at], "true") && !is(code[at], "false")) return false;
    at++;
    if (wrapped && !is(code[at++], ")")) return false;
  }
  const token = code[at];
  return !token || is(token, ";") || token.lineBreak && !token.quoted
    && /^[A-Za-z_$][\w$]*$/.test(token.text) && !is(token, "version");
}

function request(plugins: Block, found: Request): Request {
  if (!plugins.complete || found.kind === "unresolved") return { kind: "unresolved" };
  const code = plugins.body;
  for (const i of topLevel(code)) {
    // A plugin alias can name GradleRIO through a catalog supplied by settings.
    if (is(code[i], "alias")) return { kind: "unresolved" };
    if (!is(code[i], "id") || is(code[i - 1], ".") && !is(code[i - 2], "this")) continue;
    const parens = is(code[i + 1], "(");
    const id = code[i + (parens ? 2 : 1)];
    if (!id?.quoted || /[\\$]/.test(id.text) || parens && !is(code[i + 3], ")")) return { kind: "unresolved" };
    if (!gradleRioId.test(id.text)) continue;
    let at = i + (parens ? 4 : 2);
    if (found.kind !== "none") return { kind: "unresolved" };
    if (is(code[at], ".") && is(code[at + 1], "version")) at++;
    if (!is(code[at], "version")) {
      if (!endOfRequest(code, at)) return { kind: "unresolved" };
      found = { kind: "versionless" };
      continue;
    }
    const wrapped = is(code[++at], "(");
    if (wrapped) at++;
    const value = code[at++];
    if (!value?.quoted || !/^\d{4}\.\d[.\w-]*$/.test(value.text)
      || wrapped && !is(code[at++], ")") || !endOfRequest(code, at)) return { kind: "unresolved" };
    found = { kind: "pinned", version: value.text };
  }
  return found;
}

function gradleRioRequest(code: readonly Token[]): Request {
  return blocks(code, "plugins").reduce<Request>((found, plugins) => request(plugins, found), { kind: "none" });
}

function indirectGradleRio(code: readonly Token[]): boolean {
  return code.some((token, i) => {
    if (is(token, "apply")) {
      const at = i + (is(code[i + 1], "(") ? 2 : 1);
      if (is(code[at], "from") && (is(code[at + 1], ":") || is(code[at + 1], "="))) return true;
    }
    if (!token.quoted) return false;
    const call = code.slice(Math.max(0, i - 4), i);
    return gradleRioId.test(token.text) && call.some((before) => is(before, "apply"))
      || /(?:^|:)GradleRIO:|\.GradleRIO\.gradle\.plugin:/.test(token.text) && call.some((before) => is(before, "classpath"));
  });
}

/** Read local requests without evaluating script imports, version catalogs or Gradle init scripts. */
export function gradleRioPin(build: string, settings = "", kotlin: { build?: boolean; settings?: boolean } = {}) {
  const buildCode = lex(build, !!kotlin.build);
  const direct = gradleRioRequest(buildCode);
  const settingsCode = lex(settings, !!kotlin.settings);
  const management = blocks(settingsCode, "pluginManagement");
  const [first] = management;
  const defaults = gradleRioRequest(first?.body ?? []);
  const unresolved = () => ({ gradleRio: null, gradleRioUnresolved: true });
  // A script applied by settings can change how Gradle resolves a literal request.
  if (direct.kind === "unresolved" || indirectGradleRio(settingsCode) || management.length > 1 || first && (!first.complete
    || first.body.some((token) => is(token, "resolutionStrategy") || is(token, "includeBuild")))) return unresolved();
  if (direct.kind === "pinned") return { gradleRio: direct.version };
  if (indirectGradleRio(buildCode) || defaults.kind === "unresolved"
    || gradleRioRequest(settingsCode).kind !== "none") return unresolved();
  if (defaults.kind === "pinned") {
    return direct.kind === "versionless" ? { gradleRio: defaults.version } : unresolved();
  }
  return { gradleRio: null };
}
