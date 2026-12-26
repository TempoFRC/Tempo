import { sourceMask } from "../../code/existing";

interface Statement { text: string; code: string; skeleton: string }

const MEMBER_TYPES = new Set([
  "Composer", "com.tempo.Composer", "Setlist", "com.tempo.Setlist", "com.tempo.wpi.Setlist",
]);
const DECLARATION = /^(\s*)(?:final\s+)?([A-Za-z_$][\w$]*(?:\s*\.\s*[A-Za-z_$][\w$]*)*)\s+([A-Za-z_$][\w$]*)\s*=(?!=)/;

function statements(body: string): { statements: Statement[]; trailing: string } {
  const code = sourceMask(body, "java").code;
  const result: Statement[] = [];
  const stack: string[] = [];
  let start = 0, skeleton = "";
  for (let index = 0; index < code.length; index++) {
    const char = code[index];
    if ("([{".includes(char)) {
      if (!stack.length) skeleton += char === "(" ? "()" : char;
      stack.push(char);
    } else if (")]}".includes(char)) {
      if ("([{".indexOf(stack.pop() ?? "!") !== ")]}".indexOf(char)) {
        throw new Error("Generated Java autos contain unbalanced delimiters.");
      }
    } else if (!stack.length) {
      if (char === ",") throw new Error("Generated Java auto declarations must define one field at a time.");
      skeleton += char;
      if (char === ";") {
        result.push({ text: body.slice(start, index + 1), code: code.slice(start, index + 1), skeleton });
        start = index + 1;
        skeleton = "";
      }
    }
  }
  if (stack.length || code.slice(start).trim()) throw new Error("Generated Java autos contain an incomplete statement.");
  return { statements: result, trailing: body.slice(start).trim() };
}

/** a run's footprint bound to its command, which a class runs in an instance initializer. */
const FOOTPRINT_BIND = /^\s*Tempo\s*\.\s*commands\s*\(\s*\)\s*\.\s*bind\s*\(/;

/**
 * Shapes fresh method-local generated statements; class members and initializer blocks are not inputs.
 * Footprint binds come before the fields that run their commands, in one instance initializer, which
 * Java runs in its place among the field initializers.
 */
export function javaAutoMembers(body: string): string {
  const parsed = statements(body);
  const members: string[] = [];
  const declared = new Set<string>();
  const binds: string[] = [];
  const flushBinds = () => {
    if (binds.length) members.push(`{\n${binds.map((bind) => `    ${bind.trim()}`).join("\n")}\n}`);
    binds.length = 0;
  };
  for (const statement of parsed.statements) {
    if (FOOTPRINT_BIND.test(statement.code)) { binds.push(statement.text); continue; }
    flushBinds();
    const declaration = DECLARATION.exec(statement.code);
    if (!declaration) throw new Error("Generated Java autos contain an unsupported top-level statement.");
    const type = declaration[2].replace(/\s+/g, "");
    const symbol = declaration[3];
    if (!MEMBER_TYPES.has(type) || declared.has(symbol) || !statement.text.slice(declaration[0].length, -1).trim()) {
      throw new Error(`Generated Java auto field '${symbol}' has an unsupported declaration.`);
    }
    declared.add(symbol);
    const typeStart = statement.code.indexOf(declaration[2], declaration[1].length);
    members.push(`${statement.text.slice(0, declaration[1].length)}public final ${statement.text.slice(typeStart)}`.trim());
  }
  flushBinds();
  if (parsed.trailing) members.push(parsed.trailing);
  return members.join("\n\n");
}
