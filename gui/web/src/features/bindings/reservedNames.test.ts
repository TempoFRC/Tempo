// reservedNames.generated.ts is read from Tempo's tracked API surface and from
// python3 by scripts/reserved-names.mjs. Tempo's names must match what the
// script reads now; the Python builtins must cover the local python3's, so a
// newer Python that adds a builtin asks for the file to be written again
// (node scripts/reserved-names.mjs).
import { join } from "node:path";
import { describe, expect, it } from "vitest";
import { PYTHON_BUILTIN_NAMES, TEMPO_CPP_NAMES, TEMPO_JAVA_NAMES, TEMPO_PYTHON_NAMES } from "./reservedNames.generated";
import { RESERVED_NAMES } from "./reservedNames";
import { PYTHON } from "../../test/stubToolchains";

interface Generator {
  tempoJavaNames(): string[];
  tempoPythonNames(): string[];
  tempoCppNames(): string[];
  pythonBuiltinNames(): string[];
}
const generator = () => import(/* @vite-ignore */ join(__dirname, "..", "..", "..", "scripts", "reserved-names.mjs")) as Promise<Generator>;

describe("the reserved names", () => {
  it("hold Tempo's public names exactly as the API surface lists them", async () => {
    const script = await generator();
    expect(TEMPO_JAVA_NAMES).toEqual(script.tempoJavaNames());
    expect(TEMPO_PYTHON_NAMES).toEqual(script.tempoPythonNames());
    expect(TEMPO_CPP_NAMES).toEqual(script.tempoCppNames());
  });

  it.skipIf(PYTHON == null)("hold every keyword and builtin of the local python3", async () => {
    const script = await generator();
    expect(script.pythonBuiltinNames().filter((name) => !PYTHON_BUILTIN_NAMES.includes(name))).toEqual([]);
  });

  it("hold the names the review found taken: Tempo's markers, C library macros and Windows' min and max", () => {
    for (const name of ["tempo_command", "tempo_sensor", "print", "list", "commands2"]) expect(RESERVED_NAMES.python.has(name), name).toBe(true);
    for (const name of ["errno", "assert", "NULL", "EOF", "min", "max", "units", "std", "sqrt"]) expect(RESERVED_NAMES.cpp.has(name), name).toBe(true);
    for (const name of ["class", "var", "Commands", "TempoCommand", "edu"]) expect(RESERVED_NAMES.java.has(name), name).toBe(true);
  });
});
