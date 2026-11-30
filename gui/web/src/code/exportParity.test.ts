// Source hashes use three-decimal numeric spelling.
// Exact numeric emission is checked by serializationPrecision.property.test.ts.
import { createHash } from "node:crypto";
import { describe, expect, it } from "vitest";
import { sourceMask } from "./existing";
import type { CodeLang } from "./types";
import { generateRoutineSource } from "./codegen";
import { PARITY_AUTOS, PARITY_LOOKUP } from "./exportParity.fixtures";

const hash = (text: string) => createHash("sha256").update(text).digest("hex").slice(0, 16);

function recordedPrecision(source: string, language: CodeLang): string {
  const code = sourceMask(source, language).code;
  const numbers = [...code.matchAll(/(?<![\w.])[+-]?(?:\d+\.\d+|\d+e[+-]?\d+)(?:e[+-]?\d+)?/gi)];
  for (const number of numbers.reverse()) {
    const rounded = String(Math.round(Number(number[0]) * 1000) / 1000);
    source = source.slice(0, number.index) + rounded + source.slice(number.index! + number[0].length);
  }
  return source;
}

const RECORDED: Readonly<Record<string, string>> = {
  "everything java 2026": "4fc8916e1f4f907c",
  "everything java 2027": "02c2467efd50f0db",
  "everything python 2026": "d76a2d0af14b1367",
  "everything python 2027": "792fce307eedc9d8",
  "everything cpp 2026": "6b480eed87d78ba1",
  "everything cpp 2027": "6aaa11d1adf5f4ba",
  "back-out-auto java 2026": "445baff5ee874245",
  "back-out-auto java 2027": "bb133e44f9ffd3a5",
  "back-out-auto python 2026": "627c37e6e4e69fb9",
  "back-out-auto python 2027": "c97f71c2e969869b",
  "back-out-auto cpp 2026": "e3674c23790ef050",
  "back-out-auto cpp 2027": "e3674c23790ef050",
  "plain java 2026": "094c23bd6cf1c529",
  "plain java 2027": "ba31e814f0dbe303",
  "plain python 2026": "61fdb73e269dbab8",
  "plain python 2027": "d7543bd89871222f",
  "plain cpp 2026": "66f32704d9a18b59",
  "plain cpp 2027": "dfdbbd86051d32c3",
  "featured-run java 2026": "a41a980f3c880e70",
  "featured-run java 2027": "1c634dd4612fbe16",
  "featured-run python 2026": "cce1292df0049519",
  "featured-run python 2027": "65e994dfbe9260cf",
  "featured-run cpp 2026": "718ec057eb8d7546",
  "featured-run cpp 2027": "718ec057eb8d7546",
  "mixed-group java 2026": "57633c21ee80c2af",
  "mixed-group java 2027": "786e2e1b067e0418",
  "mixed-group python 2026": "e57f0b40bff1df21",
  "mixed-group python 2027": "cce3d67b38dd7d3e",
  "mixed-group cpp 2026": "83b455738a450ac8",
  "mixed-group cpp 2027": "acc61516f0f7d4a9",
  "nested-runner java 2026": "9063fcb542b188fa",
  "nested-runner java 2027": "0b1546f54cad6d2c",
  "nested-runner python 2026": "13056cdeeaeef541",
  "nested-runner python 2027": "9c92e260537406f0",
  "nested-runner cpp 2026": "251982e1f6b91aa9",
  "nested-runner cpp 2027": "7203ec99c9d88b3f",
  "empty java 2026": "09fe010f2d901ed4",
  "empty java 2027": "6f7620a8bcce2bb0",
  "empty python 2026": "f676f05433be800b",
  "empty python 2027": "f676f05433be800b",
  "empty cpp 2026": "9fd54b02dc55be8a",
  "empty cpp 2027": "9fd54b02dc55be8a",
};

describe("the export of an auto with no run commands, checks or sequence groups", () => {
  for (const auto of PARITY_AUTOS) {
    for (const language of ["java", "python", "cpp"] as const) {
      for (const year of ["2026", "2027"] as const) {
        it(`is the pinned ${auto.id} source in ${language} for ${year}`, () => {
          const result = generateRoutineSource(auto, language, PARITY_LOOKUP, year);
          const text = result.ok ? result.value.source : JSON.stringify(result.issues);
          expect(hash(result.ok ? recordedPrecision(text, language) : text)).toBe(RECORDED[`${auto.id} ${language} ${year}`]);
        });
      }
    }
  }

  it("covers autos that export, not only refusals", () => {
    for (const auto of PARITY_AUTOS.filter((value) => value.id !== "empty")) {
      expect(generateRoutineSource(auto, "java", PARITY_LOOKUP).ok, auto.id).toBe(true);
    }
  });
});
