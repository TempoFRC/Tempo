import { expect, test } from "vitest";
import { nextMark, previousMark, steadyNumber } from "./playbackMarks";

const marks = [0, 1.5, 4.2, 6];

test("next steps to the first waypoint time after the playhead, and stops at the last", () => {
  expect(nextMark(marks, 0)).toBe(1.5);
  expect(nextMark(marks, 1.5)).toBe(4.2);
  expect(nextMark(marks, 2)).toBe(4.2);
  expect(nextMark(marks, 6)).toBeNull();
});

test("previous steps back past a waypoint the playhead only just left", () => {
  expect(previousMark(marks, 5)).toBe(4.2);
  expect(previousMark(marks, 4.3)).toBe(1.5);
  expect(previousMark(marks, 4.2)).toBe(1.5);
  expect(previousMark(marks, 0.1)).toBeNull();
  expect(previousMark(marks, 0)).toBeNull();
});

test("a steady number keeps one width and its decimals as the value changes", () => {
  const widths = [0, 0.5, 1.25, 9.999, 12.3456].map((value) => steadyNumber(value, 3, 15).width);
  expect(new Set(widths)).toEqual(new Set([6]));
  expect(steadyNumber(1.2, 3, 15).text).toBe("1.200");
  expect(steadyNumber(12.3456, 3, 15).text).toBe("12.346");
});

test("a signed steady number keeps a place for the sign and never shows minus zero", () => {
  expect(steadyNumber(-1.5, 3, 99, true)).toEqual({ text: "-1.500", width: 7 });
  expect(steadyNumber(1.5, 3, 99, true)).toEqual({ text: "1.500", width: 7 });
  expect(steadyNumber(-0.0001, 3, 99, true).text).toBe("0.000");
});
