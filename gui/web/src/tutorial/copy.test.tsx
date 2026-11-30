import { expect, it } from "vitest";
import { LESSONS } from "./lessons";

it("contains eighteen independently accessible lessons", () => {
  expect(LESSONS).toHaveLength(18);
  expect(new Set(LESSONS.map((lesson) => lesson.id)).size).toBe(18);
});
it.each(LESSONS)("keeps $title to single actions and at most 25 words per step", (lesson) => {
  expect(new Set(lesson.steps.map((step) => step.id)).size).toBe(lesson.steps.length);
  expect(lesson.steps.at(-1)?.action.kind).toBe("wrap");
  for (const [index, step] of lesson.steps.entries()) {
    const prose = `${step.goal} ${step.why}`.trim();
    expect(prose.split(/\s+/).length, `${lesson.id}/${step.id}: ${prose}`).toBeLessThanOrEqual(25);
    expect(prose).not.toMatch(/[\u2014]|\b(?:you|your|amazing|awesome|seamless|magical)\b|\bnot\b[^.!?]*\bbut\b/i);
    expect(step.goal).not.toMatch(/\n|, then| and (?:click|enter|press|play|choose|set)| then /i);
    expect(step.check).not.toBe("review");
    if (index < lesson.steps.length - 1) expect(step.action.kind).not.toBe("wrap");
    expect(step.target).toBeTruthy();
  }
});
