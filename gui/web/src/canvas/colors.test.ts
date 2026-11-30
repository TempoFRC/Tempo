import { speedColor, speedColorNorm } from "./colors";

test("the speed gradient passes through its authored stops", () => {
  expect(speedColorNorm(0)).toBe("#cf6679");
  expect(speedColorNorm(0.4)).toBe("#e8834a");
  expect(speedColorNorm(0.7)).toBe("#ffc544");
  expect(speedColorNorm(1)).toBe("#4caf7d");
  expect(speedColorNorm(0.2)).toBe("#dc7562");
});

test("colours interpolate linearly between adjacent stops", () => {
  expect(speedColorNorm(0.55)).toBe("#f4a447");
  expect(speedColorNorm(0.85)).toBe("#a6ba61");
  const red = (u: number) => parseInt(speedColorNorm(u).slice(1, 3), 16);
  expect(red(0)).toBeLessThan(red(0.4));
  expect(red(0.4)).toBeLessThan(red(0.7));
  expect(red(1)).toBeLessThan(red(0.7));
});

test("speedColor scales by the maximum and clamps out-of-range input", () => {
  expect(speedColor(2, 4)).toBe(speedColorNorm(0.5));
  expect(speedColor(-5, 4)).toBe(speedColorNorm(0));
  expect(speedColor(99, 4)).toBe(speedColorNorm(1));
  expect(speedColor(3, 0)).toBe(speedColorNorm(0));
  expect(speedColorNorm(NaN)).toBe(speedColorNorm(0));
});
