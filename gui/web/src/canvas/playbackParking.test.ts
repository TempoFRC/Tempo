import { describe, expect, it } from "vitest";
import { playbackRobotParked } from "./playbackParking";
import { createCommandFlashPlayer } from "./path/commandFlash";

const end = { x: 8, y: 6, headingRad: 0 };
const outlines = [{ x: 2, y: 2, headingRad: 0 }, end];

describe("playbackRobotParked", () => {
  it("parks on the outline at the auto's end once nothing cues", () => {
    expect(playbackRobotParked({ playing: false, cursorS: 4.5, totalS: 4.5, pose: end, outlines, flashAlpha: 0 })).toBe(true);
  });

  it("keeps the robot drawn while a command cue shows at the auto's last instant", () => {
    // a command after the last arrival starts at the auto's total length; playback stops on the same frame.
    const player = createCommandFlashPlayer();
    const flash = player.sample([{ startS: 4.5, endS: 4.5, color: "#ff0000" }], 4.5, false, 4.5, 1000, false, 4.48);
    expect(flash.alpha).toBeGreaterThan(0);
    expect(playbackRobotParked({ playing: false, cursorS: 4.5, totalS: 4.5, pose: end, outlines, flashAlpha: flash.alpha })).toBe(false);
  });

  it("never parks while playing or between the ends", () => {
    expect(playbackRobotParked({ playing: true, cursorS: 4.5, totalS: 4.5, pose: end, outlines, flashAlpha: 0 })).toBe(false);
    expect(playbackRobotParked({ playing: false, cursorS: 2, totalS: 4.5, pose: end, outlines, flashAlpha: 0 })).toBe(false);
  });

  it("parks only where an outline stands", () => {
    expect(playbackRobotParked({ playing: false, cursorS: 0, totalS: 4.5, pose: { x: 5, y: 5, headingRad: 0 }, outlines, flashAlpha: 0 })).toBe(false);
    expect(playbackRobotParked({ playing: false, cursorS: 0, totalS: 4.5, pose: { x: 2, y: 2, headingRad: 0 }, outlines, flashAlpha: 0 })).toBe(true);
  });
});
