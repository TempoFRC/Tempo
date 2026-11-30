// whether the auto's playback robot steps aside for a robot outline drawn
// where it stands. Stopped at the auto's start or end, the playback robot
// would cover that outline's route color with its own, so it is not drawn
// there. A command cue still showing keeps it drawn: the cue is painted on the
// robot, and a command that runs as the auto ends (one after the last
// arrival) cues at the last instant.

interface Pose { x: number; y: number; headingRad: number }

export const SAME_PLACE_M = 0.02, SAME_HEADING_RAD = 0.02;

export function playbackRobotParked({ playing, cursorS, totalS, pose, outlines, flashAlpha }: {
  playing: boolean; cursorS: number; totalS: number; pose: Pose | null; outlines: readonly Pose[]; flashAlpha: number;
}): boolean {
  if (playing || pose == null || flashAlpha > 0) return false;
  if (cursorS > 0 && cursorS < totalS) return false;
  return outlines.some((o) => Math.hypot(pose.x - o.x, pose.y - o.y) < SAME_PLACE_M
    && Math.abs(Math.atan2(Math.sin(pose.headingRad - o.headingRad), Math.cos(pose.headingRad - o.headingRad))) < SAME_HEADING_RAD);
}
