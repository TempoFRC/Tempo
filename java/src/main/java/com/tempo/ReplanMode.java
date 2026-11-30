package com.tempo;

/**
 * Where a mid-leg replan heads after the robot is pushed off its leg's path
 * (off the path, behind schedule, or relocalized); set with
 * {@link ReplanSettings#mode(ReplanMode)} or
 * {@link com.tempo.config.ReplanningConfigs#mode(ReplanMode)}.
 *
 * <ul>
 *   <li>{@link #REJOIN_PATH}: back onto the planned path at the nearest point
 *       ahead of where the robot fell behind, then along it with its headings,
 *       so a path shaped on purpose (a sweep over game pieces) is still driven.
 *       When no clear way back exists, the robot drives a new path to the leg's
 *       end and Tempo logs the {@code rejoin} warning. The default.</li>
 *   <li>{@link #NEW_PATH}: a new path from where the robot is to the leg's end,
 *       which drops any stretch of the planned path not yet driven.</li>
 * </ul>
 *
 * <p>Replans for a crossing, and the plan that replaces a long leg's opening,
 * plan a fresh path in either mode.
 */
public enum ReplanMode {
    /** back onto the planned path ahead, then along it; a new path to the leg's end when no clear way back exists. The default. */
    REJOIN_PATH,
    /** a new path from where the robot is to the leg's end. */
    NEW_PATH;

    /**
     * Native code in {@code CReplanSettings.mode}: 0 = rejoin, 1 = new path.
     *
     * @return 0 for {@link #REJOIN_PATH}, 1 for {@link #NEW_PATH}
     */
    public byte code() {
        return this == NEW_PATH ? (byte) 1 : (byte) 0;
    }
}
