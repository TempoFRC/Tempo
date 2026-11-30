package com.tempo.config;

/** the four corners of the robot, named in the robot frame ({@code +X} forward, {@code +Y} left). */
public enum Corner {
    /** the front-left corner (+X, +Y). */
    FRONT_LEFT,
    /** the front-right corner (+X, -Y). */
    FRONT_RIGHT,
    /** the back-left corner (-X, +Y). */
    BACK_LEFT,
    /** the back-right corner (-X, -Y). */
    BACK_RIGHT
}
