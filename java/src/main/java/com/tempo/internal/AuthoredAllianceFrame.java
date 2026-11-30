package com.tempo.internal;

import com.tempo.Alliance;

/** the common frame of mixed-origin routes when the live alliance is neutral. */
public final class AuthoredAllianceFrame {
    private Alliance first;
    private boolean blue;
    private boolean red;

    public void addPath(Alliance origin) {
        if (origin == null) return;
        if (first == null) first = origin;
        blue |= origin == Alliance.BLUE;
        red |= origin == Alliance.RED;
    }

    public Alliance fallback() { return blue && red ? first : null; }
}
