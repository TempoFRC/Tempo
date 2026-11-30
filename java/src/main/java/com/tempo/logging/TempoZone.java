package com.tempo.logging;

import edu.wpi.first.math.geometry.Translation2d;

/**
 * a zone the current leg's plan was made around.
 *
 * @param kind what kind of zone it is
 * @param name its name in the game pack, or {@code keepIn<i>} for a leg's keep-in region
 * @param outline its corners in order, in the field frame; a circle is drawn with 24
 */
public record TempoZone(Kind kind, String name, Translation2d[] outline) {

    /** what kind of zone a {@link TempoZone} is. */
    public enum Kind {
        /** permanent field structure. */
        OBSTACLE("obstacle"),
        /** a game pack avoid zone the route keeps out of. */
        AVOID("avoid"),
        /** an obstacle the route added. */
        CUSTOM("custom"),
        /** a region the leg's route stays inside. */
        KEEP_IN("keepIn"),
        /** terrain, an obstacle unless the leg crosses it. */
        TERRAIN("terrain");

        private final String text;

        Kind(String text) {
            this.text = text;
        }

        /** the name the {@code Zones/Names} key carries, such as {@code obstacle}. */
        @Override
        public String toString() {
            return text;
        }
    }
}
