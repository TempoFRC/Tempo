package com.tempo.logging;

import edu.wpi.first.math.geometry.Rotation2d;

/**
 * a rotation rule took over the robot's heading.
 *
 * @param leg the leg, counting from 0
 * @param kind the kind of rule
 * @param index which of the leg's rules of that kind, counting from 0
 * @param heading the heading it commanded first, or null where none resolved
 */
public record TempoRotationEvent(int leg, Kind kind, int index, Rotation2d heading) {

    /** the kind of rotation rule. */
    public enum Kind {
        /** a leg's aim. */
        AIM("aim");

        private final String text;

        Kind(String text) {
            this.text = text;
        }

        /** the name the {@code RotationEvents/Kind} key carries, such as {@code aim}. */
        @Override
        public String toString() {
            return text;
        }
    }
}
