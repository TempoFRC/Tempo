package com.tempo;

import org.junit.jupiter.api.Test;

import static org.junit.jupiter.api.Assertions.*;

class FollowerGainsTest {

    @Test
    void sixDoubleAndPidConstantsFormsAreEquivalent() {
        FollowerGains terse = new FollowerGains(3.0, 0.0, 0.1, 4.0, 0.0, 0.2);
        FollowerGains explicit = new FollowerGains(
            new PIDConstants(3.0, 0.0, 0.1), new PIDConstants(4.0, 0.0, 0.2));

        assertEquals(explicit, terse);
        assertEquals(terse.translation(), new PIDConstants(3.0, 0.0, 0.1));
        assertEquals(terse.rotation(), new PIDConstants(4.0, 0.0, 0.2));
    }

    @Test
    void flatAccessorsMatchComponents() {
        FollowerGains g = new FollowerGains(
            new PIDConstants(1.0, 2.0, 3.0), new PIDConstants(4.0, 5.0, 6.0));

        assertEquals(1.0, g.kpXy());
        assertEquals(2.0, g.kiXy());
        assertEquals(3.0, g.kdXy());
        assertEquals(4.0, g.kpTheta());
        assertEquals(5.0, g.kiTheta());
        assertEquals(6.0, g.kdTheta());
    }

    @Test
    void pidConstantsConvenienceConstructors() {
        assertEquals(new PIDConstants(5.0, 0.0, 0.0), new PIDConstants(5.0));
        assertEquals(new PIDConstants(5.0, 0.0, 0.1), new PIDConstants(5.0, 0.1));
    }

    @Test
    void defaultsGains() {
        FollowerGains g = FollowerGains.defaults();
        assertEquals(8.0, g.kpXy());
        assertEquals(0.0, g.kdXy());
        assertEquals(6.0, g.kpTheta());
        assertEquals(0.0, g.kdTheta());
    }

    @Test
    void nullComponentsRejected() {
        assertThrows(NullPointerException.class,
            () -> new FollowerGains(null, new PIDConstants(1.0)));
        assertThrows(NullPointerException.class,
            () -> new FollowerGains(new PIDConstants(1.0), null));
    }
}
