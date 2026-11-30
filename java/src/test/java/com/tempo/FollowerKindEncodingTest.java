package com.tempo;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertSame;

import java.util.Map;
import org.junit.jupiter.api.Test;

/** Native drivetrain codes are independent of Java enum ordinals. */
class FollowerKindEncodingTest {
    @Test
    void kindCodeMatchesNativeMapping() {
        var expected = Map.of(Control.Base.TRAJECTORY, (byte) 0,
            Control.Base.DIFFERENTIAL, (byte) 2);
        assertEquals(expected.keySet(), java.util.Set.of(Control.Base.values()));
        for (var entry : expected.entrySet()) {
            Control control = Control.ofBase(entry.getKey(), 0.0, 0.6);
            assertSame(entry.getKey(), control.base());
            assertEquals(entry.getValue(), control.kindCode());
        }
    }
}
