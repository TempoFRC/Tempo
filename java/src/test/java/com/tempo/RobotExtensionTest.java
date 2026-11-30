package com.tempo;

import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;

class RobotExtensionTest {
    @Test
    void unionTakesPerDirectionMax() {
        assertEquals(RobotExtension.rect(0.2, 0.3, 0, 0),
            RobotExtension.front(0.2).union(RobotExtension.back(0.3)));
    }

    @Test
    void unionWithNullReturnsThis() {
        RobotExtension f = RobotExtension.front(0.2);
        assertEquals(f, f.union(null));
    }

    @Test
    void unionWithNoneIsIdentity() {
        RobotExtension f = RobotExtension.front(0.2);
        assertEquals(f, f.union(RobotExtension.none()));
        assertEquals(f, RobotExtension.none().union(f));
    }
}
