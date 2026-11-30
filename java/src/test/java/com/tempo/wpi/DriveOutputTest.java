package com.tempo.wpi;

import static org.junit.jupiter.api.Assertions.*;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import org.junit.jupiter.api.Test;

class DriveOutputTest {
    @Test
    void recordsTheInputBeforeTheConsumerMutatesIt() {
        DriveOutput output = DriveOutput.wrap(command -> {
            command.vxMetersPerSecond = 99.0;
            command.vyMetersPerSecond = 98.0;
            command.omegaRadiansPerSecond = 97.0;
        });
        assertNull(output.last());
        output.accept(new ChassisSpeeds(-0.0, 2.0, 3.0));
        ChassisSpeeds last = output.last();
        assertEquals(Double.doubleToRawLongBits(-0.0),
            Double.doubleToRawLongBits(last.vxMetersPerSecond));
        assertEquals(2.0, last.vyMetersPerSecond);
        assertEquals(3.0, last.omegaRadiansPerSecond);
        last.vyMetersPerSecond = 100.0;
        assertEquals(2.0, output.last().vyMetersPerSecond);
    }

    @Test
    void aRefusedWriteKeepsThePreviousSnapshot() {
        DriveOutput output = DriveOutput.wrap(command -> {
            if (command.vxMetersPerSecond == 2.0) throw new IllegalStateException("refused");
        });
        output.accept(new ChassisSpeeds(1.0, 2.0, 3.0));
        assertThrows(IllegalStateException.class,
            () -> output.accept(new ChassisSpeeds(2.0, 4.0, 6.0)));
        assertEquals(1.0, output.last().vxMetersPerSecond);
        assertEquals(2.0, output.last().vyMetersPerSecond);
        assertEquals(3.0, output.last().omegaRadiansPerSecond);
    }

    @Test
    void aReentrantWriteCommitsInReturnOrder() {
        DriveOutput[] output = new DriveOutput[1];
        output[0] = DriveOutput.wrap(command -> {
            if (command.vxMetersPerSecond == 1.0) {
                assertNull(output[0].last());
                output[0].accept(new ChassisSpeeds(2.0, 4.0, 6.0));
                assertEquals(2.0, output[0].last().vxMetersPerSecond);
            }
        });
        output[0].accept(new ChassisSpeeds(1.0, 2.0, 3.0));
        assertEquals(1.0, output[0].last().vxMetersPerSecond);
    }
}
