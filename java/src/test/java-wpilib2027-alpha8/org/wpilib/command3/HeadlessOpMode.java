package org.wpilib.command3;
public final class HeadlessOpMode {
    public static void install() {
        RobotStateFetcher.setFetcher(new RobotStateFetcher() {
            @Override long getOpModeId() { return 0; }
            @Override String getOpModeName() { return ""; }
            @Override org.wpilib.hardware.hal.RobotMode getRobotMode() {
                return org.wpilib.hardware.hal.RobotMode.AUTONOMOUS;
            }
            // alpha-8's scheduler refuses a command that requires a mechanism not
            // controllable while disabled, so the headless robot reports enabled.
            @Override boolean isEnabled() { return true; }
        });
    }
}
