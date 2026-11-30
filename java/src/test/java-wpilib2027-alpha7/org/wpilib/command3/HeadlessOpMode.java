package org.wpilib.command3;
public final class HeadlessOpMode {
    public static void install() {
        OpModeFetcher.setFetcher(new OpModeFetcher() {
            @Override long getOpModeId() { return 0; }
            @Override String getOpModeName() { return ""; }
        });
    }
}
