package com.tempo.wpi;

import java.util.List;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;

/** a command that yields {@code loops} times and runs {@code onExit} through alpha-8's whenExited. */
final class CommandsV3TestExits {
    static final boolean EXITS = true;

    private CommandsV3TestExits() {}

    static Command looping(String name, int loops, Runnable onExit, Mechanism... requirements) {
        return Command.requiring(List.of(requirements)).executing(co -> {
            for (int i = 0; i < loops; i++) co.yield();
        }).whenExited(onExit).named(name);
    }
}
