package com.tempo.wpi;

import java.util.List;
import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;

/** a command that yields {@code loops} times; alpha-7's commands have no exit callback. */
final class CommandsV3TestExits {
    static final boolean EXITS = false;

    private CommandsV3TestExits() {}

    static Command looping(String name, int loops, Runnable onExit, Mechanism... requirements) {
        return Command.requiring(List.of(requirements)).executing(co -> {
            for (int i = 0; i < loops; i++) co.yield();
        }).named(name);
    }
}
