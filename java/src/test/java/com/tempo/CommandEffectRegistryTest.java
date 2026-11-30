package com.tempo;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;

class CommandEffectRegistryTest {
    @AfterEach
    void clearRegistries() {
        Tempo.extensions().clear();
        Tempo.commands().clear();
    }

    @Test
    void effectFactoriesCarryKindAndTarget() {
        CommandEffect set = CommandEffect.set(RobotExtension.front(0.2));
        assertEquals(CommandEffect.Kind.SET, set.kind());
        assertEquals(RobotExtension.front(0.2), set.inlineExtension());
        assertNull(set.extensionName());

        CommandEffect named = CommandEffect.whileRunning("Front intake");
        assertEquals(CommandEffect.Kind.WHILE_RUNNING, named.kind());
        assertEquals("Front intake", named.extensionName());
        assertNull(named.inlineExtension());

        assertEquals(CommandEffect.Kind.CLEAR, CommandEffect.clear().kind());
        assertEquals(CommandEffect.Kind.NONE, CommandEffect.none().kind());
    }

    @Test
    void boundCommandResolvesNamedAndInlineEffects() {
        Tempo.extensions().define("Front intake", RobotExtension.front(0.2));
        Command deploy = Commands.none();
        Command retract = Commands.none();
        Command run = Commands.none();
        Tempo.commands()
            .bind("intake.deploy", deploy, CommandEffect.set("Front intake"))
            .bind("intake.retract", retract, CommandEffect.clear())
            .bind("intake.run", run, CommandEffect.whileRunning(RobotExtension.front(0.2)));

        CommandRegistry.ResolvedEffect d = Tempo.commands().effectFor(deploy);
        assertEquals(CommandEffect.Kind.SET, d.kind());
        assertEquals(RobotExtension.front(0.2), d.ext());

        assertEquals(CommandEffect.Kind.CLEAR, Tempo.commands().effectFor(retract).kind());
        assertNull(Tempo.commands().effectFor(retract).ext());

        assertEquals(CommandEffect.Kind.WHILE_RUNNING, Tempo.commands().effectFor(run).kind());
        assertEquals(RobotExtension.front(0.2), Tempo.commands().effectFor(run).ext());

        assertNull(Tempo.commands().effectFor(Commands.none()), "unbound command has no effect");
        assertEquals(deploy, Tempo.commands().get("intake.deploy"));
    }

    @Test
    void noneEffectIsDroppedAndDanglingNameResolvesToNone() {
        Command plain = Commands.none();
        Tempo.commands().bind("plain", plain, CommandEffect.none());
        assertNull(Tempo.commands().effectFor(plain), "NONE effect yields no ResolvedEffect");

        Command dangling = Commands.none();
        Tempo.commands().bind("d", dangling, CommandEffect.set("Missing"));
        assertEquals(RobotExtension.none(), Tempo.commands().effectFor(dangling).ext(),
            "dangling name contributes no footprint");
    }

    @Test
    void bindBeforeDefineResolvesAtEffectForTime() {
        // bind before defining the extension; lazy resolution must pick it up at effectFor() time.
        Command deploy = Commands.none();
        Tempo.commands().bind("intake.deploy", deploy, CommandEffect.set("Front"));
        // at this point "Front" is not yet defined; with eager resolution this would yield none().
        Tempo.extensions().define("Front", RobotExtension.front(0.2));
        // Lazy resolution now finds the extension defined after the bind.
        CommandRegistry.ResolvedEffect r = Tempo.commands().effectFor(deploy);
        assertNotNull(r, "bound command must have a ResolvedEffect");
        assertEquals(CommandEffect.Kind.SET, r.kind());
        assertEquals(RobotExtension.front(0.2), r.ext(),
            "bind() before define() resolves at effectFor() time");
    }
}
