package com.tempo.internal;

import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import com.tempo.logging.TempoWarning;
import java.util.EnumSet;
import java.util.Set;

/**
 * which Tempo console lines print. The core drops its own lines by the same settings; the
 * lines the binding prints check {@link #quiet()}. Fatal errors and the start-up refusals
 * print regardless.
 */
public final class ConsoleSettings {
    private static volatile boolean quiet;
    private static final Set<TempoWarning.Code> SILENCED = EnumSet.noneOf(TempoWarning.Code.class);
    private static volatile com.google.gson.JsonElement coreAnswer;

    private ConsoleSettings() {}

    /** whether every console line but a fatal one is dropped. */
    public static boolean quiet() {
        return quiet;
    }

    /** whether the console lines of warnings with {@code code} are dropped. */
    public static synchronized boolean silenced(TempoWarning.Code code) {
        return SILENCED.contains(code);
    }

    /** drop, or print again, every console line but a fatal one. */
    public static synchronized void setQuiet(boolean silence) {
        quiet = silence;
        tellCore();
    }

    /** drop, or print again, the console lines of warnings with {@code code}. */
    public static synchronized void setSilenced(TempoWarning.Code code, boolean silence) {
        if (silence) SILENCED.add(code);
        else SILENCED.remove(code);
        tellCore();
    }

    private static void tellCore() {
        var request = new JsonObject();
        request.addProperty("op", "console");
        request.addProperty("quiet", quiet);
        var codes = new JsonArray();
        for (TempoWarning.Code code : SILENCED) codes.add(code.toString());
        request.add("silenced", codes);
        coreAnswer = AuthoringQuery.call(request, null);
    }

    /** the settings the core answered it holds, after the last change; null before one. */
    public static com.google.gson.JsonElement coreSettings() {
        return coreAnswer;
    }
}
