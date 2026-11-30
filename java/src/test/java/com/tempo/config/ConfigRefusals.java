package com.tempo.config;

import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import java.io.IOException;
import java.io.UncheckedIOException;
import java.nio.file.Files;
import java.nio.file.Path;

/** The shared text of a config refusal, from {@code tests/fixtures/api/configParts.json}. */
final class ConfigRefusals {

    private ConfigRefusals() {}

    /**
     * a refusal with each call and setting in its Java spelling.
     *
     * @param name the key under {@code messages}
     * @param values placeholder and value pairs for what is not a call, such as {@code missing}
     * @return the message as Java words it
     */
    static String refusal(String name, String... values) {
        JsonObject table;
        try {
            table = JsonParser.parseString(
                Files.readString(Path.of("../tests/fixtures/api/configParts.json")))
                .getAsJsonObject();
        } catch (IOException e) {
            throw new UncheckedIOException(e);
        }
        String text = table.getAsJsonObject("messages").get(name).getAsString();
        for (var call : table.getAsJsonObject("calls").getAsJsonObject("java").entrySet()) {
            text = text.replace("{" + call.getKey() + "}", call.getValue().getAsString());
        }
        for (int i = 0; i < values.length; i += 2) {
            text = text.replace("{" + values[i] + "}", values[i + 1]);
        }
        return text;
    }
}
