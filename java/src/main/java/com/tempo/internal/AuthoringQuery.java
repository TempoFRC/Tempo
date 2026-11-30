package com.tempo.internal;

import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParser;
import com.sun.jna.Pointer;
import java.nio.charset.StandardCharsets;

/** Owned JSON results for configuration, freeze and Setlist joins. */
public final class AuthoringQuery {
    private AuthoringQuery() {}

    public static com.google.gson.JsonArray numbers(double... values) {
        var out = new com.google.gson.JsonArray();
        for (double value : values) {
            if (Double.isFinite(value)) out.add(value);
            else out.add(Double.toString(value));
        }
        return out;
    }

    public static double scalar(String operation, String[] names, double... values) {
        var request = new JsonObject();
        request.addProperty("op", operation);
        var numbers = numbers(values);
        for (int i = 0; i < names.length; i++) request.add(names[i], numbers.get(i));
        return call(request, null).getAsDouble();
    }

    private static void coordinateText(JsonObject object, String source, String destination) {
        if (!object.has(source) || object.get(source).isJsonNull()) return;
        var text = new com.google.gson.JsonArray();
        for (var value : object.getAsJsonArray(source)) text.add(value.getAsString());
        object.add(destination, text);
    }

    public static JsonElement call(JsonObject request, Pointer pack) {
        request.addProperty("language", "java");
        // Coordinate strings retain Double.toString spelling across JSON parsing.
        switch (request.get("op").getAsString()) {
            case "bounds" -> coordinateText(request, "point", "point");
            case "route" -> {
                coordinateText(request, "start", "start");
                for (var leg : request.getAsJsonArray("legs")) {
                    coordinateText(leg.getAsJsonObject(), "target", "target");
                }
            }
            case "connector" -> coordinateText(request, "start", "startText");
            default -> { }
        }
        byte[] bytes = request.toString().getBytes(StandardCharsets.UTF_8);
        Pointer answer = TempoNative.INSTANCE.tempo_authoring_query_v1(pack, bytes, bytes.length);
        if (answer == null) {
            throw new IllegalStateException(TempoNative.INSTANCE.tempo_last_error());
        }
        try {
            JsonElement result = JsonParser.parseString(answer.getString(0, StandardCharsets.UTF_8.name()));
            if (result.isJsonObject() && result.getAsJsonObject().has("problems")) {
                for (var entry : result.getAsJsonObject().getAsJsonArray("problems")) {
                    var problem = entry.getAsJsonObject();
                    String message = problem.get("message").getAsString();
                    switch (problem.get("code").getAsString()) {
                        case "argument" -> throw new IllegalArgumentException(message);
                        case "pack" -> throw new com.tempo.TempoException(message);
                        case "state", "missing_start", "empty_route", "missing_track_width" ->
                            throw new IllegalStateException(message);
                        default -> throw new IllegalStateException("unknown authoring code: " + problem.get("code"));
                    }
                }
            }
            return result;
        } finally {
            TempoNative.INSTANCE.tempo_authoring_free_v1(answer);
        }
    }
}
