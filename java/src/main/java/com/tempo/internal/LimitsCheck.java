package com.tempo.internal;

import java.util.List;

/**
 * the console line a route prints as it freezes when a leg asks for more than the robot's
 * {@code Speed.FULL}: a velocity, acceleration or centripetal acceleration limit the drivetrain
 * cannot deliver, which the core lowers to {@code Speed.FULL}'s.
 *
 * <p>{@code tests/fixtures/api/limitsAboveFull.json} holds the wording and its cases for Java,
 * Python and C++.
 */
public final class LimitsCheck {

    private LimitsCheck() {}

    /**
     * the line for a route named {@code routeName} (null when unnamed) whose legs have the
     * {velocity, acceleration, centripetal} limits {@code legs}, against {@code full}; null when
     * no leg exceeds it.
     */
    public static String line(String routeName, double[] full, List<double[]> legs) {
        var request = new com.google.gson.JsonObject();
        request.addProperty("op", "limits");
        request.addProperty("route", routeName);
        request.add("full", AuthoringQuery.numbers(full));
        var values = new com.google.gson.JsonArray();
        for (double[] leg : legs) values.add(AuthoringQuery.numbers(leg));
        request.add("legs", values);
        var result = AuthoringQuery.call(request, null);
        return result.isJsonNull() ? null : result.getAsString();
    }
}
