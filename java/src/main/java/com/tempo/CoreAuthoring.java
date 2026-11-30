package com.tempo;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.tempo.internal.AuthoringQuery;
import com.tempo.internal.CorePose;
import java.util.List;
import java.util.OptionalDouble;

/** Authoring metadata and exception mapping for the core's freeze checks. */
final class CoreAuthoring {
    private CoreAuthoring() {}

    static JsonArray numbers(double... values) {
        return AuthoringQuery.numbers(values);
    }

    static JsonArray legs(List<Composer.SegmentSpec> specs, List<boolean[]> requests) {
        JsonArray out = new JsonArray();
        for (int i = 0; i < specs.size(); i++) {
            Composer.SegmentSpec spec = specs.get(i);
            var heading = spec.rotation();
            JsonObject leg = new JsonObject();
            JsonObject rotation = new JsonObject();
            rotation.add("startHeadingRad", numbers(heading.startHeadingRad).get(0));
            rotation.addProperty("faceTravel", heading.faceTravel);
            JsonArray keys = new JsonArray();
            for (var key : heading.keyframes) {
                keys.add(numbers(key.atFraction(), key.angleRad()));
            }
            rotation.add("keyframes", keys);
            leg.add("rotation", rotation);
            JsonArray markers = new JsonArray();
            for (var marker : heading.rotationLocks) {
                JsonObject item = new JsonObject();
                item.addProperty("kind", marker.key() ? "key" : "lock");
                item.addProperty("at", marker.atFraction());
                markers.add(item);
            }
            leg.add("rotationLocks", markers);
            leg.addProperty("hasAim", !spec.aims().isEmpty());
            leg.addProperty("suppliedTarget", spec.targetSupplier() != null);
            leg.addProperty("differential", spec.followMode() != null && spec.followMode().isHeadingCoupled());
            leg.addProperty("trackM", spec.followMode() == null ? 0 : spec.followMode().trackM());
            leg.addProperty("arriveWith", spec.arriveWith() != null);
            leg.addProperty("incomingSpeed", spec.junctionFromPrevious() instanceof Junction.Smooth smooth
                ? smooth.velocityFraction() : 0);
            leg.addProperty("waypointHeading", !heading.keyframes.isEmpty());
            if (requests != null) {
                leg.addProperty("rotationRequested", requests.get(i)[0]);
                leg.addProperty("aimRequested", requests.get(i)[1]);
            }
            leg.add("target", numbers(spec.target().xM(), spec.target().yM()));
            JsonArray crossings = new JsonArray();
            for (var crossing : spec.crossings()) crossings.add(crossing.id());
            leg.add("crossings", crossings);
            out.add(leg);
        }
        return out;
    }

    static JsonObject check(JsonObject request) {
        return AuthoringQuery.call(request, Tempo.isReady() ? Tempo.pack().handle() : null).getAsJsonObject();
    }

    static OptionalDouble exitHeading(List<Composer.SegmentSpec> specs) {
        JsonObject request = new JsonObject();
        request.addProperty("op", "headings");
        request.add("legs", legs(specs, null));
        return heading(check(request));
    }

    /** the fixed exit heading; mecanum free headings are chosen by the planner. */
    static OptionalDouble endpointHeading(List<Composer.SegmentSpec> specs, boolean resetsStart) {
        JsonArray authored = legs(specs, null);
        for (int i = 0; i < specs.size(); ++i) {
            var spec = specs.get(i);
            var rotation = spec.rotation();
            boolean free = rotation.freeHeading && (Tempo.config().mecanum() != null
                || (i == 0 && !resetsStart));
            boolean travel = rotation.keyframes.isEmpty() && (rotation.faceTravel
                || spec.followMode().resolvedBase(Tempo.config().isDifferential())
                    == Control.Base.DIFFERENTIAL || !spec.crossings().isEmpty());
            if (free || travel || spec.targetSupplier() != null || !spec.aims().isEmpty()
                    || spec.arriveWith() != null || spec.until() != null) {
                // an unknown exit carries through holds until a fixed rotation target
                JsonObject leg = authored.get(i).getAsJsonObject();
                leg.addProperty("hasAim", true);
                leg.addProperty("differential", false);
                leg.getAsJsonObject("rotation").addProperty("faceTravel", false);
                leg.getAsJsonObject("rotation").add("keyframes", new JsonArray());
            }
        }
        JsonObject request = new JsonObject();
        request.addProperty("op", "headings");
        request.add("legs", authored);
        return heading(check(request));
    }

    static OptionalDouble validate(CorePose start, Bias startBias, boolean live, boolean reset,
            List<Composer.SegmentSpec> specs, List<boolean[]> requests) {
        JsonObject request = new JsonObject();
        request.addProperty("op", "route");
        if (start != null) request.add("start", numbers(start.xM(), start.yM()));
        if (startBias != null) {
            double[] v = startBias.vector();
            request.add("startBias", numbers(v[0], v[1]));
        }
        request.addProperty("liveStart", live);
        request.addProperty("reset", reset);
        request.addProperty("trackM", Tempo.isReady() ? Tempo.config().trackWidthM() : 0);
        request.addProperty("radius", Tempo.isReady() ? Tempo.config().footprint().circumradiusM() : 0);
        request.add("legs", legs(specs, requests));
        return heading(check(request));
    }

    private static OptionalDouble heading(JsonObject result) {
        JsonElement value = result.get("exitHeading");
        return value.isJsonNull() ? OptionalDouble.empty() : OptionalDouble.of(value.getAsDouble());
    }

    static JsonObject connector(CorePose start, CorePose entry, boolean free,
            TrajectoryConstraints limits) {
        JsonObject request = new JsonObject();
        request.addProperty("op", "connector");
        request.add("route", new JsonObject());
        request.add("start", numbers(start.xM(), start.yM(), start.headingRad()));
        request.add("entry", numbers(entry.xM(), entry.yM(), entry.headingRad()));
        request.addProperty("freeHeading", free);
        request.addProperty("differential", Control.standard().isHeadingCoupled());
        request.addProperty("trackM", Tempo.config().trackWidthM());
        request.addProperty("radius", Tempo.config().footprint().circumradiusM());
        request.add("constraints", numbers(limits.maxVelocityMps(), limits.maxAccelerationMps2(),
            limits.maxCentripetalMps2(), limits.startVelocityMps(), limits.endVelocityMps(),
            limits.maxSteerRateRadps(), limits.maxAngularVelocityRadS(), limits.maxAngularAccelerationRadS2()));
        return check(request);
    }

    /**
     * a connecting drive's one leg from the values {@code tempo_route_connector_v1} writes:
     * target x, y, the eight limits, the heading it starts on and the heading it arrives on,
     * NaN where it arrives on none.
     */
    static Composer.SegmentSpec connectorLeg(double[] leg) {
        boolean free = Double.isNaN(leg[11]);
        List<com.tempo.internal.HeadingSpec.Keyframe> keys = free ? List.of()
            : List.of(new com.tempo.internal.HeadingSpec.Keyframe(1.0, leg[11], null));
        return new Composer.SegmentSpec(
            new com.tempo.internal.Point2d(leg[0], leg[1]),
            new TrajectoryConstraints(leg[2], leg[3], leg[4], leg[5], leg[6], leg[7], leg[8],
                leg[9]),
            new com.tempo.internal.HeadingSpec(leg[10], false, keys, List.of(), free),
            null, List.of(), List.of(), List.of(), List.of(), null, null, null, null, null,
            List.of(), Control.standard(), null, null, CurveStyle.SMOOTH, List.of(),
            RobotExtension.none(), null, List.of(), null, null, null);
    }
}
