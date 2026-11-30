package com.tempo.logging;

import com.tempo.TempoAuto;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.ArrayList;
import java.util.List;
import java.util.Set;
import java.util.function.Consumer;

/**
 * the consumers {@link TempoLogging#everything(String, TempoLogSink)} writes through: each item
 * to its documented keys under the prefix. Every key is made once, here, so a loop builds no
 * string.
 */
final class SinkWiring {

    // the names TempoState's phase carries under State/Phase, in TempoAuto.Phase order.
    private static final String[] PHASES = {
        "notStarted", "preBlocking", "driving", "postBlocking", "waiting", "done", "cancelled",
        "handedOff",
    };

    private SinkWiring() {}

    /** the text {@code State/Phase} carries for {@code phase}. */
    static String phaseText(TempoAuto.Phase phase) {
        return PHASES[phase.ordinal()];
    }

    /** put the sink's consumer for each of {@code items} beside the ones in {@code wired}. */
    @SuppressWarnings({"unchecked", "rawtypes"})
    static void wire(String prefix, TempoLogSink sink, Set<TempoLogging.Item> items,
            Consumer<?>[] wired) {
        for (TempoLogging.Item item : items) {
            Consumer sinkConsumer = consumer(item, prefix + "/", sink);
            Consumer existing = wired[item.ordinal()];
            wired[item.ordinal()] = existing == null ? sinkConsumer : sinkConsumer.andThen(existing);
        }
    }

    private static Consumer<?> consumer(TempoLogging.Item item, String p, TempoLogSink sink) {
        return switch (item) {
            case POSE -> {
                String key = p + "Pose";
                yield (Consumer<Pose2d>) pose -> sink.pose(key, pose);
            }
            case PLANNED_POSE -> {
                String key = p + "PlannedPose";
                yield (Consumer<Pose2d>) pose -> sink.pose(key, pose);
            }
            case PATH -> {
                String key = p + "Path";
                yield (Consumer<Pose2d[]>) path -> sink.poses(key, path);
            }
            case TARGET -> {
                String key = p + "Target";
                yield (Consumer<Pose2d>) pose -> sink.pose(key, pose);
            }
            case ERROR -> {
                String x = p + "Error/X";
                String y = p + "Error/Y";
                String rotation = p + "Error/Rotation";
                yield (Consumer<Transform2d>) error -> {
                    sink.number(x, error.getX());
                    sink.number(y, error.getY());
                    sink.number(rotation, error.getRotation().getRadians());
                };
            }
            case SPEEDS -> speeds(p + "Speeds/", sink);
            case PLANNED_SPEEDS -> speeds(p + "PlannedSpeeds/", sink);
            case REPLANS -> {
                String count = p + "Replans/Count";
                String leg = p + "Replans/Leg";
                String reason = p + "Replans/Reason";
                String installed = p + "Replans/Installed";
                String error = p + "Replans/TrackingError";
                int[] seen = {0};
                yield (Consumer<TempoReplan>) replan -> {
                    sink.number(count, ++seen[0]);
                    sink.number(leg, replan.leg());
                    sink.text(reason, replan.reason().toString());
                    sink.flag(installed, replan.installed());
                    sink.number(error, replan.trackingErrorMeters());
                };
            }
            case CONNECTS -> {
                String count = p + "Connects/Count";
                String step = p + "Connects/Step";
                String from = p + "Connects/From";
                String to = p + "Connects/To";
                int[] seen = {0};
                yield (Consumer<TempoConnect>) connect -> {
                    sink.number(count, ++seen[0]);
                    sink.number(step, connect.step());
                    sink.pose(from, connect.from());
                    sink.pose(to, connect.to());
                };
            }
            case GIVE_UPS -> {
                String count = p + "GiveUps/Count";
                String leg = p + "GiveUps/Leg";
                String cause = p + "GiveUps/Cause";
                String pose = p + "GiveUps/Pose";
                int[] seen = {0};
                yield (Consumer<TempoGiveUp>) giveUp -> {
                    sink.number(count, ++seen[0]);
                    sink.number(leg, giveUp.leg());
                    sink.text(cause, giveUp.cause().toString());
                    if (giveUp.pose() != null) {
                        sink.pose(pose, giveUp.pose());
                    }
                };
            }
            case COMMANDS -> {
                String count = p + "Commands/Count";
                String name = p + "Commands/Name";
                String leg = p + "Commands/Leg";
                int[] seen = {0};
                yield (Consumer<TempoCommandEvent>) command -> {
                    sink.number(count, ++seen[0]);
                    sink.text(name, command.name());
                    sink.number(leg, command.leg());
                };
            }
            case ROTATION_EVENTS -> {
                String count = p + "RotationEvents/Count";
                String kind = p + "RotationEvents/Kind";
                String leg = p + "RotationEvents/Leg";
                String index = p + "RotationEvents/Index";
                String heading = p + "RotationEvents/Heading";
                int[] seen = {0};
                yield (Consumer<TempoRotationEvent>) event -> {
                    sink.number(count, ++seen[0]);
                    sink.text(kind, event.kind().toString());
                    sink.number(leg, event.leg());
                    sink.number(index, event.index());
                    sink.number(heading,
                        event.heading() == null ? Double.NaN : event.heading().getRadians());
                };
            }
            case ARRIVALS -> {
                String count = p + "Arrivals/Count";
                String leg = p + "Arrivals/Leg";
                String reached = p + "Arrivals/Reached";
                String translation = p + "Arrivals/TranslationError";
                String rotation = p + "Arrivals/RotationError";
                int[] seen = {0};
                yield (Consumer<TempoArrival>) arrival -> {
                    sink.number(count, ++seen[0]);
                    sink.number(leg, arrival.leg());
                    sink.flag(reached, arrival.reached());
                    sink.number(translation, arrival.translationErrorMeters());
                    sink.number(rotation, arrival.rotationErrorRadians());
                };
            }
            case WARNINGS -> {
                String count = p + "Warnings/Count";
                String code = p + "Warnings/Code";
                String message = p + "Warnings/Message";
                int[] seen = {0};
                yield (Consumer<TempoWarning>) warning -> {
                    sink.number(count, ++seen[0]);
                    sink.text(code, warning.code().toString());
                    sink.text(message, warning.message());
                };
            }
            case STATE -> {
                String auto = p + "State/Auto";
                String step = p + "State/Step";
                String waypoint = p + "State/Waypoint";
                String phase = p + "State/Phase";
                yield (Consumer<TempoState>) state -> {
                    sink.text(auto, state.auto());
                    sink.number(step, state.step());
                    sink.number(waypoint, state.waypoint());
                    sink.text(phase, phaseText(state.phase()));
                };
            }
            case ZONES -> zones(p + "Zones/", sink);
            case TIMING -> {
                String core = p + "Timing/CoreTick";
                String route = p + "Timing/RouteTick";
                String queued = p + "Timing/PlansQueued";
                String held = p + "Timing/HeldForPlan";
                String dropped = p + "Timing/DroppedEvents";
                yield (Consumer<TempoTiming>) timing -> {
                    sink.number(core, timing.coreTickSeconds());
                    sink.number(route, timing.routeTickSeconds());
                    sink.number(queued, timing.plansQueued());
                    sink.number(held, timing.heldForPlanSeconds());
                    sink.number(dropped, timing.droppedEvents());
                };
            }
            case PRE_PLAN -> {
                String auto = p + "PrePlan/Auto";
                String ready = p + "PrePlan/Ready";
                String plansReady = p + "PrePlan/PlansReady";
                String plansTotal = p + "PrePlan/PlansTotal";
                yield (Consumer<TempoPrePlan>) prePlan -> {
                    sink.text(auto, prePlan.auto());
                    sink.flag(ready, prePlan.ready());
                    sink.number(plansReady, prePlan.plansReady());
                    sink.number(plansTotal, prePlan.plansTotal());
                };
            }
            case CALIBRATION -> {
                String routine = p + "Calibration/Routine";
                String velocity = p + "Calibration/MaxVelocity";
                String acceleration = p + "Calibration/MaxAcceleration";
                String deceleration = p + "Calibration/MaxDeceleration";
                String angularVelocity = p + "Calibration/MaxAngularVelocity";
                String angularAcceleration = p + "Calibration/MaxAngularAcceleration";
                String lag = p + "Calibration/Lag";
                String steeringLag = p + "Calibration/SteeringLag";
                String wheelRadius = p + "Calibration/WheelRadius";
                yield (Consumer<com.tempo.TempoCalibrationResult>) result -> {
                    sink.text(routine, result.routine());
                    sink.number(velocity, result.maxVelocityMps());
                    sink.number(acceleration, result.maxAccelerationMps2());
                    sink.number(deceleration, result.maxDecelerationMps2());
                    sink.number(angularVelocity, result.maxAngularVelocityRadS());
                    sink.number(angularAcceleration, result.maxAngularAccelerationRadS2());
                    sink.number(lag, result.lagS());
                    sink.number(steeringLag, result.steeringLagS());
                    sink.number(wheelRadius, result.wheelRadiusM());
                };
            }
        };
    }

    private static Consumer<ChassisSpeeds> speeds(String p, TempoLogSink sink) {
        String vx = p + "Vx";
        String vy = p + "Vy";
        String omega = p + "Omega";
        return speeds -> {
            sink.number(vx, speeds.vxMetersPerSecond);
            sink.number(vy, speeds.vyMetersPerSecond);
            sink.number(omega, speeds.omegaRadiansPerSecond);
        };
    }

    private static final Pose2d[] NO_POSES = new Pose2d[0];

    private static Consumer<TempoZone[]> zones(String p, TempoLogSink sink) {
        String count = p + "Count";
        String names = p + "Names";
        List<String> outlineKeys = new ArrayList<>();
        int[] written = {0};
        return zones -> {
            StringBuilder joined = new StringBuilder();
            for (int i = 0; i < zones.length; i++) {
                if (i > 0) {
                    joined.append(',');
                }
                joined.append(zones[i].kind()).append(':').append(zones[i].name());
                while (outlineKeys.size() <= i) {
                    outlineKeys.add(p + outlineKeys.size());
                }
                sink.poses(outlineKeys.get(i), closedOutline(zones[i].outline()));
            }
            // the outlines of zones the last leg had and this one does not are emptied.
            for (int i = zones.length; i < written[0]; i++) {
                sink.poses(outlineKeys.get(i), NO_POSES);
            }
            written[0] = zones.length;
            sink.number(count, zones.length);
            sink.text(names, joined.toString());
        };
    }

    /** the outline as poses, its first corner repeated at the end so a line draws it closed. */
    private static Pose2d[] closedOutline(Translation2d[] outline) {
        if (outline.length == 0) {
            return NO_POSES;
        }
        Pose2d[] poses = new Pose2d[outline.length + 1];
        for (int i = 0; i < outline.length; i++) {
            poses[i] = new Pose2d(outline[i], Rotation2d.kZero);
        }
        poses[outline.length] = poses[0];
        return poses;
    }
}
