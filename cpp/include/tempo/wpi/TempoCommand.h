#pragma once

// WPILib adapter. This header pulls in the command framework, geometry and
// NetworkTables through WpiCompat.h, which resolves the season's spelling. It
// is not part of the core `tempo` target, build it only in a robot project
// that already links wpilibc (see cpp/README.md).

#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "tempo/wpi/WpiCompat.h"
#include "tempo/wpi/Warmable.h"

#include "tempo/Composer.h"   // CommandHandle
#include "tempo/TempoAuto.h"
#include "tempo/Types.h"

namespace tempo {

namespace detail { class RouteCommandCore; }

/// runs a `TempoAuto` as a WPILib command. Drives Tempo's phase machine, runs
/// the route's hook commands, blocks on run_before/run_after, checks
/// tolerance-based completion, and starts one fail-case fallback when a
/// segment stalls or reaches its optional failure timeout. Mirrors the Java
/// `com.tempo.wpi.TempoCommand` universal watchdog policy.
///
/// the runtime factory's route is only known once it runs, so this command
/// requires `requirements` alone and schedules its hook commands on their own,
/// as a command that does not require their subsystems can do safely; they
/// end when the route ends, and a `run_on_failure` recovery outlives it. A hook
/// or recovery that requires one of `requirements` is skipped with a console
/// line. A route Setlist or Composer builds runs its hooks as part of itself
/// instead.
///
/// the drive interface is three `std::function`s so teams can wire whatever
/// method names their subsystem already has. Opaque `CommandHandle`s stored in `SegmentSpec` are
/// `wpilib::commands::Command*`.
class TempoCommand
    : public wpilib::commands::CommandHelper<wpilib::commands::Command, TempoCommand>,
      public wpi::Warmable {
public:
    /// returns the robot's current field-frame pose.
    using PoseGetter = std::function<wpilib::Pose2d()>;
    /// resets the pose estimator to a field-frame pose.
    using PoseSetter = std::function<void(const wpilib::Pose2d&)>;
    /// applies robot-relative chassis speeds; zero speeds stop the robot.
    using VelocityRunner = std::function<void(const wpilib::ChassisSpeeds&)>;
    /// builds the route runtime when the command initializes.
    using RuntimeFactory = std::function<std::unique_ptr<TempoAuto>()>;

    /// a command that builds its route from `runtimeFactory` as it initializes
    /// and drives it.
    ///
    /// @param requirements   subsystem(s) the command requires
    /// @param poseGetter     current field-frame pose each tick
    /// @param poseSetter     resets the pose estimator (called once at auto start)
    /// @param velocityRunner applies a robot-relative WPILib ChassisSpeeds command
    /// @param runtimeFactory builds the TempoAuto on initialize()
    TempoCommand(wpilib::commands::Requirements requirements, PoseGetter poseGetter,
                 PoseSetter poseSetter, VelocityRunner velocityRunner,
                 RuntimeFactory runtimeFactory);
    ~TempoCommand() override;
    TempoCommand(TempoCommand&&) noexcept;
    TempoCommand& operator=(TempoCommand&&) noexcept;

    /// start a run: adopt the runtime the warm-up built, or build one, and
    /// reset odometry where the route resets it.
    void Initialize() override;
    /// run one loop of the route: tick the core, drive the result and run the
    /// hooks due.
    void Execute() override;
    /// whether the route has finished, or its run has ended.
    ///
    /// @return true once the route is done
    bool IsFinished() override;
    /// end the run and release its runtime; an interrupted route stops the
    /// chassis.
    ///
    /// @param interrupted whether the command was interrupted before its route
    ///     finished
    void End(bool interrupted) override;

    /// Build the runtime and its plans while disabled. Does nothing when
    /// already warm and the alliance has not changed, or while running,
    /// whether scheduled or inside a larger command. Only a routine that
    /// drives from its authored start plans its
    /// first leg here; a first leg from the live pose cannot be precomputed.
    /// Every later leg whose start the route fixes is planned too, so a run
    /// driven as authored plans none of them (`warm_progress()`). The next
    /// initialize adopts the runtime, and destroying the command unused frees
    /// it. The C++ spelling of Java's `TempoCommand.warmup()`; call it from the
    /// robot's disabled loop.
    void Warmup() override;
    /// how this route's pre-planning stands: the plans its warm-up asked for,
    /// the first leg's where the route drives from its authored start and each
    /// later leg's whose start the route fixes, and how many have landed. Not
    /// ready while the runtime is still being built, while the plans are still
    /// to be asked for, or while the command runs.
    ///
    /// @return the progress; all zero and not ready before a warm-up has built
    ///     its runtime
    wpi::WarmProgress warm_progress() const override;
    /// what the run's first leg drove: `"warm-adopted plan"` where the core
    /// drove the plan the warm-up made, or `"live plan (...)"` naming why it
    /// planned from the robot's pose instead (no warmed plan, start offset
    /// beyond tolerance, clearance check failed, heading beyond tolerance, or
    /// a plan that did not fit the robot's motion). Empty until the core has
    /// decided. Mirrors Java `TempoCommand.planSource()`.
    ///
    /// @return the plan source, or empty until the core has decided
    std::optional<std::string> plan_source() const;

private:
    // the route's lifecycle, hooks, recoveries and telemetry; WPILib-free apart
    // from the callbacks and publishers it was built with.
    std::unique_ptr<detail::RouteCommandCore> core_;
};

} // namespace tempo
