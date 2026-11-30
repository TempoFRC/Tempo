#pragma once

#include <functional>
#include <initializer_list>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "tempo/Auto.h"
#include "tempo/TempoCalibrationResult.h"
#include "tempo/MeasuredConfigs.h"

namespace tempo {

namespace detail {
class CalibrationRun;
struct CalibrationState;
struct CalibrationAccess;
}  // namespace detail

/// autos that measure the robot's own limits so routes plan with them: the
/// top speed and the acceleration at each speed, braking, how fast the robot
/// can still turn while it drives, the top turn rate and angular acceleration
/// in place, the command lag and the wheel radius. Each is an ordinary Tempo
/// `Auto` that names itself and registers with `TempoAutos` as it is made,
/// like `Setlist::named(...)`.
///
/// ```cpp
/// tempo::TempoCalibration::Routine calibrate_ = tempo::TempoCalibration::all()
///     .module_positions([this] { return drivetrain_.GetState().ModulePositions; });
/// frc2::CommandPtr calibrate_command_ = tempo::wpi::command(calibrate_);
///
/// autoChooser_.AddOption("Calibrate", calibrate_command_.get());  // a team's own chooser
/// // or: tempo::wpi::TempoAutos::chooser() lists it; or calibrate_.start() without the scheduler
/// ```
///
/// The straight drives run first, forward and back along the way the robot
/// faces at full speed, so aim it at clear floor; the routines that turn it
/// run last, and each turns it back to the heading it started at. Every drive
/// stays within half of `Routine::space(...)` either side of where the robot
/// starts. Disabling the robot stops it at once.
///
/// The configured limits do not cap the routines: they measure the robot,
/// and the limits a team states still lower the measured ones when routes
/// plan. `Routine::respect_limits()` keeps every command within the
/// configured limits instead, and marks a reading at one of them capped.
///
/// When a routine ends it prints what it measured, ending with a
/// `MeasuredConfigs` block to paste into `TempoConfig::with_measured(...)`,
/// and hands the result to `TempoLogging::calibration(...)`. With
/// `Routine::save_to_robot()` it also merges the readings into
/// `MeasuredConfigs::saved_file()`, where `MeasuredConfigs::saved()`
/// loads them. Mirrors Java
/// `com.tempo.TempoCalibration`.
class TempoCalibration {
public:
    /// the clear floor a routine assumes when none is given (m, in a line).
    static constexpr double kDefaultSpaceM = 3.0;

    /// one calibration auto: a single routine, or `all()` of them. The options
    /// chain as a Setlist's do: on a named routine each returns it by
    /// reference, on a temporary by value. A routine moves, taking its
    /// `TempoAutos` registration along, and does not copy.
    class Routine final : public Auto {
    public:
        /// the clear floor the robot has in a straight line along the way it
        /// faces, in meters; 3 m by default. The robot starts in the middle
        /// and stays within half of it either way. 2 m reads the acceleration
        /// to about half the top speed of most FRC drivetrains and estimates
        /// the rest from the drive model; 6 m reads the top speed itself.
        /// Spins need only the robot's own footprint. A space that is not
        /// finite and positive throws `std::invalid_argument`.
        ///
        /// @param meters clear floor in a line, in meters; finite and positive
        /// @return this auto, for chaining
        Routine& space(double meters) &;
        /// @copydoc space(double) &
        Routine space(double meters) && { return std::move(space(meters)); }

        /// the swerve modules' positions, for the wheel radius routine: a
        /// function answering a range of WPILib `SwerveModulePosition`s, such
        /// as a CTRE drivetrain's `GetState().ModulePositions`. Each distance
        /// is divided by the configured wheel radius; the drivetrain converted
        /// its wheel turns to meters by its own radius, so the radius read is
        /// right when the two are the same value, whatever it is.
        ///
        /// @tparam Positions a function answering a range of values with a `distance`
        /// @param positions answers each module's position
        /// @return this auto, for chaining
        template <class Positions>
        Routine& module_positions(Positions positions) & {
            return wheel_distances([positions = std::move(positions)]() {
                std::vector<double> out;
                for (const auto& p : positions()) out.push_back(meters_of(p.distance));
                return out;
            });
        }
        /// @copydoc module_positions(Positions) &
        template <class Positions>
        Routine module_positions(Positions positions) && {
            return std::move(module_positions(std::move(positions)));
        }

        /// the drive wheels' distances in meters, one per wheel, for the wheel
        /// radius routine: `module_positions(...)` for a differential drive's
        /// two sides or any drivetrain that reports meters.
        ///
        /// @param meters answers the distance each drive wheel has rolled, in meters
        /// @return this auto, for chaining
        Routine& wheel_distances(std::function<std::vector<double>()> meters) &;
        /// @copydoc wheel_distances(std::function<std::vector<double>()>) &
        Routine wheel_distances(std::function<std::vector<double>()> meters) && {
            return std::move(wheel_distances(std::move(meters)));
        }

        /// the drive wheels' total rotations in radians, one per wheel, for
        /// the wheel radius routine: a module's drive position before any
        /// conversion to meters.
        ///
        /// @param radians answers each drive wheel's total rotation, in radians
        /// @return this auto, for chaining
        Routine& wheel_positions(std::function<std::vector<double>()> radians) &;
        /// @copydoc wheel_positions(std::function<std::vector<double>()>) &
        Routine wheel_positions(std::function<std::vector<double>()> radians) && {
            return std::move(wheel_positions(std::move(radians)));
        }

        /// the fractions of the top speed the turning routine drives at; 0.25,
        /// 0.5, 0.75 and 1 by default, each lowered to the fastest the space
        /// holds. A fraction outside (0, 1] throws `std::invalid_argument`;
        /// none restores the default.
        ///
        /// @param fractions fractions of the top speed, each in (0, 1]
        /// @return this auto, for chaining
        Routine& turning_fractions(std::vector<double> fractions) &;
        /// @copydoc turning_fractions(std::vector<double>) &
        Routine turning_fractions(std::vector<double> fractions) && {
            return std::move(turning_fractions(std::move(fractions)));
        }

        /// keep every command within the configured top speed, acceleration,
        /// turn rate and angular acceleration, for a small or crowded floor. A
        /// reading at one of them is marked capped in the result: the robot
        /// may reach more. Off by default, when the routines measure the robot.
        ///
        /// @param enabled whether the commands stay within the configured limits
        /// @return this auto, for chaining
        Routine& respect_limits(bool enabled = true) &;
        /// @copydoc respect_limits(bool) &
        Routine respect_limits(bool enabled = true) && {
            return std::move(respect_limits(enabled));
        }

        /// merge each run's readings into the calibration file on the robot
        /// (`MeasuredConfigs::saved_file()`), which
        /// `MeasuredConfigs::saved()` loads. The report's config line then
        /// holds every reading in the file. Off by default, when nothing is
        /// written and the config line holds this run's readings.
        ///
        /// @param enabled whether runs write the robot's calibration file
        /// @return this auto, for chaining
        Routine& save_to_robot(bool enabled = true) &;
        /// @copydoc save_to_robot(bool) &
        Routine save_to_robot(bool enabled = true) && {
            return std::move(save_to_robot(enabled));
        }

        /// the name it is listed under.
        ///
        /// @return the auto's name, such as "Tempo Calibration: All"
        const std::string& name() const;

        /// the result of this auto's latest run, empty before one has run. A
        /// run's report, saving and result are made off the robot loop as it
        /// ends; this waits for them.
        ///
        /// @return the latest result, or empty
        std::optional<TempoCalibrationResult> result() const;

        /// schedule a fresh run with the command scheduler. Needs the WPILib
        /// adapter's `tempo::wpi::configure(...)`.
        void schedule() override;
        /// start a run: without the command scheduler, any auto or routine
        /// Tempo is running ends, interrupted, and this one starts now; every
        /// `Tempo::update()` after this runs one loop of it. With the
        /// drivetrain bound to a subsystem through
        /// `tempo::wpi::configure(..., requirements)`, it schedules the run instead.
        void start() override;
        /// whether the latest run has ended; false before the first.
        ///
        /// @return true once the latest run has ended
        bool is_finished() const override;
        /// end the latest run, interrupted.
        void cancel() override;
        /// a calibration plans nothing ahead.
        void warmup() override {}

        Routine(const Routine&) = delete;
        Routine& operator=(const Routine&) = delete;
        /// takes over another routine and its `TempoAutos` registration.
        Routine(Routine&& other) noexcept;
        /// takes over another routine and its `TempoAutos` registration,
        /// dropping this one's.
        ///
        /// @return this routine
        Routine& operator=(Routine&& other) noexcept;
        /// removes this routine from the `TempoAutos` registry, ending a run.
        ~Routine() override;

    private:
        friend class TempoCalibration;
        friend struct detail::CalibrationAccess;
        Routine(std::string name, std::vector<std::string> routines);

        /// a WPILib distance in meters: a `units::meter_t`, or a plain number.
        template <class Distance>
        static double meters_of(const Distance& distance) {
            if constexpr (requires { distance.value(); }) {
                return static_cast<double>(distance.value());
            } else {
                return static_cast<double>(distance);
            }
        }

        std::shared_ptr<detail::CalibrationState> state_;
        std::shared_ptr<detail::CalibrationRun> run_;
        // the command a scheduled start runs, made on the first one.
        std::shared_ptr<void> command_;
        // whether the latest start scheduled a command rather than running
        // the step from `Tempo::update()`.
        bool scheduled_ = false;
        bool started_ = false;
    };

    /// every routine in order: translation, command lag, turning, rotation,
    /// wheel radius. The straight drives run first, while the robot faces the
    /// floor it was aimed at. Listed as "Tempo Calibration: All".
    ///
    /// @return a new calibration auto
    static Routine all();
    /// drives forward and back that read the top speed, the acceleration at
    /// each speed and the braking deceleration. Listed as "Tempo Calibration:
    /// Translation".
    ///
    /// @return a new calibration auto
    static Routine translation();
    /// a speed ramp out and back that reads how far the drivetrain trails its
    /// commands. Listed as "Tempo Calibration: Command Lag".
    ///
    /// @return a new calibration auto
    static Routine lag();
    /// drives that read how fast the robot can still turn at each speed.
    /// Listed as "Tempo Calibration: Turning".
    ///
    /// @return a new calibration auto
    static Routine turning();
    /// spins in place that read the top turn rate and angular acceleration.
    /// Listed as "Tempo Calibration: Rotation".
    ///
    /// @return a new calibration auto
    static Routine rotation();
    /// one drive forward, held until its speed settles: the measured top
    /// speed, which replaces one `all()` estimated in a short space when it
    /// is saved. `all()` does not run it. It needs more floor than the
    /// others, about 8.5 m for a robot of 5 m/s and 10 m/s^2; in less it reads
    /// the fastest speed reached as a lower bound and reports the floor it
    /// needs. Listed as "Tempo Calibration: Top Speed".
    ///
    /// @return a new calibration auto
    static Routine top_speed();
    /// a slow spin in place that reads the wheel radius from the gyro and the
    /// wheel positions, which it needs (`Routine::module_positions(...)`).
    /// Listed as "Tempo Calibration: Wheel Radius".
    ///
    /// @return a new calibration auto
    static Routine wheel_radius();

    TempoCalibration() = delete;
};

}  // namespace tempo
