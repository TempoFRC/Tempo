#include "subsystems/CommandSwerveDrivetrain.hpp"
#include "tempo/Tempo.h"
#include "tempo/wpi/Setlist.h"
#include "wpi/driverstation/MatchState.hpp"
#include "wpi/driverstation/RobotState.hpp"
#include "wpi/system/RobotController.hpp"

using namespace subsystems;

void CommandSwerveDrivetrain::RegisterAlerts()
{
    /* register alerts for all the devices in the drivetrain */
    for (auto const &module : GetModules()) {
        deviceAlerts.WithAlertable(module->GetDriveMotor())
            .WithAlertable(module->GetSteerMotor())
            .WithAlertable(module->GetEncoder());
    }
    deviceAlerts.WithAlertable(GetPigeon2());
}

void CommandSwerveDrivetrain::ConfigureTempo()
{
    auto const config = tempo::TempoConfig{}
        .with_module(tempo::ModuleConfigs{}
            .wheel_radius(TunerConstants::FrontLeft.WheelRadius)
            .top_speed(TunerConstants::kSpeedAt12Volts)
            .cof(1.6)
            .motor(tempo::DcMotor::kraken_x60_foc())
            .ratio(TunerConstants::FrontLeft.DriveMotorGearRatio)
            .stator_current_limit(TunerConstants::FrontLeft.SlipCurrent)
            .supply_current_limit(TunerConstants::FrontLeft.DriveMotorInitialConfigs.CurrentLimits.SupplyCurrentLimit))
        .with_module_offsets(GetModuleLocations())
        .with_mass(61_kg)
        // Robot size with bumpers
        .with_footprint(tempo::RobotFootprint::rectangle(0.762_m, 0.762_m));

    tempo::wpi::configure(
        // Supplier of current robot pose
        [this] { return GetState().Pose; },
        // Consumer for seeding pose against auto
        [this](wpi::math::Pose2d const &pose) { ResetPose(pose); },
        // Supplier of current robot velocity
        [this] { return GetState().Velocity; },
        // Consumer of robot-relative ChassisVelocities to drive the robot
        [this](wpi::math::ChassisVelocities const &velocity) { SetControl(pathApplyRobotVelocity.WithVelocity(velocity)); },
        config,
        {this} // Subsystem for requirements
    );
}

void CommandSwerveDrivetrain::Periodic()
{
    /*
     * Periodically try to apply the operator forward direction for OperatorPerspective control.
     * If we haven't applied the operator forward direction before, then we should apply it regardless of DS state.
     * This allows us to correct the forward direction in case the robot code restarts mid-match.
     * Otherwise, only check and apply the operator forward direction if the DS is disabled.
     * This ensures driving behavior doesn't change until an explicit disable event occurs during testing.
     *
     * See the documentation of SetOperatorForwardDirection for more details.
     */
    if (!hasAppliedForwardDirection || wpi::RobotState::IsDisabled()) {
        auto const allianceColor = wpi::MatchState::GetAlliance();
        if (allianceColor) {
            SetOperatorForwardDirection(
                *allianceColor == wpi::Alliance::RED
                    ? RED_ALLIANCE_FORWARD_DIRECTION
                    : BLUE_ALLIANCE_FORWARD_DIRECTION
            );
            hasAppliedForwardDirection = true;
        }
    }

    deviceAlerts.Report();
}

void CommandSwerveDrivetrain::StartSimThread()
{
    lastSimTime = utils::GetCurrentTime();

    /* Run simulation at a faster rate so PID gains behave more reasonably */
    simNotifier = std::make_unique<wpi::Notifier>([this] {
        wpi::units::second_t const currentTime = utils::GetCurrentTime();
        auto const deltaTime = currentTime - lastSimTime;
        lastSimTime = currentTime;

        /* use the measured time delta, get battery voltage from WPILib */
        UpdateSimState(deltaTime, wpi::RobotController::GetBatteryVoltage());
    });
    simNotifier->StartPeriodic(SIM_LOOP_PERIOD);
}
