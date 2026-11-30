#include "subsystems/CommandSwerveDrivetrain.h"
#include <frc/RobotController.h>
#include <tempo/Tempo.h>
#include <tempo/wpi/Setlist.h>

using namespace subsystems;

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
        [this](frc::Pose2d const &pose) { ResetPose(pose); },
        // Supplier of current robot speeds
        [this] { return GetState().Speeds; },
        // Consumer of robot-relative ChassisSpeeds to drive the robot
        [this](frc::ChassisSpeeds const &speeds) { SetControl(m_pathApplyRobotSpeeds.WithSpeeds(speeds)); },
        config,
        {this} // Subsystem for requirements
    );
}

void CommandSwerveDrivetrain::Periodic()
{
    /*
     * Periodically try to apply the operator perspective.
     * If we haven't applied the operator perspective before, then we should apply it regardless of DS state.
     * This allows us to correct the perspective in case the robot code restarts mid-match.
     * Otherwise, only check and apply the operator perspective if the DS is disabled.
     * This ensures driving behavior doesn't change until an explicit disable event occurs during testing.
     */
    if (!m_hasAppliedOperatorPerspective || frc::DriverStation::IsDisabled()) {
        auto const allianceColor = frc::DriverStation::GetAlliance();
        if (allianceColor) {
            SetOperatorPerspectiveForward(
                *allianceColor == frc::DriverStation::Alliance::kRed
                    ? kRedAlliancePerspectiveRotation
                    : kBlueAlliancePerspectiveRotation
            );
            m_hasAppliedOperatorPerspective = true;
        }
    }
}

void CommandSwerveDrivetrain::StartSimThread()
{
    m_lastSimTime = utils::GetCurrentTime();

    /* Run simulation at a faster rate so PID gains behave more reasonably */
    m_simNotifier = std::make_unique<frc::Notifier>([this] {
        units::second_t const currentTime = utils::GetCurrentTime();
        auto const deltaTime = currentTime - m_lastSimTime;
        m_lastSimTime = currentTime;

        /* use the measured time delta, get battery voltage from WPILib */
        UpdateSimState(deltaTime, frc::RobotController::GetBatteryVoltage());
    });
    m_simNotifier->StartPeriodic(kSimLoopPeriod);
}
