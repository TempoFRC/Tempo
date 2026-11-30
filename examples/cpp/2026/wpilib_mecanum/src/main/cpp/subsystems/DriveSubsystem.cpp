// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "subsystems/DriveSubsystem.h"

#include <array>

#include <tempo/Tempo.h>
#include <tempo/wpi/Setlist.h>
#include <units/angle.h>
#include <units/velocity.h>
#include <units/voltage.h>

#include "Constants.h"

using namespace DriveConstants;

namespace {
std::array<double, 2> WheelOffset(const frc::Translation2d& wheel) {
  return {wheel.X().value(), wheel.Y().value()};
}
}  // namespace

DriveSubsystem::DriveSubsystem()
    : m_frontLeft{kFrontLeftMotorPort},
      m_rearLeft{kRearLeftMotorPort},
      m_frontRight{kFrontRightMotorPort},
      m_rearRight{kRearRightMotorPort},

      m_frontLeftEncoder{kFrontLeftEncoderPorts[0], kFrontLeftEncoderPorts[1],
                         kFrontLeftEncoderReversed},
      m_rearLeftEncoder{kRearLeftEncoderPorts[0], kRearLeftEncoderPorts[1],
                        kRearLeftEncoderReversed},
      m_frontRightEncoder{kFrontRightEncoderPorts[0],
                          kFrontRightEncoderPorts[1],
                          kFrontRightEncoderReversed},
      m_rearRightEncoder{kRearRightEncoderPorts[0], kRearRightEncoderPorts[1],
                         kRearRightEncoderReversed},

      m_odometry{kDriveKinematics, m_gyro.GetRotation2d(),
                 getCurrentWheelDistances(), frc::Pose2d{}} {
  wpi::SendableRegistry::AddChild(&m_drive, &m_frontLeft);
  wpi::SendableRegistry::AddChild(&m_drive, &m_rearLeft);
  wpi::SendableRegistry::AddChild(&m_drive, &m_frontRight);
  wpi::SendableRegistry::AddChild(&m_drive, &m_rearRight);

  // Set the distance per pulse for the encoders
  m_frontLeftEncoder.SetDistancePerPulse(kEncoderDistancePerPulse);
  m_rearLeftEncoder.SetDistancePerPulse(kEncoderDistancePerPulse);
  m_frontRightEncoder.SetDistancePerPulse(kEncoderDistancePerPulse);
  m_rearRightEncoder.SetDistancePerPulse(kEncoderDistancePerPulse);
  // We need to invert one side of the drivetrain so that positive voltages
  // result in both sides moving forward. Depending on how your robot's
  // gearbox is constructed, you might have to invert the left side instead.
  m_frontRight.SetInverted(true);
  m_rearRight.SetInverted(true);

  tempo::wpi::configure(
      [this] { return GetPose(); },
      [this](const frc::Pose2d& pose) { ResetOdometry(pose); },
      [this] { return GetRobotRelativeSpeeds(); },
      [this](const frc::ChassisSpeeds& speeds) { DriveRobotRelative(speeds); },
      tempo::TempoConfig{}
          .with_mecanum(tempo::MecanumConfigs{}.wheel_offsets(
              WheelOffset(kDriveKinematics.GetFrontLeft()),
              WheelOffset(kDriveKinematics.GetFrontRight()),
              WheelOffset(kDriveKinematics.GetRearLeft()),
              WheelOffset(kDriveKinematics.GetRearRight())))
          .with_limits(
              tempo::LimitsConfigs{}
                  .max_velocity(AutoConstants::kMaxSpeed)
                  .max_acceleration(AutoConstants::kMaxAcceleration)
                  .max_angular_velocity(AutoConstants::kMaxAngularSpeed)
                  .max_angular_acceleration(
                      AutoConstants::kMaxAngularAcceleration))
          .with_frame(kFrameWidth, kFrameLength)
          .with_bumpers(tempo::BumperConfigs{}.thickness(kBumperThickness)),
      {this});
}

void DriveSubsystem::Periodic() {
  // Implementation of subsystem periodic method goes here.
  m_odometry.Update(m_gyro.GetRotation2d(), getCurrentWheelDistances());
}

void DriveSubsystem::Drive(double xSpeed, double ySpeed, double rot,
                           bool fieldRelative) {
  if (fieldRelative) {
    m_drive.DriveCartesian(xSpeed, ySpeed, rot, m_gyro.GetRotation2d());
  } else {
    m_drive.DriveCartesian(xSpeed, ySpeed, rot);
  }
}

void DriveSubsystem::DriveRobotRelative(const frc::ChassisSpeeds& speeds) {
  auto wheelSpeeds = kDriveKinematics.ToWheelSpeeds(speeds);
  wheelSpeeds.Desaturate(AutoConstants::kMaxSpeed);
  const auto current = getCurrentWheelSpeeds();
  const auto output = [this](units::meters_per_second_t target,
                             units::meters_per_second_t measured,
                             frc::PIDController& controller) {
    return m_feedforward.Calculate(target) +
           units::volt_t{
               controller.Calculate(measured.value(), target.value())};
  };
  SetMotorControllersVolts(
      output(wheelSpeeds.frontLeft, current.frontLeft, m_frontLeftController),
      output(wheelSpeeds.rearLeft, current.rearLeft, m_rearLeftController),
      output(wheelSpeeds.frontRight, current.frontRight,
             m_frontRightController),
      output(wheelSpeeds.rearRight, current.rearRight, m_rearRightController));
}

void DriveSubsystem::SetMotorControllersVolts(units::volt_t frontLeftPower,
                                              units::volt_t rearLeftPower,
                                              units::volt_t frontRightPower,
                                              units::volt_t rearRightPower) {
  m_frontLeft.SetVoltage(frontLeftPower);
  m_rearLeft.SetVoltage(rearLeftPower);
  m_frontRight.SetVoltage(frontRightPower);
  m_rearRight.SetVoltage(rearRightPower);
  m_drive.Feed();
}

void DriveSubsystem::ResetEncoders() {
  m_frontLeftEncoder.Reset();
  m_rearLeftEncoder.Reset();
  m_frontRightEncoder.Reset();
  m_rearRightEncoder.Reset();
}

frc::Encoder& DriveSubsystem::GetFrontLeftEncoder() {
  return m_frontLeftEncoder;
}

frc::Encoder& DriveSubsystem::GetRearLeftEncoder() {
  return m_rearLeftEncoder;
}

frc::Encoder& DriveSubsystem::GetFrontRightEncoder() {
  return m_frontRightEncoder;
}

frc::Encoder& DriveSubsystem::GetRearRightEncoder() {
  return m_rearRightEncoder;
}

frc::MecanumDriveWheelSpeeds DriveSubsystem::getCurrentWheelSpeeds() {
  return (frc::MecanumDriveWheelSpeeds{
      units::meters_per_second_t{m_frontLeftEncoder.GetRate()},
      units::meters_per_second_t{m_frontRightEncoder.GetRate()},
      units::meters_per_second_t{m_rearLeftEncoder.GetRate()},
      units::meters_per_second_t{m_rearRightEncoder.GetRate()}});
}

frc::ChassisSpeeds DriveSubsystem::GetRobotRelativeSpeeds() {
  return kDriveKinematics.ToChassisSpeeds(getCurrentWheelSpeeds());
}

frc::MecanumDriveWheelPositions DriveSubsystem::getCurrentWheelDistances() {
  return (frc::MecanumDriveWheelPositions{
      units::meter_t{m_frontLeftEncoder.GetDistance()},
      units::meter_t{m_frontRightEncoder.GetDistance()},
      units::meter_t{m_rearLeftEncoder.GetDistance()},
      units::meter_t{m_rearRightEncoder.GetDistance()}});
}

void DriveSubsystem::SetMaxOutput(double maxOutput) {
  m_drive.SetMaxOutput(maxOutput);
}

units::degree_t DriveSubsystem::GetHeading() const {
  return m_gyro.GetRotation2d().Degrees();
}

void DriveSubsystem::ZeroHeading() {
  m_gyro.Reset();
}

double DriveSubsystem::GetTurnRate() {
  return -m_gyro.GetRate();
}

frc::Pose2d DriveSubsystem::GetPose() {
  return m_odometry.GetPose();
}

void DriveSubsystem::ResetOdometry(frc::Pose2d pose) {
  m_odometry.ResetPosition(m_gyro.GetRotation2d(), getCurrentWheelDistances(),
                           pose);
}
