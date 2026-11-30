// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#include "subsystems/DriveSubsystem.h"

#include <frc/geometry/Rotation2d.h>
#include <frc/kinematics/DifferentialDriveWheelSpeeds.h>
#include <tempo/Tempo.h>
#include <tempo/wpi/Setlist.h>

using namespace DriveConstants;

DriveSubsystem::DriveSubsystem()
    : m_left1{kLeftMotor1Port},
      m_left2{kLeftMotor2Port},
      m_right1{kRightMotor1Port},
      m_right2{kRightMotor2Port},
      m_leftEncoder{kLeftEncoderPorts[0], kLeftEncoderPorts[1],
                    kLeftEncoderReversed},
      m_rightEncoder{kRightEncoderPorts[0], kRightEncoderPorts[1],
                     kRightEncoderReversed},
      m_odometry{m_gyro.GetRotation2d(), units::meter_t{0}, units::meter_t{0}} {
  wpi::SendableRegistry::AddChild(&m_drive, &m_left1);
  wpi::SendableRegistry::AddChild(&m_drive, &m_right1);

  m_left1.AddFollower(m_left2);
  m_right1.AddFollower(m_right2);

  // We need to invert one side of the drivetrain so that positive voltages
  // result in both sides moving forward. Depending on how your robot's
  // gearbox is constructed, you might have to invert the left side instead.
  m_right1.SetInverted(true);

  // Set the distance per pulse for the encoders
  m_leftEncoder.SetDistancePerPulse(kEncoderDistancePerPulse.value());
  m_rightEncoder.SetDistancePerPulse(kEncoderDistancePerPulse.value());

  ResetEncoders();

  const auto side = tempo::TankSideConfigs{}
                        .motor(tempo::DcMotor::neo())
                        .motor_count(kMotorsPerSide)
                        .ratio(kGearRatio)
                        .wheel_radius(kWheelDiameter / 2)
                        .stator_current_limit(kCurrentLimit);
  tempo::wpi::configure(
      [this] { return GetPose(); },
      [this](const frc::Pose2d& pose) { ResetOdometry(pose); },
      [this] { return GetRobotRelativeSpeeds(); },
      [this](const frc::ChassisSpeeds& speeds) { DriveRobotRelative(speeds); },
      tempo::TempoConfig{}
          .with_tank(tempo::TankConfigs{}
                         .left(side)
                         .right(side)
                         .top_speed(kTopSpeed)
                         .track_width(kTrackwidth))
          .with_limits(tempo::LimitsConfigs{}
                           .max_velocity(AutoConstants::kMaxSpeed)
                           .max_acceleration(AutoConstants::kMaxAcceleration))
          .with_mass(kMass)
          .with_frame(kFrameWidth, kFrameLength)
          .with_bumpers(tempo::BumperConfigs{}.thickness(kBumperThickness)),
      {this});
}

void DriveSubsystem::Periodic() {
  // Implementation of subsystem periodic method goes here.
  m_odometry.Update(m_gyro.GetRotation2d(),
                    units::meter_t{m_leftEncoder.GetDistance()},
                    units::meter_t{m_rightEncoder.GetDistance()});
}

void DriveSubsystem::ArcadeDrive(double fwd, double rot) {
  m_drive.ArcadeDrive(fwd, rot);
}

void DriveSubsystem::TankDriveVolts(units::volt_t left, units::volt_t right) {
  m_left1.SetVoltage(left);
  m_right1.SetVoltage(right);
  m_drive.Feed();
}

void DriveSubsystem::DriveRobotRelative(const frc::ChassisSpeeds& speeds) {
  const auto target = kDriveKinematics.ToWheelSpeeds(speeds);
  const auto current = GetWheelSpeeds();
  TankDriveVolts(m_feedforward.Calculate(target.left) +
                     units::volt_t{m_leftController.Calculate(
                         current.left.value(), target.left.value())},
                 m_feedforward.Calculate(target.right) +
                     units::volt_t{m_rightController.Calculate(
                         current.right.value(), target.right.value())});
}

void DriveSubsystem::ResetEncoders() {
  m_leftEncoder.Reset();
  m_rightEncoder.Reset();
}

double DriveSubsystem::GetAverageEncoderDistance() {
  return (m_leftEncoder.GetDistance() + m_rightEncoder.GetDistance()) / 2.0;
}

frc::Encoder& DriveSubsystem::GetLeftEncoder() {
  return m_leftEncoder;
}

frc::Encoder& DriveSubsystem::GetRightEncoder() {
  return m_rightEncoder;
}

void DriveSubsystem::SetMaxOutput(double maxOutput) {
  m_drive.SetMaxOutput(maxOutput);
}

units::degree_t DriveSubsystem::GetHeading() const {
  return m_gyro.GetRotation2d().Degrees();
}

double DriveSubsystem::GetTurnRate() {
  return -m_gyro.GetRate();
}

frc::Pose2d DriveSubsystem::GetPose() {
  return m_odometry.GetPose();
}

frc::DifferentialDriveWheelSpeeds DriveSubsystem::GetWheelSpeeds() {
  return {units::meters_per_second_t{m_leftEncoder.GetRate()},
          units::meters_per_second_t{m_rightEncoder.GetRate()}};
}

frc::ChassisSpeeds DriveSubsystem::GetRobotRelativeSpeeds() {
  return kDriveKinematics.ToChassisSpeeds(GetWheelSpeeds());
}

void DriveSubsystem::ResetOdometry(frc::Pose2d pose) {
  m_odometry.ResetPosition(m_gyro.GetRotation2d(),
                           units::meter_t{m_leftEncoder.GetDistance()},
                           units::meter_t{m_rightEncoder.GetDistance()}, pose);
}
