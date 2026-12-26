// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

#pragma once

#include <numbers>

#include <tempo/Tempo.h>
#include <tempo/wpi/Setlist.h>

#include "wpi/commands2/SubsystemBase.hpp"
#include "wpi/drivers/motor/PWMSparkMax.hpp"
#include "wpi/hardware/imu/OnboardIMU.hpp"
#include "wpi/hardware/rotation/QuadratureEncoder.hpp"
#include "wpi/math/controller/PIDController.hpp"
#include "wpi/math/controller/SimpleMotorFeedforward.hpp"
#include "wpi/math/geometry/Translation2d.hpp"
#include "wpi/math/kinematics/MecanumDriveKinematics.hpp"
#include "wpi/math/kinematics/MecanumDriveOdometry.hpp"
#include "wpi/math/kinematics/MecanumDriveWheelVelocities.hpp"
#include "wpi/units/acceleration.hpp"
#include "wpi/units/length.hpp"

/**
 * Represents a mecanum drive style drivetrain.
 */
class Drivetrain : public wpi::cmd::SubsystemBase {
 public:
  Drivetrain() {
    imu.ResetYaw();
    // We need to invert one side of the drivetrain so that positive voltages
    // result in both sides moving forward. Depending on how your robot's
    // gearbox is constructed, you might have to invert the left side instead.
    frontRightMotor.SetInverted(true);
    backRightMotor.SetInverted(true);

    // Set the distance per pulse for the drive encoders. We can simply use the
    // distance traveled for one rotation of the wheel divided by the encoder
    // resolution.
    for (auto* encoder : {&frontLeftEncoder, &frontRightEncoder,
                          &backLeftEncoder, &backRightEncoder}) {
      encoder->SetDistancePerPulse(
          (2 * std::numbers::pi * WHEEL_RADIUS / ENCODER_RESOLUTION).value());
    }

    tempo::wpi::configure(
        [this] { return odometry.GetPose(); },
        [this](const wpi::math::Pose2d& pose) {
          odometry.ResetPosition(imu.GetRotation2d(),
                                 GetCurrentWheelDistances(), pose);
        },
        [this] {
          return kinematics.ToChassisVelocities(GetCurrentWheelVelocities());
        },
        [this](const wpi::math::ChassisVelocities& velocities) {
          SetVelocities(kinematics.ToWheelVelocities(velocities)
                            .Desaturate(MAX_VELOCITY));
        },
        tempo::TempoConfig{}
            .with_mecanum(tempo::MecanumConfigs{}.wheel_offsets(
                {frontLeftLocation.X().value(), frontLeftLocation.Y().value()},
                {frontRightLocation.X().value(),
                 frontRightLocation.Y().value()},
                {backLeftLocation.X().value(), backLeftLocation.Y().value()},
                {backRightLocation.X().value(), backRightLocation.Y().value()}))
            .with_limits(tempo::LimitsConfigs{}
                             .max_velocity(MAX_VELOCITY)
                             .max_acceleration(MAX_ACCELERATION)
                             .max_angular_velocity(MAX_ANGULAR_VELOCITY))
            .with_frame(FRAME_WIDTH, FRAME_LENGTH)
            .with_bumpers(tempo::BumperConfigs{}.thickness(BUMPER_THICKNESS)),
        {this});
  }

  wpi::math::MecanumDriveWheelPositions GetCurrentWheelDistances() const;
  wpi::math::MecanumDriveWheelVelocities GetCurrentWheelVelocities() const;
  void SetVelocities(
      const wpi::math::MecanumDriveWheelVelocities& wheelVelocities);
  void Drive(wpi::units::meters_per_second_t xVelocity,
             wpi::units::meters_per_second_t yVelocity,
             wpi::units::radians_per_second_t rot, bool fieldRelative,
             wpi::units::second_t period);
  void UpdateOdometry();

  void Periodic() override;

  static constexpr wpi::units::meters_per_second_t MAX_VELOCITY =
      3.0_mps;  // 3 meters per second
  static constexpr wpi::units::radians_per_second_t MAX_ANGULAR_VELOCITY{
      std::numbers::pi};  // 1/2 rotation per second
  static constexpr wpi::units::meters_per_second_squared_t MAX_ACCELERATION =
      3.0_mps_sq;

  // Frame size without bumpers, and the bumper thickness
  static constexpr wpi::units::meter_t FRAME_WIDTH = 0.86_m;
  static constexpr wpi::units::meter_t FRAME_LENGTH = 0.86_m;
  static constexpr wpi::units::meter_t BUMPER_THICKNESS = 0.09_m;

 private:
  static constexpr wpi::units::meter_t WHEEL_RADIUS = 0.0508_m;
  static constexpr int ENCODER_RESOLUTION = 4096;

  wpi::PWMSparkMax frontLeftMotor{1};
  wpi::PWMSparkMax frontRightMotor{2};
  wpi::PWMSparkMax backLeftMotor{3};
  wpi::PWMSparkMax backRightMotor{4};

  wpi::QuadratureEncoder frontLeftEncoder{0, 1};
  wpi::QuadratureEncoder frontRightEncoder{2, 3};
  wpi::QuadratureEncoder backLeftEncoder{4, 5};
  wpi::QuadratureEncoder backRightEncoder{6, 7};

  wpi::math::Translation2d frontLeftLocation{0.381_m, 0.381_m};
  wpi::math::Translation2d frontRightLocation{0.381_m, -0.381_m};
  wpi::math::Translation2d backLeftLocation{-0.381_m, 0.381_m};
  wpi::math::Translation2d backRightLocation{-0.381_m, -0.381_m};

  wpi::math::PIDController frontLeftPIDController{1.0, 0.0, 0.0};
  wpi::math::PIDController frontRightPIDController{1.0, 0.0, 0.0};
  wpi::math::PIDController backLeftPIDController{1.0, 0.0, 0.0};
  wpi::math::PIDController backRightPIDController{1.0, 0.0, 0.0};

  wpi::OnboardIMU imu{wpi::OnboardIMU::FLAT};

  wpi::math::MecanumDriveKinematics kinematics{
      frontLeftLocation, frontRightLocation, backLeftLocation,
      backRightLocation};

  wpi::math::MecanumDriveOdometry odometry{kinematics, imu.GetRotation2d(),
                                           GetCurrentWheelDistances()};

  // Gains are for example purposes only - must be determined for your own
  // robot!
  wpi::math::SimpleMotorFeedforward<wpi::units::meters> feedforward{
      1_V, 3_V / 1_mps};
};
