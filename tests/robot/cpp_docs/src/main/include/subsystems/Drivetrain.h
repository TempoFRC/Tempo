// a minimal swerve drivetrain for the Tempo example.
//
// RunVelocity stores robot-frame ChassisSpeeds; each loop integrates that
// twist through Pose2d.Exp without motor or module-PID dynamics. Tempo uses
// GetPose, ResetPose, and RunVelocity; other methods support visualization
// and teleop.
#pragma once

#include <frc/geometry/Pose2d.h>
#include <frc/kinematics/ChassisSpeeds.h>
#include <frc/smartdashboard/Field2d.h>
#include <frc2/command/SubsystemBase.h>
#include <units/angular_velocity.h>
#include <units/velocity.h>

class Drivetrain : public frc2::SubsystemBase {
 public:
  Drivetrain();

  void Periodic() override;

  // the three hooks Tempo drives through (passed to TempoCommand)
  frc::Pose2d GetPose() const;
  void ResetPose(const frc::Pose2d& pose);
  void RunVelocity(const frc::ChassisSpeeds& speeds);  // robot-relative

  // teleop helpers
  void DriveFieldRelative(units::meters_per_second_t vx,
                          units::meters_per_second_t vy,
                          units::radians_per_second_t omega);
  void Stop();

 private:
  frc::Pose2d m_pose;
  frc::ChassisSpeeds m_speeds;  // last commanded, robot-relative
  frc::Field2d m_field;
};
