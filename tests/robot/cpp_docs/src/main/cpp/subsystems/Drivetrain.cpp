#include "subsystems/Drivetrain.h"

#include <frc/geometry/Twist2d.h>
#include <frc/smartdashboard/SmartDashboard.h>

namespace {
constexpr units::second_t kLoopPeriod = 20_ms;
}

Drivetrain::Drivetrain() {
  frc::SmartDashboard::PutData("Field", &m_field);
}

void Drivetrain::Periodic() {
  // advance the pose by the commanded robot-relative twist over one loop.
  frc::Twist2d twist{m_speeds.vx * kLoopPeriod, m_speeds.vy * kLoopPeriod,
                     m_speeds.omega * kLoopPeriod};
  m_pose = m_pose.Exp(twist);
  m_field.SetRobotPose(m_pose);
}

frc::Pose2d Drivetrain::GetPose() const {
  return m_pose;
}

void Drivetrain::ResetPose(const frc::Pose2d& pose) {
  m_pose = pose;
}

void Drivetrain::RunVelocity(const frc::ChassisSpeeds& speeds) {
  m_speeds = speeds;
}

void Drivetrain::DriveFieldRelative(units::meters_per_second_t vx,
                                    units::meters_per_second_t vy,
                                    units::radians_per_second_t omega) {
  RunVelocity(frc::ChassisSpeeds::FromFieldRelativeSpeeds(vx, vy, omega,
                                                          m_pose.Rotation()));
}

void Drivetrain::Stop() {
  RunVelocity(frc::ChassisSpeeds{});
}
