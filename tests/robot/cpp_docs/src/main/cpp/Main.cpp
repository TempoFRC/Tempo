#include <frc/RobotBase.h>

#include "Robot.h"

// GradleRIO defines RUNNING_FRC_TESTS for the test binary, whose own main()
// runs the tests.
#ifndef RUNNING_FRC_TESTS
int main() {
  return frc::StartRobot<Robot>();
}
#endif
