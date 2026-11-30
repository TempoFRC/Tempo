#include "ProcessExit.h"

#include <chrono>
#include <cstdio>
#include <string>
#include <thread>

#include <frc/geometry/Pose2d.h>
#include <frc/kinematics/ChassisSpeeds.h>
#include <frc2/command/CommandScheduler.h>
#include <frc2/command/Commands.h>
#include <frc2/command/SubsystemBase.h>
#include <gtest/gtest.h>

#include "tempo/Setlist.h"
#include "tempo/Tempo.h"
#include "tempo/wpi/Setlist.h"

#ifdef _WIN32
#include <process.h>
#include <windows.h>
#else
#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
extern char** environ;
#endif

namespace tempo_test {

std::string& self_path() {
  static std::string path;
  return path;
}

namespace {

class ProbeDrive final : public frc2::SubsystemBase {};

// a clean exit takes well under a second; a process stuck in static
// destruction never ends.
constexpr auto kExitDeadline = std::chrono::seconds(30);

enum class Outcome { Exited, Failed, TimedOut };

/// run this binary again as the exit probe and wait for it, for at most
/// kExitDeadline. `status` is its exit status once it has exited.
Outcome run_probe(int& status) {
  const std::string path = self_path();
#ifdef _WIN32
  const char* args[] = {path.c_str(), kExitProbeFlag, nullptr};
  const intptr_t handle = ::_spawnv(_P_NOWAIT, path.c_str(), args);
  if (handle == -1) return Outcome::Failed;
  HANDLE process = reinterpret_cast<HANDLE>(handle);
  const DWORD waited = ::WaitForSingleObject(
      process, static_cast<DWORD>(
                   std::chrono::milliseconds(kExitDeadline).count()));
  if (waited != WAIT_OBJECT_0) {
    ::TerminateProcess(process, 1);
    ::CloseHandle(process);
    return Outcome::TimedOut;
  }
  DWORD code = 0;
  ::GetExitCodeProcess(process, &code);
  ::CloseHandle(process);
  status = static_cast<int>(code);
  return Outcome::Exited;
#else
  char* args[] = {const_cast<char*>(path.c_str()),
                  const_cast<char*>(kExitProbeFlag), nullptr};
  pid_t child = 0;
  if (::posix_spawn(&child, path.c_str(), nullptr, nullptr, args, environ) != 0) {
    return Outcome::Failed;
  }
  const auto deadline = std::chrono::steady_clock::now() + kExitDeadline;
  while (std::chrono::steady_clock::now() < deadline) {
    int raw = 0;
    const pid_t done = ::waitpid(child, &raw, WNOHANG);
    if (done == child) {
      status = WIFEXITED(raw) ? WEXITSTATUS(raw) : 128 + WTERMSIG(raw);
      return Outcome::Exited;
    }
    if (done < 0) return Outcome::Failed;
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  ::kill(child, SIGKILL);
  ::waitpid(child, nullptr, 0);
  return Outcome::TimedOut;
#endif
}

}  // namespace

int run_exit_probe() {
  tempo::detail::RobotConfig config;
  config.constraints = {5.0, 6.0, 7.0, 0.0, 0.0};
  config.robot_radius_m = 0.46;
  auto& scheduler = frc2::CommandScheduler::GetInstance();
  {
    // the drivetrain and the auto end before the process does, as a robot's
    // members end with the robot.
    ProbeDrive drive;
    tempo::wpi::configure(
        [] { return frc::Pose2d{}; }, [](const frc::Pose2d&) {},
        [] { return frc::ChassisSpeeds{}; }, [](const frc::ChassisSpeeds&) {}, config,
        {&drive});
    tempo::Setlist probe =
        tempo::Setlist::named("Exit probe").then(frc2::cmd::None());
    probe.schedule();
    for (int loop = 0; loop < 3; ++loop) scheduler.Run();
  }
  std::fprintf(stderr, "[exit probe] returning from main\n");
  return 0;
}

TEST(ProcessExit, AProcessThatBoundTheDrivetrainExitsWithNoReset) {
  ASSERT_FALSE(self_path().empty());
  int status = -1;
  const Outcome outcome = run_probe(status);
  ASSERT_NE(outcome, Outcome::Failed) << "could not start " << self_path();
  ASSERT_NE(outcome, Outcome::TimedOut)
      << "the probe did not exit within "
      << std::chrono::seconds(kExitDeadline).count() << " s";
  EXPECT_EQ(status, 0);
}

}  // namespace tempo_test
