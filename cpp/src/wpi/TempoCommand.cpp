#include "tempo/wpi/TempoCommand.h"

#include <utility>
#include <vector>

#include "tempo/wpi/WpiCompat.h"

#include "internal/RouteIo.h"
#include "internal/WpiCommandOps.h"
#include "internal/LoopPriorityCheck.h"
#include "internal/WpilibVersionCheck.h"
#include "internal/WpiScheduler.h"
#include "../internal/PlanningMode.h"
#include "../internal/RouteSteps.h"

namespace tempo {

TempoCommand::TempoCommand(wpilib::commands::Requirements requirements, PoseGetter poseGetter,
                           PoseSetter poseSetter, VelocityRunner velocityRunner,
                           RuntimeFactory runtimeFactory) {
    ::tempo::wpi::internal::require_wpilib_version();
    // a real robot plans in robot mode whatever TEMPO_PLANNING_MODE says
    ::tempo::detail::set_on_real_robot(::tempo::wpilib::on_real_robot());
    ::tempo::wpi::internal::install_loop_priority_check();
    std::vector<wpilib::commands::Subsystem*> drive;
    for (wpilib::commands::Subsystem* requirement : requirements) {
        drive.push_back(requirement);
    }
    AddRequirements(requirements);
    // the route's hooks are unknown until it runs, so they are scheduled on
    // their own, and one needing a subsystem this command holds is skipped.
    detail::HookPolicy hooks;
    hooks.inline_hooks = false;
    hooks.held.assign(drive.begin(), drive.end());
    hooks.scheduler = detail::make_scheduler_port(wpi::internal::scheduler_backend(), nullptr,
                                                  nullptr);
    core_ = std::make_unique<detail::RouteCommandCore>(
        std::move(runtimeFactory),
        wpi::internal::route_io(std::move(poseGetter), std::move(poseSetter),
                                std::move(velocityRunner)),
        wpi::internal::wpilib_command_ops(std::move(drive)), std::move(hooks));
}

TempoCommand::~TempoCommand() = default;
TempoCommand::TempoCommand(TempoCommand&&) noexcept = default;
TempoCommand& TempoCommand::operator=(TempoCommand&&) noexcept = default;

void TempoCommand::Warmup() {
    if (IsScheduled()) {
        return;
    }
    core_->set_name(GetName());
    core_->warmup_selected();
}

wpi::WarmProgress TempoCommand::warm_progress() const {
    const detail::WarmCounts counts = core_->warm_progress();
    return {counts.plans_landed, counts.plans_asked, counts.ready};
}

std::optional<std::string> TempoCommand::plan_source() const { return core_->plan_source(); }

void TempoCommand::Initialize() {
    // a hook's subsystem this command holds is never another command's.
    core_->set_owner(this);
    core_->set_name(GetName());
    core_->initialize();
}

void TempoCommand::Execute() { core_->execute(); }

bool TempoCommand::IsFinished() { return core_->is_finished(); }

void TempoCommand::End(bool interrupted) { core_->end(interrupted); }

namespace wpi {

bool warmup(wpilib::commands::Command* command) {
    auto* warmable = dynamic_cast<Warmable*>(command);
    if (warmable == nullptr) return false;
    warmable->Warmup();
    return true;
}

std::optional<WarmProgress> warm_progress(wpilib::commands::Command* command) {
    auto* warmable = dynamic_cast<Warmable*>(command);
    if (warmable == nullptr) return std::nullopt;
    return warmable->warm_progress();
}

}  // namespace wpi

} // namespace tempo
