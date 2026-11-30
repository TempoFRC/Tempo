#include "tempo/wpi/TempoAutos.h"

#include <memory>
#include <stdexcept>
#include <string>
#include <utility>

#include "../internal/AutoRegistry.h"
#include "internal/AutoOptions.h"
#include "internal/WpilibVersionCheck.h"

namespace tempo::wpi {
namespace {

std::shared_ptr<AutoChooser> make(tempo::Auto* default_auto, const TempoAutos::Filter& filter) {
    ::tempo::wpi::internal::require_wpilib_version();
    detail::AutoRegistry::install_disabled_source([] { return wpilib::robot_disabled(); });
    auto made = std::make_shared<AutoChooser>();
    std::weak_ptr<AutoChooser> weak = made;
    detail::ChooserPort port;
    port.add_option = [weak](const std::string& name, tempo::Auto* routine) {
        if (auto chooser = weak.lock()) wpilib::chooser_add(*chooser, name, routine);
    };
    port.set_default = [weak](const std::string& name, tempo::Auto* routine) {
        if (auto chooser = weak.lock()) wpilib::chooser_add_default(*chooser, name, routine);
    };
    port.selected = [weak]() -> tempo::Auto* {
        auto chooser = weak.lock();
        return chooser ? chooser->GetSelected() : nullptr;
    };
    port.alive = [weak] { return !weak.expired(); };
    const void* identity = made.get();
    detail::AutoRegistry::chooser(identity, std::move(port), default_auto, filter);
    made->OnChange([identity](tempo::Auto*) { detail::AutoRegistry::picked(identity); });
    return made;
}

}  // namespace

std::shared_ptr<AutoChooser> TempoAutos::chooser() {
    return make(nullptr, detail::AutoRegistry::all_filter());
}

std::shared_ptr<AutoChooser> TempoAutos::chooser(tempo::Auto& default_auto) {
    return make(&default_auto, detail::AutoRegistry::all_filter());
}

std::shared_ptr<AutoChooser> TempoAutos::chooser(std::function<Filter(Filter)> only) {
    if (!only) throw std::invalid_argument("[Tempo] a chooser filter is required here; got none");
    return make(nullptr, only(detail::AutoRegistry::all_filter()));
}

void TempoAutos::populate(CommandChooser& chooser) {
    ::tempo::wpi::internal::require_wpilib_version();
    detail::AutoRegistry::install_disabled_source([] { return wpilib::robot_disabled(); });
    detail::ChooserPort port;
    port.add_option = [&chooser](const std::string& name, tempo::Auto*) {
        wpilib::chooser_add(chooser, name, internal::auto_option(&chooser, name));
    };
    port.selected = [&chooser]() -> tempo::Auto* {
        return internal::auto_of_option(chooser.GetSelected());
    };
    detail::AutoRegistry::populate(&chooser, std::move(port));
}

}  // namespace tempo::wpi
