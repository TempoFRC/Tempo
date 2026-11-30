#pragma once

// a stock chooser's stand-in over the auto registry's chooser port, which the
// WPILib adapter fills with the season's SendableChooser.

#include <map>
#include <string>
#include <utility>

#include "internal/AutoRegistry.h"
#include "tempo/TempoAutos.h"

namespace auto_registry_test {

/// a stock chooser's stand-in: the options it was given by name, its default,
/// and the name picked on it.
struct FakeChooser {
    std::map<std::string, tempo::Auto*> options;
    std::string default_name;
    std::string picked;
    // how many times a populated chooser was given an option.
    int adds = 0;

    tempo::Auto* selected() const {
        const std::string& name = picked.empty() ? default_name : picked;
        const auto found = options.find(name);
        return found == options.end() ? nullptr : found->second;
    }

    /// pick `name`, as a dashboard does, which fires the chooser's change.
    void pick(const std::string& name) {
        picked = name;
        tempo::detail::AutoRegistry::picked(this);
    }
};

/// build a chooser over `chooser` as the adapter's `TempoAutos::chooser` does.
inline void build(FakeChooser& chooser, tempo::Auto* default_auto,
                  const tempo::TempoAutos::Filter& filter =
                      tempo::detail::AutoRegistry::all_filter()) {
    tempo::detail::ChooserPort port;
    port.add_option = [&chooser](const std::string& name, tempo::Auto* routine) {
        chooser.options[name] = routine;
    };
    port.set_default = [&chooser](const std::string& name, tempo::Auto* routine) {
        chooser.default_name = name;
        chooser.options[name] = routine;
    };
    port.selected = [&chooser] { return chooser.selected(); };
    port.alive = [] { return true; };
    tempo::detail::AutoRegistry::chooser(&chooser, std::move(port), default_auto, filter);
}

/// fill `chooser` as the adapter's `TempoAutos::populate` fills a team's own.
inline void populate(FakeChooser& chooser) {
    tempo::detail::ChooserPort port;
    port.add_option = [&chooser](const std::string& name, tempo::Auto* routine) {
        ++chooser.adds;
        chooser.options[name] = routine;
    };
    port.selected = [&chooser] { return chooser.selected(); };
    tempo::detail::AutoRegistry::populate(&chooser, std::move(port));
}

}  // namespace auto_registry_test
