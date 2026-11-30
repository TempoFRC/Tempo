#pragma once
#include <concepts>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include "tempo/RobotExtension.h"
#include "tempo/CommandEffect.h"
#include "tempo/Hooks.h"   // for CommandHandle

namespace tempo {

/** Named robot extensions, registered once and referenced by name in CommandEffect. */
class ExtensionRegistry {
public:
    ExtensionRegistry& define(std::string name, RobotExtension ext) {
        by_name_[std::move(name)] = ext;
        return *this;
    }
    std::optional<RobotExtension> get(const std::string& name) const {
        auto it = by_name_.find(name);
        return it == by_name_.end() ? std::nullopt : std::optional<RobotExtension>(it->second);
    }
    void clear() { by_name_.clear(); }
private:
    std::unordered_map<std::string, RobotExtension> by_name_;
};

namespace detail {

/// a type that holds a command and hands it out with `get()`, such as a
/// WPILib `CommandPtr` or a `std::unique_ptr`.
template <typename T>
concept OwnsACommand = requires(T& owner) {
    { owner.get() } -> std::convertible_to<const void*>;
};

}  // namespace detail

/** A command's effect with its extension resolved (none() for Clear / dangling name). */
struct ResolvedEffect { CommandEffect::Kind kind; RobotExtension ext; };

/** Binds commands (by CommandHandle identity) to footprint effects. */
class CommandRegistry {
public:
    explicit CommandRegistry(const ExtensionRegistry& extensions) : extensions_(extensions) {}

    CommandRegistry& bind(std::string id, CommandHandle command, CommandEffect effect) {
        // a nullptr command is a no-op; storing it would poison lookups.
        if (command == nullptr) return *this;
        by_id_[std::move(id)] = command;
        // the raw CommandEffect is stored and resolved lazily in effect_for(), so
        // bind()-before-define() sees the current extension at query time.
        if (effect.kind() != CommandEffect::Kind::None) {
            raw_effects_.insert_or_assign(command, std::move(effect));
        }
        return *this;
    }
    /// a command is bound by its own address. An owner such as a WPILib
    /// `CommandPtr` or a `std::unique_ptr` has a different address than the
    /// command it holds, so a pointer to one never matches the command a
    /// route runs; pass `owner.get()`.
    template <detail::OwnsACommand Owner>
    CommandRegistry& bind(std::string id, Owner* command, CommandEffect effect) = delete;
    CommandHandle get(const std::string& id) const {
        auto it = by_id_.find(id);
        return it == by_id_.end() ? nullptr : it->second;
    }
    std::optional<ResolvedEffect> effect_for(CommandHandle command) const {
        // a null handle binds nothing.
        if (command == nullptr) return std::nullopt;
        auto it = raw_effects_.find(command);
        if (it == raw_effects_.end()) return std::nullopt;
        const CommandEffect& effect = it->second;
        // resolve the extension now (lazy), so define() after bind() is respected.
        RobotExtension ext = RobotExtension::none();
        if (effect.kind() != CommandEffect::Kind::Clear) {
            if (effect.inline_extension()) {
                ext = *effect.inline_extension();
            } else if (auto name = effect.extension_name()) {
                if (auto named = extensions_.get(*name)) ext = *named;  // else stays none() (dangling)
            }
        }
        return ResolvedEffect{effect.kind(), ext};
    }
    void clear() { raw_effects_.clear(); by_id_.clear(); }
private:
    // Invariant: refers to the Tempo::extensions() Meyers singleton, which is constructed before
    // (and destroyed after) the Tempo::commands() singleton, so this reference is always valid.
    const ExtensionRegistry& extensions_;
    // raw (unresolved) effects; resolution is deferred to effect_for().
    std::unordered_map<CommandHandle, CommandEffect> raw_effects_;
    std::unordered_map<std::string, CommandHandle> by_id_;
};

} // namespace tempo
