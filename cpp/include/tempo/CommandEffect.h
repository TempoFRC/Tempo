#pragma once
#include <optional>
#include <string>
#include <utility>
#include "tempo/RobotExtension.h"

namespace tempo {

/** A command's physical footprint effect (see spec §4). set/while_running target a named
 *  (Tempo::extensions()) or inline RobotExtension; clear reverts to none; none has no effect. */
class CommandEffect {
public:
    enum class Kind { None, Set, Clear, WhileRunning };

    static CommandEffect none() { return CommandEffect(Kind::None, std::nullopt, std::nullopt); }
    static CommandEffect clear() { return CommandEffect(Kind::Clear, std::nullopt, std::nullopt); }
    static CommandEffect set(RobotExtension ext) { return CommandEffect(Kind::Set, ext, std::nullopt); }
    static CommandEffect set(std::string name) { return CommandEffect(Kind::Set, std::nullopt, std::move(name)); }
    static CommandEffect while_running(RobotExtension ext) { return CommandEffect(Kind::WhileRunning, ext, std::nullopt); }
    static CommandEffect while_running(std::string name) { return CommandEffect(Kind::WhileRunning, std::nullopt, std::move(name)); }

    Kind kind() const { return kind_; }
    const std::optional<RobotExtension>& inline_extension() const { return inline_; }
    const std::optional<std::string>& extension_name() const { return name_; }

private:
    CommandEffect(Kind k, std::optional<RobotExtension> in, std::optional<std::string> name)
        : kind_(k), inline_(in), name_(std::move(name)) {}
    Kind kind_;
    std::optional<RobotExtension> inline_;
    std::optional<std::string> name_;
};

} // namespace tempo
