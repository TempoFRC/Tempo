#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <exception>
#include <functional>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace tempo::detail {

class LiveAnswers;

/// what the robot loop remembers of the settings whose latest answer it could
/// not use. Each vector has one slot per setting, or per value for `refused`.
struct LiveFailures {
    /// the cause last said for a setting, without the number it refused; empty
    /// while the setting answers well.
    std::vector<std::string> said;
    /// the answer a setting's check refused, so the same answer is not checked
    /// again on each sample.
    std::vector<double> refused;
    /// whether `refused` holds the answer behind `said`, rather than a throw.
    std::vector<char> by_value;
};

/// the suppliers a config section was given in place of numbers, one per
/// setting. A setting given a plain number later drops its supplier, so only
/// settings that are still live are sampled. Internal to the config builders.
class LiveValues {
public:
    /// the most numbers one setting answers: a PID's three gains.
    static constexpr std::size_t kMaxCount = 3;
    /// reads one setting's supplier into its `count` values.
    using Reader = std::function<void(double*)>;
    /// throws the refusal for an answer the setting cannot take.
    using Check = std::function<void(const double*)>;

    void set(const std::string& setting, std::size_t count, Reader reader, Check check) {
        for (auto& entry : entries_) {
            if (entry.name == setting) {
                entry.count = count;
                entry.read = std::move(reader);
                entry.check = std::move(check);
                return;
            }
        }
        entries_.push_back({setting, count, std::move(reader), std::move(check)});
    }

    /// makes `source` a live setting of one number.
    ///
    /// @param setting the setting's name
    /// @param source the team's supplier, which only the robot loop calls
    /// @param check returns a good answer and throws for a bad one
    /// @return what the config reads: the answer a rebuild was handed, or else
    ///     the supplier's, through `check`
    template <class CheckNumber>
    std::function<double()> tunable(const std::string& setting, std::function<double()> source,
                                    CheckNumber check);

    void clear(const std::string& setting) {
        for (auto it = entries_.begin(); it != entries_.end(); ++it) {
            if (it->name == setting) {
                entries_.erase(it);
                return;
            }
        }
    }

    void add_all(const LiveValues& other) {
        for (const auto& entry : other.entries_) {
            set(entry.name, entry.count, entry.read, entry.check);
        }
    }

    /// replaces one setting's check, where the drivetrain narrows what it takes.
    void check_with(const std::string& setting, Check check) {
        for (auto& entry : entries_) {
            if (entry.name == setting) entry.check = std::move(check);
        }
    }

    bool empty() const { return entries_.empty(); }

    /// how many settings there are.
    std::size_t settings() const { return entries_.size(); }

    /// how many numbers all the settings answer together.
    std::size_t values() const {
        std::size_t total = 0;
        for (const auto& entry : entries_) total += entry.count;
        return total;
    }

    /// every live setting's current value, in the order the settings were given.
    /// A supplier that throws throws here.
    std::vector<double> sample() const {
        std::vector<double> out(values());
        std::size_t at = 0;
        for (const auto& entry : entries_) {
            entry.read(out.data() + at);
            at += entry.count;
        }
        return out;
    }

    /// which of the values are follower gains, one flag per value.
    std::vector<char> gain_slots() const {
        std::vector<char> out;
        for (const auto& entry : entries_) {
            out.insert(out.end(), entry.count, entry.name.rfind("gains.", 0) == 0 ? 1 : 0);
        }
        return out;
    }

    /// reads each setting on its own into `wanted`. An answer that throws or that
    /// its check refuses takes that setting's value from `last_good`, and calls
    /// `say(name, reason)` when the reason is new for that setting.
    ///
    /// @param last_good each setting's value in the last installed config
    /// @param wanted receives the values to build from
    /// @param failures what is remembered of the settings that are failing
    /// @param say prints one line
    template <class Say>
    void read_into(const std::vector<double>& last_good, std::vector<double>& wanted,
                   LiveFailures& failures, Say&& say) const {
        failures.said.resize(entries_.size());
        failures.by_value.resize(entries_.size(), 0);
        failures.refused.resize(last_good.size());
        wanted.resize(last_good.size());
        std::size_t at = 0;
        std::array<double, kMaxCount> read{};
        for (std::size_t i = 0; i < entries_.size(); at += entries_[i].count, ++i) {
            const Entry& entry = entries_[i];
            const std::size_t bytes = entry.count * sizeof(double);
            std::memcpy(wanted.data() + at, last_good.data() + at, bytes);
            const auto fail = [&](const char* reason, bool by_value) {
                failures.by_value[i] = by_value ? 1 : 0;
                if (by_value) std::memcpy(failures.refused.data() + at, read.data(), bytes);
                // the same refusal of another bad number is the same failure
                const std::string text = *reason != '\0' ? reason : "a supplier threw";
                const std::string cause = text.substr(0, text.find("; got"));
                if (failures.said[i] != cause) {
                    failures.said[i] = cause;
                    say(entry.name, text);
                }
            };
            try {
                entry.read(read.data());
            } catch (const std::exception& thrown) {
                fail(thrown.what(), false);
                continue;
            } catch (...) {
                fail("a supplier threw", false);
                continue;
            }
            if (std::memcmp(read.data(), last_good.data() + at, bytes) == 0) {
                failures.said[i].clear();
                continue;
            }
            if (!failures.said[i].empty() && failures.by_value[i] != 0
                && std::memcmp(read.data(), failures.refused.data() + at, bytes) == 0) {
                continue;
            }
            try {
                entry.check(read.data());
            } catch (const std::exception& refused) {
                fail(refused.what(), true);
                continue;
            } catch (...) {
                fail("a supplier answered a value its setting refuses", true);
                continue;
            }
            std::memcpy(wanted.data() + at, read.data(), bytes);
            failures.said[i].clear();
        }
    }

    /// whether two samples hold the same bits; a NaN answered twice is no change.
    static bool same_sample(const std::vector<double>& a, const std::vector<double>& b) {
        return a.size() == b.size()
            && (a.empty() || std::memcmp(a.data(), b.data(), a.size() * sizeof(double)) == 0);
    }

private:
    friend class LiveAnswers;

    struct Entry {
        std::string name;
        std::size_t count;
        Reader read;
        Check check;
    };

    std::vector<Entry> entries_;
};

/// for its life, a config resolving on this thread reads its live settings from
/// `answers` and calls no supplier, so a helper thread can build a config
/// without running team code.
class LiveAnswers {
public:
    LiveAnswers(const LiveValues& settings, const std::vector<double>& answers)
        : settings_(settings), answers_(answers), outer_(slot()) {
        slot() = this;
    }
    ~LiveAnswers() { slot() = outer_; }
    LiveAnswers(const LiveAnswers&) = delete;
    LiveAnswers& operator=(const LiveAnswers&) = delete;

    /// @return the answers in force on this thread, or nullptr
    static const LiveAnswers* current() { return slot(); }

    /// @param setting a setting of the config being resolved
    /// @return that setting's answers
    /// @throws std::logic_error for a setting the answers do not hold, rather
    ///     than call its supplier off the robot loop
    const double* of(const std::string& setting) const {
        std::size_t at = 0;
        for (const auto& entry : settings_.entries_) {
            if (entry.name == setting) return answers_.data() + at;
            at += entry.count;
        }
        throw std::logic_error("[Tempo] a live config has no answer for " + setting);
    }

private:
    static const LiveAnswers*& slot() {
        thread_local const LiveAnswers* current = nullptr;
        return current;
    }

    const LiveValues& settings_;
    const std::vector<double>& answers_;
    const LiveAnswers* outer_;
};

template <class CheckNumber>
std::function<double()> LiveValues::tunable(const std::string& setting,
                                            std::function<double()> source, CheckNumber check) {
    // one callable behind every copy of the config, so a callable object with
    // state keeps it.
    auto shared = std::make_shared<std::function<double()>>(std::move(source));
    set(
        setting, 1, [shared](double* out) { *out = (*shared)(); },
        [check](const double* value) { (void)check(*value); });
    return [setting, shared, check]() -> double {
        if (const LiveAnswers* answers = LiveAnswers::current()) {
            return check(*answers->of(setting));
        }
        return check((*shared)());
    };
}

/// print the one line a tunable value that was refused or threw leaves.
///
/// @param reason why the value was ignored
void say_live_value_ignored(const char* reason);

/// for its life, the drive calibration warnings raised on this thread go to the
/// console thread, each text once across the scopes sharing `said`. A live
/// config resolves in one, where a value tuned at 5 Hz would otherwise write the
/// same line to stderr on every rebuild.
class LiveWarningScope {
public:
    explicit LiveWarningScope(std::set<std::string>& said);
    ~LiveWarningScope();
    LiveWarningScope(const LiveWarningScope&) = delete;
    LiveWarningScope& operator=(const LiveWarningScope&) = delete;

private:
    std::set<std::string>* outer_;
};

/// one setting's plain number or the supplier answering it. Giving either one
/// drops the other.
class TunableNumber {
public:
    void set(double value) {
        value_ = value;
        source_ = nullptr;
    }

    void set(std::function<double()> source) {
        value_.reset();
        source_ = std::move(source);
    }

    /// @return whether a number or a supplier was given
    bool is_set() const { return value_.has_value() || static_cast<bool>(source_); }

    /// the setting's value.
    ///
    /// @param check validates a supplier's answer and returns it
    /// @return the plain number or the checked answer, empty when unset
    template <class Check>
    std::optional<double> read(Check&& check) const {
        if (source_) return check(source_());
        return value_;
    }

private:
    std::optional<double> value_;
    std::function<double()> source_;
};

}  // namespace tempo::detail
