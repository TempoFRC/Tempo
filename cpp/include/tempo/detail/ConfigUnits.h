#pragma once

#include <concepts>
#include <functional>
#include <initializer_list>
#include <string>
#include <type_traits>
#include <utility>

// WPILib units for the config setters. The core stays WPILib-free: the unit
// overloads exist only when the season's units headers are on the include path,
// as they are in every robot project. TEMPO_WPILIB_YEAR, when defined, picks the
// season the same way include/tempo/wpi/WpiCompat.h does.
#ifndef TEMPO_CONFIG_UNITS_SEASON
#  if defined(__has_include)
#    if (!defined(TEMPO_WPILIB_YEAR) || TEMPO_WPILIB_YEAR >= 2027) \
        && __has_include(<wpi/units/length.hpp>) \
        && __has_include(<wpi/units/angular_acceleration.hpp>)
#      define TEMPO_CONFIG_UNITS_SEASON 2027
#    elif (!defined(TEMPO_WPILIB_YEAR) || TEMPO_WPILIB_YEAR < 2027) \
        && __has_include(<units/length.h>) && __has_include(<units/angular_acceleration.h>)
#      define TEMPO_CONFIG_UNITS_SEASON 2026
#    else
#      define TEMPO_CONFIG_UNITS_SEASON 0
#    endif
#  else
#    define TEMPO_CONFIG_UNITS_SEASON 0
#  endif
#endif

#if TEMPO_CONFIG_UNITS_SEASON >= 2027
#include <wpi/units/acceleration.hpp>
#include <wpi/units/angle.hpp>
#include <wpi/units/angular_acceleration.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/current.hpp>
#include <wpi/units/frequency.hpp>
#include <wpi/units/length.hpp>
#include <wpi/units/mass.hpp>
#include <wpi/units/time.hpp>
#include <wpi/units/velocity.hpp>
#elif TEMPO_CONFIG_UNITS_SEASON > 0
#include <units/acceleration.h>
#include <units/angle.h>
#include <units/angular_acceleration.h>
#include <units/angular_velocity.h>
#include <units/current.h>
#include <units/frequency.h>
#include <units/length.h>
#include <units/mass.h>
#include <units/time.h>
#include <units/velocity.h>
#endif

#if TEMPO_CONFIG_UNITS_SEASON > 0
namespace tempo::detail::config_units {
#if TEMPO_CONFIG_UNITS_SEASON >= 2027
namespace season = ::wpi::units;
#else
namespace season = ::units;
#endif
using meter_t = season::meter_t;
using kilogram_t = season::kilogram_t;
using second_t = season::second_t;
using ampere_t = season::ampere_t;
using meters_per_second_t = season::meters_per_second_t;
using meters_per_second_squared_t = season::meters_per_second_squared_t;
using radian_t = season::radian_t;
using radians_per_second_t = season::radians_per_second_t;
using radians_per_second_squared_t = season::radians_per_second_squared_t;
using hertz_t = season::hertz_t;
}  // namespace tempo::detail::config_units
#endif

namespace tempo::detail {

/// the settings a group is missing, in order, joined for its refusal.
///
/// @param settings each setting's name and whether it is unset
/// @return the unset names joined by ", ", empty when every setting is given
inline std::string join_unset(
    std::initializer_list<std::pair<const char*, bool>> settings) {
    std::string out;
    for (const auto& [name, unset] : settings) {
        if (!unset) continue;
        if (!out.empty()) out += ", ";
        out += name;
    }
    return out;
}

/// the function a live setting reads its number from: a lambda, function pointer
/// or `std::function<double()>`. A WPILib unit is callable as well and would
/// otherwise convert to a `std::function`, so anything with a `value()` is left
/// out: a unit picks the setter of its own dimension or does not compile.
class NumberSupplier {
public:
    template <class F>
        requires(!std::same_as<std::remove_cvref_t<F>, NumberSupplier>
                 && !requires(const std::remove_cvref_t<F>& f) { f.value(); }
                 && std::constructible_from<std::function<double()>, F>)
    NumberSupplier(F&& source) : source_(std::forward<F>(source)) {}

    /// @return the function, empty if it was given empty
    std::function<double()> take() && { return std::move(source_); }

private:
    std::function<double()> source_;
};

}  // namespace tempo::detail

// A setter called on a temporary returns the object by value, moved out of the
// temporary, so `auto x = T{}.a().b();` and `const T& x = T{}.a();` each hold a
// live object. The named form beside it changes the object and returns it.
#define TEMPO_DETAIL_CHAIN(Type, name, params, args) \
    Type name params && { return std::move(name args); }

// the same setter taking one value in any unit of `Unit`'s dimension.
#if TEMPO_CONFIG_UNITS_SEASON > 0
#define TEMPO_DETAIL_UNIT_SETTER(Type, name, Unit)                                  \
    Type& name(::tempo::detail::config_units::Unit value) & {                       \
        return name(value.value());                                                 \
    }                                                                               \
    Type name(::tempo::detail::config_units::Unit value) && {                       \
        return std::move(name(value.value()));                                      \
    }
#else
#define TEMPO_DETAIL_UNIT_SETTER(Type, name, Unit)
#endif
