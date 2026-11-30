#pragma once

#include <stdexcept>

namespace tempo {

/// Starting wheel-to-carpet coefficients of friction for common treads.
/// Each value is a typical starting value for fresh tread on carpet. Grip drops
/// as tread wears and varies with the carpet and the robot's load, so lower the
/// value for worn tread or replace it with a measured `cof(...)`. SpikeGrip is a
/// planning default.
enum class WheelTread {
    SpikeGrip,     ///< SDS Spike Grip tread, the MK5 default, planning COF 1.6.
    VexGripV2,     ///< VEX Grip V2 tread, COF 1.916.
    BlackNitrile,  ///< Black nitrile tread, COF 1.542.
    SlickNeoprene, ///< Slick neoprene tread, COF 0.978.
    Colson         ///< Colson wheel, COF 0.899.
};

/// Return the starting coefficient of friction for a tread.
///
/// @param tread the tread label
/// @return the coefficient of friction
constexpr double wheel_tread_cof(WheelTread tread) {
    switch (tread) {
        case WheelTread::SpikeGrip: return 1.6;
        case WheelTread::VexGripV2: return 1.916;
        case WheelTread::BlackNitrile: return 1.542;
        case WheelTread::SlickNeoprene: return 0.978;
        case WheelTread::Colson: return 0.899;
    }
    throw std::invalid_argument("wheel_tread must be a valid WheelTread");
}

}  // namespace tempo
