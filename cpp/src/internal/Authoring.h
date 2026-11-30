#pragma once

#include "../Native.h"
#include <nlohmann/json.hpp>
#include <memory>
#include <stdexcept>
#include <cmath>

namespace tempo::detail {

inline nlohmann::json authoring_number(double value) {
    if (std::isfinite(value)) return value;
    if (std::isinf(value)) return value > 0.0 ? "inf" : "-inf";
    return "nan";
}

inline nlohmann::json authoring_query(nlohmann::json request, const void* pack = nullptr) {
    const auto& native = native::symbols();
    request["language"] = "cpp";
    const std::string bytes = request.dump();
    if (bytes.size() > UINT32_MAX) throw std::length_error("authoring query exceeds u32");
    char* answer = native.authoring_query(pack,
        reinterpret_cast<const uint8_t*>(bytes.data()), static_cast<uint32_t>(bytes.size()));
    if (!answer) {
        const char* error = native.last_error();
        throw std::runtime_error(error ? error : "core authoring query failed");
    }
    std::unique_ptr<char, decltype(native.authoring_free)> owned(answer, native.authoring_free);
    auto result = nlohmann::json::parse(answer);
    if (result.contains("problems")) {
        for (const auto& problem : result["problems"]) {
            const std::string message = problem["message"];
            if (problem["code"] == "argument" || problem["code"] == "pack") throw std::invalid_argument(message);
            if (problem["code"] == "state" || problem["code"] == "missing_start"
                || problem["code"] == "empty_route" || problem["code"] == "missing_track_width")
                throw std::logic_error(message);
            throw std::runtime_error(message);
        }
    }
    return result;
}

}
