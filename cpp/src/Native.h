// source-compatibility shim for internal translation units and tests.
#pragma once

#include <tempo/detail/Native.h>

namespace tempo::native {

// the configuration and authored-route handles (ffi.rs ROUTE-CONFIG block): a
// robot configuration and a route are each read once, and a runtime is built
// from the pair with no route text.
using config_new_v1_fn = void* (*)(const uint8_t*, uint32_t);
using config_free_v1_fn = void (*)(void*);
using config_speed_v1_fn = int32_t (*)(const void*, uint8_t, double*);
using config_angular_v1_fn = int32_t (*)(const void*, double*);
using config_same_route_v1_fn = int32_t (*)(const void*, const void*);
using route_new_v1_fn = void* (*)(const uint8_t*, uint32_t);
using route_free_v1_fn = void (*)(void*);
using auto_new_v2_fn = void* (*)(void*, const void*, const void*, uint8_t, uint8_t, double,
                                 uint8_t*);
using route_json_v1_fn = int32_t (*)(const void*, const void*, uint8_t*, uint32_t);
using route_connector_v1_fn = void* (*)(const void*, const void*, const void*, const double*,
                                        double, uint8_t, double*, uint8_t*);
using auto_flow_into_v2_fn = int32_t (*)(void*, const void*, const void*, double, uint8_t,
                                         uint8_t, double, double, uint8_t*);

struct RouteConfigSymbols {
    config_new_v1_fn config_new;
    config_free_v1_fn config_free;
    config_speed_v1_fn config_speed;
    config_angular_v1_fn config_angular;
    config_same_route_v1_fn config_same_route;
    route_new_v1_fn route_new;
    route_free_v1_fn route_free;
    auto_new_v2_fn auto_new;
    route_json_v1_fn route_json;
    route_connector_v1_fn route_connector;
    auto_flow_into_v2_fn auto_flow_into;
};

const RouteConfigSymbols& route_config_symbols();

} // namespace tempo::native
