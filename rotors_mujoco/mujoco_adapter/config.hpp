#pragma once

namespace rotors_mujoco {

struct VehicleConfig;

namespace detail {

void validate_config(const VehicleConfig& config);

}  // namespace detail
}  // namespace rotors_mujoco
