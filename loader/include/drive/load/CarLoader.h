#pragma once
#include <filesystem>
#include <stdexcept>
#include <string_view>

#include "drive/Vehicle.h"

namespace drive::load {

// Thrown for any problem in a car or part file. The message names the file
// and the field path, e.g.
//   "tires/touring_road.json > mu_lat: expected a number in [0.1, 3], got 30"
struct LoadError : std::runtime_error {
    using std::runtime_error::runtime_error;
};

// Load a car definition. Part references ("engine": "engines/i4_2l_na")
// resolve to <partsRoot>/engines/i4_2l_na.json.
//
// A part can be given three ways:
//   "engine": "engines/i4_2l_na"                          reference a part file
//   "engine": { ...all fields... }                        inline
//   "tires_rear": { "base": "tires/touring_road",         a part file with
//                   "mu_lat": 1.10 }                      some fields overridden
//
// Every physical field is required, carries its unit in its name, and is
// range-checked. Unknown fields are errors (they are almost always typos).
VehicleParams loadCar(const std::filesystem::path& carFile, const std::filesystem::path& partsRoot);

VehicleParams loadCarFromString(std::string_view json, const std::filesystem::path& partsRoot,
                                std::string_view sourceName = "<string>");

} // namespace drive::load
