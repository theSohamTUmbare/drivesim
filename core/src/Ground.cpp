#include "drive/Ground.h"

#include <array>

namespace drive {

const SurfaceProps& surfaceProps(Surface s) {
    static const std::array<SurfaceProps, static_cast<size_t>(Surface::Count)> table{{
        {"dry asphalt", 1.00, 0.000},
        {"wet asphalt", 0.70, 0.002}, // water film; worse still with standing water
        {"gravel", 0.60, 0.020},      // loose stones roll under the tire
        {"grass", 0.45, 0.050},       // soft soil: the tire sinks in
        {"snow", 0.25, 0.030},        // packed snow
        {"ice", 0.08, 0.000},
    }};
    return table.at(static_cast<size_t>(s));
}

} // namespace drive
