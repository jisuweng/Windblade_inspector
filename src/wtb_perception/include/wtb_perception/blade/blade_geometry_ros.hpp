#pragma once

#include <wtb_interfaces/BladeBBox.h>

#include "wtb_perception/blade/blade_geometry.hpp"

namespace wtb_perception {

BladeGeometry bladeBBoxToGeometry(const wtb_interfaces::BladeBBox& message);
wtb_interfaces::BladeBBox geometryToBladeBBox(const BladeGeometry& geometry);

}  // namespace wtb_perception
