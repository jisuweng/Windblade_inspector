#pragma once

#include <wtb_perception/BladeBBox.h>

#include "wtb_perception/blade/blade_geometry.hpp"

namespace wtb_perception {

BladeGeometry bladeBBoxToGeometry(const wtb_perception::BladeBBox& message);
wtb_perception::BladeBBox geometryToBladeBBox(const BladeGeometry& geometry);

}  // namespace wtb_perception
