#pragma once

#include <fans_move/BladeBBox.h>

#include "wtb_perception/blade/blade_geometry.hpp"

namespace wtb_perception {

BladeGeometry bladeBBoxToGeometry(const fans_move::BladeBBox& message);
fans_move::BladeBBox geometryToBladeBBox(const BladeGeometry& geometry);

}  // namespace wtb_perception
