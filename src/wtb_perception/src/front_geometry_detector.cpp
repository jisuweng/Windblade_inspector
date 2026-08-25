#include "wtb_perception/front_geometry_detector.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace wtb_perception {
namespace {

bool finiteVector(const Eigen::Vector3d& value) {
  return value.array().isFinite().all();
}

double median(std::vector<double> values) {
  if (values.empty()) {
    return std::numeric_limits<double>::quiet_NaN();
  }
  const std::size_t middle = values.size() / 2;
  std::nth_element(values.begin(), values.begin() + middle, values.end());
  const double upper = values[middle];
  if (values.size() % 2 != 0) {
    return upper;
  }
  const double lower = *std::max_element(values.begin(),
                                         values.begin() + middle);
  return 0.5 * (lower + upper);
}

Eigen::Vector3d componentMedian(
    const std::vector<Eigen::Vector3d>& values) {
  Eigen::Vector3d result;
  for (int axis = 0; axis < 3; ++axis) {
    std::vector<double> components;
    components.reserve(values.size());
    for (const auto& value : values) {
      components.push_back(value[axis]);
    }
    result[axis] = median(std::move(components));
  }
  return result;
}

}  // namespace

FrontGeometryDetector::FrontGeometryDetector(
    const FrontGeometryConfig& config)
    : config_(config) {
  config_.vote_window = std::max<std::size_t>(1, config_.vote_window);
  config_.vote_required = std::max<std::size_t>(1, config_.vote_required);
  config_.hub_mad_limit_m = std::abs(config_.hub_mad_limit_m);
  config_.stop_lead_m = std::max(0.0, config_.stop_lead_m);
  config_.confirmation_hold_s =
      std::max(0.0, config_.confirmation_hold_s);
}

void FrontGeometryDetector::reset(const std::string& reason) {
  if (status_.latched) {
    return;
  }
  history_.clear();
  status_.geometry_confirmed = false;
  status_.confirmed_stamp_s = std::numeric_limits<double>::quiet_NaN();
  status_.reason = reason;
}

bool FrontGeometryDetector::update(
    const FrontGeometryObservation& observation, const double vehicle_z) {
  if (status_.latched) {
    return true;
  }

  if (status_.geometry_confirmed) {
    const double age_s = observation.stamp_s - status_.confirmed_stamp_s;
    if (age_s > config_.confirmation_hold_s) {
      reset("geometry_confirmation_expired");
    } else {
      if (!std::isfinite(vehicle_z)) {
        status_.reason = "nonfinite_vehicle_z";
        return false;
      }
      if (!config_.use_proximity_gate ||
          vehicle_z >= status_.representative_hub.z() -
                           config_.stop_lead_m) {
        status_.latched = true;
        status_.reason = "confirmed_front_geometry_and_proximity";
        return true;
      }
      status_.reason = "approaching_locked_hub";
      return false;
    }
  }

  if (!history_.empty() &&
      std::abs(history_.back().stamp_s - observation.stamp_s) < 1.0e-6) {
    status_.reason = "duplicate_cloud_stamp";
    return false;
  }
  history_.push_back(observation);
  while (history_.size() > config_.vote_window) {
    history_.pop_front();
  }

  if (!observation.candidate) {
    status_.reason = "current_front_geometry_rejected";
    return false;
  }
  if (history_.size() < config_.vote_window) {
    status_.reason = "warming_confirmation_window";
    return false;
  }

  std::vector<Eigen::Vector3d> hubs;
  std::vector<Eigen::Vector3d> normals;
  for (const auto& item : history_) {
    if (!item.candidate) {
      continue;
    }
    if (finiteVector(item.hub)) {
      hubs.push_back(item.hub);
    }
    if (finiteVector(item.normal)) {
      normals.push_back(item.normal);
    }
  }
  if (hubs.size() < config_.vote_required) {
    status_.reason = "insufficient_confirmation_hubs";
    return false;
  }

  const Eigen::Vector3d representative_hub = componentMedian(hubs);
  std::vector<double> z_residuals;
  z_residuals.reserve(hubs.size());
  for (const auto& hub : hubs) {
    z_residuals.push_back(std::abs(hub.z() - representative_hub.z()));
  }
  const double hub_z_mad = median(std::move(z_residuals));
  if (!std::isfinite(hub_z_mad) ||
      hub_z_mad > config_.hub_mad_limit_m) {
    status_.reason = "hub_z_mad_exceeded";
    return false;
  }
  if (!std::isfinite(vehicle_z)) {
    status_.reason = "nonfinite_vehicle_z";
    return false;
  }
  if (normals.size() < config_.vote_required) {
    status_.reason = "insufficient_confirmation_normals";
    return false;
  }

  Eigen::Vector3d representative_normal = componentMedian(normals);
  const double normal_norm = representative_normal.norm();
  if (!std::isfinite(normal_norm) || normal_norm <= 1.0e-9) {
    status_.reason = "invalid_representative_normal";
    return false;
  }
  representative_normal /= normal_norm;
  status_.representative_hub = representative_hub;
  status_.representative_normal = representative_normal;
  status_.geometry_confirmed = true;
  status_.confirmed_stamp_s = observation.stamp_s;

  if (!config_.use_proximity_gate ||
      vehicle_z >= representative_hub.z() - config_.stop_lead_m) {
    status_.latched = true;
    status_.reason = "confirmed_front_geometry_and_proximity";
    return true;
  }
  status_.reason = "approaching_locked_hub";
  return false;
}

const FrontGeometryStatus& FrontGeometryDetector::status() const {
  return status_;
}

std::size_t FrontGeometryDetector::historySize() const {
  return history_.size();
}

}  // namespace wtb_perception
