#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <exception>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include <geometry_msgs/PointStamped.h>
#include <geometry_msgs/PoseArray.h>
#include <geometry_msgs/Vector3Stamped.h>
#include <nav_msgs/Odometry.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Header.h>

#include "wtb_perception/blade_rest_angle_estimator.hpp"
#include "wtb_perception/fermat_hub_refinement.hpp"

namespace wp = wtb_perception;
namespace {

struct GeometryBundle {
  bool have_hub{false};
  bool have_normal{false};
  bool have_directions{false};
  Eigen::Vector3d hub{Eigen::Vector3d::Zero()};
  Eigen::Vector3d normal{Eigen::Vector3d::Zero()};
  std::array<Eigen::Vector3d, 3> directions;
};

struct TowerBundle {
  bool ready{false};
  bool have_point{false};
  bool have_identity{false};
  geometry_msgs::PointStamped point;
  std_msgs::Header identity;

  bool synchronized() const {
    return ready && have_point && have_identity && identity.seq > 0 &&
           !identity.stamp.isZero() &&
           point.header.stamp == identity.stamp &&
           normalized(point.header.frame_id) == normalized(identity.frame_id);
  }

  static std::string normalized(std::string frame) {
    while (!frame.empty() && frame.front() == '/') frame.erase(frame.begin());
    return frame;
  }
};

struct Evaluation {
  std::string bag;
  int expected_angle{-1};
  std::string recorded_label;
  int occupancy_attempts{0};
  bool cpp_fermat_success{false};
  std::string cpp_reason;
  double cpp_map_time{std::numeric_limits<double>::quiet_NaN()};
  double cpp_angle{std::numeric_limits<double>::quiet_NaN()};
  double cpp_error{std::numeric_limits<double>::quiet_NaN()};
  double python_angle{std::numeric_limits<double>::quiet_NaN()};
  double cpp_python_delta{std::numeric_limits<double>::quiet_NaN()};
  double hub_delta_m{std::numeric_limits<double>::quiet_NaN()};
  std::string axis_source;
};

bool finite(const Eigen::Vector3d& value) {
  return value.array().isFinite().all();
}

std::string basename(const std::string& path) {
  const std::size_t position = path.find_last_of('/');
  return position == std::string::npos ? path : path.substr(position + 1);
}

std::string displayName(const std::string& path) {
  const std::size_t end = path.find_last_of('/');
  if (end == std::string::npos) return path;
  const std::size_t start = path.find_last_of('/', end - 1);
  return path.substr(start == std::string::npos ? 0 : start + 1);
}

int expectedAngle(const std::string& path) {
  const std::size_t angle_prefix = path.rfind("angle_");
  try {
    if (angle_prefix != std::string::npos) {
      return std::stoi(path.substr(angle_prefix + 6, 3));
    }
    const std::string name = basename(path);
    const std::size_t suffix = name.find("度_");
    if (suffix != std::string::npos) return std::stoi(name.substr(0, suffix));
  } catch (const std::exception&) {
  }
  return -1;
}

std::string recordedLabel(const std::string& path) {
  if (path.find("angle_") != std::string::npos) return "PASS_STOP";
  const std::string name = basename(path);
  const std::size_t separator = name.rfind('_');
  const std::size_t extension = name.rfind(".bag");
  if (separator == std::string::npos || extension == std::string::npos ||
      separator >= extension) {
    return "未知";
  }
  return name.substr(separator + 1, extension - separator - 1);
}

std::string csv(const std::string& value) {
  std::string escaped;
  for (char character : value) {
    if (character == '"') escaped += '"';
    escaped += character;
  }
  return '"' + escaped + '"';
}

std::vector<Eigen::Vector3d> cloudPoints(
    const sensor_msgs::PointCloud2& cloud) {
  std::vector<Eigen::Vector3d> points;
  sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x");
  sensor_msgs::PointCloud2ConstIterator<float> y(cloud, "y");
  sensor_msgs::PointCloud2ConstIterator<float> z(cloud, "z");
  for (; x != x.end(); ++x, ++y, ++z) {
    const Eigen::Vector3d point(*x, *y, *z);
    if (finite(point)) points.push_back(point);
  }
  return points;
}

wp::BladeRestAngleResult estimateAngle(const GeometryBundle& geometry,
                                       const TowerBundle& tower) {
  wp::BladeRestAngleInput input;
  input.hub = geometry.hub;
  input.normal = geometry.normal;
  input.directions = geometry.directions;
  input.tower_reference_available = tower.synchronized();
  if (tower.have_point) {
    input.tower_reference = Eigen::Vector3d(
        tower.point.point.x, tower.point.point.y, tower.point.point.z);
  }
  return wp::BladeRestAngleEstimator().estimate(input);
}

double absoluteError(double estimate, int expected) {
  return expected < 0 || !std::isfinite(estimate)
             ? std::numeric_limits<double>::quiet_NaN()
             : std::abs(estimate - static_cast<double>(expected));
}

Evaluation evaluate(const std::string& path) {
  Evaluation output;
  output.bag = displayName(path);
  output.expected_angle = expectedAngle(path);
  output.recorded_label = recordedLabel(path);

  wp::FermatRefinementConfig config;
  config.resolution_m = 0.20;
  wp::FermatHubRefinement refinement(config);
  bool stop = false;
  bool coarse_ready = false;
  bool have_coarse_normal = false;
  bool have_plane = false;
  bool have_odometry = false;
  bool have_search_origin = false;
  Eigen::Vector3d coarse_normal = Eigen::Vector3d::Zero();
  Eigen::Vector3d plane = Eigen::Vector3d::Zero();
  Eigen::Vector3d odometry = Eigen::Vector3d::Zero();
  Eigen::Vector3d search_origin = Eigen::Vector3d::Zero();
  TowerBundle tower;
  TowerBundle tower_at_cpp;
  TowerBundle tower_at_python;
  GeometryBundle cpp_geometry;
  GeometryBundle python_geometry;
  bool captured_python_tower = false;
  std::uint64_t map_revision = 0;

  const std::vector<std::string> topics{
      "/wtb/climb/stop",
      "/wtb/blade_inspection/coarse_geometry_ready",
      "/rotor_normal",
      "/rotor_plane_point",
      "/wtb/odom",
      "/wtb/occupied_cloud",
      "/wtb/tower_profile/axis_reference",
      "/wtb/tower_profile/axis_reference_identity",
      "/wtb/tower_profile/ready",
      "/fermat_hub",
      "/blade_direction",
      "/wtb/blade_inspection/oriented_rotor_normal"};

  rosbag::Bag bag;
  bag.open(path, rosbag::bagmode::Read);
  rosbag::View view(bag, rosbag::TopicQuery(topics));
  for (const rosbag::MessageInstance& message : view) {
    const std::string topic = message.getTopic();
    if (topic == "/wtb/climb/stop") {
      const auto value = message.instantiate<std_msgs::Bool>();
      if (value && value->data) stop = true;
    } else if (topic == "/wtb/blade_inspection/coarse_geometry_ready") {
      const auto value = message.instantiate<std_msgs::Bool>();
      if (value) coarse_ready = value->data;
    } else if (topic == "/rotor_normal") {
      const auto value = message.instantiate<geometry_msgs::Vector3Stamped>();
      if (value) {
        coarse_normal = Eigen::Vector3d(value->vector.x, value->vector.y,
                                        value->vector.z);
        have_coarse_normal = finite(coarse_normal) &&
                             coarse_normal.norm() > 1.0e-9;
      }
    } else if (topic == "/rotor_plane_point") {
      const auto value = message.instantiate<geometry_msgs::PointStamped>();
      if (value) {
        plane = Eigen::Vector3d(value->point.x, value->point.y,
                                value->point.z);
        have_plane = finite(plane);
      }
    } else if (topic == "/wtb/odom") {
      const auto value = message.instantiate<nav_msgs::Odometry>();
      if (value) {
        odometry = Eigen::Vector3d(value->pose.pose.position.x,
                                   value->pose.pose.position.y,
                                   value->pose.pose.position.z);
        have_odometry = finite(odometry);
      }
    } else if (topic == "/wtb/tower_profile/axis_reference") {
      const auto value = message.instantiate<geometry_msgs::PointStamped>();
      if (value) {
        tower.point = *value;
        tower.have_point = true;
      }
    } else if (topic == "/wtb/tower_profile/axis_reference_identity") {
      const auto value = message.instantiate<std_msgs::Header>();
      if (value) {
        tower.identity = *value;
        tower.have_identity = true;
      }
    } else if (topic == "/wtb/tower_profile/ready") {
      const auto value = message.instantiate<std_msgs::Bool>();
      if (value) tower.ready = value->data;
    } else if (topic == "/fermat_hub") {
      const auto value = message.instantiate<geometry_msgs::PointStamped>();
      if (value) {
        python_geometry.hub = Eigen::Vector3d(
            value->point.x, value->point.y, value->point.z);
        python_geometry.have_hub = finite(python_geometry.hub);
        tower_at_python = tower;
        captured_python_tower = true;
      }
    } else if (topic == "/blade_direction") {
      const auto value = message.instantiate<geometry_msgs::PoseArray>();
      if (value && value->poses.size() == 3) {
        python_geometry.have_directions = true;
        for (std::size_t index = 0; index < 3; ++index) {
          python_geometry.directions[index] = Eigen::Vector3d(
              value->poses[index].position.x,
              value->poses[index].position.y,
              value->poses[index].position.z);
          python_geometry.have_directions =
              python_geometry.have_directions &&
              finite(python_geometry.directions[index]);
        }
        if (!captured_python_tower) tower_at_python = tower;
      }
    } else if (topic ==
               "/wtb/blade_inspection/oriented_rotor_normal") {
      const auto value = message.instantiate<geometry_msgs::Vector3Stamped>();
      if (value) {
        python_geometry.normal = Eigen::Vector3d(
            value->vector.x, value->vector.y, value->vector.z);
        python_geometry.have_normal = finite(python_geometry.normal);
      }
    } else if (topic == "/wtb/occupied_cloud" &&
               !output.cpp_fermat_success && stop && coarse_ready &&
               have_coarse_normal && have_plane && have_search_origin) {
      const auto value = message.instantiate<sensor_msgs::PointCloud2>();
      if (!value) continue;
      ++output.occupancy_attempts;
      ++map_revision;
      wp::FermatRefinementInput input;
      input.occupied_voxel_centers = cloudPoints(*value);
      input.coarse_normal = coarse_normal;
      input.plane_reference = plane;
      input.search_origin = search_origin;
      input.map_revision = map_revision;
      wp::FermatRefinementResult result = refinement.refine(input);
      output.cpp_reason = result.reason;
      if (result.success) {
        output.cpp_fermat_success = true;
        output.cpp_map_time = message.getTime().toSec();
        cpp_geometry.have_hub = true;
        cpp_geometry.have_normal = true;
        cpp_geometry.have_directions = true;
        cpp_geometry.hub = result.fermat_hub;
        cpp_geometry.normal = result.normal;
        cpp_geometry.directions = result.directions;
        tower_at_cpp = tower;
      }
    }
    if (!have_search_origin && stop && coarse_ready && have_coarse_normal &&
        have_plane && have_odometry) {
      // 与生产FSM一致：粗几何锁定时冻结p_H,F，等待其后的新地图；不能
      // 在地图到达时再取一个更晚的里程计位置。
      search_origin = odometry;
      have_search_origin = true;
    }
  }
  bag.close();

  if (output.cpp_fermat_success) {
    const wp::BladeRestAngleResult angle =
        estimateAngle(cpp_geometry, tower_at_cpp);
    if (angle.success) {
      output.cpp_angle = angle.restAngleDeg();
      output.cpp_error = absoluteError(output.cpp_angle,
                                       output.expected_angle);
      output.axis_source = angle.axis_source;
    } else {
      output.cpp_reason += "; rest angle: " + angle.reason;
    }
  }
  if (python_geometry.have_hub && python_geometry.have_normal &&
      python_geometry.have_directions) {
    const wp::BladeRestAngleResult angle =
        estimateAngle(python_geometry, tower_at_python);
    if (angle.success) output.python_angle = angle.restAngleDeg();
  }
  if (output.cpp_fermat_success && python_geometry.have_hub) {
    output.hub_delta_m = (cpp_geometry.hub - python_geometry.hub).norm();
  }
  if (std::isfinite(output.cpp_angle) &&
      std::isfinite(output.python_angle)) {
    output.cpp_python_delta =
        std::abs(output.cpp_angle - output.python_angle);
  }
  return output;
}

void print(const Evaluation& value) {
  std::cout << csv(value.bag) << ',' << value.expected_angle << ','
            << csv(value.recorded_label) << ',' << value.occupancy_attempts
            << ',' << (value.cpp_fermat_success ? "true" : "false") << ','
            << std::setprecision(10) << value.cpp_map_time << ','
            << value.cpp_angle << ',' << value.cpp_error << ','
            << value.python_angle << ',' << value.cpp_python_delta << ','
            << value.hub_delta_m << ',' << csv(value.axis_source) << ','
            << csv(value.cpp_reason) << '\n';
}

}  // namespace

int main(int argc, char** argv) {
  if (argc < 2) {
    std::cerr << "用法: stop_angle_bag_evaluator <bag> [bag ...]\n";
    return 2;
  }
  std::cout << "bag,command_angle_deg,recorded_label,occupancy_attempts,"
               "cpp_fermat_success,cpp_map_time_s,cpp_angle_deg,"
               "cpp_direct_command_delta_deg,python_recorded_angle_deg,"
               "cpp_python_delta_deg,hub_delta_m,axis_source,detail\n";
  bool any_failure = false;
  for (int index = 1; index < argc; ++index) {
    try {
      const Evaluation result = evaluate(argv[index]);
      print(result);
      any_failure = any_failure || !result.cpp_fermat_success;
    } catch (const std::exception& error) {
      Evaluation result;
      result.bag = displayName(argv[index]);
      result.expected_angle = expectedAngle(argv[index]);
      result.recorded_label = recordedLabel(argv[index]);
      result.cpp_reason = error.what();
      print(result);
      any_failure = true;
    }
  }
  return any_failure ? 1 : 0;
}
