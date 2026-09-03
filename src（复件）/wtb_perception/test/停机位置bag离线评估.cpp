#include <algorithm>
#include <cmath>
#include <cstdint>
#include <exception>
#include <iomanip>
#include <iostream>
#include <limits>
#include <numeric>
#include <sstream>
#include <string>
#include <vector>

#include <nav_msgs/Odometry.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>

#include "wtb_perception/front_geometry_detector.hpp"

namespace wp = wtb_perception;
namespace {

constexpr double kBurnInS = 5.0;
constexpr double kUpdatePeriodS = 0.10;

struct CloudFrame {
  double stamp_s{0.0};
  std::vector<Eigen::Vector3d> points;
};

struct OdomFrame {
  double header_stamp_s{0.0};
  double receipt_stamp_s{0.0};
  Eigen::Vector3d position{Eigen::Vector3d::Zero()};
};

struct BagData {
  double start_s{0.0};
  double end_s{0.0};
  double recorded_stop_s{std::numeric_limits<double>::quiet_NaN()};
  std::vector<CloudFrame> clouds;
  std::vector<OdomFrame> odometry;
};

struct TriggerResult {
  bool triggered{false};
  double stamp_s{std::numeric_limits<double>::quiet_NaN()};
  Eigen::Vector3d position{Eigen::Vector3d::Constant(
      std::numeric_limits<double>::quiet_NaN())};
  Eigen::Vector3d hub{Eigen::Vector3d::Constant(
      std::numeric_limits<double>::quiet_NaN())};
};

struct TrialResult {
  TriggerResult geometry;
  TriggerResult production;
  std::size_t updates{0};
  double runtime_median_ms{std::numeric_limits<double>::quiet_NaN()};
  double runtime_p95_ms{std::numeric_limits<double>::quiet_NaN()};
};

bool finite(const Eigen::Vector3d& value) {
  return value.array().isFinite().all();
}

std::string basename(const std::string& path) {
  const std::size_t end = path.find_last_of('/');
  if (end == std::string::npos) return path;
  const std::size_t start = path.find_last_of('/', end - 1);
  return path.substr(start == std::string::npos ? 0 : start + 1);
}

std::string csv(const std::string& value) {
  std::string escaped;
  for (const char character : value) {
    if (character == '"') escaped += '"';
    escaped += character;
  }
  return '"' + escaped + '"';
}

double percentile(std::vector<double> values, const double fraction) {
  if (values.empty()) return std::numeric_limits<double>::quiet_NaN();
  std::sort(values.begin(), values.end());
  const double index = fraction * static_cast<double>(values.size() - 1U);
  const std::size_t lower = static_cast<std::size_t>(std::floor(index));
  const std::size_t upper = static_cast<std::size_t>(std::ceil(index));
  const double ratio = index - static_cast<double>(lower);
  return values[lower] + ratio * (values[upper] - values[lower]);
}

std::vector<Eigen::Vector3d> cloudPoints(
    const sensor_msgs::PointCloud2& cloud) {
  std::vector<Eigen::Vector3d> points;
  points.reserve(static_cast<std::size_t>(cloud.width) * cloud.height);
  try {
    sensor_msgs::PointCloud2ConstIterator<float> x(cloud, "x");
    sensor_msgs::PointCloud2ConstIterator<float> y(cloud, "y");
    sensor_msgs::PointCloud2ConstIterator<float> z(cloud, "z");
    for (; x != x.end(); ++x, ++y, ++z) {
      const Eigen::Vector3d point(*x, *y, *z);
      if (finite(point)) points.push_back(point);
    }
  } catch (const std::runtime_error&) {
    points.clear();
  }
  return points;
}

bool isTriggeredStatus(const std::string& value) {
  return value.find("\"triggered\": true") != std::string::npos ||
         value.find("\"triggered\":true") != std::string::npos;
}

BagData loadBag(const std::string& path) {
  BagData output;
  rosbag::Bag bag;
  bag.open(path, rosbag::bagmode::Read);
  const std::vector<std::string> topics{
      "/wtb/cloud_without_tower", "/wtb/odom",
      "/wtb/front_geometry_stop", "/wtb/climb/stop"};
  rosbag::View full_view(bag);
  rosbag::View view(bag, rosbag::TopicQuery(topics));
  output.start_s = full_view.getBeginTime().toSec();
  output.end_s = full_view.getEndTime().toSec();
  for (const rosbag::MessageInstance& message : view) {
    const std::string topic = message.getTopic();
    if (topic == "/wtb/cloud_without_tower") {
      const auto value = message.instantiate<sensor_msgs::PointCloud2>();
      if (!value) continue;
      const double stamp_s = value->header.stamp.toSec();
      if (!std::isfinite(stamp_s)) continue;
      CloudFrame frame;
      frame.stamp_s = stamp_s;
      frame.points = cloudPoints(*value);
      output.clouds.push_back(std::move(frame));
    } else if (topic == "/wtb/odom") {
      const auto value = message.instantiate<nav_msgs::Odometry>();
      if (!value) continue;
      OdomFrame frame;
      frame.header_stamp_s = value->header.stamp.toSec();
      frame.receipt_stamp_s = message.getTime().toSec();
      frame.position = Eigen::Vector3d(
          value->pose.pose.position.x, value->pose.pose.position.y,
          value->pose.pose.position.z);
      if (std::isfinite(frame.header_stamp_s) && finite(frame.position)) {
        output.odometry.push_back(frame);
      }
    } else if (topic == "/wtb/front_geometry_stop") {
      const auto value = message.instantiate<std_msgs::String>();
      if (value && !std::isfinite(output.recorded_stop_s) &&
          isTriggeredStatus(value->data)) {
        output.recorded_stop_s = message.getTime().toSec();
      }
    } else if (topic == "/wtb/climb/stop") {
      const auto value = message.instantiate<std_msgs::Bool>();
      if (value && value->data && !std::isfinite(output.recorded_stop_s)) {
        output.recorded_stop_s = message.getTime().toSec();
      }
    }
  }
  bag.close();
  std::sort(output.clouds.begin(), output.clouds.end(),
            [](const CloudFrame& left, const CloudFrame& right) {
              return left.stamp_s < right.stamp_s;
            });
  std::sort(output.odometry.begin(), output.odometry.end(),
            [](const OdomFrame& left, const OdomFrame& right) {
              return left.header_stamp_s < right.header_stamp_s;
            });
  return output;
}

bool interpolateHeaderPosition(const std::vector<OdomFrame>& frames,
                               const double stamp_s,
                               Eigen::Vector3d* position) {
  if (frames.empty()) return false;
  const auto later = std::lower_bound(
      frames.begin(), frames.end(), stamp_s,
      [](const OdomFrame& frame, const double stamp) {
        return frame.header_stamp_s < stamp;
      });
  if (later == frames.begin()) {
    if (std::abs(later->header_stamp_s - stamp_s) > 0.15) return false;
    *position = later->position;
    return true;
  }
  if (later == frames.end()) {
    const auto& last = frames.back();
    if (stamp_s - last.header_stamp_s > 0.15) return false;
    *position = last.position;
    return true;
  }
  const auto& before = *(later - 1);
  const double span = later->header_stamp_s - before.header_stamp_s;
  if (span <= 1.0e-9) {
    *position = later->position;
    return true;
  }
  const double ratio = (stamp_s - before.header_stamp_s) / span;
  *position = before.position + ratio * (later->position - before.position);
  return finite(*position);
}

Eigen::Vector3d nearestReceiptPosition(const std::vector<OdomFrame>& frames,
                                       const double stamp_s) {
  if (frames.empty() || !std::isfinite(stamp_s)) {
    return Eigen::Vector3d::Constant(std::numeric_limits<double>::quiet_NaN());
  }
  const auto nearest = std::min_element(
      frames.begin(), frames.end(),
      [stamp_s](const OdomFrame& left, const OdomFrame& right) {
        return std::abs(left.receipt_stamp_s - stamp_s) <
               std::abs(right.receipt_stamp_s - stamp_s);
      });
  return nearest->position;
}

double maxReceiptHeight(const std::vector<OdomFrame>& frames,
                        const double beginning_s, const double ending_s) {
  double value = std::numeric_limits<double>::quiet_NaN();
  for (const auto& frame : frames) {
    if (frame.receipt_stamp_s < beginning_s ||
        frame.receipt_stamp_s > ending_s) {
      continue;
    }
    value = std::isfinite(value) ? std::max(value, frame.position.z())
                                 : frame.position.z();
  }
  return value;
}

double medianReceiptHeight(const std::vector<OdomFrame>& frames,
                           const double beginning_s, const double ending_s) {
  std::vector<double> values;
  for (const auto& frame : frames) {
    if (frame.receipt_stamp_s >= beginning_s &&
        frame.receipt_stamp_s <= ending_s) {
      values.push_back(frame.position.z());
    }
  }
  return percentile(std::move(values), 0.5);
}

TriggerResult triggerResult(const wp::FrontGeometryDetector& detector,
                            const double stamp_s,
                            const Eigen::Vector3d& position) {
  TriggerResult output;
  output.triggered = true;
  output.stamp_s = stamp_s;
  output.position = position;
  output.hub = detector.status().representative_hub;
  return output;
}

TrialResult replay(const BagData& bag, const std::uint32_t seed) {
  TrialResult output;
  if (bag.clouds.empty() || bag.odometry.empty()) return output;

  wp::FrontGeometryConfig production_config;
  production_config.seed = seed;
  wp::FrontGeometryConfig geometry_config = production_config;
  geometry_config.use_proximity_gate = false;
  wp::FrontGeometryDetector production(production_config);
  wp::FrontGeometryDetector geometry(geometry_config);

  const double beginning_s = std::max(
      bag.start_s + kBurnInS, bag.odometry.front().header_stamp_s);
  double ending_s = std::min(bag.end_s, bag.odometry.back().header_stamp_s);
  // 旧控制器发出stop后，后续轨迹已经受到制动动作影响，不能作为新控制器
  // 的反事实输入。停机位置对比只回放到旧系统的首次stop时刻。
  if (std::isfinite(bag.recorded_stop_s)) {
    ending_s = std::min(ending_s, bag.recorded_stop_s);
  }
  std::size_t cloud_begin = 0;
  std::size_t cloud_end = 0;
  std::vector<double> runtimes;
  for (std::size_t step = 0;; ++step) {
    const double stamp_s = beginning_s +
                           static_cast<double>(step) * kUpdatePeriodS;
    if (stamp_s > ending_s + 1.0e-9) break;
    while (cloud_begin < bag.clouds.size() &&
           bag.clouds[cloud_begin].stamp_s <=
               stamp_s - production_config.window_s) {
      ++cloud_begin;
    }
    cloud_end = std::max(cloud_end, cloud_begin);
    while (cloud_end < bag.clouds.size() &&
           bag.clouds[cloud_end].stamp_s <= stamp_s) {
      ++cloud_end;
    }
    Eigen::Vector3d position;
    if (!interpolateHeaderPosition(bag.odometry, stamp_s, &position)) {
      continue;
    }
    wp::FrontGeometryInput input;
    input.stamp_s = stamp_s;
    input.has_sensor_position = true;
    input.sensor_position = position;
    std::size_t point_count = 0;
    for (std::size_t index = cloud_begin; index < cloud_end; ++index) {
      point_count += bag.clouds[index].points.size();
    }
    input.points.reserve(point_count);
    for (std::size_t index = cloud_begin; index < cloud_end; ++index) {
      input.points.insert(input.points.end(), bag.clouds[index].points.begin(),
                          bag.clouds[index].points.end());
    }
    const wp::FrontGeometryObservation observation = production.observe(input);
    runtimes.push_back(observation.runtime_ms);
    ++output.updates;
    if (!output.geometry.triggered &&
        geometry.update(observation, position.z())) {
      output.geometry = triggerResult(geometry, stamp_s, position);
    }
    if (!output.production.triggered &&
        production.update(observation, position.z())) {
      output.production = triggerResult(production, stamp_s, position);
    }
    if (output.geometry.triggered && output.production.triggered) break;
  }
  output.runtime_median_ms = percentile(runtimes, 0.5);
  output.runtime_p95_ms = percentile(std::move(runtimes), 0.95);
  return output;
}

void printNumber(const double value) {
  if (std::isfinite(value)) std::cout << value;
}

void printVector(const Eigen::Vector3d& value) {
  for (int index = 0; index < 3; ++index) {
    if (index > 0) std::cout << ',';
    printNumber(value[index]);
  }
}

void printTrigger(const TriggerResult& trigger, const double bag_start_s) {
  std::cout << (trigger.triggered ? 1 : 0) << ',';
  printNumber(trigger.stamp_s - bag_start_s);
  std::cout << ',';
  printVector(trigger.position);
  std::cout << ',';
  printNumber(trigger.hub.z());
}

std::vector<std::uint32_t> seeds(int argc, char** argv, int* first_path) {
  std::vector<std::uint32_t> output{7U};
  *first_path = 1;
  if (argc > 1 && std::string(argv[1]) == "--all-seeds") {
    output.resize(10U);
    std::iota(output.begin(), output.end(), 0U);
    *first_path = 2;
  }
  return output;
}

}  // namespace

int main(int argc, char** argv) {
  int first_path = 1;
  const std::vector<std::uint32_t> trial_seeds = seeds(argc, argv, &first_path);
  if (argc <= first_path) {
    std::cerr << "usage: stop_position_bag_evaluator [--all-seeds] BAG...\n";
    return 2;
  }
  std::cout << std::fixed << std::setprecision(6);
  std::cout
      << "bag,seed,old_stop_s,old_x,old_y,old_z,old_max_z_5s,"
         "old_median_z_2_5s,old_overshoot_5s,"
         "cpp_geometry_triggered,cpp_geometry_s,cpp_geometry_x,"
         "cpp_geometry_y,cpp_geometry_z,cpp_geometry_hub_z,"
         "cpp_stop_triggered,cpp_stop_s,cpp_stop_x,cpp_stop_y,cpp_stop_z,"
         "cpp_stop_hub_z,cpp_minus_old_z,cpp_minus_old_s,cpp_before_old,"
         "updates,runtime_median_ms,runtime_p95_ms\n";
  int failures = 0;
  for (int index = first_path; index < argc; ++index) {
    const std::string path(argv[index]);
    try {
      const BagData bag = loadBag(path);
      const Eigen::Vector3d old_position = nearestReceiptPosition(
          bag.odometry, bag.recorded_stop_s);
      const double old_max_z = maxReceiptHeight(
          bag.odometry, bag.recorded_stop_s, bag.recorded_stop_s + 5.0);
      const double old_median_z = medianReceiptHeight(
          bag.odometry, bag.recorded_stop_s + 2.0,
          bag.recorded_stop_s + 5.0);
      for (const std::uint32_t seed : trial_seeds) {
        const TrialResult result = replay(bag, seed);
        std::cout << csv(basename(path)) << ',' << seed << ',';
        printNumber(bag.recorded_stop_s - bag.start_s);
        std::cout << ',';
        printVector(old_position);
        std::cout << ',';
        printNumber(old_max_z);
        std::cout << ',';
        printNumber(old_median_z);
        std::cout << ',';
        printNumber(old_max_z - old_position.z());
        std::cout << ',';
        printTrigger(result.geometry, bag.start_s);
        std::cout << ',';
        printTrigger(result.production, bag.start_s);
        std::cout << ',';
        printNumber(result.production.position.z() - old_position.z());
        std::cout << ',';
        printNumber(result.production.stamp_s - bag.recorded_stop_s);
        std::cout << ','
                  << (result.production.triggered &&
                              result.production.stamp_s <= bag.recorded_stop_s
                          ? 1
                          : 0)
                  << ',' << result.updates << ',';
        printNumber(result.runtime_median_ms);
        std::cout << ',';
        printNumber(result.runtime_p95_ms);
        std::cout << '\n';
        if (!result.production.triggered) ++failures;
      }
    } catch (const std::exception& error) {
      std::cerr << path << ": " << error.what() << '\n';
      ++failures;
    }
  }
  return failures == 0 ? 0 : 1;
}
