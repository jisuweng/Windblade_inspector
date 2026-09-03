#include <wtb_perception/tower/tower_profile_pipeline.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iomanip>
#include <limits>
#include <mutex>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include <geometry_msgs/PointStamped.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/PointField.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Header.h>
#include <std_msgs/String.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

namespace wtb_perception {
namespace {

using tower::PointVector;
using tower::TowerPipelineConfig;
using tower::TowerProfile;
using tower::TowerProfilePipeline;

std::string normalizedFrame(std::string frame) {
  while (!frame.empty() && frame.front() == '/') {
    frame.erase(frame.begin());
  }
  return frame;
}

template <typename T>
T byteSwapped(T value) {
  T result;
  const auto* source = reinterpret_cast<const std::uint8_t*>(&value);
  auto* target = reinterpret_cast<std::uint8_t*>(&result);
  std::reverse_copy(source, source + sizeof(T), target);
  return result;
}

bool readCoordinate(const sensor_msgs::PointCloud2& cloud,
                    const sensor_msgs::PointField& field,
                    std::size_t point_offset, double* value) {
  const std::size_t offset = point_offset + field.offset;
  if (field.count == 0U || offset >= cloud.data.size()) {
    return false;
  }
  if (field.datatype == sensor_msgs::PointField::FLOAT32 &&
      offset + sizeof(float) <= cloud.data.size()) {
    float scalar;
    std::memcpy(&scalar, cloud.data.data() + offset, sizeof(scalar));
    if (cloud.is_bigendian) {
      scalar = byteSwapped(scalar);
    }
    *value = scalar;
    return true;
  }
  if (field.datatype == sensor_msgs::PointField::FLOAT64 &&
      offset + sizeof(double) <= cloud.data.size()) {
    double scalar;
    std::memcpy(&scalar, cloud.data.data() + offset, sizeof(scalar));
    if (cloud.is_bigendian) {
      scalar = byteSwapped(scalar);
    }
    *value = scalar;
    return true;
  }
  return false;
}

bool findField(const sensor_msgs::PointCloud2& cloud, const std::string& name,
               sensor_msgs::PointField* result) {
  for (const auto& field : cloud.fields) {
    if (field.name == name) {
      *result = field;
      return true;
    }
  }
  return false;
}

struct DecodedCloud {
  PointVector points;
  std::vector<std::size_t> byte_offsets;
};

bool decodeCloud(const sensor_msgs::PointCloud2& cloud, DecodedCloud* decoded) {
  sensor_msgs::PointField x_field;
  sensor_msgs::PointField y_field;
  sensor_msgs::PointField z_field;
  if (!findField(cloud, "x", &x_field) || !findField(cloud, "y", &y_field) ||
      !findField(cloud, "z", &z_field) || cloud.point_step == 0U) {
    return false;
  }
  decoded->points.clear();
  decoded->byte_offsets.clear();
  decoded->points.reserve(static_cast<std::size_t>(cloud.width) * cloud.height);
  decoded->byte_offsets.reserve(decoded->points.capacity());
  for (std::uint32_t row = 0; row < cloud.height; ++row) {
    for (std::uint32_t column = 0; column < cloud.width; ++column) {
      const std::size_t offset = static_cast<std::size_t>(row) * cloud.row_step +
                                 static_cast<std::size_t>(column) * cloud.point_step;
      double x = 0.0;
      double y = 0.0;
      double z = 0.0;
      if (offset + cloud.point_step > cloud.data.size() ||
          !readCoordinate(cloud, x_field, offset, &x) ||
          !readCoordinate(cloud, y_field, offset, &y) ||
          !readCoordinate(cloud, z_field, offset, &z)) {
        return false;
      }
      if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) {
        decoded->points.emplace_back(x, y, z);
        decoded->byte_offsets.push_back(offset);
      }
    }
  }
  return true;
}

sensor_msgs::PointCloud2 subsetCloud(const sensor_msgs::PointCloud2& input,
                                    const std::vector<std::size_t>& offsets,
                                    const std::vector<bool>* removal_mask,
                                    bool select_removed,
                                    const std::string& normalized_frame) {
  sensor_msgs::PointCloud2 output;
  output.header = input.header;
  output.header.frame_id = normalized_frame;
  output.height = 1;
  output.fields = input.fields;
  output.is_bigendian = input.is_bigendian;
  output.point_step = input.point_step;
  output.is_dense = true;
  for (std::size_t index = 0; index < offsets.size(); ++index) {
    const bool removed = removal_mask != nullptr && (*removal_mask)[index];
    if (removal_mask != nullptr && removed != select_removed) {
      continue;
    }
    const auto begin = input.data.begin() +
                       static_cast<std::ptrdiff_t>(offsets[index]);
    output.data.insert(output.data.end(), begin, begin + input.point_step);
  }
  output.width = static_cast<std::uint32_t>(
      output.point_step == 0U ? 0U : output.data.size() / output.point_step);
  output.row_step = output.width * output.point_step;
  return output;
}

}  // namespace

class TowerProfileNode {
 public:
  TowerProfileNode()
      : private_node_("~"), pipeline_config_(loadPipelineConfig()),
        pipeline_(pipeline_config_),
        axis_generation_(randomGeneration()) {
    loadInterfaceConfig();
    output_pub_ = node_.advertise<sensor_msgs::PointCloud2>(output_topic_, 1);
    if (publish_removed_) {
      removed_pub_ = node_.advertise<sensor_msgs::PointCloud2>(removed_topic_, 1);
    }
    if (publish_markers_) {
      marker_pub_ =
          node_.advertise<visualization_msgs::MarkerArray>(markers_topic_, 1);
    }
    status_pub_ = node_.advertise<std_msgs::String>(status_topic_, 1, true);
    ready_pub_ = node_.advertise<std_msgs::Bool>(ready_topic_, 1, true);
    reference_pub_ =
        node_.advertise<geometry_msgs::PointStamped>(reference_topic_, 1);
    axis_reference_pub_ = node_.advertise<geometry_msgs::PointStamped>(
        axis_reference_topic_, 1, true);
    axis_identity_pub_ = node_.advertise<std_msgs::Header>(
        axis_identity_topic_, 1, true);
    odom_sub_ = node_.subscribe(odom_topic_, 5, &TowerProfileNode::odomCallback,
                                this);
    cloud_sub_ = node_.subscribe(input_topic_, 1,
                                 &TowerProfileNode::cloudCallback, this);
    stop_sub_ = node_.subscribe(stop_topic_, 1,
                                &TowerProfileNode::stopCallback, this);
    hub_sub_ = node_.subscribe(hub_topic_, 1, &TowerProfileNode::hubCallback,
                               this);
    publishReady(false);
    publishInvalidAxis(ros::Time::now());
    publishStatus("waiting for odometry", 0U, 0U, 0U);
    ROS_INFO_STREAM("tower profile C++ node ready: input=" << input_topic_
                    << " output=" << output_topic_);
  }

 private:
  TowerPipelineConfig loadPipelineConfig() {
    TowerPipelineConfig value;
#define LOAD_PARAM(name) private_node_.param(#name, value.name, value.name)
    LOAD_PARAM(bootstrap_z_min);
    LOAD_PARAM(bootstrap_z_max);
    LOAD_PARAM(bootstrap_range_min);
    LOAD_PARAM(bootstrap_range_max);
    LOAD_PARAM(bootstrap_min_frames);
    LOAD_PARAM(bootstrap_max_points);
    LOAD_PARAM(bootstrap_voxel_size);
    LOAD_PARAM(fit_interval);
    LOAD_PARAM(stable_fit_count);
    LOAD_PARAM(stable_center_distance);
    LOAD_PARAM(stable_radius_rmse);
#undef LOAD_PARAM
#define LOAD_PROFILE(name) \
  private_node_.param(#name, value.profile.name, value.profile.name)
    LOAD_PROFILE(height_bin_size);
    LOAD_PROFILE(radius_min);
    LOAD_PROFILE(radius_max);
    LOAD_PROFILE(radial_histogram_bin);
    LOAD_PROFILE(fit_distance_threshold);
    LOAD_PROFILE(min_points_per_bin);
    LOAD_PROFILE(min_profile_bins);
    LOAD_PROFILE(min_height_span);
    LOAD_PROFILE(min_bootstrap_angle_deg);
    LOAD_PROFILE(max_profile_step);
    LOAD_PROFILE(max_center_condition);
    LOAD_PROFILE(fit_max_points);
    LOAD_PROFILE(ransac_iterations);
    LOAD_PROFILE(tracking_lookahead);
    LOAD_PROFILE(tracking_search_width);
    LOAD_PROFILE(tracking_distance_threshold);
    LOAD_PROFILE(tracking_min_points);
    LOAD_PROFILE(tracking_min_angle_deg);
    LOAD_PROFILE(tracking_alpha);
    LOAD_PROFILE(max_taper_per_meter);
    LOAD_PROFILE(max_radius_increase);
    LOAD_PROFILE(max_predicted_bins);
    LOAD_PROFILE(occlusion_monitor_z_window);
    LOAD_PROFILE(occlusion_shell_width);
    LOAD_PROFILE(occlusion_outer_margin);
    LOAD_PROFILE(occlusion_max_radial_offset);
    LOAD_PROFILE(occlusion_min_outer_points);
    LOAD_PROFILE(occlusion_min_outer_fraction);
    LOAD_PROFILE(occlusion_min_supported_bins);
    LOAD_PROFILE(occlusion_min_missing_bins);
    LOAD_PROFILE(occlusion_radius_jump);
    LOAD_PROFILE(occlusion_min_jump_bins);
    LOAD_PROFILE(occlusion_required_signals);
    LOAD_PROFILE(occlusion_consecutive_frames);
    LOAD_PROFILE(occlusion_guidance_lookahead);
    LOAD_PROFILE(confirmed_inner_margin);
    LOAD_PROFILE(confirmed_outer_margin);
    LOAD_PROFILE(predicted_inner_margin);
    LOAD_PROFILE(predicted_outer_margin);
    LOAD_PROFILE(remove_solid_tower);
#undef LOAD_PROFILE
    return value;
  }

  void loadInterfaceConfig() {
    private_node_.param("input_topic", input_topic_,
                        std::string("/wtb/current_cloud_world"));
    private_node_.param("odom_topic", odom_topic_, std::string("/wtb/odom"));
    private_node_.param("output_topic", output_topic_,
                        std::string("/wtb/cloud_without_tower"));
    private_node_.param("removed_topic", removed_topic_,
                        std::string("/wtb/removed_tower_cloud"));
    private_node_.param("markers_topic", markers_topic_,
                        std::string("/wtb/tower_profile/markers"));
    private_node_.param("status_topic", status_topic_,
                        std::string("/wtb/tower_profile/status"));
    private_node_.param("ready_topic", ready_topic_,
                        std::string("/wtb/tower_profile/ready"));
    private_node_.param("reference_topic", reference_topic_,
                        std::string("/wtb/tower_profile/reference"));
    private_node_.param("axis_reference_topic", axis_reference_topic_,
                        std::string("/wtb/tower_profile/axis_reference"));
    private_node_.param(
        "axis_reference_identity_topic", axis_identity_topic_,
        std::string("/wtb/tower_profile/axis_reference_identity"));
    private_node_.param("stop_position_topic", stop_topic_,
                        std::string("/wtb/climb/stop_at_position"));
    private_node_.param("hub_position_topic", hub_topic_,
                        std::string("/wtb/front_geometry_stop/hub"));
    private_node_.param("publish_rate", publish_rate_, 0.0);
    private_node_.param("publish_removed", publish_removed_, true);
    private_node_.param("publish_markers", publish_markers_, true);
  }

  static std::uint32_t randomGeneration() {
    std::random_device source;
    std::uint32_t value = source();
    return value == 0U ? 1U : value;
  }

  void publishReady(bool ready) {
    std_msgs::Bool message;
    message.data = ready;
    ready_pub_.publish(message);
  }

  void publishInvalidAxis(const ros::Time& stamp) {
    axis_identity_pub_.publish(std_msgs::Header());
    geometry_msgs::PointStamped invalid;
    invalid.header.stamp = stamp;
    invalid.point.x = std::numeric_limits<double>::quiet_NaN();
    invalid.point.y = invalid.point.x;
    invalid.point.z = invalid.point.x;
    axis_reference_pub_.publish(invalid);
  }

  void reset(const ros::Time& stamp) {
    ++axis_generation_;
    if (axis_generation_ == 0U) {
      axis_generation_ = 1U;
    }
    pipeline_.reset();
    have_odom_ = false;
    odom_frame_.clear();
    model_frame_.clear();
    last_stamp_ = ros::Time();
    last_publish_stamp_ = ros::Time();
    publishReady(false);
    publishInvalidAxis(stamp);
  }

  bool shouldProcess(const ros::Time& stamp) {
    if (!last_stamp_.isZero() && stamp < last_stamp_) {
      ROS_WARN("point-cloud time moved backwards; resetting tower model");
      reset(stamp);
    }
    last_stamp_ = stamp;
    if (publish_rate_ <= 0.0 || last_publish_stamp_.isZero() ||
        (stamp - last_publish_stamp_).toSec() >= 1.0 / publish_rate_) {
      last_publish_stamp_ = stamp;
      return true;
    }
    return false;
  }

  void odomCallback(const nav_msgs::OdometryConstPtr& message) {
    const std::string frame = normalizedFrame(message->header.frame_id);
    const Eigen::Vector3d position(message->pose.pose.position.x,
                                   message->pose.pose.position.y,
                                   message->pose.pose.position.z);
    if (frame.empty() || !position.allFinite()) {
      ROS_ERROR_THROTTLE(1.0, "ignoring invalid tower-profile odometry");
      return;
    }
    std::lock_guard<std::mutex> guard(mutex_);
    if (!model_frame_.empty() && frame != model_frame_) {
      ROS_ERROR_THROTTLE(1.0, "tower-profile odometry/model frame mismatch");
      return;
    }
    latest_odom_ = position;
    have_odom_ = true;
    odom_frame_ = frame;
    pipeline_.initializeOdometry(position.z());
    const ros::Time stamp = message->header.stamp.isZero()
                                ? ros::Time::now()
                                : message->header.stamp;
    publishReferences(stamp, model_frame_.empty() ? odom_frame_ : model_frame_);
  }

  void stopCallback(const std_msgs::BoolConstPtr& message) {
    if (!message->data) {
      return;
    }
    std::lock_guard<std::mutex> guard(mutex_);
    pipeline_.requestStop(have_odom_ ? latest_odom_.z()
                                    : std::numeric_limits<double>::quiet_NaN());
    ROS_INFO("tower model frozen by stop-position topic");
  }

  void hubCallback(const geometry_msgs::PointStampedConstPtr& message) {
    std::lock_guard<std::mutex> guard(mutex_);
    pipeline_.setHubHeight(message->point.z);
  }

  void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& message) {
    const ros::Time stamp =
        message->header.stamp.isZero() ? ros::Time::now() : message->header.stamp;
    const std::string frame = normalizedFrame(message->header.frame_id);
    std::lock_guard<std::mutex> guard(mutex_);
    if (frame.empty()) {
      ROS_ERROR_THROTTLE(1.0, "ignoring tower cloud with empty frame");
      return;
    }
    if (!shouldProcess(stamp)) {
      return;
    }
    if (odom_frame_.empty() || frame != odom_frame_) {
      ROS_ERROR_THROTTLE(1.0, "tower cloud/odometry frame mismatch");
      return;
    }
    if (!model_frame_.empty() && frame != model_frame_) {
      ROS_ERROR_THROTTLE(1.0, "tower cloud/model frame mismatch");
      return;
    }
    if (model_frame_.empty()) {
      model_frame_ = frame;
    }
    if (!have_odom_) {
      publishStatus("waiting for odometry", 0U, 0U, 0U);
      return;
    }
    DecodedCloud decoded;
    if (!decodeCloud(*message, &decoded)) {
      ROS_WARN_THROTTLE(1.0, "input cloud has unsupported or invalid x/y/z fields");
      return;
    }
    if (decoded.points.empty()) {
      const sensor_msgs::PointCloud2 empty = subsetCloud(
          *message, decoded.byte_offsets, nullptr, false, frame);
      output_pub_.publish(empty);
      if (publish_removed_) {
        removed_pub_.publish(empty);
      }
      return;
    }

    const tower::TowerPipelineOutput output =
        pipeline_.process(decoded.points, latest_odom_, stamp.toSec());
    if (!output.model_ready) {
      const std::vector<std::size_t> no_points;
      const sensor_msgs::PointCloud2 empty =
          subsetCloud(*message, no_points, nullptr, false, frame);
      output_pub_.publish(empty);
      if (publish_removed_) {
        removed_pub_.publish(empty);
      }
      std::ostringstream detail;
      detail << "collecting model; tower-free output held until model is ready "
             << "(total=" << decoded.points.size()
             << ", bootstrap_frames=" << pipeline_.bootstrapFrames()
             << ", stable=" << pipeline_.stableCount() << ')';
      publishStatus(detail.str(), decoded.points.size(), 0U, 0U);
      return;
    }

    const sensor_msgs::PointCloud2 kept = subsetCloud(
        *message, decoded.byte_offsets, &output.removal_mask, false, frame);
    const sensor_msgs::PointCloud2 removed = subsetCloud(
        *message, decoded.byte_offsets, &output.removal_mask, true, frame);
    output_pub_.publish(kept);
    if (publish_removed_) {
      removed_pub_.publish(removed);
    }
    publishReferences(stamp, model_frame_);
    publishMarkers(stamp, model_frame_);
    publishStatus("", decoded.points.size(), kept.width, removed.width);
  }

  void publishReferences(const ros::Time& stamp, const std::string& frame) {
    const TowerProfile* model = pipeline_.model();
    if (model == nullptr || !have_odom_ || frame.empty()) {
      return;
    }
    const tower::RadiusEstimate radius =
        model->radiusForBin(model->binIndex(latest_odom_.z()), profileConfig());
    if (radius.valid) {
      geometry_msgs::PointStamped reference;
      reference.header.stamp = stamp;
      reference.header.frame_id = frame;
      reference.point.x = model->center_xy.x();
      reference.point.y = model->center_xy.y();
      reference.point.z = radius.radius;
      reference_pub_.publish(reference);
    }
    if (model->confirmed.empty()) {
      return;
    }
    const int top_bin = *model->confirmed.rbegin();
    geometry_msgs::PointStamped axis;
    axis.header.stamp = stamp;
    axis.header.frame_id = frame;
    axis.point.x = model->center_xy.x();
    axis.point.y = model->center_xy.y();
    axis.point.z = model->origin_z + (top_bin + 0.5) * model->bin_size;
    std_msgs::Header identity = axis.header;
    identity.seq = axis_generation_;
    axis_reference_pub_.publish(axis);
    axis_identity_pub_.publish(identity);
  }

  const tower::TowerProfileConfig& profileConfig() const {
    return pipeline_config_.profile;
  }

  void publishMarkers(const ros::Time& stamp, const std::string& frame) {
    if (!publish_markers_ || pipeline_.model() == nullptr) {
      return;
    }
    const TowerProfile& model = *pipeline_.model();
    visualization_msgs::MarkerArray array;
    visualization_msgs::Marker clear;
    clear.header.stamp = stamp;
    clear.header.frame_id = frame;
    clear.action = visualization_msgs::Marker::DELETEALL;
    array.markers.push_back(clear);
    if (model.confirmed.empty()) {
      marker_pub_.publish(array);
      return;
    }
    const int min_bin = *model.confirmed.begin();
    int max_bin = *model.confirmed.rbegin();
    if (!model.guidance_radii.empty()) {
      max_bin = std::max(max_bin, model.guidance_radii.rbegin()->first);
    }
    visualization_msgs::Marker axis;
    axis.header = clear.header;
    axis.ns = "tower_profile_axis";
    axis.type = visualization_msgs::Marker::LINE_STRIP;
    axis.action = visualization_msgs::Marker::ADD;
    axis.scale.x = 0.08;
    axis.color.r = 0.1;
    axis.color.g = 1.0;
    axis.color.b = 0.2;
    axis.color.a = 1.0;
    geometry_msgs::Point lower;
    lower.x = model.center_xy.x();
    lower.y = model.center_xy.y();
    lower.z = model.origin_z + min_bin * model.bin_size;
    geometry_msgs::Point upper = lower;
    upper.z = model.origin_z + (max_bin + 1) * model.bin_size;
    axis.points = {lower, upper};
    array.markers.push_back(axis);
    int marker_id = 0;
    const int stride = std::max(1, static_cast<int>(std::lround(2.0 / model.bin_size)));
    auto append_rings = [&](const std::map<int, double>& radii,
                            const std::string& name, float red, float green,
                            float blue, float alpha) {
      int ordinal = 0;
      for (const auto& item : radii) {
        if (ordinal++ % stride != 0) {
          continue;
        }
        visualization_msgs::Marker ring;
        ring.header = clear.header;
        ring.ns = name;
        ring.id = marker_id++;
        ring.type = visualization_msgs::Marker::LINE_STRIP;
        ring.action = visualization_msgs::Marker::ADD;
        ring.scale.x = 0.05;
        ring.color.r = red;
        ring.color.g = green;
        ring.color.b = blue;
        ring.color.a = alpha;
        const double z = model.origin_z + (item.first + 0.5) * model.bin_size;
        for (int sample = 0; sample <= 36; ++sample) {
          const double angle = 2.0 * M_PI * sample / 36.0;
          geometry_msgs::Point point;
          point.x = model.center_xy.x() + item.second * std::cos(angle);
          point.y = model.center_xy.y() + item.second * std::sin(angle);
          point.z = z;
          ring.points.push_back(point);
        }
        array.markers.push_back(ring);
      }
    };
    std::map<int, double> confirmed;
    for (int bin : model.confirmed) {
      confirmed[bin] = model.radii.at(bin);
    }
    append_rings(confirmed, "tower_profile_rings", 0.1F, 0.7F, 1.0F, 0.8F);
    append_rings(model.guidance_radii, "tower_profile_occlusion_guidance", 1.0F,
                 0.55F, 0.05F, 0.9F);
    marker_pub_.publish(array);
  }

  void publishStatus(const std::string& detail, std::size_t total,
                     std::size_t kept, std::size_t removed) {
    const TowerProfile* model = pipeline_.model();
    std::ostringstream text;
    text << pipeline_.state() << ": ";
    if (!detail.empty()) {
      text << detail;
    } else {
      const auto& tracking = pipeline_.trackingStatus();
      text << "total=" << total << ", kept=" << kept << ", removed=" << removed
           << ", bootstrap_frames=" << pipeline_.bootstrapFrames()
           << ", stable=" << pipeline_.stableCount()
           << ", frozen=" << (tracking.frozen ? "True" : "False")
           << ", frames=" << tracking.occlusion_frames
           << ", gaps=" << tracking.missing_bins
           << ", jumps=" << tracking.jump_bins
           << ", outer=" << tracking.outer_points
           << ", shell=" << tracking.shell_points
           << ", signals=" << tracking.signals
           << ", guide_bins=" << (model == nullptr ? 0U : model->guidance_radii.size());
    }
    if (model != nullptr && !model->confirmed.empty()) {
      const int first = *model->confirmed.begin();
      const int last = *model->confirmed.rbegin();
      text << std::fixed << std::setprecision(3)
           << ", center=(" << model->center_xy.x() << ',' << model->center_xy.y()
           << "), z=[" << std::setprecision(2)
           << model->origin_z + first * model->bin_size << ','
           << model->origin_z + (last + 1) * model->bin_size << "], bins="
           << model->confirmed.size() << std::setprecision(3)
           << ", fit_mad=" << model->fit_mad << std::setprecision(1)
           << ", condition=" << model->center_condition;
    }
    std_msgs::String message;
    message.data = text.str();
    status_pub_.publish(message);
    publishReady(model != nullptr);
    ROS_INFO_STREAM_THROTTLE(1.0, "[TowerProfile] " << message.data);
  }

  ros::NodeHandle node_;
  ros::NodeHandle private_node_;
  TowerPipelineConfig pipeline_config_;
  TowerProfilePipeline pipeline_;
  std::mutex mutex_;
  ros::Publisher output_pub_;
  ros::Publisher removed_pub_;
  ros::Publisher marker_pub_;
  ros::Publisher status_pub_;
  ros::Publisher ready_pub_;
  ros::Publisher reference_pub_;
  ros::Publisher axis_reference_pub_;
  ros::Publisher axis_identity_pub_;
  ros::Subscriber odom_sub_;
  ros::Subscriber cloud_sub_;
  ros::Subscriber stop_sub_;
  ros::Subscriber hub_sub_;
  std::string input_topic_;
  std::string odom_topic_;
  std::string output_topic_;
  std::string removed_topic_;
  std::string markers_topic_;
  std::string status_topic_;
  std::string ready_topic_;
  std::string reference_topic_;
  std::string axis_reference_topic_;
  std::string axis_identity_topic_;
  std::string stop_topic_;
  std::string hub_topic_;
  double publish_rate_{0.0};
  bool publish_removed_{true};
  bool publish_markers_{true};
  bool have_odom_{false};
  Eigen::Vector3d latest_odom_{Eigen::Vector3d::Zero()};
  std::string odom_frame_;
  std::string model_frame_;
  ros::Time last_stamp_;
  ros::Time last_publish_stamp_;
  std::uint32_t axis_generation_;
};

}  // namespace wtb_perception

int main(int argc, char** argv) {
  ros::init(argc, argv, "automatic_tower_profile_filter");
  wtb_perception::TowerProfileNode node;
  ros::spin();
  return 0;
}
