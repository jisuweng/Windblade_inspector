#pragma once

#include <cstdint>
#include <string>

#include <Eigen/Core>

#include <ros/time.h>

#include "wtb_control/controller_types.hpp"

namespace wtb_control {

struct HubControllerConfig {
  double stale_timeout{1.0};
  double position_kp{0.30};
  double position_deadband{0.20};
  double arrival_yaw_tolerance{0.08726646259971647};
  double arrival_hold_time{0.50};
  double ack_repeat_period{0.50};
  int target_confirmations{3};
  double same_id_position_tolerance{0.01};
  double same_id_yaw_tolerance{0.0017453292519943296};
};

class HubController {
 public:
  void configure(const HubControllerConfig& config);
  void setTargetReady(bool ready, const VehicleStateSnapshot& vehicle,
                      const ros::Time& now);
  void updateTargetIdentity(std::uint32_t sequence, const ros::Time& stamp,
                            const std::string& frame,
                            const VehicleStateSnapshot& vehicle,
                            const ros::Time& now);
  void invalidateTargetIdentity();
  void updateTargetPose(const Eigen::Vector3d& position, double yaw,
                        const ros::Time& stamp, const std::string& frame,
                        const VehicleStateSnapshot& vehicle,
                        const ros::Time& now);
  void tryAcceptTarget(const VehicleStateSnapshot& vehicle,
                       const ros::Time& now);
  bool targetFresh(const VehicleStateSnapshot& vehicle,
                   const ros::Time& now) const;
  HubControlResult computeReference(const VehicleStateSnapshot& vehicle,
                                    const ros::Time& now);
  void resetForAuthorityChange();
  void clearTarget();

 private:
  struct Identity {
    std::uint32_t sequence{0};
    ros::Time stamp;
    std::string frame;
  };
  struct TargetPose {
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};
    double yaw{0.0};
    ros::Time stamp;
    std::string frame;
  };

  bool sameIdentity(const Identity& lhs, const Identity& rhs) const;
  bool ageFresh(const ros::Time& now, const ros::Time& received,
                double timeout) const;
  void clearAcceptedTarget();

  HubControllerConfig config_;
  bool target_ready_{false};
  bool have_target_identity_{false};
  Identity target_identity_;
  bool have_target_pose_{false};
  TargetPose target_pose_;
  bool have_candidate_{false};
  Identity candidate_identity_;
  Eigen::Vector3d candidate_position_{Eigen::Vector3d::Zero()};
  double candidate_yaw_{0.0};
  int candidate_confirmations_{0};
  bool have_accepted_target_{false};
  Identity accepted_identity_;
  Eigen::Vector3d accepted_position_{Eigen::Vector3d::Zero()};
  double accepted_yaw_{0.0};
  ros::Time accepted_received_;
  ros::Time arrival_started_;
  ros::Time last_ack_time_;
};

}  // namespace wtb_control
