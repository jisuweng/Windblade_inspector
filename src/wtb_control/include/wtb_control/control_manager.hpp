#pragma once

#include <cstdint>
#include <string>

#include <Eigen/Core>

#include <ros/time.h>
#include <sensor_msgs/PointCloud2.h>

#include "wtb_control/blade_controller.hpp"
#include "wtb_control/command_limiter.hpp"
#include "wtb_control/controller_types.hpp"
#include "wtb_control/hub_controller.hpp"
#include "wtb_control/mission_status_wire.hpp"
#include "wtb_control/tower_controller.hpp"

namespace wtb_control {

struct ControlManagerConfig {
  double authority_hold_duration{0.35};
  TowerControllerConfig tower;
  HubControllerConfig hub;
  BladeControllerConfig blade;
};

struct AuthorityTransitionResult {
  MissionAuthorityUpdate update{MissionAuthorityUpdate::UNCHANGED};
  bool command_limiter_reset{false};
  bool controllers_reset{false};
  bool tower_climb_entry_reset{false};
};

struct ControlManagerResult {
  ControlReference reference;
  bool authority_active{false};
  std::string phase{"WAITING"};
  std::string detail{"no FSM epoch"};

  bool target_reached_ack_due{false};
  std::uint32_t target_sequence{0};
  ros::Time target_stamp;
  std::string target_frame;

  bool blade_fault_due{false};
  std::uint32_t blade_fault_epoch{0};
  std::string blade_fault_text;
};

class ControlManager {
 public:
  explicit ControlManager(CommandLimiter* command_limiter);

  void configure(const ControlManagerConfig& config);
  AuthorityTransitionResult updateMissionAuthority(
      const DecodedMissionStatus& status, const ros::Time& received);
  ControlManagerResult compute(const VehicleStateSnapshot& vehicle,
                               const ros::Time& now, double dt,
                               bool control_allowed);

  void updateTowerReference(const Eigen::Vector3d& reference,
                            const std::string& frame,
                            const ros::Time& received);
  void updateFrontCloud(const sensor_msgs::PointCloud2& cloud,
                        const ros::Time& received);
  void setHubTargetReady(bool ready, const VehicleStateSnapshot& vehicle,
                         const ros::Time& now);
  void updateHubTargetIdentity(std::uint32_t sequence,
                               const ros::Time& stamp,
                               const std::string& frame,
                               const VehicleStateSnapshot& vehicle,
                               const ros::Time& now);
  void invalidateHubTargetIdentity();
  void updateHubTargetPose(const Eigen::Vector3d& position, double yaw,
                           const ros::Time& stamp, const std::string& frame,
                           const VehicleStateSnapshot& vehicle,
                           const ros::Time& now);
  void tryAcceptHubTarget(const VehicleStateSnapshot& vehicle,
                          const ros::Time& now);
  bool updateBladeActivePoints(const Eigen::Vector3d& observation_point,
                               const Eigen::Vector3d& flight_point,
                               const std::string& frame,
                               const ros::Time& stamp,
                               const ros::Time& received);
  bool updateBladeActiveSpeed(double speed);

  bool referenceValid(const VehicleStateSnapshot& vehicle,
                      const ros::Time& now) const;
  bool haveAuthority() const { return have_epoch_; }
  std::uint32_t epoch() const { return epoch_; }
  const std::string& missionState() const { return mission_state_; }
  const ros::Time& epochEntered() const { return epoch_entered_; }
  const ros::Time& authorityReceived() const { return epoch_received_; }
  const std::string& authorityPhase() const { return authority_phase_; }
  int currentBladeId() const { return current_blade_id_; }

 private:
  static ControlReference hardHold(const std::string& source,
                                   const std::string& detail);
  ControlManagerResult selectReference(const VehicleStateSnapshot& vehicle,
                                       const ros::Time& now, double dt);

  CommandLimiter* command_limiter_{nullptr};
  TowerController tower_controller_;
  HubController hub_controller_;
  BladeController blade_controller_;
  double authority_hold_duration_{0.35};

  bool have_epoch_{false};
  std::uint32_t epoch_{0};
  std::string mission_state_;
  ros::Time epoch_entered_;
  ros::Time epoch_received_;
  std::string authority_phase_{"WAITING"};
  ros::Time authority_phase_started_;
  int current_blade_id_{1};
};

}  // namespace wtb_control
