#include <gtest/gtest.h>

#include "wtb_control/mission_status_wire.hpp"

namespace wc = wtb_control;
using Status = wtb_interfaces::MissionStatus;

namespace {

ros::Time timeAt(const double seconds) {
  ros::Time value;
  value.fromSec(seconds);
  return value;
}

wc::MissionSnapshot snapshotAt(const std::uint32_t epoch,
                               const double entered,
                               const std::string& compatibility_state) {
  wc::MissionSnapshot snapshot;
  snapshot.compatibility_epoch = epoch;
  snapshot.compatibility_entered = timeAt(entered);
  snapshot.compatibility_state = compatibility_state;
  return snapshot;
}

}  // namespace

TEST(MissionStatusWire, MapsEnumsWithoutDependingOnInternalOrdinals) {
  EXPECT_EQ(wc::toWireMissionState(wc::MissionState::HUB_PROCESS),
            Status::MISSION_HUB_PROCESS);
  EXPECT_EQ(wc::toWireHubState(wc::HubState::HOLD_AND_REFINE),
            Status::HUB_HOLD_AND_REFINE);
  EXPECT_EQ(wc::toWireBladeState(wc::BladeState::EXECUTE_PATH),
            Status::BLADE_EXECUTE_PATH);
  EXPECT_EQ(wc::toWireBladeSegment(wc::BladeSegment::PURPLE_TO_BLUE),
            Status::BLADE_SEGMENT_PURPLE_TO_BLUE);
  EXPECT_EQ(wc::toWireFaultReason(wc::FaultReason::CONTROL_FAILED),
            Status::FAULT_CONTROL_FAILED);
  EXPECT_EQ(wc::toWireCompatibilityState("INSPECTION_FINISHED"),
            Status::COMPATIBILITY_INSPECTION_FINISHED);
  EXPECT_EQ(wc::toWireCompatibilityState("not-a-state"),
            Status::COMPATIBILITY_UNKNOWN);
}

TEST(MissionStatusWire, PreservesTowerHubBladeAuthorityFields) {
  wc::MissionSnapshot tower = snapshotAt(7, 10.0, "TOWER_CLIMB");
  tower.mission_state = wc::MissionState::TOWER_CLIMB;
  tower.current_blade_id = 1;

  wc::MissionSnapshot hub = snapshotAt(8, 20.0, "HUB_ALIGNMENT");
  hub.mission_state = wc::MissionState::HUB_PROCESS;
  hub.hub_state = wc::HubState::ALIGN_TARGET;
  hub.current_blade_id = 1;

  wc::MissionSnapshot blade = snapshotAt(9, 30.0, "BLADE_YELLOW");
  blade.mission_state = wc::MissionState::BLADE_INSPECTION;
  blade.hub_state = wc::HubState::COMPLETE;
  blade.blade_state = wc::BladeState::EXECUTE_PATH;
  blade.blade_segment = wc::BladeSegment::YELLOW;
  blade.current_blade_id = 2;

  const wc::MissionSnapshot snapshots[]{tower, hub, blade};
  bool have_authority = false;
  std::uint32_t current_epoch = 0;
  ros::Time current_entered_at;
  std::string current_state;
  for (const auto& snapshot : snapshots) {
    const Status wire = wc::makeMissionStatus(snapshot, timeAt(100.0));
    wc::DecodedMissionStatus decoded;
    ASSERT_TRUE(wc::decodeMissionStatus(wire, &decoded));
    EXPECT_EQ(wire.header.stamp, timeAt(100.0));
    EXPECT_EQ(decoded.epoch, snapshot.compatibility_epoch);
    EXPECT_EQ(decoded.state_entered_at, snapshot.compatibility_entered);
    EXPECT_EQ(decoded.compatibility_state, snapshot.compatibility_state);
    EXPECT_EQ(decoded.current_blade_id, snapshot.current_blade_id);
    EXPECT_EQ(wc::classifyMissionAuthority(
                  decoded, have_authority, current_epoch, current_entered_at,
                  current_state),
              wc::MissionAuthorityUpdate::CHANGED);
    have_authority = true;
    current_epoch = decoded.epoch;
    current_entered_at = decoded.state_entered_at;
    current_state = decoded.compatibility_state;
  }

  wc::DecodedMissionStatus duplicate;
  ASSERT_TRUE(wc::decodeMissionStatus(
      wc::makeMissionStatus(blade, timeAt(101.0)), &duplicate));
  EXPECT_EQ(wc::classifyMissionAuthority(
                duplicate, have_authority, current_epoch, current_entered_at,
                current_state),
            wc::MissionAuthorityUpdate::UNCHANGED);

  wc::DecodedMissionStatus stale;
  ASSERT_TRUE(wc::decodeMissionStatus(
      wc::makeMissionStatus(hub, timeAt(102.0)), &stale));
  EXPECT_EQ(wc::classifyMissionAuthority(
                stale, have_authority, current_epoch, current_entered_at,
                current_state),
            wc::MissionAuthorityUpdate::REJECT_OLDER);
}

TEST(MissionStatusWire, RejectsUnknownOrMissingAuthorityFields) {
  Status wire;
  wire.epoch = 1;
  wire.state_entered_at = timeAt(1.0);
  wire.compatibility_state = Status::COMPATIBILITY_UNKNOWN;
  wire.mission_state = Status::MISSION_INIT;
  wire.hub_state = Status::HUB_INACTIVE;
  wire.blade_state = Status::BLADE_INACTIVE;
  wire.blade_segment = Status::BLADE_SEGMENT_NONE;
  wire.fault_reason = Status::FAULT_NONE;
  wc::DecodedMissionStatus decoded;
  EXPECT_FALSE(wc::decodeMissionStatus(wire, &decoded));

  wire.compatibility_state = Status::COMPATIBILITY_INIT;
  wire.state_entered_at = ros::Time(0);
  EXPECT_FALSE(wc::decodeMissionStatus(wire, &decoded));
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
