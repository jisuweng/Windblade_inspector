#pragma once

#include <cstdint>
#include <string>

namespace wtb_perception {

enum class FermatPhase { WAIT_CLIMB_STOP, WAIT_COARSE_GEOMETRY, WAIT_TARGET_REACHED,
                         WAIT_NEW_OCCUPANCY_MAP, SEARCHING_BRI, WAIT_FINAL_TARGET_REACHED,
                         GEOMETRY_CONVERGED, FAILED_HOLD };
std::string toString(FermatPhase phase);

struct FermatFsmConfig { int max_outer_iterations{8}; int max_search_failures{30}; double target_reach_timeout_s{180.0}; double session_timeout_s{600.0}; bool require_climb_stop{true}; };
struct FermatFsmContext { double now_s{0.0}; bool climb_stop_latched{false}; bool coarse_inputs_ready{false}; std::uint64_t map_revision{0}; double map_stamp_s{0.0}; bool target_ack_matches{false}; bool target_ack_odometry_valid{false}; bool search_completed{false}; bool search_succeeded{false}; bool geometry_converged{false}; bool fatal_failure{false}; std::string failure_detail; };
struct FermatFsmSnapshot { FermatPhase phase{FermatPhase::WAIT_CLIMB_STOP}; double phase_started_s{0.0}; double session_started_s{0.0}; double map_required_after_s{0.0}; std::uint64_t map_required_after_revision{0}; int outer_iteration{0}; int search_failures{0}; std::string failure_detail; };
struct FermatFsmUpdate { bool changed{false}; bool reset_session{false}; bool capture_search_origin{false}; bool run_search{false}; bool publish_geometry{false}; bool publish_target{false}; bool final_target{false}; bool publish_converged{false}; bool alignment_complete{false}; std::string reason; };

class HubRefineFsm {
 public:
  explicit HubRefineFsm(const FermatFsmConfig& config = FermatFsmConfig());
  void reset(double now_s);
  FermatFsmUpdate update(const FermatFsmContext& context);
  FermatFsmSnapshot snapshot() const;
 private:
  void transit(FermatPhase next, double now_s, const std::string& reason, FermatFsmUpdate* update);
  void fail(double now_s, const std::string& reason, FermatFsmUpdate* update);
  FermatFsmConfig config_;
  FermatFsmSnapshot snapshot_;
};

}  // namespace wtb_perception
