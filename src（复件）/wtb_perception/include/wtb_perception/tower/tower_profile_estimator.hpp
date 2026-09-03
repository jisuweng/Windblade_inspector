#pragma once

#include <wtb_perception/tower/tower_profile.hpp>

#include <Eigen/Core>
#include <Eigen/StdVector>

#include <cstdint>
#include <random>
#include <vector>

namespace wtb_perception {
namespace tower {

using PointVector =
    std::vector<Eigen::Vector3d, Eigen::aligned_allocator<Eigen::Vector3d>>;

class TowerProfileEstimator {
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  struct RadialPeakResult {
    double score = 0.0;
    double radius = 0.0;
    int support = 0;
    double coverage_deg = 0.0;
    double mad = 0.0;
  };

  explicit TowerProfileEstimator(const TowerProfileConfig& config,
                                 std::uint32_t random_seed = 7U);

  bool fit(const PointVector& input_points, double origin_z,
           TowerProfile* profile);

  static double circularCoverage(std::vector<double> angles);
  static bool circumcircle(const Eigen::Vector2d& p0,
                           const Eigen::Vector2d& p1,
                           const Eigen::Vector2d& p2,
                           Eigen::Vector2d* center, double* radius);
  static std::vector<double> monotoneNonincreasing(
      const std::vector<double>& values, const std::vector<double>& weights);

  bool radialPeak(const std::vector<double>& radii,
                  const std::vector<double>& angles, double predicted,
                  double search_width, int min_points, double min_angle_deg,
                  double distance_threshold, RadialPeakResult* peak) const;

 private:
  struct ProfileCandidate {
    double score = 0.0;
    std::map<int, double> radii;
    std::map<int, int> supports;
    double fit_mad = 0.0;
  };

  bool profileForCenter(const PointVector& points, double origin_z,
                        const Eigen::Vector2d& center,
                        ProfileCandidate* candidate) const;
  Eigen::Vector2d refineCenter(const PointVector& points, double origin_z,
                               const Eigen::Vector2d& initial_center,
                               double* condition) const;
  int heightBin(double z, double origin_z) const;

  TowerProfileConfig config_;
  std::mt19937 random_;
};

}  // namespace tower
}  // namespace wtb_perception
