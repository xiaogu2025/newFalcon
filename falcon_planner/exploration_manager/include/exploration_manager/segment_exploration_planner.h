#ifndef _SEGMENT_EXPLORATION_PLANNER_H_
#define _SEGMENT_EXPLORATION_PLANNER_H_

#include <memory>
#include <vector>

#include <Eigen/Eigen>

#include "exploration_preprocessing/frontier_finder.h"

namespace fast_planner {

class SegmentExplorationPlanner {
public:
  struct Params {
    int segment_sample_num = 5;
    double terminal_cover_ratio = 0.22;
    double pass_cover_ratio = 0.16;
    double main_gain_cap = 2.5;
    double pass_gain_cap = 1.5;
    double main_gain_weight = 2.8;
    double pass_gain_weight = 1.0;
    double motion_cost_weight = 1.0;
    double yaw_cost_weight = 0.30;
    double residual_penalty_weight = 0.35;
    double min_accept_score = 0.15;
    double max_motion_cost = 499.0;
  };

  struct Result {
    bool valid = false;
    Eigen::Vector3d terminal_pos = Eigen::Vector3d::Zero();
    double terminal_yaw = 0.0;
    int source_frontier_id = -1;
    double score = -1e9;
    double motion_cost = 0.0;
    double yaw_delta = 0.0;
    double main_gain = 0.0;
    double pass_gain = 0.0;
    double residual_penalty = 0.0;
    std::vector<int> main_frontiers;
    std::vector<int> pass_frontiers;
  };

  SegmentExplorationPlanner();
  explicit SegmentExplorationPlanner(const Params &params);

  void setParams(const Params &params);

  bool selectBestSegment(const Eigen::Vector3d &cur_pos,
                         const Eigen::Vector3d &cur_vel,
                         const Eigen::Vector3d &cur_yaw,
                         const std::vector<int> &frontier_ids,
                         const std::vector<std::vector<Eigen::Vector3d>> &candidate_points,
                         const std::vector<std::vector<double>> &candidate_yaws,
                         const Eigen::Vector3d &next_grid_pos,
                         const std::shared_ptr<FrontierFinder> &frontier_finder,
                         Result &result) const;

private:
  Params params_;

  static double normalizeYaw(double yaw);
  static double yawDiff(double yaw_a, double yaw_b);
  static double yawFromTo(const Eigen::Vector3d &from,
                          const Eigen::Vector3d &to,
                          double fallback_yaw);
  static double weightedYaw(double yaw_a, double weight_a,
                            double yaw_b, double weight_b);
};

} // namespace fast_planner

#endif
