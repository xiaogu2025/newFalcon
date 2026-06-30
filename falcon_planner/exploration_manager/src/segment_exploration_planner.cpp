#include "exploration_manager/segment_exploration_planner.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>

#include <ros/ros.h>

#include "pathfinding/path_cost_evaluator.h"

namespace fast_planner {

SegmentExplorationPlanner::SegmentExplorationPlanner() {}

SegmentExplorationPlanner::SegmentExplorationPlanner(const Params &params) : params_(params) {}

void SegmentExplorationPlanner::setParams(const Params &params) { params_ = params; }

double SegmentExplorationPlanner::normalizeYaw(double yaw) {
  while (yaw > M_PI) yaw -= 2.0 * M_PI;
  while (yaw < -M_PI) yaw += 2.0 * M_PI;
  return yaw;
}

double SegmentExplorationPlanner::yawDiff(double yaw_a, double yaw_b) {
  return std::fabs(normalizeYaw(yaw_a - yaw_b));
}

double SegmentExplorationPlanner::yawFromTo(const Eigen::Vector3d &from,
                                            const Eigen::Vector3d &to,
                                            double fallback_yaw) {
  Eigen::Vector3d dir = to - from;
  dir.z() = 0.0;
  if (dir.norm() < 1e-3) return fallback_yaw;
  return std::atan2(dir.y(), dir.x());
}

double SegmentExplorationPlanner::weightedYaw(double yaw_a, double weight_a,
                                              double yaw_b, double weight_b) {
  const double x = weight_a * std::cos(yaw_a) + weight_b * std::cos(yaw_b);
  const double y = weight_a * std::sin(yaw_a) + weight_b * std::sin(yaw_b);
  if (std::fabs(x) + std::fabs(y) < 1e-6) return yaw_a;
  return std::atan2(y, x);
}

bool SegmentExplorationPlanner::selectBestSegment(
    const Eigen::Vector3d &cur_pos,
    const Eigen::Vector3d &cur_vel,
    const Eigen::Vector3d &cur_yaw,
    const std::vector<int> &frontier_ids,
    const std::vector<std::vector<Eigen::Vector3d>> &candidate_points,
    const std::vector<std::vector<double>> &candidate_yaws,
    const Eigen::Vector3d &next_grid_pos,
    const std::shared_ptr<FrontierFinder> &frontier_finder,
    Result &result) const {
  result = Result();

  if (!frontier_finder || frontier_ids.empty()) return false;
  if (candidate_points.size() != frontier_ids.size() || candidate_yaws.size() != frontier_ids.size()) {
    ROS_WARN("[SegmentExplorationPlanner] Candidate size mismatch, skip SEH segment planning.");
    return false;
  }

  const double current_yaw = cur_yaw[0];
  const double current_yaw_rate = cur_yaw[1];

  std::set<std::pair<int, int>> used_candidates;

  for (int src_local = 0; src_local < static_cast<int>(frontier_ids.size()); ++src_local) {
    const int source_fid = frontier_ids[src_local];
    const int cand_num = std::min(candidate_points[src_local].size(), candidate_yaws[src_local].size());

    for (int cand_id = 0; cand_id < cand_num; ++cand_id) {
      if (used_candidates.count({source_fid, cand_id}) > 0) continue;
      used_candidates.insert({source_fid, cand_id});

      const Eigen::Vector3d terminal_pos = candidate_points[src_local][cand_id];
      double terminal_yaw = candidate_yaws[src_local][cand_id];
      const double path_yaw = yawFromTo(cur_pos, terminal_pos, terminal_yaw);

      std::vector<Eigen::Vector3d> path;
      double motion_cost = PathCostEvaluator::computeCost(cur_pos, terminal_pos,
                                                          current_yaw, terminal_yaw,
                                                          cur_vel, current_yaw_rate,
                                                          path);

      if (!std::isfinite(motion_cost) || motion_cost >= params_.max_motion_cost) continue;

      double main_gain = 0.0;
      double pass_gain = 0.0;
      double residual_penalty = 0.0;
      std::vector<int> main_frontiers;
      std::vector<int> pass_frontiers;

      for (const int target_fid : frontier_ids) {
        const double terminal_ratio =
            frontier_finder->getFrontierVisibleRatio(terminal_pos, terminal_yaw, target_fid);
        const double segment_ratio =
            frontier_finder->getSegmentVisibleRatio(cur_pos, terminal_pos, target_fid,
                                                    params_.segment_sample_num);

        if (terminal_ratio >= params_.terminal_cover_ratio) {
          main_gain += std::min(1.0, terminal_ratio);
          main_frontiers.push_back(target_fid);
        } else if (segment_ratio >= params_.pass_cover_ratio) {
          pass_gain += std::min(0.8, segment_ratio);
          pass_frontiers.push_back(target_fid);
        } else if (target_fid == source_fid) {
          // This source frontier produced the candidate, but the candidate cannot see it well.
          // Treat it as a residual risk instead of deleting it or forcing a fallback.
          residual_penalty += 1.0;
        }
      }

      main_gain = std::min(params_.main_gain_cap, main_gain);
      pass_gain = std::min(params_.pass_gain_cap, pass_gain);

      if (main_gain + pass_gain <= 1e-3) continue;

      // If the segment itself sees useful frontier mass, allow yaw to follow path direction.
      // This approximates heading sweep without changing the downstream trajectory server.
      if (pass_gain > 0.0) {
        terminal_yaw = weightedYaw(terminal_yaw, std::max(0.1, main_gain),
                                   path_yaw, std::max(0.1, pass_gain));
        path.clear();
        motion_cost = PathCostEvaluator::computeCost(cur_pos, terminal_pos,
                                                     current_yaw, terminal_yaw,
                                                     cur_vel, current_yaw_rate,
                                                     path);
        if (!std::isfinite(motion_cost) || motion_cost >= params_.max_motion_cost) continue;
      }

      const double yaw_delta = yawDiff(current_yaw, terminal_yaw);

      // Keep the global skeleton influence: viewpoints moving roughly toward next grid center
      // are slightly preferred, but this is not a hard filter.
      double skeleton_penalty = 0.0;
      if ((next_grid_pos - cur_pos).norm() > 1e-3) {
        const double skeleton_yaw = yawFromTo(cur_pos, next_grid_pos, current_yaw);
        const double segment_yaw = yawFromTo(cur_pos, terminal_pos, current_yaw);
        skeleton_penalty = 0.15 * yawDiff(skeleton_yaw, segment_yaw);
      }

      const double score =
          params_.main_gain_weight * main_gain +
          params_.pass_gain_weight * pass_gain -
          params_.motion_cost_weight * motion_cost -
          params_.yaw_cost_weight * yaw_delta -
          params_.residual_penalty_weight * residual_penalty -
          skeleton_penalty;

      if (score > result.score) {
        result.valid = true;
        result.terminal_pos = terminal_pos;
        result.terminal_yaw = terminal_yaw;
        result.source_frontier_id = source_fid;
        result.score = score;
        result.motion_cost = motion_cost;
        result.yaw_delta = yaw_delta;
        result.main_gain = main_gain;
        result.pass_gain = pass_gain;
        result.residual_penalty = residual_penalty;
        result.main_frontiers = main_frontiers;
        result.pass_frontiers = pass_frontiers;
      }
    }
  }

  return result.valid && result.score >= params_.min_accept_score;
}

} // namespace fast_planner
