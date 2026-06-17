// #include <exploration_manager/cp_orp_planner.h>

// #include <pathfinding/path_cost_evaluator.h>

// namespace fast_planner {

// void CPORPPlanner::init(ros::NodeHandle& nh) {
//   nh.param("/cp_orp/enable", enable_, false);
//   nh.param("/cp_orp/use_momentum", use_momentum_, true);
//   nh.param("/cp_orp/log_debug", log_debug_, true);

//   nh.param("/cp_orp/top_k", top_k_, 5);
//   nh.param("/cp_orp/cp_lookahead_num", cp_lookahead_num_, 4);
//   nh.param("/cp_orp/cp_future_start", cp_future_start_, 3);

//   nh.param("/cp_orp/d_cp_th", d_cp_th_, 5.0);
//   nh.param("/cp_orp/d_now_th", d_now_th_, 20.0);
//   nh.param("/cp_orp/insert_th", insert_th_, 8.0);
//   nh.param("/cp_orp/size_th", size_th_, 80.0);

//   nh.param("/cp_orp/w_gain", w_gain_, 0.2);
//   nh.param("/cp_orp/w_residual", w_residual_, 1.0);
//   nh.param("/cp_orp/w_insert", w_insert_, 1.0);
//   nh.param("/cp_orp/w_now", w_now_, 0.2);
//   nh.param("/cp_orp/w_momentum", w_momentum_, 0.5);
//   nh.param("/cp_orp/w_main_bonus", w_main_bonus_, 0.2);

//   nh.param("/cp_orp/momentum_alpha", momentum_alpha_, 0.8);

//   if (log_debug_) {
//     ROS_INFO("[CPORP] enable=%d top_k=%d lookahead=%d future_start=%d "
//              "d_cp=%.2f d_now=%.2f insert_th=%.2f size_th=%.2f "
//              "w_gain=%.2f w_res=%.2f w_insert=%.2f w_now=%.2f w_mom=%.2f",
//              int(enable_), top_k_, cp_lookahead_num_, cp_future_start_,
//              d_cp_th_, d_now_th_, insert_th_, size_th_,
//              w_gain_, w_residual_, w_insert_, w_now_, w_momentum_);
//   }
// }

// double CPORPPlanner::computePathCost(
//     const Vector3d& from,
//     const Vector3d& to,
//     double from_yaw,
//     double to_yaw,
//     const Vector3d& cur_vel,
//     double cur_yaw_rate) const {
//   vector<Vector3d> path;

//   double cost = PathCostEvaluator::computeCost(
//       from,
//       to,
//       from_yaw,
//       to_yaw,
//       cur_vel,
//       cur_yaw_rate,
//       path);

//   if (!std::isfinite(cost) || cost >= 499.0) {
//     return kInfCost_;
//   }

//   return cost;
// }

// double CPORPPlanner::estimateYawAlongCP(
//     const vector<Vector3d>& cp_tour,
//     int idx) const {
//   if (cp_tour.size() < 2) return 0.0;

//   int i = std::max(0, std::min(idx, int(cp_tour.size()) - 1));
//   Vector3d dir;

//   if (i < int(cp_tour.size()) - 1) {
//     dir = cp_tour[i + 1] - cp_tour[i];
//   } else {
//     dir = cp_tour[i] - cp_tour[i - 1];
//   }

//   if (dir.head<2>().norm() < 1e-3) return 0.0;
//   return std::atan2(dir.y(), dir.x());
// }

// double CPORPPlanner::computeInsertCost(
//     const Vector3d& residual_pos,
//     double residual_yaw,
//     const Vector3d& cur_vel,
//     double cur_yaw_rate,
//     const vector<Vector3d>& cp_tour) const {
//   if (cp_tour.size() < 2) return kInfCost_;

//   double best = kInfCost_;

//   const int max_k = std::min<int>(int(cp_tour.size()) - 1, cp_lookahead_num_);

//   for (int k = 0; k < max_k; ++k) {
//     const Vector3d& cp_a = cp_tour[k];
//     const Vector3d& cp_b = cp_tour[k + 1];

//     const double yaw_a = estimateYawAlongCP(cp_tour, k);
//     const double yaw_b = estimateYawAlongCP(cp_tour, k + 1);

//     double cost_ab;
//     if (k == 0) {
//       cost_ab = computePathCost(cp_a, cp_b, yaw_a, yaw_b, cur_vel, cur_yaw_rate);
//     } else {
//       cost_ab = computePathCost(cp_a, cp_b, yaw_a, yaw_b, Vector3d::Zero(), 0.0);
//     }

//     double cost_ar = computePathCost(cp_a, residual_pos, yaw_a, residual_yaw,
//                                      k == 0 ? cur_vel : Vector3d::Zero(),
//                                      k == 0 ? cur_yaw_rate : 0.0);

//     double cost_rb = computePathCost(residual_pos, cp_b, residual_yaw, yaw_b,
//                                      Vector3d::Zero(), 0.0);

//     if (cost_ab >= kInfCost_ || cost_ar >= kInfCost_ || cost_rb >= kInfCost_) {
//       continue;
//     }

//     double insert_cost = cost_ar + cost_rb - cost_ab;
//     insert_cost = std::max(0.0, insert_cost);
//     best = std::min(best, insert_cost);
//   }

//   return best;
// }

// double CPORPPlanner::computeFutureDistance(
//     const Vector3d& residual_pos,
//     double residual_yaw,
//     const Vector3d& cur_vel,
//     double cur_yaw_rate,
//     const vector<Vector3d>& cp_tour) const {
//   if (cp_tour.size() < 2) return 0.0;

//   int start = std::min<int>(cp_future_start_, int(cp_tour.size()) - 1);
//   if (start <= 1 && cp_tour.size() > 3) start = 2;

//   double best_future = kInfCost_;

//   for (int k = start; k < int(cp_tour.size()); ++k) {
//     double cp_yaw = estimateYawAlongCP(cp_tour, k);

//     double cost = computePathCost(
//         cp_tour[k],
//         residual_pos,
//         cp_yaw,
//         residual_yaw,
//         Vector3d::Zero(),
//         0.0);

//     best_future = std::min(best_future, cost);
//   }

//   if (best_future >= kInfCost_) return 0.0;
//   return best_future;
// }

// double CPORPPlanner::computeBaseGain(
//     int frontier_id,
//     const vector<vector<Vector3d>>& frontier_cells) const {
//   if (frontier_id < 0 || frontier_id >= int(frontier_cells.size())) {
//     return 1.0;
//   }

//   return std::log(1.0 + double(frontier_cells[frontier_id].size()));
// }

// double CPORPPlanner::computeResidualRisk(
//     int frontier_id,
//     double d_future,
//     const vector<vector<Vector3d>>& frontier_cells) const {
//   double size = 1.0;

//   if (frontier_id >= 0 && frontier_id < int(frontier_cells.size())) {
//     size = std::max(1.0, double(frontier_cells[frontier_id].size()));
//   }

//   // 小 frontier 更容易被原始 FALCON 跳过，所以 size 越小 residual risk 越高。
//   double size_risk = 1.0 / std::sqrt(size);

//   // future distance 越大，后期折返补漏越贵。
//   // 用一个温和归一化，避免数值爆炸。
//   double future_risk = d_future / (d_future + 10.0);

//   // 如果 frontier 大于 size_th，仍然可以参与，但 residual 属性会弱化。
//   double residual_gate = 1.0;
//   if (size > size_th_) {
//     residual_gate = size_th_ / size;
//   }

//   return residual_gate * (size_risk + future_risk);
// }

// double CPORPPlanner::computeMomentumScore(
//     const Vector3d& cur_pos,
//     const Vector3d& candidate_pos,
//     const vector<Vector3d>& cp_tour) const {
//   Vector3d ref_dir = momentum_dir_;

//   if (!momentum_initialized_ || ref_dir.norm() < 1e-3) {
//     if (cp_tour.size() >= 2) {
//       ref_dir = cp_tour[1] - cp_tour[0];
//     } else {
//       ref_dir = candidate_pos - cur_pos;
//     }
//   }

//   if (ref_dir.head<2>().norm() < 1e-3) return 0.0;

//   Vector3d cand_dir = candidate_pos - cur_pos;
//   if (cand_dir.head<2>().norm() < 1e-3) return 0.0;

//   ref_dir.z() = 0.0;
//   cand_dir.z() = 0.0;

//   ref_dir.normalize();
//   cand_dir.normalize();

//   return ref_dir.dot(cand_dir);  // [-1, 1]
// }

// ORPCandidate CPORPPlanner::evaluateCandidate(
//     const Vector3d& cur_pos,
//     double cur_yaw,
//     const Vector3d& cur_vel,
//     double cur_yaw_rate,
//     const vector<Vector3d>& cp_tour,
//     const vector<Vector3d>& frontier_points,
//     const vector<double>& frontier_yaws,
//     const vector<Vector3d>& frontier_averages,
//     const vector<vector<Vector3d>>& frontier_cells,
//     int frontier_id,
//     bool is_main,
//     bool is_residual) const {
//   ORPCandidate c;
//   c.frontier_id = frontier_id;
//   c.is_main = is_main;
//   c.is_residual = is_residual;

//   if (frontier_id < 0 || frontier_id >= int(frontier_points.size())) {
//     c.total_score = -kInfCost_;
//     return c;
//   }

//   c.pos = frontier_points[frontier_id];
//   c.yaw = frontier_yaws[frontier_id];

//   c.d_now = computePathCost(cur_pos, c.pos, cur_yaw, c.yaw, cur_vel, cur_yaw_rate);
//   c.reachable = c.d_now < kInfCost_;

//   if (!c.reachable) {
//     c.total_score = -kInfCost_;
//     return c;
//   }

//   c.insert_cost = computeInsertCost(c.pos, c.yaw, cur_vel, cur_yaw_rate, cp_tour);
//   c.d_future = computeFutureDistance(c.pos, c.yaw, cur_vel, cur_yaw_rate, cp_tour);
//   c.residual_risk = is_residual ? computeResidualRisk(frontier_id, c.d_future, frontier_cells) : 0.0;
//   c.momentum_score = use_momentum_ ? computeMomentumScore(cur_pos, c.pos, cp_tour) : 0.0;
//   c.base_gain = computeBaseGain(frontier_id, frontier_cells);

//   double main_bonus = is_main ? w_main_bonus_ : 0.0;

//   c.total_score =
//       main_bonus
//     + w_gain_ * c.base_gain
//     + w_residual_ * c.residual_risk
//     + w_momentum_ * c.momentum_score
//     - w_insert_ * c.insert_cost
//     - w_now_ * c.d_now;

//   return c;
// }

// vector<ORPCandidate> CPORPPlanner::buildMainCandidates(
//     const Vector3d& cur_pos,
//     double cur_yaw,
//     const Vector3d& cur_vel,
//     double cur_yaw_rate,
//     const vector<Vector3d>& cp_tour,
//     const vector<Vector3d>& frontier_points,
//     const vector<double>& frontier_yaws,
//     const vector<Vector3d>& frontier_averages,
//     const vector<vector<Vector3d>>& frontier_cells,
//     const vector<int>& frontier_ids) const {
//   vector<ORPCandidate> main_candidates;

//   for (int id : frontier_ids) {
//     ORPCandidate c = evaluateCandidate(
//         cur_pos,
//         cur_yaw,
//         cur_vel,
//         cur_yaw_rate,
//         cp_tour,
//         frontier_points,
//         frontier_yaws,
//         frontier_averages,
//         frontier_cells,
//         id,
//         true,
//         false);

//     if (c.reachable) {
//       main_candidates.push_back(c);
//     }
//   }

//   return main_candidates;
// }

// vector<ORPCandidate> CPORPPlanner::detectResidualCandidates(
//     const Vector3d& cur_pos,
//     double cur_yaw,
//     const Vector3d& cur_vel,
//     double cur_yaw_rate,
//     const vector<Vector3d>& cp_tour,
//     const vector<Vector3d>& frontier_points,
//     const vector<double>& frontier_yaws,
//     const vector<Vector3d>& frontier_averages,
//     const vector<vector<Vector3d>>& frontier_cells,
//     const std::unordered_set<int>& main_id_set) const {
//   vector<ORPCandidate> residual_candidates;

//   if (cp_tour.size() < 2) return residual_candidates;

//   const int num_frontiers = frontier_points.size();

//   for (int id = 0; id < num_frontiers; ++id) {
//     if (main_id_set.count(id)) continue;

//     const Vector3d& p = frontier_points[id];

//     // 先用欧氏距离只做“粗筛”，不是最终 insert cost。
//     // 粗筛的目的只是减少 A* 调用次数。
//     double min_euclid_to_cp = 1e9;
//     int max_k = std::min<int>(int(cp_tour.size()), cp_lookahead_num_ + 1);
//     for (int k = 0; k < max_k; ++k) {
//       min_euclid_to_cp = std::min(min_euclid_to_cp, (p - cp_tour[k]).norm());
//     }
//     if (min_euclid_to_cp > d_cp_th_) continue;

//     // 小区域优先。注意：这里不是 cell type，而是 frontier cluster size。
//     if (id >= 0 && id < int(frontier_cells.size())) {
//       double sz = double(frontier_cells[id].size());
//       if (sz > size_th_ * 3.0) {
//         continue;
//       }
//     }

//     ORPCandidate c = evaluateCandidate(
//         cur_pos,
//         cur_yaw,
//         cur_vel,
//         cur_yaw_rate,
//         cp_tour,
//         frontier_points,
//         frontier_yaws,
//         frontier_averages,
//         frontier_cells,
//         id,
//         false,
//         true);

//     if (!c.reachable) continue;
//     if (c.d_now > d_now_th_) continue;
//     if (c.insert_cost >= kInfCost_) continue;
//     if (c.insert_cost > insert_th_) continue;

//     residual_candidates.push_back(c);
//   }

//   return residual_candidates;
// }

// void CPORPPlanner::reorderFrontiersByORP(
//     const Vector3d& cur_pos,
//     double cur_yaw,
//     const Vector3d& cur_vel,
//     double cur_yaw_rate,
//     const vector<Vector3d>& cp_tour,
//     const vector<Vector3d>& frontier_points,
//     const vector<double>& frontier_yaws,
//     const vector<Vector3d>& frontier_averages,
//     const vector<vector<Vector3d>>& frontier_cells,
//     vector<int>& frontier_ids) {
//   if (!enable_) return;
//   if (frontier_points.empty()) return;
//   if (cp_tour.size() < 2) return;

//   std::unordered_set<int> main_id_set;
//   for (int id : frontier_ids) {
//     main_id_set.insert(id);
//   }

//   vector<ORPCandidate> candidates;

//   auto main_candidates = buildMainCandidates(
//       cur_pos,
//       cur_yaw,
//       cur_vel,
//       cur_yaw_rate,
//       cp_tour,
//       frontier_points,
//       frontier_yaws,
//       frontier_averages,
//       frontier_cells,
//       frontier_ids);

//   auto residual_candidates = detectResidualCandidates(
//       cur_pos,
//       cur_yaw,
//       cur_vel,
//       cur_yaw_rate,
//       cp_tour,
//       frontier_points,
//       frontier_yaws,
//       frontier_averages,
//       frontier_cells,
//       main_id_set);

//   candidates.insert(candidates.end(), main_candidates.begin(), main_candidates.end());
//   candidates.insert(candidates.end(), residual_candidates.begin(), residual_candidates.end());

//   if (candidates.empty()) return;

//   std::sort(candidates.begin(), candidates.end(),
//             [](const ORPCandidate& a, const ORPCandidate& b) {
//               return a.total_score > b.total_score;
//             });

//   vector<int> new_frontier_ids;
//   std::unordered_set<int> used;

//   int keep_num = std::min<int>(top_k_, candidates.size());
//   for (int i = 0; i < keep_num; ++i) {
//     int id = candidates[i].frontier_id;
//     if (used.count(id)) continue;
//     new_frontier_ids.push_back(id);
//     used.insert(id);
//   }

//   // 保底：把原始 SOP 剩余 frontier 追加到后面，避免 CP-ORP 过度删候选。
//   for (int id : frontier_ids) {
//     if (!used.count(id)) {
//       new_frontier_ids.push_back(id);
//       used.insert(id);
//     }
//   }

//   if (log_debug_) {
//     ROS_INFO("[CPORP] main=%lu residual=%lu all=%lu selected_frontiers=%lu",
//              main_candidates.size(),
//              residual_candidates.size(),
//              candidates.size(),
//              new_frontier_ids.size());

//     int print_num = std::min<int>(5, candidates.size());
//     for (int i = 0; i < print_num; ++i) {
//       const auto& c = candidates[i];
//       ROS_INFO("[CPORP] rank=%d fid=%d main=%d residual=%d score=%.3f "
//                "gain=%.3f res=%.3f insert=%.3f d_now=%.3f d_future=%.3f mom=%.3f",
//                i,
//                c.frontier_id,
//                int(c.is_main),
//                int(c.is_residual),
//                c.total_score,
//                c.base_gain,
//                c.residual_risk,
//                c.insert_cost,
//                c.d_now,
//                c.d_future,
//                c.momentum_score);
//     }

//     std::string ids;
//     for (int id : new_frontier_ids) {
//       ids += std::to_string(id) + ", ";
//     }
//     ROS_INFO("[CPORP] reordered frontier_ids: %s", ids.c_str());
//   }

//   frontier_ids = new_frontier_ids;
// }

// void CPORPPlanner::updateMomentum(
//     const Vector3d& cur_pos,
//     const Vector3d& selected_goal) {
//   if (!enable_ || !use_momentum_) return;

//   Vector3d d = selected_goal - cur_pos;
//   d.z() = 0.0;

//   if (d.norm() < 1e-3) return;
//   d.normalize();

//   if (!momentum_initialized_ || momentum_dir_.norm() < 1e-3) {
//     momentum_dir_ = d;
//     momentum_initialized_ = true;
//     return;
//   }

//   momentum_dir_ = momentum_alpha_ * momentum_dir_ + (1.0 - momentum_alpha_) * d;

//   if (momentum_dir_.norm() > 1e-3) {
//     momentum_dir_.normalize();
//   }
// }

// }  // namespace fast_planner


#include <exploration_manager/cp_orp_planner_old.h>
#include <pathfinding/path_cost_evaluator.h>
#include <raycast/raycast.h>
#include <voxel_mapping/occupancy_grid.h>

namespace fast_planner {

void CPORPPlanner::init(ros::NodeHandle& nh) {
  nh.param("/cp_orp/enable", enable_, false);
  nh.param("/cp_orp/use_momentum", use_momentum_, true);
  nh.param("/cp_orp/log_debug", log_debug_, true);

  nh.param("/cp_orp/cp_lookahead_num", cp_lookahead_num_, 5);
  nh.param("/cp_orp/cp_future_start", cp_future_start_, 3);
  nh.param("/cp_orp/max_residual_add_num", max_residual_add_num_, 2);

  nh.param("/cp_orp/d_cp_th", d_cp_th_, 6.0);
  nh.param("/cp_orp/d_now_th", d_now_th_, 25.0);
  nh.param("/cp_orp/insert_th", insert_th_, 8.0);
  nh.param("/cp_orp/size_th", size_th_, 80.0);

  nh.param("/cp_orp/min_global_reorder_step", min_global_reorder_step_, 2);
  nh.param("/cp_orp/local_no_reorder_steps", local_no_reorder_steps_, 2);

  nh.param("/cp_orp/enable_yaw_repair", enable_yaw_repair_, true);
  nh.param("/cp_orp/yaw_repair_radius", yaw_repair_radius_, 4.0);
  nh.param("/cp_orp/yaw_repair_max_delta", yaw_repair_max_delta_, 0.65);
  nh.param("/cp_orp/yaw_repair_gain", yaw_repair_gain_, 0.7);
  nh.param("/cp_orp/yaw_repair_min_score", yaw_repair_min_score_, 0.15);
  nh.param("/cp_orp/yaw_repair_size_th", yaw_repair_size_th_, 120.0);


  nh.param("/cp_orp/score_margin", score_margin_, 0.15);


  nh.param("/cp_orp/enable_immediate_local_explore",enable_immediate_local_explore_, true);
  nh.param("/cp_orp/immediate_local_radius",immediate_local_radius_, 4.0);
  nh.param("/cp_orp/immediate_size_th",immediate_size_th_, 120.0);
  nh.param("/cp_orp/immediate_d_now_th",immediate_d_now_th_, 10.0);
  nh.param("/cp_orp/immediate_min_score",immediate_min_score_, 0.10);
  nh.param("/cp_orp/immediate_max_yaw_jump",immediate_max_yaw_jump_, 1.57);



  nh.param("/cp_orp/local_residual_radius", local_residual_radius_, 4.0);
  nh.param("/cp_orp/los_block_unknown", los_block_unknown_, true);
  nh.param("/cp_orp/use_los_filter", use_los_filter_, true);

  nh.param("/cp_orp/residual_risk_th", residual_risk_th_, 0.12);
  nh.param("/cp_orp/min_momentum_score", min_momentum_score_, -0.15);
  nh.param("/cp_orp/max_yaw_jump", max_yaw_jump_, 1.57);

  nh.param("/cp_orp/w_gain", w_gain_, 0.05);
  nh.param("/cp_orp/w_residual", w_residual_, 1.2);
  nh.param("/cp_orp/w_insert", w_insert_, 1.0);
  nh.param("/cp_orp/w_now", w_now_, 0.15);
  nh.param("/cp_orp/w_momentum", w_momentum_, 0.25);
  nh.param("/cp_orp/w_yaw", w_yaw_, 0.25);
  nh.param("/cp_orp/w_switch", w_switch_, 1.0);

  nh.param("/cp_orp/momentum_alpha", momentum_alpha_, 0.8);
  nh.param("/cp_orp/min_switch_interval", min_switch_interval_, 1.5);

  if (log_debug_) {
    ROS_INFO("[CPORP] enable=%d pre_sop=%d lookahead=%d max_add=%d "
             "d_cp=%.2f d_now=%.2f insert=%.2f size=%.2f risk_th=%.2f "
             "min_step=%d local_radius=%.2f yaw_delta=%.2f score_margin=%.2f",
             int(enable_), int(use_pre_sop_augment_), cp_lookahead_num_,
             max_residual_add_num_, d_cp_th_, d_now_th_, insert_th_, size_th_,
             residual_risk_th_, min_global_reorder_step_, local_residual_radius_,
             yaw_repair_max_delta_, score_margin_);
  }
}






void CPORPPlanner::onPlanningRoundStart() {
  if (local_no_reorder_countdown_ > 0) {
    --local_no_reorder_countdown_;

    if (log_debug_) {
      ROS_INFO("[CPORP-LOCAL-LOCK] local residual reorder locked, remaining=%d",
               local_no_reorder_countdown_);
    }
  }
}

bool CPORPPlanner::isFrozen() const {
  return local_no_reorder_countdown_ > 0;
}

bool CPORPPlanner::isLocalResidual(
    const Vector3d& cur_pos,
    const Vector3d& candidate_pos) const {
  Vector3d diff = candidate_pos - cur_pos;
  diff.z() = 0.0;

  return diff.norm() <= local_residual_radius_;
}

bool CPORPPlanner::hasLineObstacle(
    const Vector3d& from,
    const Vector3d& to) const {
  if (!use_los_filter_) return false;

  if (!PathCostEvaluator::caster_ || !PathCostEvaluator::map_server_) {
    ROS_WARN_THROTTLE(1.0, "[CPORP-LOS] caster or map_server is null, skip LOS filter");
    return false;
  }

  Vector3d dir = to - from;
  double dist = dir.norm();

  if (dist < 1e-3) return false;

  // 用项目已有 RayCaster 做体素级直线检查。
  PathCostEvaluator::caster_->input(from, to);

  VoxelIndex idx;
  while (PathCostEvaluator::caster_->nextId(idx)) {
    auto occ = PathCostEvaluator::map_server_->getOccupancyGrid()->getVoxel(idx).value;

    if (occ == voxel_mapping::OccupancyType::OCCUPIED) {
      if (log_debug_) {
        ROS_INFO("[CPORP-LOS] blocked by OCCUPIED between current and candidate");
      }
      return true;
    }

    if (los_block_unknown_ && occ == voxel_mapping::OccupancyType::UNKNOWN) {
      if (log_debug_) {
        ROS_INFO("[CPORP-LOS] blocked by UNKNOWN between current and candidate");
      }
      return true;
    }
  }

  return false;
}






double CPORPPlanner::angleDiff(double a, double b) const {
  return std::fabs(std::atan2(std::sin(a - b), std::cos(a - b)));
}

double CPORPPlanner::computePathCost(
    const Vector3d& from,
    const Vector3d& to,
    double from_yaw,
    double to_yaw,
    const Vector3d& cur_vel,
    double cur_yaw_rate) const {
  vector<Vector3d> path;

  double cost = PathCostEvaluator::computeCost(
      from,
      to,
      from_yaw,
      to_yaw,
      cur_vel,
      cur_yaw_rate,
      path);

  if (!std::isfinite(cost) || cost >= 499.0) {
    return kInfCost_;
  }

  return cost;
}

double CPORPPlanner::estimateYawAlongCP(
    const vector<Vector3d>& cp_tour,
    int idx) const {
  if (cp_tour.size() < 2) return 0.0;

  int i = std::max(0, std::min(idx, int(cp_tour.size()) - 1));

  Vector3d dir;
  if (i < int(cp_tour.size()) - 1) {
    dir = cp_tour[i + 1] - cp_tour[i];
  } else {
    dir = cp_tour[i] - cp_tour[i - 1];
  }

  dir.z() = 0.0;
  if (dir.norm() < 1e-3) return 0.0;

  return std::atan2(dir.y(), dir.x());
}

bool CPORPPlanner::coarseNearCP(
    const Vector3d& p,
    const vector<Vector3d>& cp_tour) const {
  if (cp_tour.empty()) return false;

  int max_k = std::min<int>(int(cp_tour.size()), cp_lookahead_num_ + 1);

  double min_dist = std::numeric_limits<double>::max();
  for (int k = 0; k < max_k; ++k) {
    min_dist = std::min(min_dist, (p - cp_tour[k]).norm());
  }

  return min_dist <= d_cp_th_;
}

InsertResult CPORPPlanner::computeInsertCostWithStep(
    const Vector3d& residual_pos,
    double residual_yaw,
    const Vector3d& cur_vel,
    double cur_yaw_rate,
    const vector<Vector3d>& cp_tour) const {
  InsertResult result;

  if (cp_tour.size() < 2) return result;

  double best = kInfCost_;
  int best_step = -1;

  int max_k = std::min<int>(int(cp_tour.size()) - 1, cp_lookahead_num_);

  for (int k = 0; k < max_k; ++k) {
    const Vector3d& cp_a = cp_tour[k];
    const Vector3d& cp_b = cp_tour[k + 1];

    double yaw_a = estimateYawAlongCP(cp_tour, k);
    double yaw_b = estimateYawAlongCP(cp_tour, k + 1);

    Vector3d vel_a = (k == 0) ? cur_vel : Vector3d::Zero();
    double yaw_rate_a = (k == 0) ? cur_yaw_rate : 0.0;

    double cost_ab = computePathCost(cp_a, cp_b, yaw_a, yaw_b, vel_a, yaw_rate_a);
    double cost_ar = computePathCost(cp_a, residual_pos, yaw_a, residual_yaw, vel_a, yaw_rate_a);
    double cost_rb = computePathCost(residual_pos, cp_b, residual_yaw, yaw_b, Vector3d::Zero(), 0.0);

    if (cost_ab >= kInfCost_ || cost_ar >= kInfCost_ || cost_rb >= kInfCost_) {
      continue;
    }

    double insert_cost = cost_ar + cost_rb - cost_ab;
    insert_cost = std::max(0.0, insert_cost);

    if (insert_cost < best) {
      best = insert_cost;
      best_step = k;
    }
  }

  result.cost = best;
  result.best_step = best_step;
  return result;
}

double CPORPPlanner::computeFutureDistance(
    const Vector3d& residual_pos,
    double residual_yaw,
    const vector<Vector3d>& cp_tour) const {
  if (cp_tour.size() < 3) return 0.0;

  int start = std::min<int>(cp_future_start_, int(cp_tour.size()) - 1);
  double best = kInfCost_;

  for (int k = start; k < int(cp_tour.size()); ++k) {
    double cp_yaw = estimateYawAlongCP(cp_tour, k);

    double cost = computePathCost(
        cp_tour[k],
        residual_pos,
        cp_yaw,
        residual_yaw,
        Vector3d::Zero(),
        0.0);

    best = std::min(best, cost);
  }

  if (best >= kInfCost_) return 0.0;
  return best;
}

double CPORPPlanner::computeClusterSpread(
    const vector<Vector3d>& cells) const {
  if (cells.empty()) return 0.0;

  Vector3d centroid = Vector3d::Zero();
  for (const auto& p : cells) {
    centroid += p;
  }
  centroid /= double(cells.size());

  double spread = 0.0;
  for (const auto& p : cells) {
    Vector3d d = p - centroid;
    d.z() = 0.0;
    spread += d.norm();
  }

  return spread / double(cells.size());
}

double CPORPPlanner::computeResidualRisk(
    int frontier_id,
    double d_future,
    const vector<vector<Vector3d>>& frontier_cells) const {
  double size = 1.0;
  double spread = 0.0;

  if (frontier_id >= 0 && frontier_id < int(frontier_cells.size())) {
    size = std::max(1.0, double(frontier_cells[frontier_id].size()));
    spread = computeClusterSpread(frontier_cells[frontier_id]);
  }

  // 越小越容易被原始信息增益忽略
  double size_risk = 1.0 / std::sqrt(size);

  // 越紧凑越像局部残留小块
  double compact_risk = 1.0 / (1.0 + spread);

  // 未来回来补越远，越应该提前顺手处理
  double future_risk = d_future / (d_future + 10.0);

  // 太大的 frontier 不作为强 residual，只弱化处理
  double residual_gate = 1.0;
  if (size > size_th_) {
    residual_gate = size_th_ / size;
  }

  return residual_gate * (
      0.4 * size_risk +
      0.3 * compact_risk +
      0.3 * future_risk);
}

double CPORPPlanner::computeMomentumScore(
    const Vector3d& cur_pos,
    const Vector3d& candidate_pos,
    const vector<Vector3d>& cp_tour) const {
  Vector3d ref_dir = momentum_dir_;

  if (!momentum_initialized_ || ref_dir.norm() < 1e-3) {
    if (cp_tour.size() >= 2) {
      ref_dir = cp_tour[1] - cp_tour[0];
    } else {
      ref_dir = candidate_pos - cur_pos;
    }
  }

  ref_dir.z() = 0.0;
  if (ref_dir.norm() < 1e-3) return 0.0;

  Vector3d cand_dir = candidate_pos - cur_pos;
  cand_dir.z() = 0.0;
  if (cand_dir.norm() < 1e-3) return 0.0;

  ref_dir.normalize();
  cand_dir.normalize();

  return ref_dir.dot(cand_dir);
}

double CPORPPlanner::computeYawCost(
    double cur_yaw,
    double candidate_yaw,
    const vector<Vector3d>& cp_tour) const {
  double cp_yaw = estimateYawAlongCP(cp_tour, 0);

  return 0.5 * angleDiff(candidate_yaw, cur_yaw)
       + 0.5 * angleDiff(candidate_yaw, cp_yaw);
}

double CPORPPlanner::computeBaseGain(
    int frontier_id,
    const vector<vector<Vector3d>>& frontier_cells) const {
  if (frontier_id < 0 || frontier_id >= int(frontier_cells.size())) {
    return 1.0;
  }

  // 这里只做弱权重，不和原始 FALCON viewpoint gain 打架
  return std::log(1.0 + double(frontier_cells[frontier_id].size()));
}

bool CPORPPlanner::isRecentlySelected(int frontier_id) const {
  if (last_selected_frontier_id_ < 0) return false;
  if (frontier_id == last_selected_frontier_id_) return false;

  if (last_switch_time_.isZero()) return false;

  double dt = (ros::Time::now() - last_switch_time_).toSec();
  return dt < min_switch_interval_;
}

ORPCandidate CPORPPlanner::evaluateCandidate(
    const Vector3d& cur_pos,
    double cur_yaw,
    const Vector3d& cur_vel,
    double cur_yaw_rate,
    const vector<Vector3d>& cp_tour,
    const vector<Vector3d>& frontier_points,
    const vector<double>& frontier_yaws,
    const vector<Vector3d>& frontier_averages,
    const vector<vector<Vector3d>>& frontier_cells,
    int frontier_id) const {
  ORPCandidate c;
  c.frontier_id = frontier_id;
  c.is_residual = true;

  if (frontier_id < 0 || frontier_id >= int(frontier_points.size())) {
    c.total_score = -kInfCost_;
    return c;
  }

  c.pos = frontier_points[frontier_id];
  c.yaw = frontier_yaws[frontier_id];

  c.d_now = computePathCost(cur_pos, c.pos, cur_yaw, c.yaw, cur_vel, cur_yaw_rate);
  c.reachable = c.d_now < kInfCost_;

  if (!c.reachable) {
    c.total_score = -kInfCost_;
    return c;
  }

  InsertResult insert_result = computeInsertCostWithStep(
      c.pos, c.yaw, cur_vel, cur_yaw_rate, cp_tour);

  c.insert_cost = insert_result.cost;
  c.insert_step = insert_result.best_step;
  c.is_local_residual = isLocalResidual(cur_pos, c.pos);
  c.d_future = computeFutureDistance(c.pos, c.yaw, cp_tour);
  c.residual_risk = computeResidualRisk(frontier_id, c.d_future, frontier_cells);
  c.momentum_score = use_momentum_ ? computeMomentumScore(cur_pos, c.pos, cp_tour) : 0.0;
  c.yaw_cost = computeYawCost(cur_yaw, c.yaw, cp_tour);
  c.base_gain = computeBaseGain(frontier_id, frontier_cells);

  double switch_penalty = isRecentlySelected(frontier_id) ? 1.0 : 0.0;

  c.total_score =
      w_gain_ * c.base_gain
    + w_residual_ * c.residual_risk
    + w_momentum_ * c.momentum_score
    - w_insert_ * c.insert_cost
    - w_now_ * c.d_now
    - w_yaw_ * c.yaw_cost
    - w_switch_ * switch_penalty;

  return c;
}


bool CPORPPlanner::selectImmediateLocalResidual(
    const Vector3d& cur_pos,
    double cur_yaw,
    const Vector3d& cur_vel,
    double cur_yaw_rate,
    const vector<Vector3d>& frontier_points,
    const vector<double>& frontier_yaws,
    const vector<Vector3d>& frontier_averages,
    const vector<vector<Vector3d>>& frontier_cells,
    const vector<int>& frontier_ids_no_tsp,
    int& selected_frontier_id,
    Vector3d& selected_pos,
    double& selected_yaw) {
  selected_frontier_id = -1;
  selected_pos = Vector3d::Zero();
  selected_yaw = cur_yaw;

  if (!enable_ || !enable_immediate_local_explore_) return false;
  if (frontier_points.empty()) return false;

  std::unordered_set<int> existing_ids;
  for (int id : frontier_ids_no_tsp) {
    existing_ids.insert(id);
  }

  double best_score = -1e9;
  int best_id = -1;
  Vector3d best_pos = Vector3d::Zero();
  double best_yaw = cur_yaw;

  for (int id = 0; id < int(frontier_points.size()); ++id) {
    if (id >= int(frontier_yaws.size())) continue;
    if (id >= int(frontier_averages.size())) continue;

    const Vector3d& vp = frontier_points[id];
    const Vector3d& avg = frontier_averages[id];

    double size = 1.0;
    if (id < int(frontier_cells.size())) {
      size = std::max(1.0, double(frontier_cells[id].size()));
    }

    // 只处理小 residual，避免把大 frontier 直接插队。
    if (size > immediate_size_th_) continue;

    Vector3d d_vp = vp - cur_pos;
    d_vp.z() = 0.0;

    Vector3d d_avg = avg - cur_pos;
    d_avg.z() = 0.0;

    // 当前局部范围内的小区域。
    // 注意这里同时看 viewpoint 和 frontier average：
    // 有些 frontier average 很近，但 viewpoint 会稍微偏一点。
    bool local_near =
        d_vp.norm() <= immediate_local_radius_ ||
        d_avg.norm() <= immediate_local_radius_;

    if (!local_near) continue;

    // 如果直线被障碍/未知挡住，说明不是“当前就能顺手探索”的局部小区域。
    if (use_los_filter_ && hasLineObstacle(cur_pos, avg)) {
      if (log_debug_) {
        ROS_INFO("[CPORP-IMMEDIATE] reject fid=%d due to LOS obstacle", id);
      }
      continue;
    }

    // 当前到该 viewpoint 必须可达。
    double d_now = computePathCost(
        cur_pos,
        vp,
        cur_yaw,
        frontier_yaws[id],
        cur_vel,
        cur_yaw_rate);

    if (d_now >= kInfCost_) continue;
    if (d_now > immediate_d_now_th_) continue;

    double yaw_jump = angleDiff(frontier_yaws[id], cur_yaw);
    if (yaw_jump > immediate_max_yaw_jump_) continue;

    double spread = 0.0;
    if (id < int(frontier_cells.size())) {
      spread = computeClusterSpread(frontier_cells[id]);
    }

    double small_score = 1.0 / std::sqrt(size);
    double compact_score = 1.0 / (1.0 + spread);
    double near_score = 1.0 / (1.0 + d_now);

    // 如果这个 id 本来就在当前 next/current cell 的局部候选中，
    // 说明 FALCON 已经认为它局部相关，给一点稳定 bonus。
    double already_local_bonus = existing_ids.count(id) ? 0.15 : 0.0;

    // 这里故意不使用 insert_cost / insert_step。
    // 因为 immediate local residual 不参与后续整体顺序。
    double score =
        0.45 * small_score
      + 0.35 * compact_score
      + 0.35 * near_score
      + already_local_bonus
      - 0.20 * yaw_jump;

    if (score > best_score) {
      best_score = score;
      best_id = id;
      best_pos = vp;
      best_yaw = frontier_yaws[id];
    }
  }

  if (best_id < 0) return false;
  if (best_score < immediate_min_score_) return false;

  selected_frontier_id = best_id;
  selected_pos = best_pos;
  selected_yaw = best_yaw;

  if (log_debug_) {
    ROS_INFO("[CPORP-IMMEDIATE] select fid=%d score=%.3f pos=(%.2f, %.2f, %.2f) yaw=%.2f",
             selected_frontier_id,
             best_score,
             selected_pos.x(),
             selected_pos.y(),
             selected_pos.z(),
             selected_yaw);
  }

  return true;
}


void CPORPPlanner::augmentFrontiersBeforeSOP(
    const Vector3d& cur_pos,
    double cur_yaw,
    const Vector3d& cur_vel,
    double cur_yaw_rate,
    const vector<Vector3d>& cp_tour,
    const vector<Vector3d>& frontier_points,
    const vector<double>& frontier_yaws,
    const vector<Vector3d>& frontier_averages,
    const vector<vector<Vector3d>>& frontier_cells,
    vector<int>& frontier_ids_no_tsp,
    vector<Vector3d>& frontiers_vps) {
  if (!enable_ || !use_pre_sop_augment_) return;
  if (cp_tour.size() < 2) return;
  if (frontier_points.empty()) return;




  // 如果刚刚选定过目标，则接下来若干次局部规划不临时加入 residual。
  // 这样可以避免“向前走几步又突然回头”。
  if (isFrozen()) {
    if (log_debug_) {
      ROS_INFO("[CPORP-LOCAL-LOCK] skip residual augmentation, yaw repair still allowed");
    }
    return;
  }





  std::unordered_set<int> existing_ids;
  for (int id : frontier_ids_no_tsp) {
    existing_ids.insert(id);
  }

  vector<ORPCandidate> residuals;



  for (int id = 0; id < int(frontier_points.size()); ++id) {
    if (existing_ids.count(id)) continue;

    const Vector3d& cand_pos = frontier_points[id];

    bool local_residual = isLocalResidual(cur_pos, cand_pos);

    // 局部 residual 不进入 SOP 重排。
    // 它只能在 FALCON 已经选出的 selected_pos 附近，
    // 由 repairYawForNearbyResiduals() 做局部位置/yaw 修正。
    if (local_residual) {
      continue;
    }

    // 非局部 residual 必须靠近 CP 前方候选范围。
    if (!coarseNearCP(cand_pos, cp_tour)) continue;

    // 太大的 frontier 不作为 residual 强插入。
    if (id >= 0 && id < int(frontier_cells.size())) {
      double sz = double(frontier_cells[id].size());
      if (sz > size_th_ * 3.0) continue;
    }

    ORPCandidate c = evaluateCandidate(
        cur_pos,
        cur_yaw,
        cur_vel,
        cur_yaw_rate,
        cp_tour,
        frontier_points,
        frontier_yaws,
        frontier_averages,
        frontier_cells,
        id);

    if (!c.reachable) continue;

    // 核心：只允许 CP 后面步数的 residual 参与重新排序。
    // 当前局部几步不重新排序。
    if (c.insert_step < min_global_reorder_step_) {
      if (log_debug_) {
        ROS_INFO("[CPORP-AUG] reject fid=%d insert_step=%d < min_global_reorder_step=%d",
                id, c.insert_step, min_global_reorder_step_);
      }
      continue;
    }

    if (c.d_now > d_now_th_) continue;
    if (c.insert_cost > insert_th_) continue;
    if (c.residual_risk < residual_risk_th_) continue;

    if (use_momentum_ && c.momentum_score < min_momentum_score_) continue;

    if (angleDiff(c.yaw, cur_yaw) > max_yaw_jump_) continue;

    residuals.push_back(c);
  }


  double margin = score_margin_;

  std::stable_sort(residuals.begin(), residuals.end(),
    [margin](const ORPCandidate& a, const ORPCandidate& b) {
      if (std::fabs(a.total_score - b.total_score) > margin) {
        return a.total_score > b.total_score;
      }
      if (a.insert_step != b.insert_step) {
        return a.insert_step < b.insert_step;
      }
      if (std::fabs(a.insert_cost - b.insert_cost) > 1e-3) {
        return a.insert_cost < b.insert_cost;
      }
      return a.frontier_id < b.frontier_id;
    });

  int add_num = std::min<int>(max_residual_add_num_, residuals.size());

  for (int i = 0; i < add_num; ++i) {
    int id = residuals[i].frontier_id;
    if (existing_ids.count(id)) continue;

    frontier_ids_no_tsp.push_back(id);
    frontiers_vps.push_back(frontier_points[id]);
    existing_ids.insert(id);
  }

  if (log_debug_) {
    ROS_INFO("[CPORP-AUG] residual_candidates=%lu add=%d existing_before=%lu",
             residuals.size(), add_num, existing_ids.size());

    for (int i = 0; i < add_num; ++i) {
      const auto& c = residuals[i];
      ROS_INFO("[CPORP-AUG] add fid=%d score=%.3f d_now=%.3f insert=%.3f "
               "future=%.3f risk=%.3f mom=%.3f yaw_cost=%.3f",
               c.frontier_id,
               c.total_score,
               c.d_now,
               c.insert_cost,
               c.d_future,
               c.residual_risk,
               c.momentum_score,
               c.yaw_cost);
    }
  }
}

void CPORPPlanner::updateMomentum(
    const Vector3d& cur_pos,
    const Vector3d& selected_goal) {
  if (!enable_ || !use_momentum_) return;

  Vector3d d = selected_goal - cur_pos;
  d.z() = 0.0;

  if (d.norm() < 1e-3) return;
  d.normalize();

  if (!momentum_initialized_ || momentum_dir_.norm() < 1e-3) {
    momentum_dir_ = d;
    momentum_initialized_ = true;
    return;
  }

  momentum_dir_ = momentum_alpha_ * momentum_dir_ + (1.0 - momentum_alpha_) * d;

  if (momentum_dir_.norm() > 1e-3) {
    momentum_dir_.normalize();
  }
}

void CPORPPlanner::updateSelectedTarget(
    int frontier_id,
    const Vector3d& selected_goal) {
  bool target_changed = false;

  if (last_selected_frontier_id_ < 0) {
    target_changed = true;
  } else if (frontier_id >= 0 && frontier_id != last_selected_frontier_id_) {
    target_changed = true;
  } else {
    Vector3d diff = selected_goal - last_selected_goal_;
    diff.z() = 0.0;

    if (diff.norm() > 1.0) {
      target_changed = true;
    }
  }

  last_selected_frontier_id_ = frontier_id;
  last_selected_goal_ = selected_goal;
  last_switch_time_ = ros::Time::now();

  if (target_changed) {
    local_no_reorder_countdown_ = std::max(0, local_no_reorder_steps_);

    if (log_debug_) {
      ROS_INFO("[CPORP-LOCAL-LOCK] target changed fid=%d, lock residual reorder for %d planning rounds",
               frontier_id, local_no_reorder_countdown_);
    }
  } else {
    if (log_debug_) {
      ROS_INFO("[CPORP-LOCAL-LOCK] target unchanged fid=%d, remaining lock=%d",
               frontier_id, local_no_reorder_countdown_);
    }
  }
}

double CPORPPlanner::clampYawDelta(
    double base_yaw,
    double target_yaw,
    double max_delta) const {
  double diff = std::atan2(std::sin(target_yaw - base_yaw),
                           std::cos(target_yaw - base_yaw));

  diff = std::max(-max_delta, std::min(max_delta, diff));

  return base_yaw + diff;
}

// double CPORPPlanner::yawRepairScore(
//     const Vector3d& selected_pos,
//     double selected_yaw,
//     double candidate_yaw,
//     int frontier_id,
//     const vector<Vector3d>& frontier_averages,
//     const vector<vector<Vector3d>>& frontier_cells) const {
//   if (frontier_id < 0 || frontier_id >= int(frontier_averages.size())) {
//     return -1e3;
//   }

//   Vector3d avg = frontier_averages[frontier_id];

//   Vector3d dir = avg - selected_pos;
//   dir.z() = 0.0;

//   if (dir.norm() < 1e-3) return -1e3;

//   double desired_yaw = std::atan2(dir.y(), dir.x());

//   double align_cost = angleDiff(candidate_yaw, desired_yaw);
//   double yaw_change = angleDiff(candidate_yaw, selected_yaw);

//   double size = 1.0;
//   if (frontier_id >= 0 && frontier_id < int(frontier_cells.size())) {
//     size = std::max(1.0, double(frontier_cells[frontier_id].size()));
//   }

//   // 小区域更需要 yaw repair
//   double small_bonus = 1.0 / std::sqrt(size);

//   // 紧凑区域更可能是边界/角落小残留
//   double spread = 0.0;
//   if (frontier_id >= 0 && frontier_id < int(frontier_cells.size())) {
//     spread = computeClusterSpread(frontier_cells[frontier_id]);
//   }
//   double compact_bonus = 1.0 / (1.0 + spread);


//   double boundary_bonus = 0.0;
//   if (frontier_id >= 0 && frontier_id < int(frontier_cells.size())) {
//     double spread = computeClusterSpread(frontier_cells[frontier_id]);
//     if (spread < 1.0) {
//       boundary_bonus = yaw_repair_boundary_bonus_;
//     }
//   }

//   double score =
//       0.6 * small_bonus
//     + 0.4 * compact_bonus
//     + boundary_bonus
//     - 0.8 * align_cost
//     - 0.4 * yaw_change;

//   return score;
// }

bool CPORPPlanner::repairYawForNearbyResiduals(
    const Vector3d& cur_pos,
    double cur_yaw,
    const Vector3d& cur_vel,
    double cur_yaw_rate,
    const Vector3d& selected_pos,
    double selected_yaw,
    const vector<Vector3d>& frontier_points,
    const vector<double>& frontier_yaws,
    const vector<Vector3d>& frontier_averages,
    const vector<vector<Vector3d>>& frontier_cells,
    const vector<int>& current_frontier_ids,
    Vector3d& repaired_pos,
    double& repaired_yaw,
    int& repaired_frontier_id) {
  repaired_pos = selected_pos;
  repaired_yaw = selected_yaw;
  repaired_frontier_id = -1;

  if (!enable_ || !enable_yaw_repair_) {
    return false;
  }

  if (frontier_points.empty()) {
    return false;
  }

  std::unordered_set<int> current_ids;
  for (int id : current_frontier_ids) {
    current_ids.insert(id);
  }

  double best_score = -1e9;
  int best_id = -1;
  Vector3d best_pos = selected_pos;
  double best_yaw = selected_yaw;
  bool best_shift_pos = false;

  for (int id = 0; id < int(frontier_points.size()); ++id) {
    if (id >= int(frontier_yaws.size())) continue;
    if (id >= int(frontier_averages.size())) continue;

    // 已经在当前局部规划 frontier_ids 中，说明 FALCON 已经显式处理，
    // 不作为“遗漏小区域”重复修正。
    if (current_ids.count(id)) continue;

    double size = 1.0;
    if (id < int(frontier_cells.size())) {
      size = std::max(1.0, double(frontier_cells[id].size()));
    }

    // 只处理小 residual，避免大 frontier 干扰当前局部目标
    if (size > yaw_repair_size_th_) continue;

    const Vector3d& vp = frontier_points[id];
    const Vector3d& avg = frontier_averages[id];

    Vector3d d_avg_sel = avg - selected_pos;
    d_avg_sel.z() = 0.0;

    Vector3d d_vp_sel = vp - selected_pos;
    d_vp_sel.z() = 0.0;

    // 核心约束：
    // 必须在 FALCON 已经选出的 selected_pos 附近，
    // 不能因为 UAV 当前附近有小点就改变整体探索范围。
    if (d_avg_sel.norm() > local_residual_radius_ &&
        d_vp_sel.norm() > local_residual_radius_) {
      continue;
    }

    // selected_pos 到该 residual 平均位置之间不能有障碍/未知。
    // 这表示它确实属于当前 selected local area，而不是隔墙小区域。
    if (use_los_filter_ && hasLineObstacle(selected_pos, avg)) {
      if (log_debug_) {
        ROS_INFO("[CPORP-LOCAL] reject fid=%d due to LOS obstacle from selected_pos", id);
      }
      continue;
    }

    // 当前到该 viewpoint 也必须可达，否则不能小范围修正位置。
    double d_now = computePathCost(
        cur_pos,
        vp,
        cur_yaw,
        frontier_yaws[id],
        cur_vel,
        cur_yaw_rate);

    if (d_now >= kInfCost_) continue;

    // yaw 不能大跳变。这里用 selected_yaw，而不是 cur_yaw，
    // 因为这是对本轮已选目标的局部修正。
    double yaw_jump_from_selected = angleDiff(frontier_yaws[id], selected_yaw);
    if (yaw_jump_from_selected > max_yaw_jump_) continue;

    double spread = 0.0;
    if (id < int(frontier_cells.size())) {
      spread = computeClusterSpread(frontier_cells[id]);
    }

    double small_score = 1.0 / std::sqrt(size);
    double compact_score = 1.0 / (1.0 + spread);
    double near_selected_score = 1.0 / (1.0 + std::min(d_avg_sel.norm(), d_vp_sel.norm()));
    double path_score = 1.0 / (1.0 + d_now);

    // 判断是否需要小范围移动位置：
    // 如果 viewpoint 离 selected_pos 很近，可以把 next_pos 小范围修到 vp；
    // 如果 viewpoint 偏移较大，就只修 yaw，不动 next_pos。
    bool can_shift_pos = d_vp_sel.norm() <= local_residual_radius_;

    // 候选 yaw：
    // 如果移动到 vp，就用该 frontier viewpoint yaw；
    // 如果不移动，就从 selected_pos 朝 frontier average 微调 yaw。
    double candidate_yaw = selected_yaw;

    if (can_shift_pos) {
      candidate_yaw = frontier_yaws[id];
    } else {
      double desired_yaw = std::atan2(d_avg_sel.y(), d_avg_sel.x());
      candidate_yaw = clampYawDelta(
          selected_yaw,
          desired_yaw,
          yaw_repair_max_delta_);
    }

    double yaw_change = angleDiff(candidate_yaw, selected_yaw);

    // 不允许修正 yaw 过大
    if (yaw_change > yaw_repair_max_delta_) continue;

    double score =
        0.35 * small_score
      + 0.30 * compact_score
      + 0.25 * near_selected_score
      + 0.20 * path_score
      - 0.35 * yaw_change;

    // 小范围修位置比单纯 yaw repair 更“强”，但不能太激进，
    // 给一点点 bonus，表示如果它确实在 selected_pos 附近，可以直接补掉。
    if (can_shift_pos) {
      score += 0.10;
    }

    if (score > best_score) {
      best_score = score;
      best_id = id;
      best_yaw = candidate_yaw;
      best_shift_pos = can_shift_pos;
      best_pos = can_shift_pos ? vp : selected_pos;
    }
  }

  if (best_id < 0) {
    return false;
  }

  if (best_score < yaw_repair_min_score_) {
    return false;
  }

  repaired_frontier_id = best_id;
  repaired_pos = best_pos;

  if (best_shift_pos) {
    // 小范围修正位置：直接使用该局部 residual viewpoint yaw
    repaired_yaw = best_yaw;
  } else {
    // 只修 yaw：用 gain 做平滑，避免突然转头
    double diff = std::atan2(std::sin(best_yaw - selected_yaw),
                             std::cos(best_yaw - selected_yaw));
    repaired_yaw = selected_yaw + yaw_repair_gain_ * diff;
  }

  if (log_debug_) {
    ROS_INFO("[CPORP-LOCAL] fid=%d score=%.3f mode=%s "
             "old_pos=(%.2f, %.2f, %.2f), new_pos=(%.2f, %.2f, %.2f), "
             "old_yaw=%.3f, new_yaw=%.3f",
             repaired_frontier_id,
             best_score,
             best_shift_pos ? "SHIFT_POS" : "YAW_ONLY",
             selected_pos.x(), selected_pos.y(), selected_pos.z(),
             repaired_pos.x(), repaired_pos.y(), repaired_pos.z(),
             selected_yaw,
             repaired_yaw);
  }

  return true;
}

}  // namespace fast_planner