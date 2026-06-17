// #include <exploration_manager/cp_orp_planner.h>

// #include <pathfinding/path_cost_evaluator.h>
// #include <raycast/raycast.h>
// #include <voxel_mapping/occupancy_grid.h>

// namespace fast_planner {

// void CPORPPlanner::init(ros::NodeHandle& nh) {
//   nh.param("/cp_orp/enable", enable_, false);
//   nh.param("/cp_orp/use_momentum", use_momentum_, true);
//   nh.param("/cp_orp/log_debug", log_debug_, true);
//   nh.param("/cp_orp/use_pre_sop_augment", use_pre_sop_augment_, true);

//   // 旧创新点 1-3：全局后段 residual 评估
//   nh.param("/cp_orp/cp_lookahead_num", cp_lookahead_num_, 4);
//   nh.param("/cp_orp/cp_future_start", cp_future_start_, 3);
//   nh.param("/cp_orp/max_residual_add_num", max_residual_add_num_, 2);
//   nh.param("/cp_orp/d_cp_th", d_cp_th_, 7.0);
//   nh.param("/cp_orp/d_now_th", d_now_th_, 22.0);
//   nh.param("/cp_orp/insert_th", insert_th_, 7.0);
//   nh.param("/cp_orp/size_th", size_th_, 100.0);
//   nh.param("/cp_orp/residual_risk_th", residual_risk_th_, 0.10);
//   nh.param("/cp_orp/min_global_reorder_step", min_global_reorder_step_, 2);

//   // 方向/yaw 稳定
//   nh.param("/cp_orp/min_momentum_score", min_momentum_score_, 0.0);
//   nh.param("/cp_orp/max_yaw_jump", max_yaw_jump_, 1.3);
//   nh.param("/cp_orp/momentum_alpha", momentum_alpha_, 0.88);
//   nh.param("/cp_orp/min_switch_interval", min_switch_interval_, 2.0);
//   nh.param("/cp_orp/local_no_reorder_steps", local_no_reorder_steps_, 2);

//   // 评分权重
//   nh.param("/cp_orp/w_gain", w_gain_, 0.05);
//   nh.param("/cp_orp/w_residual", w_residual_, 1.4);
//   nh.param("/cp_orp/w_insert", w_insert_, 1.2);
//   nh.param("/cp_orp/w_now", w_now_, 0.18);
//   nh.param("/cp_orp/w_momentum", w_momentum_, 0.35);
//   nh.param("/cp_orp/w_yaw", w_yaw_, 0.30);
//   nh.param("/cp_orp/w_switch", w_switch_, 1.2);
//   nh.param("/cp_orp/score_margin", score_margin_, 0.15);

//   // 新核心：LOCAL_PATCH 局部补丁模式
//   nh.param("/cp_orp/enable_local_patch", enable_local_patch_, true);
//   nh.param("/cp_orp/local_patch_radius", local_patch_radius_, 3.0);
//   nh.param("/cp_orp/local_patch_path_radius", local_patch_path_radius_, 2.5);
//   nh.param("/cp_orp/local_patch_size_th", local_patch_size_th_, 120.0);
//   nh.param("/cp_orp/local_patch_d_now_th", local_patch_d_now_th_, 10.0);
//   nh.param("/cp_orp/local_patch_reach_radius", local_patch_reach_radius_, 1.0);
//   nh.param("/cp_orp/local_patch_max_targets", local_patch_max_targets_, 3);
//   nh.param("/cp_orp/local_patch_max_steps", local_patch_max_steps_, 5);
//   nh.param("/cp_orp/local_patch_max_duration", local_patch_max_duration_, 8.0);
//   nh.param("/cp_orp/local_patch_cooldown_steps", local_patch_cooldown_steps_, 2);
//   nh.param("/cp_orp/local_patch_blacklist_duration", local_patch_blacklist_duration_, 5.0);
//   nh.param("/cp_orp/local_patch_blacklist_radius", local_patch_blacklist_radius_, 1.0);

//   // 局部补丁执行中的 yaw 微调
//   nh.param("/cp_orp/enable_yaw_repair", enable_yaw_repair_, true);
//   nh.param("/cp_orp/yaw_repair_radius", yaw_repair_radius_, 3.0);
//   nh.param("/cp_orp/yaw_repair_max_delta", yaw_repair_max_delta_, 0.65);
//   nh.param("/cp_orp/yaw_repair_gain", yaw_repair_gain_, 0.7);
//   nh.param("/cp_orp/yaw_repair_min_score", yaw_repair_min_score_, 0.15);
//   nh.param("/cp_orp/yaw_repair_size_th", yaw_repair_size_th_, 120.0);

//   // 连续目标 yaw 约束
//   nh.param("/cp_orp/enable_target_yaw_continuity", enable_target_yaw_continuity_, true);
//   nh.param("/cp_orp/max_consecutive_target_yaw_diff",
//            max_consecutive_target_yaw_diff_, 2.0943951023931953);

//   // 直线遮挡
//   nh.param("/cp_orp/use_los_filter", use_los_filter_, true);
//   nh.param("/cp_orp/los_block_unknown", los_block_unknown_, true);



//   // 全局主目标前向视角约束。
//   // 注意：只约束 FALCON global next_pos，不约束 LOCAL_PATCH。
//   nh.param("/cp_orp/enable_global_target_forward_constraint",
//           enable_global_target_forward_constraint_, true);

//   nh.param("/cp_orp/global_target_forward_fov",
//           global_target_forward_fov_, 2.0943951023931953);  // 120 deg total FOV

//   nh.param("/cp_orp/reject_global_target_behind_yaw",
//           reject_global_target_behind_yaw_, true);


//   nh.param("/cp_orp/enable_local_patch_adaptive_yaw",
//           enable_local_patch_adaptive_yaw_, true);

//   nh.param("/cp_orp/local_patch_prefer_angle",
//           local_patch_prefer_angle_, 1.5707963267948966);  // 90 deg

//   nh.param("/cp_orp/local_patch_relaxed_angle",
//           local_patch_relaxed_angle_, 2.6179938779914944); // 150 deg

//   nh.param("/cp_orp/local_patch_hard_angle",
//           local_patch_hard_angle_, 3.0543261909900767);    // 175 deg

//   nh.param("/cp_orp/local_patch_high_need_score",
//           local_patch_high_need_score_, 0.30);

//   nh.param("/cp_orp/local_patch_yaw_penalty",
//           local_patch_yaw_penalty_, 0.25);



//   if (log_debug_) {
//     ROS_INFO("[CPORP] enable=%d pre_sop=%d global_step=%d local_patch=%d max_targets=%d max_steps=%d max_dur=%.1f forward_constraint=%d fov=%.3f",
//             int(enable_), int(use_pre_sop_augment_), min_global_reorder_step_,
//             int(enable_local_patch_), local_patch_max_targets_, local_patch_max_steps_,
//             local_patch_max_duration_,
//             int(enable_global_target_forward_constraint_),
//             global_target_forward_fov_);
//   }
// }

// void CPORPPlanner::onPlanningRoundStart() {
//   if (local_no_reorder_countdown_ > 0) {
//     --local_no_reorder_countdown_;
//     if (log_debug_) {
//       ROS_INFO("[CPORP-LOCK] global residual augmentation locked, remaining=%d",
//                local_no_reorder_countdown_);
//     }
//   }

//   if (local_patch_cooldown_countdown_ > 0) {
//     --local_patch_cooldown_countdown_;
//     if (log_debug_) {
//       ROS_INFO("[CPORP-PATCH] cooldown remaining=%d", local_patch_cooldown_countdown_);
//     }
//   }

//   cleanupPatchBlacklist();
// }

// bool CPORPPlanner::isLocalPatchActive() const {
//   return mode_ == ORPMode::LOCAL_PATCH || mode_ == ORPMode::RESUME_GLOBAL;
// }

// double CPORPPlanner::angleDiff(double a, double b) const {
//   return std::fabs(std::atan2(std::sin(a - b), std::cos(a - b)));
// }


// bool CPORPPlanner::isGlobalTargetAllowedByForwardView(
//     const Vector3d& cur_pos,
//     double cur_yaw,
//     const Vector3d& target_pos) const {
//   if (!enable_ || !enable_global_target_forward_constraint_) {
//     return true;
//   }

//   Vector3d d = target_pos - cur_pos;
//   d.z() = 0.0;

//   // 目标太近时，不做方向约束，避免数值抖动。
//   if (d.norm() < 1e-3) {
//     return true;
//   }

//   double target_dir = std::atan2(d.y(), d.x());

//   // signed angle: target_dir - cur_yaw
//   double diff = std::atan2(
//       std::sin(target_dir - cur_yaw),
//       std::cos(target_dir - cur_yaw));

//   // 当前 yaw 的前向单位向量
//   Vector3d front(std::cos(cur_yaw), std::sin(cur_yaw), 0.0);
//   Vector3d dir = d.normalized();

//   double dot_front = front.dot(dir);

//   // 后半平面直接舍弃。
//   if (reject_global_target_behind_yaw_ && dot_front <= 0.0) {
//     if (log_debug_) {
//       ROS_INFO("[CPORP-FWD] reject global target behind yaw: "
//                "target=(%.2f, %.2f, %.2f), cur_yaw=%.3f, diff=%.3f, dot=%.3f",
//                target_pos.x(), target_pos.y(), target_pos.z(),
//                cur_yaw, diff, dot_front);
//     }
//     return false;
//   }

//   // 前向视角总宽度 120°，所以半角是 60°。
//   double half_fov = 0.5 * std::fabs(global_target_forward_fov_);

//   if (std::fabs(diff) > half_fov) {
//     if (log_debug_) {
//       ROS_INFO("[CPORP-FWD] reject global target outside forward FOV: "
//                "target=(%.2f, %.2f, %.2f), cur_yaw=%.3f, diff=%.3f, half_fov=%.3f",
//                target_pos.x(), target_pos.y(), target_pos.z(),
//                cur_yaw, diff, half_fov);
//     }
//     return false;
//   }

//   return true;
// }







// double CPORPPlanner::clampYawDelta(
//     double base_yaw,
//     double target_yaw,
//     double max_delta) const {
//   double diff = std::atan2(std::sin(target_yaw - base_yaw),
//                            std::cos(target_yaw - base_yaw));
//   diff = std::max(-max_delta, std::min(max_delta, diff));
//   double yaw = base_yaw + diff;
//   return std::atan2(std::sin(yaw), std::cos(yaw));
// }

// double CPORPPlanner::estimateYawAlongCP(
//     const vector<Vector3d>& cp_tour,
//     int idx) const {
//   if (cp_tour.size() < 2) return 0.0;

//   int i0 = std::max(0, std::min<int>(idx, int(cp_tour.size()) - 1));
//   int i1 = std::min<int>(i0 + 1, int(cp_tour.size()) - 1);

//   if (i0 == i1 && i0 > 0) {
//     i1 = i0;
//     i0 = i0 - 1;
//   }

//   Vector3d d = cp_tour[i1] - cp_tour[i0];
//   d.z() = 0.0;

//   if (d.norm() < 1e-3) return 0.0;
//   return std::atan2(d.y(), d.x());
// }

// bool CPORPPlanner::coarseNearCP(
//     const Vector3d& p,
//     const vector<Vector3d>& cp_tour) const {
//   if (cp_tour.empty()) return false;

//   int n = std::min<int>(cp_lookahead_num_ + 1, int(cp_tour.size()));
//   for (int i = 0; i < n; ++i) {
//     Vector3d d = p - cp_tour[i];
//     d.z() = 0.0;
//     if (d.norm() <= d_cp_th_) return true;
//   }
//   return false;
// }

// bool CPORPPlanner::isLocalResidual(
//     const Vector3d& cur_pos,
//     const Vector3d& candidate_pos) const {
//   Vector3d d = candidate_pos - cur_pos;
//   d.z() = 0.0;
//   return d.norm() <= local_patch_radius_;
// }

// bool CPORPPlanner::hasLineObstacle(
//     const Vector3d& from,
//     const Vector3d& to) const {
//   if (!use_los_filter_) return false;

//   if (!PathCostEvaluator::caster_ || !PathCostEvaluator::map_server_) {
//     ROS_WARN_THROTTLE(1.0, "[CPORP-LOS] caster or map_server is null, skip LOS filter");
//     return false;
//   }

//   PathCostEvaluator::caster_->input(from, to);

//   VoxelIndex idx;
//   while (PathCostEvaluator::caster_->nextId(idx)) {
//     auto occ = PathCostEvaluator::map_server_->getOccupancyGrid()->getVoxel(idx).value;

//     if (occ == voxel_mapping::OccupancyType::OCCUPIED) {
//       return true;
//     }

//     if (los_block_unknown_ && occ == voxel_mapping::OccupancyType::UNKNOWN) {
//       return true;
//     }
//   }

//   return false;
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
//       from, to, from_yaw, to_yaw, cur_vel, cur_yaw_rate, path);

//   if (!std::isfinite(cost) || cost >= 499.0) {
//     return kInfCost_;
//   }

//   return cost;
// }

// InsertResult CPORPPlanner::computeInsertCostWithStep(
//     const Vector3d& residual_pos,
//     double residual_yaw,
//     const Vector3d& cur_vel,
//     double cur_yaw_rate,
//     const vector<Vector3d>& cp_tour) const {
//   InsertResult result;

//   if (cp_tour.size() < 2) return result;

//   double best = kInfCost_;
//   int best_step = -1;

//   int max_k = std::min<int>(int(cp_tour.size()) - 1, cp_lookahead_num_);

//   for (int k = 0; k < max_k; ++k) {
//     const Vector3d& cp_a = cp_tour[k];
//     const Vector3d& cp_b = cp_tour[k + 1];

//     double yaw_a = estimateYawAlongCP(cp_tour, k);
//     double yaw_b = estimateYawAlongCP(cp_tour, k + 1);

//     Vector3d vel_a = (k == 0) ? cur_vel : Vector3d::Zero();
//     double yaw_rate_a = (k == 0) ? cur_yaw_rate : 0.0;

//     double cost_ab = computePathCost(cp_a, cp_b, yaw_a, yaw_b, vel_a, yaw_rate_a);
//     double cost_ar = computePathCost(cp_a, residual_pos, yaw_a, residual_yaw, vel_a, yaw_rate_a);
//     double cost_rb = computePathCost(residual_pos, cp_b, residual_yaw, yaw_b, Vector3d::Zero(), 0.0);

//     if (cost_ab >= kInfCost_ || cost_ar >= kInfCost_ || cost_rb >= kInfCost_) {
//       continue;
//     }

//     double insert_cost = std::max(0.0, cost_ar + cost_rb - cost_ab);

//     if (insert_cost < best) {
//       best = insert_cost;
//       best_step = k;
//     }
//   }

//   result.cost = best;
//   result.best_step = best_step;
//   return result;
// }

// double CPORPPlanner::computeFutureDistance(
//     const Vector3d& residual_pos,
//     double residual_yaw,
//     const vector<Vector3d>& cp_tour) const {
//   if (cp_tour.empty()) return kInfCost_;

//   int start = std::min<int>(std::max(0, cp_future_start_), int(cp_tour.size()) - 1);
//   double best = kInfCost_;

//   for (int i = start; i < int(cp_tour.size()); ++i) {
//     double cp_yaw = estimateYawAlongCP(cp_tour, i);
//     double c = computePathCost(cp_tour[i], residual_pos, cp_yaw, residual_yaw,
//                                Vector3d::Zero(), 0.0);
//     best = std::min(best, c);
//   }

//   return best;
// }

// double CPORPPlanner::computeClusterSpread(const vector<Vector3d>& cells) const {
//   if (cells.empty()) return 0.0;

//   Vector3d center = Vector3d::Zero();
//   for (const auto& p : cells) center += p;
//   center /= double(cells.size());

//   double spread = 0.0;
//   for (const auto& p : cells) {
//     spread += (p - center).norm();
//   }
//   spread /= double(cells.size());

//   return spread;
// }

// double CPORPPlanner::computeResidualRisk(
//     int frontier_id,
//     double d_future,
//     const vector<vector<Vector3d>>& frontier_cells) const {
//   if (frontier_id < 0 || frontier_id >= int(frontier_cells.size())) return 0.0;

//   const auto& cells = frontier_cells[frontier_id];
//   double size = std::max(1.0, double(cells.size()));
//   double spread = computeClusterSpread(cells);

//   double size_risk = 1.0 / std::sqrt(size);
//   double compact_risk = 1.0 / (1.0 + spread);
//   double future_risk = 0.0;

//   if (d_future < kInfCost_) {
//     future_risk = d_future / (d_future + 10.0);
//   }

//   double residual_gate = 1.0;
//   if (size > size_th_) {
//     residual_gate = size_th_ / size;
//   }

//   return residual_gate * (0.4 * size_risk +
//                           0.3 * compact_risk +
//                           0.3 * future_risk);
// }

// double CPORPPlanner::computeMomentumScore(
//     const Vector3d& cur_pos,
//     const Vector3d& candidate_pos,
//     const vector<Vector3d>& cp_tour) const {
//   Vector3d cand_dir = candidate_pos - cur_pos;
//   cand_dir.z() = 0.0;
//   if (cand_dir.norm() < 1e-3) return 0.0;
//   cand_dir.normalize();

//   Vector3d ref_dir = momentum_dir_;

//   if (!momentum_initialized_ || ref_dir.norm() < 1e-3) {
//     if (cp_tour.size() >= 2) {
//       ref_dir = cp_tour[1] - cp_tour[0];
//       ref_dir.z() = 0.0;
//     }
//   }

//   if (ref_dir.norm() < 1e-3) return 0.0;
//   ref_dir.normalize();

//   return ref_dir.dot(cand_dir);
// }

// double CPORPPlanner::computeYawCost(
//     double cur_yaw,
//     double candidate_yaw,
//     const vector<Vector3d>& cp_tour) const {
//   double cp_yaw = cp_tour.size() >= 2 ? estimateYawAlongCP(cp_tour, 0) : cur_yaw;
//   return 0.5 * angleDiff(candidate_yaw, cur_yaw) +
//          0.5 * angleDiff(candidate_yaw, cp_yaw);
// }

// double CPORPPlanner::computeBaseGain(
//     int frontier_id,
//     const vector<vector<Vector3d>>& frontier_cells) const {
//   if (frontier_id < 0 || frontier_id >= int(frontier_cells.size())) return 0.0;
//   return std::log(1.0 + double(frontier_cells[frontier_id].size()));
// }

// bool CPORPPlanner::isRecentlySelected(int frontier_id) const {
//   if (frontier_id < 0) return false;
//   if (last_selected_frontier_id_ < 0) return false;
//   if (frontier_id == last_selected_frontier_id_) return false;

//   if (last_switch_time_.toSec() <= 1e-6) return false;

//   double dt = (ros::Time::now() - last_switch_time_).toSec();
//   return dt < min_switch_interval_;
// }

// ORPCandidate CPORPPlanner::evaluateCandidate(
//     const Vector3d& cur_pos,
//     double cur_yaw,
//     const Vector3d& cur_vel,
//     double cur_yaw_rate,
//     const vector<Vector3d>& cp_tour,
//     const vector<Vector3d>& frontier_points,
//     const vector<double>& frontier_yaws,
//     const vector<Vector3d>& /*frontier_averages*/,
//     const vector<vector<Vector3d>>& frontier_cells,
//     int frontier_id) const {
//   ORPCandidate c;
//   c.frontier_id = frontier_id;

//   if (frontier_id < 0 ||
//       frontier_id >= int(frontier_points.size()) ||
//       frontier_id >= int(frontier_yaws.size())) {
//     c.total_score = -kInfCost_;
//     return c;
//   }

//   c.pos = frontier_points[frontier_id];
//   c.yaw = frontier_yaws[frontier_id];
//   c.is_residual = true;

//   c.d_now = computePathCost(cur_pos, c.pos, cur_yaw, c.yaw, cur_vel, cur_yaw_rate);
//   c.reachable = c.d_now < kInfCost_;

//   if (!c.reachable) {
//     c.total_score = -kInfCost_;
//     return c;
//   }

//   InsertResult insert_result = computeInsertCostWithStep(
//       c.pos, c.yaw, cur_vel, cur_yaw_rate, cp_tour);

//   c.insert_cost = insert_result.cost;
//   c.insert_step = insert_result.best_step;
//   c.is_local_residual = isLocalResidual(cur_pos, c.pos);

//   c.d_future = computeFutureDistance(c.pos, c.yaw, cp_tour);
//   c.residual_risk = computeResidualRisk(frontier_id, c.d_future, frontier_cells);
//   c.momentum_score = use_momentum_ ? computeMomentumScore(cur_pos, c.pos, cp_tour) : 0.0;
//   c.yaw_cost = computeYawCost(cur_yaw, c.yaw, cp_tour);
//   c.base_gain = computeBaseGain(frontier_id, frontier_cells);

//   double switch_penalty = isRecentlySelected(frontier_id) ? 1.0 : 0.0;

//   c.total_score =
//       w_gain_ * c.base_gain +
//       w_residual_ * c.residual_risk +
//       w_momentum_ * c.momentum_score -
//       w_insert_ * c.insert_cost -
//       w_now_ * c.d_now -
//       w_yaw_ * c.yaw_cost -
//       w_switch_ * switch_penalty;

//   return c;
// }

// void CPORPPlanner::augmentFrontiersBeforeSOP(
//     const Vector3d& cur_pos,
//     double cur_yaw,
//     const Vector3d& cur_vel,
//     double cur_yaw_rate,
//     const vector<Vector3d>& cp_tour,
//     const vector<Vector3d>& frontier_points,
//     const vector<double>& frontier_yaws,
//     const vector<Vector3d>& frontier_averages,
//     const vector<vector<Vector3d>>& frontier_cells,
//     vector<int>& frontier_ids_no_tsp,
//     vector<Vector3d>& frontiers_vps) {
//   if (!enable_ || !use_pre_sop_augment_) return;
//   if (cp_tour.size() < 2) return;
//   if (frontier_points.empty()) return;

//   // LOCAL_PATCH/RESUME_GLOBAL 或局部锁定期间，不做全局 residual augmentation。
//   if (isLocalPatchActive()) {
//     if (log_debug_) ROS_INFO("[CPORP-AUG] skip because LOCAL_PATCH is active");
//     return;
//   }

//   if (local_no_reorder_countdown_ > 0) {
//     if (log_debug_) {
//       ROS_INFO("[CPORP-AUG] skip because local no-reorder lock active, remaining=%d",
//                local_no_reorder_countdown_);
//     }
//     return;
//   }

//   std::unordered_set<int> existing_ids;
//   for (int id : frontier_ids_no_tsp) existing_ids.insert(id);

//   vector<ORPCandidate> residuals;

//   for (int id = 0; id < int(frontier_points.size()); ++id) {
//     if (existing_ids.count(id)) continue;

//     const Vector3d& cand_pos = frontier_points[id];

//     // 当前局部 residual 不进入 SOP。它应该触发 LOCAL_PATCH，而不是改变主顺序。
//     if (isLocalResidual(cur_pos, cand_pos)) {
//       continue;
//     }

//     if (!coarseNearCP(cand_pos, cp_tour)) continue;

//     if (id >= 0 && id < int(frontier_cells.size())) {
//       double sz = double(frontier_cells[id].size());
//       if (sz > size_th_ * 3.0) continue;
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
//         id);

//     if (!c.reachable) continue;
//     if (c.insert_step < 0) continue;

//     // 关键：只有全局后段 residual 才进入 SOP。
//     if (c.insert_step < min_global_reorder_step_) {
//       if (log_debug_) {
//         ROS_INFO("[CPORP-AUG] reject fid=%d insert_step=%d < min_global_reorder_step=%d",
//                  id, c.insert_step, min_global_reorder_step_);
//       }
//       continue;
//     }

//     if (c.d_now > d_now_th_) continue;
//     if (c.insert_cost > insert_th_) continue;
//     if (c.residual_risk < residual_risk_th_) continue;
//     if (use_momentum_ && c.momentum_score < min_momentum_score_) continue;
//     if (angleDiff(c.yaw, cur_yaw) > max_yaw_jump_) continue;

//     residuals.push_back(c);
//   }

//   if (residuals.empty()) {
//     if (log_debug_) ROS_INFO("[CPORP-AUG] no global residual candidates");
//     return;
//   }

//   const double margin = score_margin_;
//   std::stable_sort(residuals.begin(), residuals.end(),
//     [margin](const ORPCandidate& a, const ORPCandidate& b) {
//       if (std::fabs(a.total_score - b.total_score) > margin) {
//         return a.total_score > b.total_score;
//       }
//       if (a.insert_step != b.insert_step) {
//         return a.insert_step < b.insert_step;
//       }
//       if (std::fabs(a.insert_cost - b.insert_cost) > 1e-3) {
//         return a.insert_cost < b.insert_cost;
//       }
//       return a.frontier_id < b.frontier_id;
//     });

//   int add_num = std::min<int>(max_residual_add_num_, int(residuals.size()));

//   for (int i = 0; i < add_num; ++i) {
//     const auto& c = residuals[i];

//     frontier_ids_no_tsp.push_back(c.frontier_id);
//     frontiers_vps.push_back(c.pos);

//     if (log_debug_) {
//       ROS_INFO("[CPORP-AUG] add fid=%d score=%.3f step=%d d_now=%.3f insert=%.3f risk=%.3f mom=%.3f",
//                c.frontier_id,
//                c.total_score,
//                c.insert_step,
//                c.d_now,
//                c.insert_cost,
//                c.residual_risk,
//                c.momentum_score);
//     }
//   }
// }

// // ============================================================
// // LOCAL_PATCH helper functions
// // ============================================================

// double CPORPPlanner::pointToSegmentDistanceXY(
//     const Vector3d& p,
//     const Vector3d& a,
//     const Vector3d& b) const {
//   Vector3d pp = p;
//   Vector3d aa = a;
//   Vector3d bb = b;

//   pp.z() = 0.0;
//   aa.z() = 0.0;
//   bb.z() = 0.0;

//   Vector3d ab = bb - aa;
//   double ab2 = ab.squaredNorm();

//   if (ab2 < 1e-6) {
//     return (pp - aa).norm();
//   }

//   double t = (pp - aa).dot(ab) / ab2;
//   t = std::max(0.0, std::min(1.0, t));

//   Vector3d proj = aa + t * ab;
//   return (pp - proj).norm();
// }

// bool CPORPPlanner::isPatchTargetReached(
//     const Vector3d& cur_pos,
//     const LocalPatchTarget& target) const {
//   Vector3d d = target.pos - cur_pos;
//   d.z() = 0.0;
//   return d.norm() <= local_patch_reach_radius_;
// }

// void CPORPPlanner::addPatchBlacklist(
//     int frontier_id,
//     const Vector3d& pos) {
//   ros::Time now = ros::Time::now();

//   if (frontier_id >= 0) {
//     patch_blacklist_id_[frontier_id] = now;
//   }

//   patch_blacklist_pos_.push_back(std::make_pair(pos, now));
// }

// bool CPORPPlanner::isPatchBlacklisted(
//     int frontier_id,
//     const Vector3d& pos) const {
//   ros::Time now = ros::Time::now();

//   if (frontier_id >= 0) {
//     auto it = patch_blacklist_id_.find(frontier_id);
//     if (it != patch_blacklist_id_.end()) {
//       if ((now - it->second).toSec() <= local_patch_blacklist_duration_) {
//         return true;
//       }
//     }
//   }

//   for (const auto& item : patch_blacklist_pos_) {
//     if ((now - item.second).toSec() > local_patch_blacklist_duration_) continue;

//     Vector3d d = pos - item.first;
//     d.z() = 0.0;

//     if (d.norm() <= local_patch_blacklist_radius_) {
//       return true;
//     }
//   }

//   return false;
// }

// void CPORPPlanner::cleanupPatchBlacklist() {
//   ros::Time now = ros::Time::now();

//   for (auto it = patch_blacklist_id_.begin(); it != patch_blacklist_id_.end();) {
//     if ((now - it->second).toSec() > local_patch_blacklist_duration_) {
//       it = patch_blacklist_id_.erase(it);
//     } else {
//       ++it;
//     }
//   }

//   vector<std::pair<Vector3d, ros::Time>> kept;
//   kept.reserve(patch_blacklist_pos_.size());
//   for (const auto& item : patch_blacklist_pos_) {
//     if ((now - item.second).toSec() <= local_patch_blacklist_duration_) {
//       kept.push_back(item);
//     }
//   }
//   patch_blacklist_pos_.swap(kept);
// }

// void CPORPPlanner::finishLocalPatch(
//     const std::string& reason) {
//   for (const auto& t : local_patch_queue_) {
//     addPatchBlacklist(t.frontier_id, t.pos);
//   }

//   local_patch_queue_.clear();
//   local_patch_index_ = 0;
//   local_patch_step_count_ = 0;
//   local_patch_cooldown_countdown_ = std::max(0, local_patch_cooldown_steps_);

//   if (locked_resume_valid_) {
//     mode_ = ORPMode::RESUME_GLOBAL;
//   } else {
//     mode_ = ORPMode::GLOBAL_FOLLOW;
//   }

//   if (log_debug_) {
//     ROS_INFO("[CPORP-PATCH] finish local patch: %s, resume_valid=%d cooldown=%d",
//              reason.c_str(), int(locked_resume_valid_), local_patch_cooldown_countdown_);
//   }
// }

// bool CPORPPlanner::buildLocalPatchQueue(
//     const Vector3d& cur_pos,
//     double cur_yaw,
//     const Vector3d& cur_vel,
//     double cur_yaw_rate,
//     const Vector3d& global_next_pos,
//     double /*global_next_yaw*/,
//     const vector<Vector3d>& frontier_points,
//     const vector<double>& frontier_yaws,
//     const vector<Vector3d>& frontier_averages,
//     const vector<vector<Vector3d>>& frontier_cells,
//     const vector<int>& current_frontier_ids) {
//   local_patch_queue_.clear();
//   local_patch_index_ = 0;

//   if (!enable_ || !enable_local_patch_) return false;
//   if (frontier_points.empty()) return false;
//   if (local_patch_cooldown_countdown_ > 0) return false;

//   std::unordered_set<int> current_ids;
//   for (int id : current_frontier_ids) current_ids.insert(id);

//   vector<LocalPatchTarget> preferred_candidates;
//   vector<LocalPatchTarget> relaxed_candidates;

//   for (int id = 0; id < int(frontier_points.size()); ++id) {
//     if (id >= int(frontier_yaws.size())) continue;
//     if (id >= int(frontier_averages.size())) continue;

//     // 主路径当前已经考虑的 frontier，不当成遗留 patch。
//     if (current_ids.count(id)) continue;

//     const Vector3d& vp = frontier_points[id];
//     const Vector3d& avg = frontier_averages[id];

//     // 已经处理过的小区域，短时间内不再触发 LOCAL_PATCH。
//     if (isPatchBlacklisted(id, avg)) continue;

//     double size = 1.0;
//     if (id < int(frontier_cells.size())) {
//       size = std::max(1.0, double(frontier_cells[id].size()));
//     }

//     // 只处理小 residual。
//     if (size > local_patch_size_th_) continue;

//     // 局部补丁必须靠近当前 UAV -> global_next_pos 的主路径线段。
//     double dist_to_path = pointToSegmentDistanceXY(avg, cur_pos, global_next_pos);
//     if (dist_to_path > local_patch_path_radius_) continue;

//     // 不能离当前无人机太远，避免变成新一轮全局探索。
//     Vector3d d_cur = avg - cur_pos;
//     d_cur.z() = 0.0;
//     if (d_cur.norm() > local_patch_radius_ * 2.0) continue;

//     // 局部补丁不能隔墙/unknown。
//     if (use_los_filter_ && hasLineObstacle(cur_pos, avg)) {
//       if (log_debug_) {
//         ROS_INFO("[CPORP-PATCH] reject fid=%d due to LOS obstacle", id);
//       }
//       continue;
//     }

//     // 当前 UAV 到 patch viewpoint 的真实路径代价不能过大。
//     double d_now = computePathCost(
//         cur_pos,
//         vp,
//         cur_yaw,
//         frontier_yaws[id],
//         cur_vel,
//         cur_yaw_rate);

//     if (d_now >= kInfCost_) continue;
//     if (d_now > local_patch_d_now_th_) continue;

//     double spread = 0.0;
//     if (id < int(frontier_cells.size())) {
//       spread = computeClusterSpread(frontier_cells[id]);
//     }

//     double small_score = 1.0 / std::sqrt(size);
//     double compact_score = 1.0 / (1.0 + spread);
//     double path_near_score = 1.0 / (1.0 + dist_to_path);
//     double path_score = 1.0 / (1.0 + d_now);

//     // residual_need 表示这个局部小区域值不值得为了它放宽转角。
//     // 小、紧凑、靠近主路径、当前路径代价低，则 need 高。
//     double residual_need =
//         0.35 * small_score +
//         0.30 * compact_score +
//         0.20 * path_near_score +
//         0.15 * path_score;

//     // ------------------------------------------------------------
//     // LOCAL_PATCH 自适应 yaw / 转角机制
//     // 注意：这里不是全局前向 120° 硬约束。
//     // 局部 patch 可以更灵活，但用 preferred / relaxed 两个池子避免乱转。
//     // ------------------------------------------------------------

//     Vector3d d_vp = vp - cur_pos;
//     d_vp.z() = 0.0;

//     double bearing_diff = 0.0;
//     if (d_vp.norm() > 1e-3) {
//       double target_dir = std::atan2(d_vp.y(), d_vp.x());
//       bearing_diff = angleDiff(target_dir, cur_yaw);
//     }

//     double view_yaw_diff = angleDiff(frontier_yaws[id], cur_yaw);

//     // bearing_diff 管目标点在不在身后；
//     // view_yaw_diff 管到达后传感器朝向变化大不大。
//     // 目标点方向更重要，所以 bearing_diff 权重大。
//     double yaw_severity =
//         0.65 * bearing_diff +
//         0.35 * view_yaw_diff;

//     LocalPatchTarget t;
//     t.frontier_id = id;
//     t.pos = vp;
//     t.yaw = frontier_yaws[id];

//     t.score =
//         0.35 * small_score +
//         0.30 * compact_score +
//         0.25 * path_near_score +
//         0.25 * path_score -
//         local_patch_yaw_penalty_ * yaw_severity;

//     // 如果关闭自适应 yaw，则保持更自由的局部 patch 行为。
//     if (!enable_local_patch_adaptive_yaw_) {
//       preferred_candidates.push_back(t);
//       continue;
//     }

//     // 极端大转角，直接舍弃。
//     // 这防止局部 patch 选到几乎正后方的目标。
//     if (yaw_severity > local_patch_hard_angle_) {
//       if (log_debug_) {
//         ROS_INFO("[CPORP-PATCH-YAW] reject fid=%d hard angle: severity=%.3f hard=%.3f need=%.3f",
//                  id,
//                  yaw_severity,
//                  local_patch_hard_angle_,
//                  residual_need);
//       }
//       continue;
//     }

//     // 小转角候选：优先使用。
//     if (yaw_severity <= local_patch_prefer_angle_) {
//       preferred_candidates.push_back(t);

//       if (log_debug_) {
//         ROS_INFO("[CPORP-PATCH-YAW] preferred fid=%d severity=%.3f need=%.3f score=%.3f",
//                  id,
//                  yaw_severity,
//                  residual_need,
//                  t.score);
//       }

//       continue;
//     }

//     // 中大转角候选：
//     // 只有 residual_need 足够高，并且当前路径代价足够低，才进入 relaxed pool。
//     if (yaw_severity <= local_patch_relaxed_angle_ &&
//         residual_need >= local_patch_high_need_score_ &&
//         d_now <= 0.8 * local_patch_d_now_th_) {
//       relaxed_candidates.push_back(t);

//       if (log_debug_) {
//         ROS_INFO("[CPORP-PATCH-YAW] relaxed fid=%d severity=%.3f need=%.3f score=%.3f",
//                  id,
//                  yaw_severity,
//                  residual_need,
//                  t.score);
//       }

//       continue;
//     }

//     if (log_debug_) {
//       ROS_INFO("[CPORP-PATCH-YAW] reject fid=%d: severity=%.3f need=%.3f score=%.3f",
//                id,
//                yaw_severity,
//                residual_need,
//                t.score);
//     }
//   }

//   // ------------------------------------------------------------
//   // 从 preferred / relaxed 两个池子中选择。
//   // 有 preferred 就不用 relaxed；
//   // 只有没有小转角候选时，才允许使用 relaxed 大转角候选。
//   // ------------------------------------------------------------

//   vector<LocalPatchTarget>* selected_pool = nullptr;
//   const char* pool_name = "none";

//   if (!preferred_candidates.empty()) {
//     selected_pool = &preferred_candidates;
//     pool_name = "preferred";
//   } else if (!relaxed_candidates.empty()) {
//     selected_pool = &relaxed_candidates;
//     pool_name = "relaxed";
//   } else {
//     return false;
//   }

//   auto& candidates = *selected_pool;

//   std::stable_sort(candidates.begin(), candidates.end(),
//     [](const LocalPatchTarget& a, const LocalPatchTarget& b) {
//       if (std::fabs(a.score - b.score) > 1e-3) {
//         return a.score > b.score;
//       }
//       return a.frontier_id < b.frontier_id;
//     });

//   int add_num = std::min<int>(local_patch_max_targets_, int(candidates.size()));

//   for (int i = 0; i < add_num; ++i) {
//     local_patch_queue_.push_back(candidates[i]);

//     if (log_debug_) {
//       ROS_INFO("[CPORP-PATCH] add local target fid=%d score=%.3f pos=(%.2f, %.2f, %.2f) pool=%s",
//                candidates[i].frontier_id,
//                candidates[i].score,
//                candidates[i].pos.x(),
//                candidates[i].pos.y(),
//                candidates[i].pos.z(),
//                pool_name);
//     }
//   }

//   return !local_patch_queue_.empty();
// }

// bool CPORPPlanner::updateLocalPatchAndGetTarget(
//     const Vector3d& cur_pos,
//     double cur_yaw,
//     const Vector3d& cur_vel,
//     double cur_yaw_rate,
//     const Vector3d& global_next_pos,
//     double global_next_yaw,
//     const vector<Vector3d>& frontier_points,
//     const vector<double>& frontier_yaws,
//     const vector<Vector3d>& frontier_averages,
//     const vector<vector<Vector3d>>& frontier_cells,
//     const vector<int>& current_frontier_ids,
//     Vector3d& patch_pos,
//     double& patch_yaw,
//     int& patch_frontier_id) {
//   patch_pos = global_next_pos;
//   patch_yaw = global_next_yaw;
//   patch_frontier_id = -1;

//   if (!enable_ || !enable_local_patch_) return false;

//   // ------------------------------------------------------------
//   // 1. 正在执行 LOCAL_PATCH：继续 patch queue
//   // ------------------------------------------------------------
//   if (mode_ == ORPMode::LOCAL_PATCH) {
//     ++local_patch_step_count_;

//     double elapsed = (ros::Time::now() - local_patch_start_time_).toSec();
//     if (local_patch_step_count_ > local_patch_max_steps_) {
//       finishLocalPatch("max_steps");
//     } else if (elapsed > local_patch_max_duration_) {
//       finishLocalPatch("max_duration");
//     }

//     if (mode_ == ORPMode::LOCAL_PATCH) {
//       // 跳过已经到达的 patch target
//       while (local_patch_index_ < int(local_patch_queue_.size()) &&
//              isPatchTargetReached(cur_pos, local_patch_queue_[local_patch_index_])) {
//         const auto& reached = local_patch_queue_[local_patch_index_];
//         addPatchBlacklist(reached.frontier_id, reached.pos);

//         if (log_debug_) {
//           ROS_INFO("[CPORP-PATCH] reached local target fid=%d",
//                    reached.frontier_id);
//         }

//         ++local_patch_index_;
//       }

//       if (local_patch_index_ < int(local_patch_queue_.size())) {
//         const auto& t = local_patch_queue_[local_patch_index_];

//         patch_pos = t.pos;
//         patch_yaw = t.yaw;
//         patch_frontier_id = t.frontier_id;

//         if (log_debug_) {
//           ROS_INFO("[CPORP-PATCH] continue local target fid=%d idx=%d/%zu step=%d",
//                    patch_frontier_id,
//                    local_patch_index_,
//                    local_patch_queue_.size(),
//                    local_patch_step_count_);
//         }

//         return true;
//       }

//       finishLocalPatch("queue_done");
//     }
//   }

//   // ------------------------------------------------------------
//   // 2. RESUME_GLOBAL：输出一次 locked_resume_pos，强制接回主路径
//   // ------------------------------------------------------------
//   if (mode_ == ORPMode::RESUME_GLOBAL) {
//     if (locked_resume_valid_) {
//       patch_pos = locked_resume_pos_;
//       patch_yaw = locked_resume_yaw_;
//       patch_frontier_id = locked_resume_frontier_id_;

//       locked_resume_valid_ = false;
//       mode_ = ORPMode::GLOBAL_FOLLOW;

//       if (log_debug_) {
//         ROS_INFO("[CPORP-PATCH] resume locked global target fid=%d pos=(%.2f, %.2f, %.2f)",
//                  patch_frontier_id,
//                  patch_pos.x(),
//                  patch_pos.y(),
//                  patch_pos.z());
//       }

//       return true;
//     }

//     mode_ = ORPMode::GLOBAL_FOLLOW;
//   }

//   // ------------------------------------------------------------
//   // 3. GLOBAL_FOLLOW：检测是否需要启动 LOCAL_PATCH
//   // ------------------------------------------------------------
//   if (mode_ == ORPMode::GLOBAL_FOLLOW) {
//     bool built = buildLocalPatchQueue(
//         cur_pos,
//         cur_yaw,
//         cur_vel,
//         cur_yaw_rate,
//         global_next_pos,
//         global_next_yaw,
//         frontier_points,
//         frontier_yaws,
//         frontier_averages,
//         frontier_cells,
//         current_frontier_ids);

//     if (!built) return false;

//     locked_resume_pos_ = global_next_pos;
//     locked_resume_yaw_ = global_next_yaw;
//     locked_resume_frontier_id_ =
//         current_frontier_ids.empty() ? -1 : current_frontier_ids.front();
//     locked_resume_valid_ = true;

//     mode_ = ORPMode::LOCAL_PATCH;
//     local_patch_index_ = 0;
//     local_patch_step_count_ = 0;
//     local_patch_start_time_ = ros::Time::now();

//     const auto& t = local_patch_queue_[local_patch_index_];

//     patch_pos = t.pos;
//     patch_yaw = t.yaw;
//     patch_frontier_id = t.frontier_id;

//     if (log_debug_) {
//       ROS_INFO("[CPORP-PATCH] start local patch, locked resume fid=%d, first local fid=%d, local_num=%zu",
//                locked_resume_frontier_id_,
//                patch_frontier_id,
//                local_patch_queue_.size());
//     }

//     return true;
//   }

//   return false;
// }

// bool CPORPPlanner::repairYawForNearbyResiduals(
//     const Vector3d& /*cur_pos*/,
//     double /*cur_yaw*/,
//     const Vector3d& selected_pos,
//     double selected_yaw,
//     const vector<Vector3d>& frontier_points,
//     const vector<Vector3d>& frontier_averages,
//     const vector<vector<Vector3d>>& frontier_cells,
//     const vector<int>& current_frontier_ids,
//     double& repaired_yaw,
//     int& repaired_frontier_id) {
//   repaired_yaw = selected_yaw;
//   repaired_frontier_id = -1;

//   if (!enable_ || !enable_yaw_repair_) return false;
//   if (frontier_points.empty()) return false;

//   std::unordered_set<int> current_ids;
//   for (int id : current_frontier_ids) current_ids.insert(id);

//   double best_score = -1e9;
//   double best_yaw = selected_yaw;
//   int best_id = -1;

//   for (int id = 0; id < int(frontier_points.size()); ++id) {
//     if (id >= int(frontier_averages.size())) continue;
//     if (current_ids.count(id)) continue;

//     double size = 1.0;
//     if (id < int(frontier_cells.size())) {
//       size = std::max(1.0, double(frontier_cells[id].size()));
//     }

//     if (size > yaw_repair_size_th_) continue;

//     const Vector3d& avg = frontier_averages[id];

//     Vector3d d = avg - selected_pos;
//     d.z() = 0.0;

//     if (d.norm() > yaw_repair_radius_) continue;

//     if (use_los_filter_ && hasLineObstacle(selected_pos, avg)) continue;

//     double desired_yaw = std::atan2(d.y(), d.x());
//     double candidate_yaw = clampYawDelta(selected_yaw, desired_yaw, yaw_repair_max_delta_);
//     double yaw_change = angleDiff(candidate_yaw, selected_yaw);

//     double spread = 0.0;
//     if (id < int(frontier_cells.size())) {
//       spread = computeClusterSpread(frontier_cells[id]);
//     }

//     double small_score = 1.0 / std::sqrt(size);
//     double compact_score = 1.0 / (1.0 + spread);
//     double near_score = 1.0 / (1.0 + d.norm());

//     double score =
//         0.35 * small_score +
//         0.35 * compact_score +
//         0.30 * near_score -
//         0.35 * yaw_change;

//     if (score > best_score) {
//       best_score = score;
//       best_yaw = candidate_yaw;
//       best_id = id;
//     }
//   }

//   if (best_id < 0) return false;
//   if (best_score < yaw_repair_min_score_) return false;

//   double diff = std::atan2(std::sin(best_yaw - selected_yaw),
//                            std::cos(best_yaw - selected_yaw));

//   repaired_yaw = selected_yaw + yaw_repair_gain_ * diff;
//   repaired_yaw = std::atan2(std::sin(repaired_yaw), std::cos(repaired_yaw));
//   repaired_frontier_id = best_id;

//   if (log_debug_) {
//     ROS_INFO("[CPORP-YAW-REPAIR] fid=%d score=%.3f old_yaw=%.3f repaired_yaw=%.3f",
//              repaired_frontier_id,
//              best_score,
//              selected_yaw,
//              repaired_yaw);
//   }

//   return true;
// }

// double CPORPPlanner::constrainTargetYawContinuity(double candidate_yaw) const {
//   if (!enable_ || !enable_target_yaw_continuity_) return candidate_yaw;
//   if (!last_target_yaw_initialized_) return candidate_yaw;

//   double diff = std::atan2(std::sin(candidate_yaw - last_target_yaw_),
//                            std::cos(candidate_yaw - last_target_yaw_));

//   double max_diff = std::fabs(max_consecutive_target_yaw_diff_);

//   if (std::fabs(diff) <= max_diff) {
//     return candidate_yaw;
//   }

//   double limited_diff = diff > 0.0 ? max_diff : -max_diff;
//   double limited_yaw = last_target_yaw_ + limited_diff;
//   limited_yaw = std::atan2(std::sin(limited_yaw), std::cos(limited_yaw));

//   if (log_debug_) {
//     ROS_INFO("[CPORP-YAW-CONT] constrain target yaw: last=%.3f raw=%.3f limited=%.3f",
//              last_target_yaw_,
//              candidate_yaw,
//              limited_yaw);
//   }

//   return limited_yaw;
// }

// void CPORPPlanner::updateMomentum(
//     const Vector3d& cur_pos,
//     const Vector3d& selected_goal) {
//   Vector3d dir = selected_goal - cur_pos;
//   dir.z() = 0.0;

//   if (dir.norm() < 1e-3) return;

//   dir.normalize();

//   if (!momentum_initialized_ || momentum_dir_.norm() < 1e-3) {
//     momentum_dir_ = dir;
//     momentum_initialized_ = true;
//     return;
//   }

//   momentum_dir_ = momentum_alpha_ * momentum_dir_ + (1.0 - momentum_alpha_) * dir;
//   momentum_dir_.z() = 0.0;

//   if (momentum_dir_.norm() > 1e-3) {
//     momentum_dir_.normalize();
//   }
// }

// void CPORPPlanner::updateSelectedTarget(
//     int frontier_id,
//     const Vector3d& selected_goal,
//     double selected_yaw) {
//   bool target_changed = false;

//   if (last_selected_frontier_id_ < 0) {
//     target_changed = true;
//   } else if (frontier_id >= 0 && frontier_id != last_selected_frontier_id_) {
//     target_changed = true;
//   } else {
//     Vector3d diff = selected_goal - last_selected_goal_;
//     diff.z() = 0.0;

//     if (diff.norm() > 1.0) {
//       target_changed = true;
//     }
//   }

//   last_selected_frontier_id_ = frontier_id;
//   last_selected_goal_ = selected_goal;
//   last_switch_time_ = ros::Time::now();

//   last_target_yaw_ = std::atan2(std::sin(selected_yaw), std::cos(selected_yaw));
//   last_target_yaw_initialized_ = true;

//   if (target_changed) {
//     local_no_reorder_countdown_ = std::max(0, local_no_reorder_steps_);

//     if (log_debug_) {
//       ROS_INFO("[CPORP-LOCK] target changed fid=%d lock=%d yaw=%.3f",
//                frontier_id,
//                local_no_reorder_countdown_,
//                last_target_yaw_);
//     }
//   } else if (log_debug_) {
//     ROS_INFO("[CPORP-LOCK] target unchanged fid=%d remaining=%d yaw=%.3f",
//              frontier_id,
//              local_no_reorder_countdown_,
//              last_target_yaw_);
//   }
// }

// }  // namespace fast_planner


#include <exploration_manager/cp_orp_planner.h>

#include <pathfinding/path_cost_evaluator.h>
#include <raycast/raycast.h>
#include <voxel_mapping/occupancy_grid.h>

namespace fast_planner {

void CPORPPlanner::init(ros::NodeHandle& nh) {
  nh.param("/cp_orp/enable", enable_, false);
  nh.param("/cp_orp/use_momentum", use_momentum_, true);
  nh.param("/cp_orp/log_debug", log_debug_, true);
  nh.param("/cp_orp/use_pre_sop_augment", use_pre_sop_augment_, true);

  // 旧创新点 1-3：全局后段 residual 评估
  nh.param("/cp_orp/cp_lookahead_num", cp_lookahead_num_, 4);
  nh.param("/cp_orp/cp_future_start", cp_future_start_, 3);
  nh.param("/cp_orp/max_residual_add_num", max_residual_add_num_, 2);
  nh.param("/cp_orp/d_cp_th", d_cp_th_, 7.0);
  nh.param("/cp_orp/d_now_th", d_now_th_, 22.0);
  nh.param("/cp_orp/insert_th", insert_th_, 7.0);
  nh.param("/cp_orp/size_th", size_th_, 100.0);
  nh.param("/cp_orp/residual_risk_th", residual_risk_th_, 0.10);
  nh.param("/cp_orp/min_global_reorder_step", min_global_reorder_step_, 2);

  // 方向/yaw 稳定
  nh.param("/cp_orp/min_momentum_score", min_momentum_score_, 0.0);
  nh.param("/cp_orp/max_yaw_jump", max_yaw_jump_, 1.3);
  nh.param("/cp_orp/momentum_alpha", momentum_alpha_, 0.88);
  nh.param("/cp_orp/min_switch_interval", min_switch_interval_, 2.0);
  nh.param("/cp_orp/local_no_reorder_steps", local_no_reorder_steps_, 2);

  // 评分权重
  nh.param("/cp_orp/w_gain", w_gain_, 0.05);
  nh.param("/cp_orp/w_residual", w_residual_, 1.4);
  nh.param("/cp_orp/w_insert", w_insert_, 1.2);
  nh.param("/cp_orp/w_now", w_now_, 0.18);
  nh.param("/cp_orp/w_momentum", w_momentum_, 0.35);
  nh.param("/cp_orp/w_yaw", w_yaw_, 0.30);
  nh.param("/cp_orp/w_switch", w_switch_, 1.2);
  nh.param("/cp_orp/score_margin", score_margin_, 0.15);

  // 新核心：LOCAL_PATCH 局部补丁模式
  nh.param("/cp_orp/enable_local_patch", enable_local_patch_, true);
  nh.param("/cp_orp/local_patch_radius", local_patch_radius_, 3.0);
  nh.param("/cp_orp/local_patch_path_radius", local_patch_path_radius_, 2.5);
  nh.param("/cp_orp/local_patch_size_th", local_patch_size_th_, 120.0);
  nh.param("/cp_orp/local_patch_d_now_th", local_patch_d_now_th_, 10.0);
  nh.param("/cp_orp/local_patch_reach_radius", local_patch_reach_radius_, 1.0);
  nh.param("/cp_orp/local_patch_max_targets", local_patch_max_targets_, 3);
  nh.param("/cp_orp/local_patch_max_steps", local_patch_max_steps_, 5);
  nh.param("/cp_orp/local_patch_max_duration", local_patch_max_duration_, 8.0);

  // LOCAL_PATCH 内连续目标 yaw 变化不能过大。默认 90 deg。
  // 这里约束的是 patch 队列内部以及最后一个 patch 与 locked/global resume 目标的 yaw 衔接，
  // 不是全局前向 120°位置约束。
  nh.param("/cp_orp/local_patch_max_consecutive_yaw_diff",
           local_patch_max_consecutive_yaw_diff_, 1.5707963267948966);

  // patch 目标补完后接回 global_next 的最大路径代价。
  // <=0 表示使用 1.5 * local_patch_d_now_th_。
  nh.param("/cp_orp/local_patch_resume_cost_th",
           local_patch_resume_cost_th_, -1.0);

  nh.param("/cp_orp/local_patch_blacklist_duration", local_patch_blacklist_duration_, 5.0);
  nh.param("/cp_orp/local_patch_blacklist_radius", local_patch_blacklist_radius_, 1.0);

  // 局部补丁执行中的 yaw 微调
  nh.param("/cp_orp/enable_yaw_repair", enable_yaw_repair_, true);
  nh.param("/cp_orp/yaw_repair_radius", yaw_repair_radius_, 3.0);
  nh.param("/cp_orp/yaw_repair_max_delta", yaw_repair_max_delta_, 0.65);
  nh.param("/cp_orp/yaw_repair_gain", yaw_repair_gain_, 0.7);
  nh.param("/cp_orp/yaw_repair_min_score", yaw_repair_min_score_, 0.15);
  nh.param("/cp_orp/yaw_repair_size_th", yaw_repair_size_th_, 120.0);

  // 连续目标 yaw 约束
  nh.param("/cp_orp/enable_target_yaw_continuity", enable_target_yaw_continuity_, true);
  nh.param("/cp_orp/max_consecutive_target_yaw_diff",
           max_consecutive_target_yaw_diff_, 2.0943951023931953);

  // 直线遮挡
  nh.param("/cp_orp/use_los_filter", use_los_filter_, true);
  nh.param("/cp_orp/los_block_unknown", los_block_unknown_, true);



  // 全局主目标前向视角约束。
  // 注意：只约束 FALCON global next_pos，不约束 LOCAL_PATCH。
  nh.param("/cp_orp/enable_global_target_forward_constraint",
          enable_global_target_forward_constraint_, true);

  nh.param("/cp_orp/global_target_forward_fov",
          global_target_forward_fov_, 2.0943951023931953);  // 120 deg total FOV

  nh.param("/cp_orp/reject_global_target_behind_yaw",
          reject_global_target_behind_yaw_, true);


  nh.param("/cp_orp/enable_local_patch_adaptive_yaw",
          enable_local_patch_adaptive_yaw_, true);

  nh.param("/cp_orp/local_patch_prefer_angle",
          local_patch_prefer_angle_, 1.5707963267948966);  // 90 deg

  nh.param("/cp_orp/local_patch_relaxed_angle",
          local_patch_relaxed_angle_, 2.6179938779914944); // 150 deg

  nh.param("/cp_orp/local_patch_hard_angle",
          local_patch_hard_angle_, 3.0543261909900767);    // 175 deg

  nh.param("/cp_orp/local_patch_high_need_score",
          local_patch_high_need_score_, 0.30);

  nh.param("/cp_orp/local_patch_yaw_penalty",
          local_patch_yaw_penalty_, 0.25);



  if (log_debug_) {
    ROS_INFO("[CPORP] enable=%d pre_sop=%d global_step=%d local_patch=%d max_targets=%d max_steps=%d max_dur=%.1f forward_constraint=%d fov=%.3f",
            int(enable_), int(use_pre_sop_augment_), min_global_reorder_step_,
            int(enable_local_patch_), local_patch_max_targets_, local_patch_max_steps_,
            local_patch_max_duration_,
            int(enable_global_target_forward_constraint_),
            global_target_forward_fov_);
  }
}

void CPORPPlanner::onPlanningRoundStart() {
  if (local_no_reorder_countdown_ > 0) {
    --local_no_reorder_countdown_;
    if (log_debug_) {
      ROS_INFO("[CPORP-LOCK] global residual augmentation locked, remaining=%d",
               local_no_reorder_countdown_);
    }
  }


  cleanupPatchBlacklist();
}

bool CPORPPlanner::isLocalPatchActive() const {
  return mode_ == ORPMode::LOCAL_PATCH || mode_ == ORPMode::RESUME_GLOBAL;
}

double CPORPPlanner::angleDiff(double a, double b) const {
  return std::fabs(std::atan2(std::sin(a - b), std::cos(a - b)));
}


bool CPORPPlanner::isGlobalTargetAllowedByForwardView(
    const Vector3d& cur_pos,
    double cur_yaw,
    const Vector3d& target_pos) const {
  if (!enable_ || !enable_global_target_forward_constraint_) {
    return true;
  }

  Vector3d d = target_pos - cur_pos;
  d.z() = 0.0;

  // 目标太近时，不做方向约束，避免数值抖动。
  if (d.norm() < 1e-3) {
    return true;
  }

  // 全局主目标使用硬 LOS 约束：当前位置到目标点之间如果有 occupied/unknown，
  // 该目标不能作为全局探索目标。LOCAL_PATCH 不调用这个硬约束。
  if (use_los_filter_ && hasLineObstacle(cur_pos, target_pos)) {
    if (log_debug_) {
      ROS_INFO("[CPORP-FWD] reject global target by LOS obstacle/unknown: "
               "target=(%.2f, %.2f, %.2f)",
               target_pos.x(), target_pos.y(), target_pos.z());
    }
    return false;
  }

  double target_dir = std::atan2(d.y(), d.x());

  // signed angle: target_dir - cur_yaw
  double diff = std::atan2(
      std::sin(target_dir - cur_yaw),
      std::cos(target_dir - cur_yaw));

  // 当前 yaw 的前向单位向量
  Vector3d front(std::cos(cur_yaw), std::sin(cur_yaw), 0.0);
  Vector3d dir = d.normalized();

  double dot_front = front.dot(dir);

  // 后半平面直接舍弃。
  if (reject_global_target_behind_yaw_ && dot_front <= 0.0) {
    if (log_debug_) {
      ROS_INFO("[CPORP-FWD] reject global target behind yaw: "
               "target=(%.2f, %.2f, %.2f), cur_yaw=%.3f, diff=%.3f, dot=%.3f",
               target_pos.x(), target_pos.y(), target_pos.z(),
               cur_yaw, diff, dot_front);
    }
    return false;
  }

  // 前向视角总宽度 120°，所以半角是 60°。
  double half_fov = 0.5 * std::fabs(global_target_forward_fov_);

  if (std::fabs(diff) > half_fov) {
    if (log_debug_) {
      ROS_INFO("[CPORP-FWD] reject global target outside forward FOV: "
               "target=(%.2f, %.2f, %.2f), cur_yaw=%.3f, diff=%.3f, half_fov=%.3f",
               target_pos.x(), target_pos.y(), target_pos.z(),
               cur_yaw, diff, half_fov);
    }
    return false;
  }

  return true;
}







double CPORPPlanner::clampYawDelta(
    double base_yaw,
    double target_yaw,
    double max_delta) const {
  double diff = std::atan2(std::sin(target_yaw - base_yaw),
                           std::cos(target_yaw - base_yaw));
  diff = std::max(-max_delta, std::min(max_delta, diff));
  double yaw = base_yaw + diff;
  return std::atan2(std::sin(yaw), std::cos(yaw));
}

double CPORPPlanner::estimateYawAlongCP(
    const vector<Vector3d>& cp_tour,
    int idx) const {
  if (cp_tour.size() < 2) return 0.0;

  int i0 = std::max(0, std::min<int>(idx, int(cp_tour.size()) - 1));
  int i1 = std::min<int>(i0 + 1, int(cp_tour.size()) - 1);

  if (i0 == i1 && i0 > 0) {
    i1 = i0;
    i0 = i0 - 1;
  }

  Vector3d d = cp_tour[i1] - cp_tour[i0];
  d.z() = 0.0;

  if (d.norm() < 1e-3) return 0.0;
  return std::atan2(d.y(), d.x());
}

bool CPORPPlanner::coarseNearCP(
    const Vector3d& p,
    const vector<Vector3d>& cp_tour) const {
  if (cp_tour.empty()) return false;

  int n = std::min<int>(cp_lookahead_num_ + 1, int(cp_tour.size()));
  for (int i = 0; i < n; ++i) {
    Vector3d d = p - cp_tour[i];
    d.z() = 0.0;
    if (d.norm() <= d_cp_th_) return true;
  }
  return false;
}

bool CPORPPlanner::isLocalResidual(
    const Vector3d& cur_pos,
    const Vector3d& candidate_pos) const {
  Vector3d d = candidate_pos - cur_pos;
  d.z() = 0.0;
  return d.norm() <= local_patch_radius_;
}

bool CPORPPlanner::hasLineObstacle(
    const Vector3d& from,
    const Vector3d& to) const {
  if (!use_los_filter_) return false;

  if (!PathCostEvaluator::caster_ || !PathCostEvaluator::map_server_) {
    ROS_WARN_THROTTLE(1.0, "[CPORP-LOS] caster or map_server is null, skip LOS filter");
    return false;
  }

  PathCostEvaluator::caster_->input(from, to);

  VoxelIndex idx;
  while (PathCostEvaluator::caster_->nextId(idx)) {
    auto occ = PathCostEvaluator::map_server_->getOccupancyGrid()->getVoxel(idx).value;

    if (occ == voxel_mapping::OccupancyType::OCCUPIED) {
      return true;
    }

    if (los_block_unknown_ && occ == voxel_mapping::OccupancyType::UNKNOWN) {
      return true;
    }
  }

  return false;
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
      from, to, from_yaw, to_yaw, cur_vel, cur_yaw_rate, path);

  if (!std::isfinite(cost) || cost >= 499.0) {
    return kInfCost_;
  }

  return cost;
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

    // 全局后段 residual 插入的障碍一致性检查：
    // 不能只看 insert_cost 数值小，还要确认 cp_a -> residual -> cp_b 两段
    // 在当前地图中没有 occupied/unknown 的直接阻隔。
    // 如果这里被墙/unknown 隔开，这个 residual 不是“顺路小残留”，不允许进入 SOP。
    if (use_los_filter_ &&
        (hasLineObstacle(cp_a, residual_pos) || hasLineObstacle(residual_pos, cp_b))) {
      if (log_debug_) {
        ROS_INFO("[CPORP-INSERT] reject segment k=%d due to obstacle/unknown between CP and residual", k);
      }
      continue;
    }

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

    double insert_cost = std::max(0.0, cost_ar + cost_rb - cost_ab);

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
  if (cp_tour.empty()) return kInfCost_;

  int start = std::min<int>(std::max(0, cp_future_start_), int(cp_tour.size()) - 1);
  double best = kInfCost_;

  for (int i = start; i < int(cp_tour.size()); ++i) {
    double cp_yaw = estimateYawAlongCP(cp_tour, i);
    double c = computePathCost(cp_tour[i], residual_pos, cp_yaw, residual_yaw,
                               Vector3d::Zero(), 0.0);
    best = std::min(best, c);
  }

  return best;
}

double CPORPPlanner::computeClusterSpread(const vector<Vector3d>& cells) const {
  if (cells.empty()) return 0.0;

  Vector3d center = Vector3d::Zero();
  for (const auto& p : cells) center += p;
  center /= double(cells.size());

  double spread = 0.0;
  for (const auto& p : cells) {
    spread += (p - center).norm();
  }
  spread /= double(cells.size());

  return spread;
}

double CPORPPlanner::computeResidualRisk(
    int frontier_id,
    double d_future,
    const vector<vector<Vector3d>>& frontier_cells) const {
  if (frontier_id < 0 || frontier_id >= int(frontier_cells.size())) return 0.0;

  const auto& cells = frontier_cells[frontier_id];
  double size = std::max(1.0, double(cells.size()));
  double spread = computeClusterSpread(cells);

  double size_risk = 1.0 / std::sqrt(size);
  double compact_risk = 1.0 / (1.0 + spread);
  double future_risk = 0.0;

  if (d_future < kInfCost_) {
    future_risk = d_future / (d_future + 10.0);
  }

  double residual_gate = 1.0;
  if (size > size_th_) {
    residual_gate = size_th_ / size;
  }

  return residual_gate * (0.4 * size_risk +
                          0.3 * compact_risk +
                          0.3 * future_risk);
}

double CPORPPlanner::computeMomentumScore(
    const Vector3d& cur_pos,
    const Vector3d& candidate_pos,
    const vector<Vector3d>& cp_tour) const {
  Vector3d cand_dir = candidate_pos - cur_pos;
  cand_dir.z() = 0.0;
  if (cand_dir.norm() < 1e-3) return 0.0;
  cand_dir.normalize();

  Vector3d ref_dir = momentum_dir_;

  if (!momentum_initialized_ || ref_dir.norm() < 1e-3) {
    if (cp_tour.size() >= 2) {
      ref_dir = cp_tour[1] - cp_tour[0];
      ref_dir.z() = 0.0;
    }
  }

  if (ref_dir.norm() < 1e-3) return 0.0;
  ref_dir.normalize();

  return ref_dir.dot(cand_dir);
}

double CPORPPlanner::computeYawCost(
    double cur_yaw,
    double candidate_yaw,
    const vector<Vector3d>& cp_tour) const {
  double cp_yaw = cp_tour.size() >= 2 ? estimateYawAlongCP(cp_tour, 0) : cur_yaw;
  return 0.5 * angleDiff(candidate_yaw, cur_yaw) +
         0.5 * angleDiff(candidate_yaw, cp_yaw);
}

double CPORPPlanner::computeBaseGain(
    int frontier_id,
    const vector<vector<Vector3d>>& frontier_cells) const {
  if (frontier_id < 0 || frontier_id >= int(frontier_cells.size())) return 0.0;
  return std::log(1.0 + double(frontier_cells[frontier_id].size()));
}

bool CPORPPlanner::isRecentlySelected(int frontier_id) const {
  if (frontier_id < 0) return false;
  if (last_selected_frontier_id_ < 0) return false;
  if (frontier_id == last_selected_frontier_id_) return false;

  if (last_switch_time_.toSec() <= 1e-6) return false;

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
    const vector<Vector3d>& /*frontier_averages*/,
    const vector<vector<Vector3d>>& frontier_cells,
    int frontier_id) const {
  ORPCandidate c;
  c.frontier_id = frontier_id;

  if (frontier_id < 0 ||
      frontier_id >= int(frontier_points.size()) ||
      frontier_id >= int(frontier_yaws.size())) {
    c.total_score = -kInfCost_;
    return c;
  }

  c.pos = frontier_points[frontier_id];
  c.yaw = frontier_yaws[frontier_id];
  c.is_residual = true;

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
      w_gain_ * c.base_gain +
      w_residual_ * c.residual_risk +
      w_momentum_ * c.momentum_score -
      w_insert_ * c.insert_cost -
      w_now_ * c.d_now -
      w_yaw_ * c.yaw_cost -
      w_switch_ * switch_penalty;

  return c;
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

  // LOCAL_PATCH/RESUME_GLOBAL 或局部锁定期间，不做全局 residual augmentation。
  if (isLocalPatchActive()) {
    if (log_debug_) ROS_INFO("[CPORP-AUG] skip because LOCAL_PATCH is active");
    return;
  }

  if (local_no_reorder_countdown_ > 0) {
    if (log_debug_) {
      ROS_INFO("[CPORP-AUG] skip because local no-reorder lock active, remaining=%d",
               local_no_reorder_countdown_);
    }
    return;
  }

  std::unordered_set<int> existing_ids;
  for (int id : frontier_ids_no_tsp) existing_ids.insert(id);

  vector<ORPCandidate> residuals;

  for (int id = 0; id < int(frontier_points.size()); ++id) {
    if (existing_ids.count(id)) continue;

    const Vector3d& cand_pos = frontier_points[id];

    // 当前局部 residual 不进入 SOP。它应该触发 LOCAL_PATCH，而不是改变主顺序。
    if (isLocalResidual(cur_pos, cand_pos)) {
      continue;
    }

    if (!coarseNearCP(cand_pos, cp_tour)) continue;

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
    if (c.insert_step < 0) continue;

    // 关键：只有全局后段 residual 才进入 SOP。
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

    // 全局后段 residual 也必须满足全局硬约束；否则不进入 SOP 排序。
    if (!isGlobalTargetAllowedByForwardView(cur_pos, cur_yaw, c.pos)) {
      if (log_debug_) {
        ROS_INFO("[CPORP-AUG] reject fid=%d by global forward/LOS constraint", id);
      }
      continue;
    }

    residuals.push_back(c);
  }

  if (residuals.empty()) {
    if (log_debug_) ROS_INFO("[CPORP-AUG] no global residual candidates");
    return;
  }

  const double margin = score_margin_;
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

  int add_num = std::min<int>(max_residual_add_num_, int(residuals.size()));

  for (int i = 0; i < add_num; ++i) {
    const auto& c = residuals[i];

    frontier_ids_no_tsp.push_back(c.frontier_id);
    frontiers_vps.push_back(c.pos);

    if (log_debug_) {
      ROS_INFO("[CPORP-AUG] add fid=%d score=%.3f step=%d d_now=%.3f insert=%.3f risk=%.3f mom=%.3f",
               c.frontier_id,
               c.total_score,
               c.insert_step,
               c.d_now,
               c.insert_cost,
               c.residual_risk,
               c.momentum_score);
    }
  }
}

// ============================================================
// LOCAL_PATCH helper functions
// ============================================================

double CPORPPlanner::pointToSegmentDistanceXY(
    const Vector3d& p,
    const Vector3d& a,
    const Vector3d& b) const {
  Vector3d pp = p;
  Vector3d aa = a;
  Vector3d bb = b;

  pp.z() = 0.0;
  aa.z() = 0.0;
  bb.z() = 0.0;

  Vector3d ab = bb - aa;
  double ab2 = ab.squaredNorm();

  if (ab2 < 1e-6) {
    return (pp - aa).norm();
  }

  double t = (pp - aa).dot(ab) / ab2;
  t = std::max(0.0, std::min(1.0, t));

  Vector3d proj = aa + t * ab;
  return (pp - proj).norm();
}

bool CPORPPlanner::isPatchTargetReached(
    const Vector3d& cur_pos,
    const LocalPatchTarget& target) const {
  Vector3d d = target.pos - cur_pos;
  d.z() = 0.0;
  return d.norm() <= local_patch_reach_radius_;
}

void CPORPPlanner::addPatchBlacklist(
    int frontier_id,
    const Vector3d& pos) {
  ros::Time now = ros::Time::now();

  if (frontier_id >= 0) {
    patch_blacklist_id_[frontier_id] = now;
  }

  patch_blacklist_pos_.push_back(std::make_pair(pos, now));
}

bool CPORPPlanner::isPatchBlacklisted(
    int frontier_id,
    const Vector3d& pos) const {
  ros::Time now = ros::Time::now();

  if (frontier_id >= 0) {
    auto it = patch_blacklist_id_.find(frontier_id);
    if (it != patch_blacklist_id_.end()) {
      if ((now - it->second).toSec() <= local_patch_blacklist_duration_) {
        return true;
      }
    }
  }

  for (const auto& item : patch_blacklist_pos_) {
    if ((now - item.second).toSec() > local_patch_blacklist_duration_) continue;

    Vector3d d = pos - item.first;
    d.z() = 0.0;

    if (d.norm() <= local_patch_blacklist_radius_) {
      return true;
    }
  }

  return false;
}

void CPORPPlanner::cleanupPatchBlacklist() {
  ros::Time now = ros::Time::now();

  for (auto it = patch_blacklist_id_.begin(); it != patch_blacklist_id_.end();) {
    if ((now - it->second).toSec() > local_patch_blacklist_duration_) {
      it = patch_blacklist_id_.erase(it);
    } else {
      ++it;
    }
  }

  vector<std::pair<Vector3d, ros::Time>> kept;
  kept.reserve(patch_blacklist_pos_.size());
  for (const auto& item : patch_blacklist_pos_) {
    if ((now - item.second).toSec() <= local_patch_blacklist_duration_) {
      kept.push_back(item);
    }
  }
  patch_blacklist_pos_.swap(kept);
}

void CPORPPlanner::finishLocalPatch(
    const std::string& reason) {
  for (const auto& t : local_patch_queue_) {
    addPatchBlacklist(t.frontier_id, t.pos);
  }

  local_patch_queue_.clear();
  local_patch_index_ = 0;
  local_patch_step_count_ = 0;
  if (locked_resume_valid_) {
    mode_ = ORPMode::RESUME_GLOBAL;
  } else {
    mode_ = ORPMode::GLOBAL_FOLLOW;
  }

  if (log_debug_) {
    ROS_INFO("[CPORP-PATCH] finish local patch: %s, resume_valid=%d",
             reason.c_str(), int(locked_resume_valid_));
  }
}

bool CPORPPlanner::buildLocalPatchQueue(
    const Vector3d& cur_pos,
    double cur_yaw,
    const Vector3d& cur_vel,
    double cur_yaw_rate,
    const Vector3d& global_next_pos,
    double global_next_yaw,
    const vector<Vector3d>& frontier_points,
    const vector<double>& frontier_yaws,
    const vector<Vector3d>& frontier_averages,
    const vector<vector<Vector3d>>& frontier_cells,
    const vector<int>& current_frontier_ids) {
  local_patch_queue_.clear();
  local_patch_index_ = 0;

  if (!enable_ || !enable_local_patch_) return false;
  if (frontier_points.empty()) return false;
  const int main_global_frontier_id =
      current_frontier_ids.empty() ? -1 : current_frontier_ids.front();

  vector<LocalPatchTarget> preferred_candidates;
  vector<LocalPatchTarget> relaxed_candidates;

  for (int id = 0; id < int(frontier_points.size()); ++id) {
    if (id >= int(frontier_yaws.size())) continue;
    if (id >= int(frontier_averages.size())) continue;

    // 只跳过当前主路径第一个目标；其余当前 SOP 候选如果靠近主路径，
    // 仍允许作为 LOCAL_PATCH 小补丁候选，避免局部探索触发过少。
    if (id == main_global_frontier_id) continue;

    const Vector3d& vp = frontier_points[id];
    const Vector3d& avg = frontier_averages[id];

    // 已经处理过的小区域，短时间内不再触发 LOCAL_PATCH。
    if (isPatchBlacklisted(id, avg)) continue;

    double size = 1.0;
    if (id < int(frontier_cells.size())) {
      size = std::max(1.0, double(frontier_cells[id].size()));
    }

    // 只处理小 residual。
    if (size > local_patch_size_th_) continue;

    // 局部补丁必须靠近当前 UAV -> global_next_pos 的主路径线段。
    // average 或 viewpoint 任意一个靠近主路径，都认为该小区域与当前主路径相关。
    double dist_to_path_avg = pointToSegmentDistanceXY(avg, cur_pos, global_next_pos);
    double dist_to_path_vp = pointToSegmentDistanceXY(vp, cur_pos, global_next_pos);
    double dist_to_path = std::min(dist_to_path_avg, dist_to_path_vp);
    if (dist_to_path > local_patch_path_radius_) continue;

    // 不能离当前无人机太远，避免变成新一轮全局探索。
    // 这里不再用过小的 2*radius 卡死，而是与局部路径代价阈值取较大值。
    Vector3d d_cur = avg - cur_pos;
    d_cur.z() = 0.0;
    double max_local_dist = std::max(local_patch_radius_ * 3.0, local_patch_d_now_th_);
    if (d_cur.norm() > max_local_dist) continue;

    // 局部补丁不做 LOS 一刀切。
    // 有遮挡的目标可以进入 relaxed 判断，但要求 residual_need 更高、路径代价更低。
    bool los_blocked = false;
    if (use_los_filter_) {
      los_blocked = hasLineObstacle(cur_pos, avg);
    }

    // 当前 UAV 到 patch viewpoint 的真实路径代价不能过大。
    double d_now = computePathCost(
        cur_pos,
        vp,
        cur_yaw,
        frontier_yaws[id],
        cur_vel,
        cur_yaw_rate);

    if (d_now >= kInfCost_) continue;
    if (d_now > local_patch_d_now_th_) continue;

    // 局部补丁必须能顺利接回全局主目标：
    // 不只看 cur_pos -> patch，还要看 patch -> global_next_pos。
    // 如果 patch 补完以后接不回主线，直接舍弃。
    bool resume_los_blocked = false;
    if (use_los_filter_) {
      resume_los_blocked = hasLineObstacle(vp, global_next_pos);
    }
    if (resume_los_blocked) {
      if (log_debug_) {
        ROS_INFO("[CPORP-PATCH] reject fid=%d due to patch->resume obstacle/unknown", id);
      }
      continue;
    }

    double resume_cost = computePathCost(
        vp,
        global_next_pos,
        frontier_yaws[id],
        global_next_yaw,
        Vector3d::Zero(),
        0.0);

    if (resume_cost >= kInfCost_) continue;

    double resume_cost_th = local_patch_resume_cost_th_ > 1e-3
                                ? local_patch_resume_cost_th_
                                : 1.5 * local_patch_d_now_th_;
    if (resume_cost > resume_cost_th) {
      if (log_debug_) {
        ROS_INFO("[CPORP-PATCH] reject fid=%d due to high resume_cost=%.3f th=%.3f",
                 id, resume_cost, resume_cost_th);
      }
      continue;
    }

    double spread = 0.0;
    if (id < int(frontier_cells.size())) {
      spread = computeClusterSpread(frontier_cells[id]);
    }

    double small_score = 1.0 / std::sqrt(size);
    double compact_score = 1.0 / (1.0 + spread);
    double path_near_score = 1.0 / (1.0 + dist_to_path);
    double path_score = 1.0 / (1.0 + d_now);
    double resume_score = 1.0 / (1.0 + resume_cost);

    // residual_need 表示这个局部小区域值不值得为了它放宽转角。
    // 小、紧凑、靠近主路径、当前路径代价低，则 need 高。
    double residual_need =
        0.35 * small_score +
        0.30 * compact_score +
        0.20 * path_near_score +
        0.15 * path_score;

    // ------------------------------------------------------------
    // LOCAL_PATCH 局部候选筛选
    // 注意：局部补丁不再使用“后方 / 前向 120°”角度约束。
    // 原因：局部补漏需要灵活处理侧向、后方、角落残留。
    // 这里仅用 residual_need、路径代价、是否靠近主路径、LOS 情况做分级筛选。
    // ------------------------------------------------------------

    LocalPatchTarget t;
    t.frontier_id = id;
    t.pos = vp;
    t.yaw = frontier_yaws[id];

    // 局部 patch 的排序分数：不再扣 yaw / bearing 角度，避免局部补漏不够灵活。
    t.score =
        0.30 * small_score +
        0.25 * compact_score +
        0.20 * path_near_score +
        0.20 * path_score +
        0.20 * resume_score;

    // preferred：无遮挡，直接作为优先局部补丁候选。
    if (!los_blocked) {
      preferred_candidates.push_back(t);

      if (log_debug_) {
        ROS_INFO("[CPORP-PATCH] preferred fid=%d need=%.3f score=%.3f d_now=%.3f dist_path=%.3f los=%d",
                 id, residual_need, t.score, d_now, dist_to_path, int(los_blocked));
      }
      continue;
    }

    // relaxed：有 LOS/unknown 阻隔时，不一刀切舍弃。
    // 但必须满足：更高 residual_need、更低路径代价、更靠近主路径。
    // 这样允许局部探索灵活补障碍边缘/角落小残留，同时避免绕远路。
    bool relaxed_ok =
        residual_need >= local_patch_high_need_score_ + 0.10 &&
        d_now <= 0.6 * local_patch_d_now_th_ &&
        dist_to_path <= 0.6 * local_patch_path_radius_;

    if (relaxed_ok) {
      // 有遮挡的候选轻微降分，避免在无遮挡候选存在时优先选它。
      t.score -= 0.15;
      relaxed_candidates.push_back(t);

      if (log_debug_) {
        ROS_INFO("[CPORP-PATCH] relaxed-los fid=%d need=%.3f score=%.3f d_now=%.3f dist_path=%.3f",
                 id, residual_need, t.score, d_now, dist_to_path);
      }
      continue;
    }

    if (log_debug_) {
      ROS_INFO("[CPORP-PATCH] reject fid=%d los-low-value: need=%.3f score=%.3f d_now=%.3f dist_path=%.3f",
               id, residual_need, t.score, d_now, dist_to_path);
    }
  }

  // ------------------------------------------------------------
  // 从 preferred / relaxed 两个池子中选择。
  // 有 preferred 就不用 relaxed；
  // 只有没有小转角候选时，才允许使用 relaxed 大转角候选。
  // ------------------------------------------------------------

  vector<LocalPatchTarget>* selected_pool = nullptr;
  const char* pool_name = "none";

  if (!preferred_candidates.empty()) {
    selected_pool = &preferred_candidates;
    pool_name = "preferred";
  } else if (!relaxed_candidates.empty()) {
    selected_pool = &relaxed_candidates;
    pool_name = "relaxed";
  } else {
    return false;
  }

  auto& candidates = *selected_pool;

  std::stable_sort(candidates.begin(), candidates.end(),
    [](const LocalPatchTarget& a, const LocalPatchTarget& b) {
      if (std::fabs(a.score - b.score) > 1e-3) {
        return a.score > b.score;
      }
      return a.frontier_id < b.frontier_id;
    });

  int add_num = std::min<int>(local_patch_max_targets_, int(candidates.size()));

  double last_patch_yaw = cur_yaw;
  for (int i = 0; i < int(candidates.size()) && int(local_patch_queue_.size()) < add_num; ++i) {
    const auto& cand = candidates[i];

    // LOCAL_PATCH 内部连续目标 yaw 约束：
    // 如果 current/previous patch yaw -> candidate yaw 超过 90°，舍弃 candidate。
    // 这里约束的是局部目标之间的 yaw 连续性，不是全局位置前向 FOV。
    double yaw_jump_from_prev = angleDiff(cand.yaw, last_patch_yaw);
    if (yaw_jump_from_prev > local_patch_max_consecutive_yaw_diff_) {
      if (log_debug_) {
        ROS_INFO("[CPORP-PATCH-YAW] reject fid=%d due to consecutive yaw jump %.3f > %.3f",
                 cand.frontier_id, yaw_jump_from_prev, local_patch_max_consecutive_yaw_diff_);
      }
      continue;
    }

    // 最后一个局部 patch 还要能顺接 global resume yaw。
    // 因为队列长度不长，这里直接要求每个候选也能与 global_next_yaw 平滑衔接，
    // 避免 patch 队列最后一个目标和 locked_resume_yaw_ 相差过大导致速度下降。
    double yaw_jump_to_resume = angleDiff(cand.yaw, global_next_yaw);
    if (yaw_jump_to_resume > local_patch_max_consecutive_yaw_diff_) {
      if (log_debug_) {
        ROS_INFO("[CPORP-PATCH-YAW] reject fid=%d due to patch->resume yaw jump %.3f > %.3f",
                 cand.frontier_id, yaw_jump_to_resume, local_patch_max_consecutive_yaw_diff_);
      }
      continue;
    }

    local_patch_queue_.push_back(cand);
    last_patch_yaw = cand.yaw;

    if (log_debug_) {
      ROS_INFO("[CPORP-PATCH] add local target fid=%d score=%.3f pos=(%.2f, %.2f, %.2f) pool=%s",
               cand.frontier_id,
               cand.score,
               cand.pos.x(),
               cand.pos.y(),
               cand.pos.z(),
               pool_name);
    }
  }

  if (local_patch_queue_.empty() && log_debug_) {
    ROS_INFO("[CPORP-PATCH] no local target kept after consecutive yaw constraint");
  }

  return !local_patch_queue_.empty();
}

bool CPORPPlanner::updateLocalPatchAndGetTarget(
    const Vector3d& cur_pos,
    double cur_yaw,
    const Vector3d& cur_vel,
    double cur_yaw_rate,
    const Vector3d& global_next_pos,
    double global_next_yaw,
    const vector<Vector3d>& frontier_points,
    const vector<double>& frontier_yaws,
    const vector<Vector3d>& frontier_averages,
    const vector<vector<Vector3d>>& frontier_cells,
    const vector<int>& current_frontier_ids,
    Vector3d& patch_pos,
    double& patch_yaw,
    int& patch_frontier_id) {
  patch_pos = global_next_pos;
  patch_yaw = global_next_yaw;
  patch_frontier_id = -1;

  if (!enable_ || !enable_local_patch_) return false;

  // ------------------------------------------------------------
  // 1. 正在执行 LOCAL_PATCH：继续 patch queue
  // ------------------------------------------------------------
  if (mode_ == ORPMode::LOCAL_PATCH) {
    ++local_patch_step_count_;

    double elapsed = (ros::Time::now() - local_patch_start_time_).toSec();
    if (local_patch_step_count_ > local_patch_max_steps_) {
      finishLocalPatch("max_steps");
    } else if (elapsed > local_patch_max_duration_) {
      finishLocalPatch("max_duration");
    }

    if (mode_ == ORPMode::LOCAL_PATCH) {
      // 跳过已经到达的 patch target
      while (local_patch_index_ < int(local_patch_queue_.size()) &&
             isPatchTargetReached(cur_pos, local_patch_queue_[local_patch_index_])) {
        const auto& reached = local_patch_queue_[local_patch_index_];
        addPatchBlacklist(reached.frontier_id, reached.pos);

        if (log_debug_) {
          ROS_INFO("[CPORP-PATCH] reached local target fid=%d",
                   reached.frontier_id);
        }

        ++local_patch_index_;
      }

      if (local_patch_index_ < int(local_patch_queue_.size())) {
        const auto& t = local_patch_queue_[local_patch_index_];

        patch_pos = t.pos;
        patch_yaw = t.yaw;
        patch_frontier_id = t.frontier_id;

        if (log_debug_) {
          ROS_INFO("[CPORP-PATCH] continue local target fid=%d idx=%d/%zu step=%d",
                   patch_frontier_id,
                   local_patch_index_,
                   local_patch_queue_.size(),
                   local_patch_step_count_);
        }

        return true;
      }

      finishLocalPatch("queue_done");
    }
  }

  // ------------------------------------------------------------
  // 2. RESUME_GLOBAL：输出一次 locked_resume_pos，强制接回主路径
  // ------------------------------------------------------------
  if (mode_ == ORPMode::RESUME_GLOBAL) {
    if (locked_resume_valid_) {
      patch_pos = locked_resume_pos_;
      patch_yaw = locked_resume_yaw_;
      patch_frontier_id = locked_resume_frontier_id_;

      locked_resume_valid_ = false;
      mode_ = ORPMode::GLOBAL_FOLLOW;

      if (log_debug_) {
        ROS_INFO("[CPORP-PATCH] resume locked global target fid=%d pos=(%.2f, %.2f, %.2f)",
                 patch_frontier_id,
                 patch_pos.x(),
                 patch_pos.y(),
                 patch_pos.z());
      }

      return true;
    }

    mode_ = ORPMode::GLOBAL_FOLLOW;
  }

  // ------------------------------------------------------------
  // 3. GLOBAL_FOLLOW：检测是否需要启动 LOCAL_PATCH
  // ------------------------------------------------------------
  if (mode_ == ORPMode::GLOBAL_FOLLOW) {
    bool built = buildLocalPatchQueue(
        cur_pos,
        cur_yaw,
        cur_vel,
        cur_yaw_rate,
        global_next_pos,
        global_next_yaw,
        frontier_points,
        frontier_yaws,
        frontier_averages,
        frontier_cells,
        current_frontier_ids);

    if (!built) return false;

    locked_resume_pos_ = global_next_pos;
    locked_resume_yaw_ = global_next_yaw;
    locked_resume_frontier_id_ =
        current_frontier_ids.empty() ? -1 : current_frontier_ids.front();
    locked_resume_valid_ = true;

    mode_ = ORPMode::LOCAL_PATCH;
    local_patch_index_ = 0;
    local_patch_step_count_ = 0;
    local_patch_start_time_ = ros::Time::now();

    const auto& t = local_patch_queue_[local_patch_index_];

    patch_pos = t.pos;
    patch_yaw = t.yaw;
    patch_frontier_id = t.frontier_id;

    if (log_debug_) {
      ROS_INFO("[CPORP-PATCH] start local patch, locked resume fid=%d, first local fid=%d, local_num=%zu",
               locked_resume_frontier_id_,
               patch_frontier_id,
               local_patch_queue_.size());
    }

    return true;
  }

  return false;
}

bool CPORPPlanner::repairYawForNearbyResiduals(
    const Vector3d& /*cur_pos*/,
    double /*cur_yaw*/,
    const Vector3d& selected_pos,
    double selected_yaw,
    const vector<Vector3d>& frontier_points,
    const vector<Vector3d>& frontier_averages,
    const vector<vector<Vector3d>>& frontier_cells,
    const vector<int>& current_frontier_ids,
    double& repaired_yaw,
    int& repaired_frontier_id) {
  repaired_yaw = selected_yaw;
  repaired_frontier_id = -1;

  if (!enable_ || !enable_yaw_repair_) return false;
  if (frontier_points.empty()) return false;

  std::unordered_set<int> current_ids;
  for (int id : current_frontier_ids) current_ids.insert(id);

  double best_score = -1e9;
  double best_yaw = selected_yaw;
  int best_id = -1;

  for (int id = 0; id < int(frontier_points.size()); ++id) {
    if (id >= int(frontier_averages.size())) continue;
    if (current_ids.count(id)) continue;

    double size = 1.0;
    if (id < int(frontier_cells.size())) {
      size = std::max(1.0, double(frontier_cells[id].size()));
    }

    if (size > yaw_repair_size_th_) continue;

    const Vector3d& avg = frontier_averages[id];

    Vector3d d = avg - selected_pos;
    d.z() = 0.0;

    if (d.norm() > yaw_repair_radius_) continue;

    if (use_los_filter_ && hasLineObstacle(selected_pos, avg)) continue;

    double desired_yaw = std::atan2(d.y(), d.x());
    double candidate_yaw = clampYawDelta(selected_yaw, desired_yaw, yaw_repair_max_delta_);
    double yaw_change = angleDiff(candidate_yaw, selected_yaw);

    double spread = 0.0;
    if (id < int(frontier_cells.size())) {
      spread = computeClusterSpread(frontier_cells[id]);
    }

    double small_score = 1.0 / std::sqrt(size);
    double compact_score = 1.0 / (1.0 + spread);
    double near_score = 1.0 / (1.0 + d.norm());

    double score =
        0.35 * small_score +
        0.35 * compact_score +
        0.30 * near_score -
        0.35 * yaw_change;

    if (score > best_score) {
      best_score = score;
      best_yaw = candidate_yaw;
      best_id = id;
    }
  }

  if (best_id < 0) return false;
  if (best_score < yaw_repair_min_score_) return false;

  double diff = std::atan2(std::sin(best_yaw - selected_yaw),
                           std::cos(best_yaw - selected_yaw));

  repaired_yaw = selected_yaw + yaw_repair_gain_ * diff;
  repaired_yaw = std::atan2(std::sin(repaired_yaw), std::cos(repaired_yaw));
  repaired_frontier_id = best_id;

  if (log_debug_) {
    ROS_INFO("[CPORP-YAW-REPAIR] fid=%d score=%.3f old_yaw=%.3f repaired_yaw=%.3f",
             repaired_frontier_id,
             best_score,
             selected_yaw,
             repaired_yaw);
  }

  return true;
}

double CPORPPlanner::constrainTargetYawContinuity(double candidate_yaw) const {
  if (!enable_ || !enable_target_yaw_continuity_) return candidate_yaw;
  if (!last_target_yaw_initialized_) return candidate_yaw;

  double diff = std::atan2(std::sin(candidate_yaw - last_target_yaw_),
                           std::cos(candidate_yaw - last_target_yaw_));

  double max_diff = std::fabs(max_consecutive_target_yaw_diff_);

  if (std::fabs(diff) <= max_diff) {
    return candidate_yaw;
  }

  double limited_diff = diff > 0.0 ? max_diff : -max_diff;
  double limited_yaw = last_target_yaw_ + limited_diff;
  limited_yaw = std::atan2(std::sin(limited_yaw), std::cos(limited_yaw));

  if (log_debug_) {
    ROS_INFO("[CPORP-YAW-CONT] constrain target yaw: last=%.3f raw=%.3f limited=%.3f",
             last_target_yaw_,
             candidate_yaw,
             limited_yaw);
  }

  return limited_yaw;
}

void CPORPPlanner::updateMomentum(
    const Vector3d& cur_pos,
    const Vector3d& selected_goal) {
  Vector3d dir = selected_goal - cur_pos;
  dir.z() = 0.0;

  if (dir.norm() < 1e-3) return;

  dir.normalize();

  if (!momentum_initialized_ || momentum_dir_.norm() < 1e-3) {
    momentum_dir_ = dir;
    momentum_initialized_ = true;
    return;
  }

  momentum_dir_ = momentum_alpha_ * momentum_dir_ + (1.0 - momentum_alpha_) * dir;
  momentum_dir_.z() = 0.0;

  if (momentum_dir_.norm() > 1e-3) {
    momentum_dir_.normalize();
  }
}

void CPORPPlanner::updateSelectedTarget(
    int frontier_id,
    const Vector3d& selected_goal,
    double selected_yaw) {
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

  last_target_yaw_ = std::atan2(std::sin(selected_yaw), std::cos(selected_yaw));
  last_target_yaw_initialized_ = true;

  if (target_changed) {
    local_no_reorder_countdown_ = std::max(0, local_no_reorder_steps_);

    if (log_debug_) {
      ROS_INFO("[CPORP-LOCK] target changed fid=%d lock=%d yaw=%.3f",
               frontier_id,
               local_no_reorder_countdown_,
               last_target_yaw_);
    }
  } else if (log_debug_) {
    ROS_INFO("[CPORP-LOCK] target unchanged fid=%d remaining=%d yaw=%.3f",
             frontier_id,
             local_no_reorder_countdown_,
             last_target_yaw_);
  }
}

}  // namespace fast_planner
