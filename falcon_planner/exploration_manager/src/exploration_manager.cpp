#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <limits>
#include <sstream>
#include <unordered_set>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <ros/package.h>
#include <thread>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>

#include "exploration_manager/exploration_manager.h"
#include "exploration_manager/exploration_data.h"
#include "exploration_preprocessing/frontier_finder.h"
#include "fast_planner/planner_manager.h"
#include "lkh_tsp_solver/lkh_interface.h"
#include "pathfinding/path_cost_evaluator.h"
#include "perception_utils/perception_utils.h"
#include "raycast/raycast.h"
#include "sop_solver/sop_solver_interface.h"

using namespace Eigen;

namespace fast_planner {

ExplorationManager::ExplorationManager() {}

ExplorationManager::~ExplorationManager() {
  PathCostEvaluator::astar_.reset();
  PathCostEvaluator::caster_.reset();
  PathCostEvaluator::map_server_.reset();
}

void ExplorationManager::initV15ForwardExtraCsv() {
  // v15 专用 CSV：只记录 Forward-Aligned Extra Frontier 的候选筛选、SOP 融合和最终目标选择。
  // 这个日志不参与规划决策；用于离线判断“前向机会 frontier 是否进入 SOP、是否影响 next_pos”。
  const char *home_env = std::getenv("HOME");
  const std::string home_dir = (home_env == nullptr) ? std::string("/home/xiaogu")
                                                     : std::string(home_env);
  const std::string log_dir = home_dir + "/myproject/falcon_ws/log";
  const std::string mkdir_cmd = std::string("mkdir -p ") + log_dir;
  std::system(mkdir_cmd.c_str());
  v15_forward_extra_csv_path_ = log_dir + "/falcon_v15_forward_aligned_extra_sop.csv";

  std::ofstream ofs(v15_forward_extra_csv_path_, std::ios::out);
  // 表头分三组：
  // 1) HGrid/TSP 引导状态：current/next/next-next cell 与 corridor cell 数；
  // 2) forward-aligned extra frontier 筛选过程：扫描、拒绝、保留、追加数量与代价；
  // 3) 后端输出：SOP/refine 后的 selected frontier、next_pos、轨迹是否成功。
  ofs << "ros_time,current_cell,next_cell,next_next_cell,corridor_cell_count,primary_count,"
      << "scanned,accepted,kept,appended,"
      << "reject_duplicate,reject_invalid,reject_unreachable_in,reject_unreachable_out,"
      << "reject_first_hop,reject_insert_abs,reject_insert_relative,"
      << "reject_current_cell,reject_backward,reject_lateral,reject_move_yaw,reject_view_yaw,"
      << "direct_to_next_cost,best_primary_first_hop,best_primary_forward_score,"
      << "kept_ids,kept_cells,kept_first_hop_costs,kept_rejoin_est_costs,kept_delta_est,"
      << "kept_forward_progresses,kept_lateral_offsets,kept_move_yaw_errors,kept_view_yaw_errors,"
      << "kept_sop_entry_penalties,kept_selection_scores,"
      << "base_extra_sop_penalty,frontier_count_for_sop,refined_count,selected_frontier_id,selected_is_extra,"
      << "next_pos_x,next_pos_y,next_pos_z,next_yaw,pos_x,pos_y,pos_z,vel_x,vel_y,vel_z,speed,traj_success\n";
  ofs.close();

  v15_forward_extra_csv_initialized_ = true;
  ROS_INFO("[V15ForwardExtraCSV] logging to %s", v15_forward_extra_csv_path_.c_str());
}

void ExplorationManager::writeV15ForwardExtraCsvRow(
    const Vector3d &pos, const Vector3d &vel, const Vector3d &next_pos, double next_yaw,
    const vector<int> &refined_ids, const vector<Vector3d> &refined_points,
    bool traj_success) const {
  // 若 initialize 阶段未成功初始化 CSV，这里直接返回，避免日志失败中断规划主流程。
  if (!v15_forward_extra_csv_initialized_ || v15_forward_extra_csv_path_.empty()) return;

  std::ofstream ofs(v15_forward_extra_csv_path_, std::ios::app);
  if (!ofs.is_open()) return;

  // selected_frontier_id：最终 refined 序列第一个目标对应的 frontier id；无法对应时写 -1。
  const int selected_frontier_id = refined_ids.empty() ? -1 : refined_ids.front();

  // selected_is_extra：最终目标是否来自本轮 Forward-Aligned Extra Frontier，便于判断该模块是否真正影响决策。
  const int selected_is_extra = isForwardExtraFrontier(selected_frontier_id) ? 1 : 0;

  ofs << std::fixed << std::setprecision(6)
      << ros::Time::now().toSec() << ","
      << last_forward_extra_frontier_stats_.current_cell_id << ","
      << last_forward_extra_frontier_stats_.next_cell_id << ","
      << last_forward_extra_frontier_stats_.next_next_cell_id << ","
      << last_forward_extra_frontier_stats_.corridor_cell_count << ","
      << last_forward_extra_frontier_stats_.primary_count << ","
      << last_forward_extra_frontier_stats_.scanned_count << ","
      << last_forward_extra_frontier_stats_.accepted_count << ","
      << last_forward_extra_frontier_stats_.kept_count << ","
      << last_forward_extra_frontier_stats_.appended_count << ","
      << last_forward_extra_frontier_stats_.duplicate_reject_count << ","
      << last_forward_extra_frontier_stats_.invalid_reject_count << ","
      << last_forward_extra_frontier_stats_.unreachable_in_reject_count << ","
      << last_forward_extra_frontier_stats_.unreachable_out_reject_count << ","
      << last_forward_extra_frontier_stats_.first_hop_reject_count << ","
      << last_forward_extra_frontier_stats_.insert_abs_reject_count << ","
      << last_forward_extra_frontier_stats_.insert_relative_reject_count << ","
      << last_forward_extra_frontier_stats_.current_cell_reject_count << ","
      << last_forward_extra_frontier_stats_.backward_reject_count << ","
      << last_forward_extra_frontier_stats_.lateral_reject_count << ","
      << last_forward_extra_frontier_stats_.move_yaw_reject_count << ","
      << last_forward_extra_frontier_stats_.view_yaw_reject_count << ","
      << last_forward_extra_frontier_stats_.direct_to_next_cost << ","
      << last_forward_extra_frontier_stats_.best_primary_first_hop_cost << ","
      << last_forward_extra_frontier_stats_.best_primary_insert_delta << ","
      << last_forward_extra_frontier_stats_.kept_ids << ","
      << last_forward_extra_frontier_stats_.kept_cells << ","
      << last_forward_extra_frontier_stats_.kept_first_hop_costs << ","
      << last_forward_extra_frontier_stats_.kept_rejoin_costs << ","
      << last_forward_extra_frontier_stats_.kept_insert_deltas << ","
      << last_forward_extra_frontier_stats_.kept_forward_progresses << ","
      << last_forward_extra_frontier_stats_.kept_lateral_offsets << ","
      << last_forward_extra_frontier_stats_.kept_move_yaw_errors << ","
      << last_forward_extra_frontier_stats_.kept_view_yaw_errors << ","
      << last_forward_extra_frontier_stats_.kept_sop_entry_penalties << ","
      << last_forward_extra_frontier_stats_.kept_selection_scores << ","
      << forward_extra_sop_penalty_ << ","
      << last_forward_extra_frontier_stats_.primary_count + last_forward_extra_frontier_stats_.appended_count << ","
      << refined_points.size() << ","
      << selected_frontier_id << ","
      << selected_is_extra << ","
      << next_pos.x() << "," << next_pos.y() << "," << next_pos.z() << "," << next_yaw << ","
      << pos.x() << "," << pos.y() << "," << pos.z() << ","
      << vel.x() << "," << vel.y() << "," << vel.z() << "," << vel.norm() << ","
      << (traj_success ? 1 : 0) << "\n";
}

int ExplorationManager::appendUniqueFrontiersForSOP(vector<int> &dst_ids,
                                                    vector<Position> &dst_vps,
                                                    const vector<int> &src_ids,
                                                    const vector<Position> &src_vps) const {
  // 只做 frontier_id 去重追加，不计算路径代价、不改变 frontier 数据、不重排 SOP 结果。
  // dst_ids/dst_vps：primary frontier 集合；src_ids/src_vps：通过 forward-aligned 筛选得到的 extra frontier 集合。
  std::unordered_set<int> used_frontier_ids;
  for (int fid : dst_ids) used_frontier_ids.insert(fid);

  const int append_num = std::min(static_cast<int>(src_ids.size()),
                                  static_cast<int>(src_vps.size()));
  int appended_count = 0;
  for (int i = 0; i < append_num; ++i) {
    const int fid = src_ids[i];
    if (used_frontier_ids.count(fid) > 0) continue;
    dst_ids.push_back(fid);
    dst_vps.push_back(src_vps[i]);
    used_frontier_ids.insert(fid);
    ++appended_count;
  }
  return appended_count;
}


long long ExplorationManager::makeCellCenterKey(const int &cell_id, const int &center_id) {
  // center_id 允许为 -1。统一 +1 后再编码，避免 (-1) 与 0 混淆。
  return (static_cast<long long>(cell_id) << 32) ^
         static_cast<unsigned int>(center_id + 1);
}

double ExplorationManager::l1OffsetForCFP(const Position &a, const Position &b) {
  const Position d = a - b;
  return std::fabs(d.x()) + std::fabs(d.y()) + 0.5 * std::fabs(d.z());
}

bool ExplorationManager::isValidLayerCellId(const int &cell_id) const {
  return hierarchical_grid_ && cell_id >= 0 && cell_id < hierarchical_grid_->getLayerNumCells(0);
}

bool ExplorationManager::isValidFrontierId(const int &frontier_id) const {
  return frontier_id >= 0 && frontier_id < static_cast<int>(ed_->points_.size()) &&
         frontier_id < static_cast<int>(ed_->yaws_.size());
}

void ExplorationManager::initCellFrontierPoolCsv() {
  if (!cfp_enable_csv_) return;

  const char *home_env = std::getenv("HOME");
  const std::string home_dir = (home_env == nullptr) ? std::string("/home/xiaogu")
                                                     : std::string(home_env);
  const std::string log_dir = home_dir + "/myproject/falcon_ws/log";
  const std::string mkdir_cmd = std::string("mkdir -p ") + log_dir;
  std::system(mkdir_cmd.c_str());
  cfp_csv_path_ = log_dir + "/falcon_v15_cell_frontier_pool.csv";

  std::ofstream ofs(cfp_csv_path_, std::ios::out);
  if (!ofs.is_open()) {
    ROS_WARN("[CellFrontierPool] failed to open CSV: %s", cfp_csv_path_.c_str());
    return;
  }

  ofs << "ros_time,current_cell,raw_next_cell,raw_next_center,raw_next_next_cell,"
      << "tsp_head_count,retained_input_count,local_count,merged_cell_count,served_cell_count,"
      << "retained_after_count,primary_frontier_count,extra_frontier_count,total_sop_frontier_count,"
      << "raw_cp_node_count,sop_cp_node_count,sop_matrix_node_count,"
      << "first_served_cell,first_served_center,sop_cost_matrix_ms,sop_ms,traj_success,"
      << "merged_cells,served_cells,retained_cells,primary_frontier_ids\n";
  ofs.close();
  cfp_csv_initialized_ = true;
  ROS_INFO("[CellFrontierPool] logging to %s", cfp_csv_path_.c_str());
}

void ExplorationManager::writeCellFrontierPoolCsvRow(double sop_cost_matrix_time,
                                                     double sop_time,
                                                     bool traj_success) const {
  if (!cfp_enable_csv_ || !cfp_csv_initialized_ || cfp_csv_path_.empty()) return;

  std::ofstream ofs(cfp_csv_path_, std::ios::app);
  if (!ofs.is_open()) return;

  ofs << std::fixed << std::setprecision(6)
      << ros::Time::now().toSec() << ","
      << last_cfp_stats_.current_cell_id << ","
      << last_cfp_stats_.raw_next_cell_id << ","
      << last_cfp_stats_.raw_next_center_id << ","
      << last_cfp_stats_.raw_next_next_cell_id << ","
      << last_cfp_stats_.tsp_head_count << ","
      << last_cfp_stats_.retained_input_count << ","
      << last_cfp_stats_.local_count << ","
      << last_cfp_stats_.merged_cell_count << ","
      << last_cfp_stats_.served_cell_count << ","
      << last_cfp_stats_.retained_after_count << ","
      << last_cfp_stats_.primary_frontier_count << ","
      << last_cfp_stats_.extra_frontier_count << ","
      << last_cfp_stats_.total_sop_frontier_count << ","
      << last_cfp_stats_.raw_cp_node_count << ","
      << last_cfp_stats_.sop_cp_node_count << ","
      << last_cfp_stats_.sop_matrix_node_count << ","
      << last_cfp_stats_.first_served_cell_id << ","
      << last_cfp_stats_.first_served_center_id << ","
      << sop_cost_matrix_time * 1000.0 << ","
      << sop_time * 1000.0 << ","
      << (traj_success ? 1 : 0) << ","
      << last_cfp_stats_.merged_cells << ","
      << last_cfp_stats_.served_cells << ","
      << last_cfp_stats_.retained_cells << ","
      << last_cfp_stats_.primary_frontier_ids << "\n";
}

void ExplorationManager::collectTspHeadCellCandidates(
    const std::vector<int> &indices,
    const std::map<int, std::pair<int, int>> &cost_mat_id_to_cell_center_id,
    std::vector<CellCandidate> &cell_candidates) const {
  const int head_num = std::min(cfp_tsp_head_window_, static_cast<int>(indices.size()));
  for (int i = 0; i < head_num; ++i) {
    auto it = cost_mat_id_to_cell_center_id.find(indices[i]);
    if (it == cost_mat_id_to_cell_center_id.end()) continue;

    CellCandidate cand;
    cand.key.cell_id = it->second.first;
    cand.key.center_id = it->second.second;
    cand.tsp_rank = i;
    cand.from_tsp = true;
    if (!isValidLayerCellId(cand.key.cell_id)) continue;
    cell_candidates.push_back(cand);
  }
}

void ExplorationManager::collectRetainedCellCandidates(
    std::vector<CellCandidate> &cell_candidates) const {
  for (const auto &retained : retained_cell_candidates_) {
    if (!isValidLayerCellId(retained.key.cell_id)) continue;
    if (retained.age > cfp_retained_cell_ttl_) continue;

    CellCandidate cand;
    cand.key = retained.key;
    cand.tsp_rank = retained.last_tsp_rank;
    cand.retained_age = retained.age;
    cand.from_retained = true;
    cell_candidates.push_back(cand);
  }
}

void ExplorationManager::collectLocalNearbyCellCandidates(
    const Position &cur_pos, std::vector<CellCandidate> &cell_candidates) const {
  if (!cfp_enable_local_cells_) return;

  const int current_cell_id = hierarchical_grid_->getLayerCellId(0, cur_pos);
  if (!isValidLayerCellId(current_cell_id)) return;

  std::unordered_set<int> visited;
  std::vector<int> frontier_cells;
  frontier_cells.push_back(current_cell_id);
  visited.insert(current_cell_id);

  for (int depth = 0; depth < cfp_local_cell_hop_; ++depth) {
    std::vector<int> next_frontier;
    for (int cid : frontier_cells) {
      std::vector<int> nearby;
      hierarchical_grid_->getLayerNearbyCellIds(0, cid, nearby);
      for (int nid : nearby) {
        if (!isValidLayerCellId(nid)) continue;
        if (visited.insert(nid).second) next_frontier.push_back(nid);
      }
    }
    frontier_cells.swap(next_frontier);
    if (frontier_cells.empty()) break;
  }

  for (int cid : visited) {
    // V16.1：如果当前 cell 已经以某个具体 center 出现在 TSP head / retained 中，
    // 不再额外加入 cid:-1 的 whole-cell local 候选。
    // 否则同一个 cell 会被 “23:0” 和 “23:-1” 展开两次，虽然 frontier 会去重，
    // 但 whole-cell 会把额外 frontier 塞进 SOP，直接放大 SOP 矩阵。
    bool already_has_cell_candidate = false;
    for (const auto &existing : cell_candidates) {
      if (existing.key.cell_id == cid) {
        already_has_cell_candidate = true;
        break;
      }
    }
    if (already_has_cell_candidate) continue;

    CellCandidate cand;
    cand.key.cell_id = cid;
    cand.key.center_id = -1;  // local 候选默认按 whole-cell 展开，避免 current center id 抖动导致漏 frontier。
    cand.from_local = true;
    cell_candidates.push_back(cand);
  }
}

void ExplorationManager::mergeCellCandidates(const std::vector<CellCandidate> &raw_candidates,
                                             std::vector<CellCandidate> &merged_candidates) const {
  merged_candidates.clear();
  std::unordered_map<long long, int> index_of;

  for (const auto &raw : raw_candidates) {
    if (!isValidLayerCellId(raw.key.cell_id)) continue;
    const long long key = makeCellCenterKey(raw.key.cell_id, raw.key.center_id);
    auto it = index_of.find(key);
    if (it == index_of.end()) {
      index_of[key] = static_cast<int>(merged_candidates.size());
      merged_candidates.push_back(raw);
      continue;
    }

    CellCandidate &dst = merged_candidates[it->second];
    dst.from_tsp = dst.from_tsp || raw.from_tsp;
    dst.from_retained = dst.from_retained || raw.from_retained;
    dst.from_local = dst.from_local || raw.from_local;
    dst.tsp_rank = std::min(dst.tsp_rank, raw.tsp_rank);
    dst.retained_age = std::max(dst.retained_age, raw.retained_age);
  }

  std::sort(merged_candidates.begin(), merged_candidates.end(),
            [this](const CellCandidate &a, const CellCandidate &b) {
              const double pa = cellCandidatePriority(a);
              const double pb = cellCandidatePriority(b);
              if (std::fabs(pa - pb) > 1e-6) return pa < pb;
              if (a.key.cell_id != b.key.cell_id) return a.key.cell_id < b.key.cell_id;
              return a.key.center_id < b.key.center_id;
            });
}

bool ExplorationManager::getFrontiersForCellCandidate(
    const CellCandidate &candidate, std::vector<int> &frontier_ids,
    std::vector<Position> &frontier_vps) const {
  frontier_ids.clear();
  frontier_vps.clear();

  if (!isValidLayerCellId(candidate.key.cell_id)) return false;

  bool use_center_frontiers = false;
  if (candidate.key.center_id >= 0) {
    UniformGrid::CENTER_TYPE center_type = UniformGrid::CENTER_TYPE::UNKNOWN;
    hierarchical_grid_->getLayerCellCenterType(0, candidate.key.cell_id,
                                                candidate.key.center_id, center_type);
    use_center_frontiers = (center_type == UniformGrid::CENTER_TYPE::FREE);
  }

  if (use_center_frontiers) {
    hierarchical_grid_->getLayerCellCenterFrontiers(0, candidate.key.cell_id,
                                                    candidate.key.center_id,
                                                    frontier_ids, frontier_vps);
  } else {
    // center_id 为 -1、UNKNOWN center，或者 retained center 已失效时，回退到 whole-cell。
    // 这样 retained cell-center 不会因为 center id 变化直接失效，也不会保留旧 frontier id。
    hierarchical_grid_->getLayerCellFrontiers(0, candidate.key.cell_id,
                                              frontier_ids, frontier_vps);
  }

  return !frontier_ids.empty();
}

double ExplorationManager::cellCandidatePriority(const CellCandidate &candidate) const {
  double score = 0.0;
  if (candidate.from_tsp) {
    score += cfp_cell_rank_weight_ * static_cast<double>(candidate.tsp_rank);
  } else {
    score += cfp_cell_rank_weight_ * static_cast<double>(cfp_tsp_head_window_ + 2);
  }
  if (candidate.from_retained) score += cfp_retained_source_penalty_;
  if (candidate.from_local) score += cfp_local_source_penalty_;
  // retained 年龄越大，越靠后，防止长期未输出 cell 后期堆积抢占预算。
  score += 0.10 * static_cast<double>(candidate.retained_age);
  return score;
}

double ExplorationManager::frontierCandidatePriority(const Position &cur_pos,
                                                     const double &cur_yaw,
                                                     const CellCandidate &candidate,
                                                     const int &frontier_id,
                                                     const Position &frontier_vp,
                                                     const int &original_order) const {
  double yaw_error = 0.0;
  const Position diff = frontier_vp - cur_pos;
  if (diff.head<2>().norm() > 1e-3) {
    const double move_yaw = std::atan2(diff.y(), diff.x());
    yaw_error = std::fabs(yawDiffForEOWI(move_yaw, cur_yaw));
  }

  return cellCandidatePriority(candidate)
      + cfp_frontier_yaw_weight_ * yaw_error
      + cfp_frontier_l1_weight_ * l1OffsetForCFP(cur_pos, frontier_vp)
      + cfp_frontier_order_weight_ * static_cast<double>(original_order)
      - 1e-4 * static_cast<double>(frontier_id);  // 稳定 tie-break，不影响主评分。
}

void ExplorationManager::expandCellCandidatesToFrontiers(
    const Position &cur_pos, const double &cur_yaw,
    std::vector<CellCandidate> &cell_candidates,
    std::vector<int> &frontier_ids,
    std::vector<Position> &frontier_vps,
    std::vector<CellCandidate> &served_cell_candidates) {
  frontier_ids.clear();
  frontier_vps.clear();
  served_cell_candidates.clear();

  std::unordered_set<int> used_frontier_ids;

  for (CellCandidate &cell_candidate : cell_candidates) {
    if (static_cast<int>(frontier_ids.size()) >= cfp_max_primary_frontiers_) break;

    std::vector<int> raw_ids;
    std::vector<Position> raw_vps;
    getFrontiersForCellCandidate(cell_candidate, raw_ids, raw_vps);

    struct RankedFrontier {
      int id = -1;
      Position vp = Position::Zero();
      double score = 0.0;
      int original_order = 0;
    };

    std::vector<RankedFrontier> ranked;
    const int raw_num = std::min(static_cast<int>(raw_ids.size()), static_cast<int>(raw_vps.size()));
    for (int i = 0; i < raw_num; ++i) {
      const int fid = raw_ids[i];
      if (!isValidFrontierId(fid)) continue;
      if (used_frontier_ids.count(fid) > 0) continue;

      RankedFrontier rf;
      rf.id = fid;
      rf.vp = raw_vps[i];
      rf.original_order = i;
      rf.score = frontierCandidatePriority(cur_pos, cur_yaw, cell_candidate, fid, raw_vps[i], i);
      ranked.push_back(rf);
    }

    cell_candidate.frontier_count = static_cast<int>(ranked.size());
    if (ranked.empty()) continue;

    std::sort(ranked.begin(), ranked.end(), [](const RankedFrontier &a, const RankedFrontier &b) {
      if (std::fabs(a.score - b.score) > 1e-6) return a.score < b.score;
      return a.id < b.id;
    });

    int added_from_cell = 0;
    for (const auto &rf : ranked) {
      if (added_from_cell >= cfp_max_frontiers_per_cell_) break;
      if (static_cast<int>(frontier_ids.size()) >= cfp_max_primary_frontiers_) break;
      if (used_frontier_ids.count(rf.id) > 0) continue;

      frontier_ids.push_back(rf.id);
      frontier_vps.push_back(rf.vp);
      used_frontier_ids.insert(rf.id);
      ++added_from_cell;
    }

    if (added_from_cell > 0) {
      served_cell_candidates.push_back(cell_candidate);
      if (last_cfp_stats_.first_served_cell_id < 0) {
        last_cfp_stats_.first_served_cell_id = cell_candidate.key.cell_id;
        last_cfp_stats_.first_served_center_id = cell_candidate.key.center_id;
      }
    }
  }
}

void ExplorationManager::updateRetainedCellCandidates(
    const std::vector<CellCandidate> &merged_candidates,
    const std::vector<CellCandidate> &served_cell_candidates) {
  std::unordered_set<long long> served_keys;
  for (const auto &served : served_cell_candidates) {
    served_keys.insert(makeCellCenterKey(served.key.cell_id, served.key.center_id));
  }

  std::vector<RetainedCellCandidate> next_retained;
  std::unordered_set<long long> added_keys;
  for (const auto &candidate : merged_candidates) {
    const long long key = makeCellCenterKey(candidate.key.cell_id, candidate.key.center_id);
    if (served_keys.count(key) > 0) continue;
    if (candidate.frontier_count <= 0) continue;  // 当前帧无有效 frontier 的 cell 不保留，避免 stale 区域堆积。

    RetainedCellCandidate retained;
    retained.key = candidate.key;
    retained.last_tsp_rank = candidate.tsp_rank;
    // 如果本轮仍在 TSP head 中，说明它不是陈旧 retained，age 重新置 0；否则延续 retained age。
    retained.age = candidate.from_tsp ? 0 : candidate.retained_age + 1;
    if (retained.age > cfp_retained_cell_ttl_) continue;

    if (added_keys.insert(key).second) next_retained.push_back(retained);
  }

  std::sort(next_retained.begin(), next_retained.end(), [](const RetainedCellCandidate &a,
                                                           const RetainedCellCandidate &b) {
    if (a.age != b.age) return a.age < b.age;
    if (a.last_tsp_rank != b.last_tsp_rank) return a.last_tsp_rank < b.last_tsp_rank;
    if (a.key.cell_id != b.key.cell_id) return a.key.cell_id < b.key.cell_id;
    return a.key.center_id < b.key.center_id;
  });

  if (static_cast<int>(next_retained.size()) > cfp_retained_cell_max_) {
    next_retained.resize(cfp_retained_cell_max_);
  }
  retained_cell_candidates_ = next_retained;
}

std::string ExplorationManager::summarizeCellCandidates(
    const std::vector<CellCandidate> &candidates) const {
  std::ostringstream ss;
  for (int i = 0; i < static_cast<int>(candidates.size()); ++i) {
    if (i > 0) ss << "|";
    const auto &c = candidates[i];
    ss << c.key.cell_id << ":" << c.key.center_id
       << ":r" << c.tsp_rank
       << ":f" << c.frontier_count
       << ":" << (c.from_tsp ? "T" : "-")
       << (c.from_retained ? "R" : "-")
       << (c.from_local ? "L" : "-");
  }
  return ss.str();
}



// ========================== V16：Rolling Frontier TSP + Weighted Refine 日志与工具函数 ==========================
void ExplorationManager::initRollingTspCsv() {
  // Rolling TSP CSV 只记录 TSP 序列组织，不参与任何规划决策。
  // 本日志用于验证：前 N 个 frontier active centers 是否被精排，tail 是否只接在 window 后面。
  if (!rolling_tsp_enable_csv_) return;

  const char *home_env = std::getenv("HOME");
  const std::string home_dir = (home_env == nullptr) ? std::string("/home/xiaogu")
                                                     : std::string(home_env);
  const std::string log_dir = home_dir + "/myproject/falcon_ws/log";
  const std::string mkdir_cmd = std::string("mkdir -p ") + log_dir;
  std::system(mkdir_cmd.c_str());

  rolling_tsp_csv_path_ = log_dir + "/falcon_v16_rolling_frontier_tsp.csv";
  std::ofstream ofs(rolling_tsp_csv_path_, std::ios::out);
  if (!ofs.is_open()) {
    ROS_WARN("[RollingTSP] failed to open CSV: %s", rolling_tsp_csv_path_.c_str());
    return;
  }

  ofs << "ros_time,raw_node_count,frontier_node_count,unknown_node_count,"
      << "window_count,remaining_frontier_count,unknown_tail_count,final_count,"
      << "anchor_mat_id,final_first_cell,final_first_center,build_time_ms,tsp_time_ms,"
      << "final_cost,fallback_raw_tsp,frontier_candidates,window_input,window_sequence,"
      << "remaining_frontier_sequence,unknown_sequence,final_sequence_head\n";
  ofs.close();

  rolling_tsp_csv_initialized_ = true;
  ROS_INFO("[RollingTSP] logging to %s", rolling_tsp_csv_path_.c_str());
}

void ExplorationManager::writeRollingTspCsvRow() const {
  // 若日志未启用或初始化失败，直接返回，避免 IO 问题影响规划主流程。
  if (!rolling_tsp_enable_csv_ || !rolling_tsp_csv_initialized_ || rolling_tsp_csv_path_.empty()) return;

  std::ofstream ofs(rolling_tsp_csv_path_, std::ios::app);
  if (!ofs.is_open()) return;

  ofs << std::fixed << std::setprecision(6)
      << last_rolling_tsp_stats_.ros_time << ","
      << last_rolling_tsp_stats_.raw_node_count << ","
      << last_rolling_tsp_stats_.frontier_node_count << ","
      << last_rolling_tsp_stats_.unknown_node_count << ","
      << last_rolling_tsp_stats_.window_count << ","
      << last_rolling_tsp_stats_.remaining_frontier_count << ","
      << last_rolling_tsp_stats_.unknown_tail_count << ","
      << last_rolling_tsp_stats_.output_remaining_frontier_count << ","
      << last_rolling_tsp_stats_.output_unknown_count << ","
      << last_rolling_tsp_stats_.truncated_count << ","
      << last_rolling_tsp_stats_.final_count << ","
      << last_rolling_tsp_stats_.anchor_mat_id << ","
      << last_rolling_tsp_stats_.final_first_cell << ","
      << last_rolling_tsp_stats_.final_first_center << ","
      << last_rolling_tsp_stats_.build_time_ms << ","
      << last_rolling_tsp_stats_.tsp_time_ms << ","
      << last_rolling_tsp_stats_.final_cost << ","
      << last_rolling_tsp_stats_.fallback_raw_tsp << ","
      << last_rolling_tsp_stats_.frontier_candidates << ","
      << last_rolling_tsp_stats_.window_input << ","
      << last_rolling_tsp_stats_.window_sequence << ","
      << last_rolling_tsp_stats_.remaining_frontier_sequence << ","
      << last_rolling_tsp_stats_.unknown_sequence << ","
      << last_rolling_tsp_stats_.final_sequence_head << "\n";
}

void ExplorationManager::initWeightedRefineCsv() {
  // Weighted Refine CSV 只记录 refine 层边权融合结果。
  // 本版不重复计算路径/yaw/转角，只记录原始边权经过 layer_weight/rank_bias 后得到的最终选择。
  if (!weighted_refine_enable_csv_) return;

  const char *home_env = std::getenv("HOME");
  const std::string home_dir = (home_env == nullptr) ? std::string("/home/xiaogu")
                                                     : std::string(home_env);
  const std::string log_dir = home_dir + "/myproject/falcon_ws/log";
  const std::string mkdir_cmd = std::string("mkdir -p ") + log_dir;
  std::system(mkdir_cmd.c_str());

  weighted_refine_csv_path_ = log_dir + "/falcon_v16_weighted_refine.csv";
  std::ofstream ofs(weighted_refine_csv_path_, std::ios::out);
  if (!ofs.is_open()) {
    ROS_WARN("[WeightedRefine] failed to open CSV: %s", weighted_refine_csv_path_.c_str());
    return;
  }

  ofs << "ros_time,enable_weighted_refine,layer_count,candidate_count,layer_sizes,"
      << "first_w,second_w,third_w,later_w,end_w,rank_w,refined_ids,path_idx,"
      << "selected_count,selected_points_yaws\n";
  ofs.close();

  weighted_refine_csv_initialized_ = true;
  ROS_INFO("[WeightedRefine] logging to %s", weighted_refine_csv_path_.c_str());
}

void ExplorationManager::writeWeightedRefineCsvRow(
    const int &layer_count, const int &candidate_count, const std::vector<int> &layer_sizes,
    const std::vector<int> &path_idx, const vector<Vector3d> &refined_pts,
    const vector<double> &refined_yaws) const {
  // refine 可能在单 frontier 和多 frontier 两种情况下调用；这里统一记录，方便对比是否第一跳被稳定保留。
  if (!weighted_refine_enable_csv_ || !weighted_refine_csv_initialized_ || weighted_refine_csv_path_.empty()) return;

  std::ofstream ofs(weighted_refine_csv_path_, std::ios::app);
  if (!ofs.is_open()) return;

  ofs << std::fixed << std::setprecision(6)
      << ros::Time::now().toSec() << ","
      << (enable_weighted_refine_ ? 1 : 0) << ","
      << layer_count << ","
      << candidate_count << ","
      << summarizeIntVector(layer_sizes) << ","
      << refine_first_edge_weight_ << ","
      << refine_second_edge_weight_ << ","
      << refine_third_edge_weight_ << ","
      << refine_later_edge_weight_ << ","
      << refine_end_edge_weight_ << ","
      << refine_rank_weight_ << ","
      << summarizeFrontierIds(ed_->refined_ids_) << ","
      << summarizeIntVector(path_idx) << ","
      << refined_pts.size() << ","
      << summarizePointYawSequence(refined_pts, refined_yaws) << "\n";
}

std::string ExplorationManager::summarizeRollingTspNodes(
    const std::vector<RollingTspNode> &nodes, int max_num) const {
  // 节点摘要格式：mat_id:cell_id:center_id:current_cost:frontier_count:类型。
  // 类型 F 表示 frontier active center，U 表示 unknown active center。
  std::ostringstream ss;
  const int n = std::min(static_cast<int>(nodes.size()), std::max(0, max_num));
  for (int i = 0; i < n; ++i) {
    if (i > 0) ss << "|";
    ss << nodes[i].mat_id << ":" << nodes[i].cell_id << ":" << nodes[i].center_id
       << ":c" << std::fixed << std::setprecision(2) << nodes[i].current_cost
       << ":f" << nodes[i].frontier_count
       << ":" << (nodes[i].has_frontier ? "F" : (nodes[i].is_unknown ? "U" : "O"));
  }
  if (static_cast<int>(nodes.size()) > n) ss << "|...";
  return ss.str();
}

std::string ExplorationManager::summarizeRollingTspMatIds(
    const std::vector<int> &mat_ids,
    const std::map<int, std::pair<int, int>> &cost_mat_id_to_cell_center_id,
    const Eigen::MatrixXd *cost_matrix,
    int max_num) const {
  // 将矩阵 id 转为 cell:center 摘要；cost_matrix 非空时同步记录 current 或 anchor 相关代价。
  std::ostringstream ss;
  const int n = std::min(static_cast<int>(mat_ids.size()), std::max(0, max_num));
  for (int i = 0; i < n; ++i) {
    if (i > 0) ss << "|";
    auto it = cost_mat_id_to_cell_center_id.find(mat_ids[i]);
    if (it == cost_mat_id_to_cell_center_id.end()) {
      ss << mat_ids[i] << ":?:?";
      continue;
    }
    ss << mat_ids[i] << ":" << it->second.first << ":" << it->second.second;
    if (cost_matrix != nullptr && mat_ids[i] >= 0 && mat_ids[i] < cost_matrix->cols()) {
      ss << ":c" << std::fixed << std::setprecision(2) << (*cost_matrix)(0, mat_ids[i]);
    }
  }
  if (static_cast<int>(mat_ids.size()) > n) ss << "|...";
  return ss.str();
}

std::string ExplorationManager::summarizeIntVector(const std::vector<int> &values) const {
  // 用 '|' 连接整数，避免 CSV 内部再出现逗号。
  std::ostringstream ss;
  for (int i = 0; i < static_cast<int>(values.size()); ++i) {
    if (i > 0) ss << "|";
    ss << values[i];
  }
  return ss.str();
}

std::string ExplorationManager::summarizePointYawSequence(const vector<Vector3d> &pts,
                                                          const vector<double> &yaws) const {
  // 记录 refine 最终输出的 viewpoint/yaw 序列，格式 x:y:z:yaw|...。
  std::ostringstream ss;
  const int n = std::min(static_cast<int>(pts.size()), static_cast<int>(yaws.size()));
  for (int i = 0; i < n; ++i) {
    if (i > 0) ss << "|";
    ss << std::fixed << std::setprecision(3)
       << pts[i].x() << ":" << pts[i].y() << ":" << pts[i].z() << ":" << yaws[i];
  }
  return ss.str();
}

bool ExplorationManager::classifyRollingTspNode(
    const int &mat_id,
    const std::map<int, std::pair<int, int>> &cost_mat_id_to_cell_center_id,
    const Eigen::MatrixXd &cost_matrix,
    RollingTspNode &node) const {
  // 只根据 HGrid 当前帧已有的 cell-center/frontier 映射分类，不重新做 large/small/group 判别。
  auto it = cost_mat_id_to_cell_center_id.find(mat_id);
  if (it == cost_mat_id_to_cell_center_id.end()) return false;

  node = RollingTspNode();
  node.mat_id = mat_id;
  node.cell_id = it->second.first;
  node.center_id = it->second.second;
  if (!isValidLayerCellId(node.cell_id) || node.center_id < 0) return false;
  if (mat_id <= 0 || mat_id >= cost_matrix.cols()) return false;
  node.current_cost = cost_matrix(0, mat_id);

  UniformGrid::CENTER_TYPE center_type = UniformGrid::CENTER_TYPE::UNKNOWN;
  hierarchical_grid_->getLayerCellCenterType(0, node.cell_id, node.center_id, center_type);
  node.is_unknown = (center_type == UniformGrid::CENTER_TYPE::UNKNOWN);

  std::vector<int> frontier_ids;
  std::vector<Position> frontier_vps;
  CellCandidate candidate;
  candidate.key.cell_id = node.cell_id;
  candidate.key.center_id = node.center_id;
  getFrontiersForCellCandidate(candidate, frontier_ids, frontier_vps);
  node.frontier_count = static_cast<int>(frontier_ids.size());
  node.has_frontier = (center_type == UniformGrid::CENTER_TYPE::FREE && !frontier_ids.empty());

  return true;
}

double ExplorationManager::computeSequenceCostFromMatrix(const Eigen::MatrixXd &cost_matrix,
                                                         const std::vector<int> &indices) const {
  // 按 current(0) -> indices[0] -> indices[1] ... 的顺序累加已有 cost_matrix 中的边权。
  // 这里不调用 A*，不计算新路径，只读唯一的 cost matrix 缓存。
  if (indices.empty()) return 0.0;
  double total = 0.0;
  int last = 0;
  for (int idx : indices) {
    if (last >= 0 && last < cost_matrix.rows() && idx >= 0 && idx < cost_matrix.cols()) {
      total += cost_matrix(last, idx);
    }
    last = idx;
  }
  return total;
}

bool ExplorationManager::buildRollingFrontierTspSequence(
    const Eigen::MatrixXd &cost_matrix,
    const std::map<int, std::pair<int, int>> &cost_mat_id_to_cell_center_id,
    std::vector<int> &final_indices,
    double &final_cost) {
  // V16 方案 B：
  //   1) 用 calculateCostMatrix2 的完整结果作为唯一代价缓存；
  //   2) 从所有 active centers 中挑出有 frontier 的 free active centers；
  //   3) 根据 current->center 代价选前 N 个做 rolling window；
  //   4) 只对 window 做小 TSP；
  //   5) 剩余 frontier centers 按 anchor->node 代价接在 window 后面；
  //   6) unknown centers 继续接在剩余 frontier 后面；
  //   7) 不允许 tail 反向插入 window 前缀，保证滚动规划前段稳定。
  TicToc tic;
  final_indices.clear();
  final_cost = 0.0;
  last_rolling_tsp_stats_ = RollingTspStats();
  last_rolling_tsp_stats_.ros_time = ros::Time::now().toSec();

  std::vector<RollingTspNode> frontier_nodes;
  std::vector<RollingTspNode> unknown_nodes;
  std::vector<RollingTspNode> other_nodes;

  for (const auto &kv : cost_mat_id_to_cell_center_id) {
    const int mat_id = kv.first;
    if (mat_id <= 0) continue;  // mat_id=0 固定为 current，不作为 TSP 目标节点。

    RollingTspNode node;
    if (!classifyRollingTspNode(mat_id, cost_mat_id_to_cell_center_id, cost_matrix, node)) continue;
    if (node.has_frontier) frontier_nodes.push_back(node);
    else if (node.is_unknown) unknown_nodes.push_back(node);
    else other_nodes.push_back(node);
  }

  last_rolling_tsp_stats_.raw_node_count = static_cast<int>(frontier_nodes.size() + unknown_nodes.size() + other_nodes.size());
  last_rolling_tsp_stats_.frontier_node_count = static_cast<int>(frontier_nodes.size());
  last_rolling_tsp_stats_.unknown_node_count = static_cast<int>(unknown_nodes.size());

  std::sort(frontier_nodes.begin(), frontier_nodes.end(), [](const RollingTspNode &a,
                                                              const RollingTspNode &b) {
    if (std::fabs(a.current_cost - b.current_cost) > 1e-6) return a.current_cost < b.current_cost;
    if (a.frontier_count != b.frontier_count) return a.frontier_count > b.frontier_count;
    if (a.cell_id != b.cell_id) return a.cell_id < b.cell_id;
    return a.center_id < b.center_id;
  });

  last_rolling_tsp_stats_.frontier_candidates =
      summarizeRollingTspNodes(frontier_nodes, rolling_tsp_log_head_num_);

  if (!enable_rolling_frontier_tsp_ || frontier_nodes.empty()) {
    // 没有 frontier active center 时，不能构造 frontier-first window。
    // 此时回退到原始全局 TSP，保证 WAIT_TRIGGER 或地图初期仍然有完整 HGrid 序列。
    TSPConfig hgrid_tsp_config;
    hgrid_tsp_config.dimension_ = cost_matrix.rows();
    hgrid_tsp_config.problem_name_ = "coverage_path";
    hgrid_tsp_config.skip_first_ = true;
    hgrid_tsp_config.result_id_offset_ = 1;
    solveTSP(cost_matrix, hgrid_tsp_config, final_indices, final_cost);
    last_rolling_tsp_stats_.fallback_raw_tsp = 1;
    last_rolling_tsp_stats_.final_count = static_cast<int>(final_indices.size());
    last_rolling_tsp_stats_.final_cost = final_cost;
    last_rolling_tsp_stats_.final_sequence_head =
        summarizeRollingTspMatIds(final_indices, cost_mat_id_to_cell_center_id, &cost_matrix,
                                  rolling_tsp_log_head_num_);
    if (!final_indices.empty()) {
      auto it_first = cost_mat_id_to_cell_center_id.find(final_indices.front());
      if (it_first != cost_mat_id_to_cell_center_id.end()) {
        last_rolling_tsp_stats_.final_first_cell = it_first->second.first;
        last_rolling_tsp_stats_.final_first_center = it_first->second.second;
      }
    }
    last_rolling_tsp_stats_.build_time_ms = tic.toc() * 1000.0;
    writeRollingTspCsvRow();
    return !final_indices.empty();
  }

  const int window_num = std::min(rolling_tsp_frontier_window_num_,
                                  static_cast<int>(frontier_nodes.size()));
  std::vector<RollingTspNode> window_nodes(frontier_nodes.begin(), frontier_nodes.begin() + window_num);
  std::vector<RollingTspNode> remaining_frontier_nodes(frontier_nodes.begin() + window_num,
                                                       frontier_nodes.end());

  last_rolling_tsp_stats_.window_count = static_cast<int>(window_nodes.size());
  last_rolling_tsp_stats_.remaining_frontier_count = static_cast<int>(remaining_frontier_nodes.size());
  last_rolling_tsp_stats_.unknown_tail_count = static_cast<int>(unknown_nodes.size());
  last_rolling_tsp_stats_.window_input = summarizeRollingTspNodes(window_nodes, rolling_tsp_log_head_num_);

  std::vector<int> window_sequence_mat_ids;
  if (window_nodes.size() == 1) {
    // 只有一个当前关键 frontier center 时，不需要调用 LKH，小 TSP 序列就是它本身。
    window_sequence_mat_ids.push_back(window_nodes.front().mat_id);
  } else {
    Eigen::MatrixXd window_cost = Eigen::MatrixXd::Zero(window_nodes.size() + 1,
                                                        window_nodes.size() + 1);
    for (int i = 0; i < static_cast<int>(window_nodes.size()); ++i) {
      window_cost(0, i + 1) = cost_matrix(0, window_nodes[i].mat_id);       // 复用 current->node 缓存。
      window_cost(i + 1, 0) = cost_matrix(window_nodes[i].mat_id, 0);       // 保持原始矩阵方向信息。
      for (int j = 0; j < static_cast<int>(window_nodes.size()); ++j) {
        window_cost(i + 1, j + 1) = cost_matrix(window_nodes[i].mat_id,
                                                window_nodes[j].mat_id);    // 复用 node->node 缓存。
      }
    }

    TSPConfig rolling_config;
    rolling_config.dimension_ = window_cost.rows();
    rolling_config.problem_name_ = "coverage_path_rolling_frontier";
    rolling_config.skip_first_ = true;
    rolling_config.result_id_offset_ = 1;

    std::vector<int> local_indices;
    double window_tsp_cost = 0.0;
    const ros::Time tsp_start = ros::Time::now();
    solveTSP(window_cost, rolling_config, local_indices, window_tsp_cost);
    last_rolling_tsp_stats_.tsp_time_ms = (ros::Time::now() - tsp_start).toSec() * 1000.0;

    for (int local_idx : local_indices) {
      const int node_idx = local_idx - 1;
      if (node_idx < 0 || node_idx >= static_cast<int>(window_nodes.size())) continue;
      window_sequence_mat_ids.push_back(window_nodes[node_idx].mat_id);
    }
  }

  // LKH 极端失败时，回退到按 current_cost 排好的 window 输入顺序，保证 final_indices 不为空。
  if (window_sequence_mat_ids.empty()) {
    for (const auto &node : window_nodes) window_sequence_mat_ids.push_back(node.mat_id);
  }

  const int anchor_mat_id = window_sequence_mat_ids.back();
  last_rolling_tsp_stats_.anchor_mat_id = anchor_mat_id;

  for (auto &node : remaining_frontier_nodes) {
    node.anchor_cost = (anchor_mat_id >= 0 && anchor_mat_id < cost_matrix.rows())
                           ? cost_matrix(anchor_mat_id, node.mat_id)
                           : node.current_cost;
  }
  std::sort(remaining_frontier_nodes.begin(), remaining_frontier_nodes.end(),
            [](const RollingTspNode &a, const RollingTspNode &b) {
              if (std::fabs(a.anchor_cost - b.anchor_cost) > 1e-6) return a.anchor_cost < b.anchor_cost;
              if (a.current_cost != b.current_cost) return a.current_cost < b.current_cost;
              if (a.cell_id != b.cell_id) return a.cell_id < b.cell_id;
              return a.center_id < b.center_id;
            });

  for (auto &node : unknown_nodes) {
    node.anchor_cost = (anchor_mat_id >= 0 && anchor_mat_id < cost_matrix.rows())
                           ? cost_matrix(anchor_mat_id, node.mat_id)
                           : node.current_cost;
  }
  std::sort(unknown_nodes.begin(), unknown_nodes.end(), [](const RollingTspNode &a,
                                                            const RollingTspNode &b) {
    if (std::fabs(a.anchor_cost - b.anchor_cost) > 1e-6) return a.anchor_cost < b.anchor_cost;
    if (a.current_cost != b.current_cost) return a.current_cost < b.current_cost;
    if (a.cell_id != b.cell_id) return a.cell_id < b.cell_id;
    return a.center_id < b.center_id;
  });

  // V16.1：grid_tour2_ 只输出“滚动规划需要的前缀”，不再把全部 unknown tail 写进去。
  // 原因：grid_tour2_ 同时用于 RViz 连线和 SOP CP 节点。把 48 个 unknown tail 全写进去，
  // 会造成 RViz 蜘蛛网，并把 SOP 矩阵从十几维撑到六十多维。
  std::vector<int> full_sequence_for_log;
  full_sequence_for_log.insert(full_sequence_for_log.end(), window_sequence_mat_ids.begin(),
                               window_sequence_mat_ids.end());

  int appended_remaining = 0;
  for (const auto &node : remaining_frontier_nodes) {
    if (appended_remaining >= rolling_tsp_remaining_tail_num_) break;
    full_sequence_for_log.push_back(node.mat_id);
    ++appended_remaining;
  }

  int appended_unknown = 0;
  if (rolling_tsp_append_unknown_tail_) {
    for (const auto &node : unknown_nodes) {
      if (appended_unknown >= rolling_tsp_unknown_tail_num_) break;
      full_sequence_for_log.push_back(node.mat_id);
      ++appended_unknown;
    }
  }

  // other_nodes 是未分类兜底节点，第一版不输出到 grid_tour2_，只保留在日志候选里，避免未知异常节点污染前缀。
  last_rolling_tsp_stats_.output_remaining_frontier_count = appended_remaining;
  last_rolling_tsp_stats_.output_unknown_count = appended_unknown;

  final_indices = full_sequence_for_log;
  if (static_cast<int>(final_indices.size()) > rolling_tsp_output_prefix_num_) {
    last_rolling_tsp_stats_.truncated_count =
        static_cast<int>(final_indices.size()) - rolling_tsp_output_prefix_num_;
    final_indices.resize(rolling_tsp_output_prefix_num_);
  }

  final_cost = computeSequenceCostFromMatrix(cost_matrix, final_indices);
  last_rolling_tsp_stats_.final_count = static_cast<int>(final_indices.size());
  last_rolling_tsp_stats_.final_cost = final_cost;
  last_rolling_tsp_stats_.window_sequence = summarizeRollingTspMatIds(
      window_sequence_mat_ids, cost_mat_id_to_cell_center_id, &cost_matrix, rolling_tsp_log_head_num_);
  std::vector<int> remaining_mat_ids;
  for (const auto &node : remaining_frontier_nodes) remaining_mat_ids.push_back(node.mat_id);
  last_rolling_tsp_stats_.remaining_frontier_sequence = summarizeRollingTspMatIds(
      remaining_mat_ids, cost_mat_id_to_cell_center_id, &cost_matrix, rolling_tsp_log_head_num_);
  std::vector<int> unknown_mat_ids;
  for (const auto &node : unknown_nodes) unknown_mat_ids.push_back(node.mat_id);
  last_rolling_tsp_stats_.unknown_sequence = summarizeRollingTspMatIds(
      unknown_mat_ids, cost_mat_id_to_cell_center_id, &cost_matrix, rolling_tsp_log_head_num_);
  last_rolling_tsp_stats_.final_sequence_head = summarizeRollingTspMatIds(
      final_indices, cost_mat_id_to_cell_center_id, &cost_matrix, rolling_tsp_log_head_num_);
  if (!final_indices.empty()) {
    auto it_first = cost_mat_id_to_cell_center_id.find(final_indices.front());
    if (it_first != cost_mat_id_to_cell_center_id.end()) {
      last_rolling_tsp_stats_.final_first_cell = it_first->second.first;
      last_rolling_tsp_stats_.final_first_center = it_first->second.second;
    }
  }
  last_rolling_tsp_stats_.build_time_ms = tic.toc() * 1000.0;

  ROS_INFO("[RollingTSP] raw=%d frontier=%d unknown=%d window=%d rem_frontier=%d tail_unknown=%d out_rem=%d out_unknown=%d trunc=%d final=%d first=(%d,%d) cost=%.2f build=%.2fms tsp=%.2fms",
           last_rolling_tsp_stats_.raw_node_count,
           last_rolling_tsp_stats_.frontier_node_count,
           last_rolling_tsp_stats_.unknown_node_count,
           last_rolling_tsp_stats_.window_count,
           last_rolling_tsp_stats_.remaining_frontier_count,
           last_rolling_tsp_stats_.unknown_tail_count,
           last_rolling_tsp_stats_.output_remaining_frontier_count,
           last_rolling_tsp_stats_.output_unknown_count,
           last_rolling_tsp_stats_.truncated_count,
           last_rolling_tsp_stats_.final_count,
           last_rolling_tsp_stats_.final_first_cell,
           last_rolling_tsp_stats_.final_first_center,
           last_rolling_tsp_stats_.final_cost,
           last_rolling_tsp_stats_.build_time_ms,
           last_rolling_tsp_stats_.tsp_time_ms);
  writeRollingTspCsvRow();
  return !final_indices.empty();
}

double ExplorationManager::refineLayerWeight(const int &layer_index, const bool &to_end) const {
  // layer_index 表示当前边属于第几层：
  //   0: current -> 第一个 frontier candidate；
  //   1: 第一个 frontier candidate -> 第二个 frontier candidate；
  //   2: 第二个 -> 第三个；
  //   ...
  // to_end=true 表示最后一个 frontier candidate -> next_grid_pos。
  if (!enable_weighted_refine_) return 1.0;
  if (to_end) return refine_end_edge_weight_;
  if (layer_index <= 0) return refine_first_edge_weight_;
  if (layer_index == 1) return refine_second_edge_weight_;
  if (layer_index == 2) return refine_third_edge_weight_;
  return refine_later_edge_weight_;
}

double ExplorationManager::applyWeightedRefineCost(const double &base_cost,
                                                   const int &layer_index,
                                                   const int &candidate_rank,
                                                   const bool &to_end) const {
  // 只对“可达的原始边权”做 layer 加权；>=1000 的不可达/大惩罚边保持原值，避免被小权重错误变便宜。
  // candidate_rank 来自 getViewpointsInfo 的候选顺序，该顺序已经包含 large/small/small_group 的 viewpoint 选择结果。
  if (!enable_weighted_refine_) return base_cost;
  if (base_cost >= 1000.0) return base_cost;
  return refineLayerWeight(layer_index, to_end) * base_cost
       + refine_rank_weight_ * static_cast<double>(std::max(0, candidate_rank));
}

std::string ExplorationManager::summarizeFrontierIds(const std::vector<int> &frontier_ids) const {
  std::ostringstream ss;
  for (int i = 0; i < static_cast<int>(frontier_ids.size()); ++i) {
    if (i > 0) ss << "|";
    ss << frontier_ids[i];
  }
  return ss.str();
}

void ExplorationManager::addCellAndNearbyToSet(int cell_id,
                                               std::unordered_set<int> &cell_set) const {
  // 把指定 cell 与它的 HGrid 几何邻接 cell 加入集合。
  // 这里读取的是 UniformGrid::nearby_cells_ids_，不连接/断开任何 connectivity graph 边。
  if (cell_id < 0 || cell_id >= hierarchical_grid_->getLayerNumCells(0)) return;
  cell_set.insert(cell_id);

  std::vector<int> nearby_cell_ids;
  hierarchical_grid_->getLayerNearbyCellIds(0, cell_id, nearby_cell_ids);
  for (int cid : nearby_cell_ids) {
    if (cid < 0 || cid >= hierarchical_grid_->getLayerNumCells(0)) continue;
    cell_set.insert(cid);
  }
}

bool ExplorationManager::isForwardExtraFrontier(int frontier_id) const {
  // 本轮通过 collectForwardAlignedExtraFrontiersForSOP 真正追加进 SOP 的 frontier，才会返回 true。
  // 这个判断只用于 SOP 代价矩阵中识别 extra frontier。
  return last_forward_extra_frontier_ids_.count(frontier_id) > 0;
}

double ExplorationManager::forwardExtraSopPenalty(int frontier_id) const {
  // 非 extra frontier 不加任何额外惩罚，完全保持原始 FALCON/SOP 代价。
  if (!isForwardExtraFrontier(frontier_id)) return 0.0;

  // extra frontier 的惩罚在 collectForwardAlignedExtraFrontiersForSOP 中按 lateral/yaw/delta 预先计算。
  // 如果极端情况下 map 中没有该 id，回退到基础惩罚，防止 extra 无惩罚抢主线。
  auto it = last_forward_extra_frontier_penalties_.find(frontier_id);
  if (it == last_forward_extra_frontier_penalties_.end()) return forward_extra_sop_penalty_;

  return it->second;
}

void ExplorationManager::collectForwardAlignedExtraFrontiersForSOP(
    const Vector3d &pos, const Vector3d &vel, const Vector3d &yaw, int current_cell_id,
    int next_cell_id, int next_next_cell_id, const Position &raw_next_grid_pos,
    const vector<int> &primary_frontier_ids, vector<int> &extra_frontier_ids,
    vector<Position> &extra_frontier_vps) {
  // v15 的核心变化：extra frontier 不再表示“顺手清理局部小 frontier”。
  // 它只表示“沿 TSP/HGrid 主前进方向、几乎不用改变运动方向和观测 yaw 的前向机会 frontier”。
  // 这样做的目的：保留你原本的提速直觉，即无人机可以继续向前走、不明显减速、不明显转头，
  // 同时避免 extra frontier 在 SOP 中过度抢占 primary next-cell frontier，导致偏离 TSP 主路线。

  extra_frontier_ids.clear();                         // 清空输出 extra frontier id，避免复用上轮结果。
  extra_frontier_vps.clear();                         // 清空输出 extra viewpoint，保证 id 和 viewpoint 一一对应。
  last_forward_extra_frontier_ids_.clear();         // 清空本轮 extra id 集合，SOP 构图时重新写入。
  last_forward_extra_frontier_penalties_.clear();   // 清空本轮 extra 动态惩罚，防止旧 frontier penalty 污染本轮。
  last_forward_extra_frontier_stats_ = ForwardAlignedExtraFrontierStats(); // 重置所有统计字段。
  last_forward_extra_frontier_stats_.ros_time = ros::Time::now().toSec(); // 记录本轮 ROS 时间。
  last_forward_extra_frontier_stats_.current_cell_id = current_cell_id;   // 记录当前 cell。
  last_forward_extra_frontier_stats_.next_cell_id = next_cell_id;         // 记录 TSP/HGrid next cell。
  last_forward_extra_frontier_stats_.next_next_cell_id = next_next_cell_id; // 记录 next-next cell。
  last_forward_extra_frontier_stats_.primary_count = static_cast<int>(primary_frontier_ids.size()); // 记录 primary 数。

  if (current_cell_id < 0 || current_cell_id >= hierarchical_grid_->getLayerNumCells(0)) {
    ROS_WARN("[ForwardExtraFrontier] invalid current_cell_id=%d, skip", current_cell_id);
    return;
  }

  // segment_vec 表示当前点指向 raw_next_grid_pos 的 TSP 主方向。
  // 后续 forward/lateral/yaw 过滤都以这个方向为参考，而不是以“离当前点最近”为参考。
  Eigen::Vector2d segment_vec(raw_next_grid_pos.x() - pos.x(), raw_next_grid_pos.y() - pos.y());
  double segment_len = segment_vec.norm();
  Eigen::Vector2d forward_dir;
  double segment_yaw = yaw[0];
  if (segment_len > 1e-3) {
    forward_dir = segment_vec / segment_len;
    segment_yaw = std::atan2(segment_vec.y(), segment_vec.x());
  } else {
    // raw_next_grid_pos 和 pos 几乎重合时，用当前 yaw 作为主方向，避免除 0。
    forward_dir = Eigen::Vector2d(std::cos(yaw[0]), std::sin(yaw[0]));
    segment_len = 1.0;
    segment_yaw = yaw[0];
  }

  // C_base：当前状态直接去 raw_next_grid_pos 的真实运动代价，只计算一次。
  // 每个 extra candidate 后面只计算 current->frontier 一次 A*，不再计算 frontier->raw_next 的第二次 A*。
  vector<Position> path_to_next;
  const double raw_next_yaw = headingYawForRefine(pos, raw_next_grid_pos, yaw[0]);
  const double direct_to_next_cost = PathCostEvaluator::computeCost(
      pos, raw_next_grid_pos, yaw[0], raw_next_yaw, vel, yaw[1], path_to_next);
  last_forward_extra_frontier_stats_.direct_to_next_cost = direct_to_next_cost;

  if (direct_to_next_cost >= forward_extra_unreachable_cost_) {
    // 如果 TSP raw_next guide 本身不可达，那么 extra 的“顺着主线继续往前”定义就不可靠。
    // 这里直接不加 extra，交回原始 fallback/重规划逻辑处理。
    ROS_WARN("[ForwardExtraFrontier] direct raw_next is unreachable, skip extra pool");
    return;
  }

  // used_frontier_ids 保存 primary frontier 和已扫描 frontier，避免同一个 frontier 重复进入候选。
  std::unordered_set<int> used_frontier_ids;
  double best_primary_first_hop = std::numeric_limits<double>::infinity();
  for (int fid : primary_frontier_ids) {
    used_frontier_ids.insert(fid);
    if (fid < 0 || fid >= static_cast<int>(ed_->points_.size()) ||
        fid >= static_cast<int>(ed_->yaws_.size())) {
      continue;
    }

    vector<Position> primary_path;
    const double c_in = PathCostEvaluator::computeCost(
        pos, ed_->points_[fid], yaw[0], ed_->yaws_[fid], vel, yaw[1], primary_path);
    if (c_in < forward_extra_unreachable_cost_) {
      best_primary_first_hop = std::min(best_primary_first_hop, c_in);
    }
  }
  if (!std::isfinite(best_primary_first_hop)) best_primary_first_hop = 0.0;
  last_forward_extra_frontier_stats_.best_primary_first_hop_cost = best_primary_first_hop;
  last_forward_extra_frontier_stats_.best_primary_insert_delta = best_primary_first_hop;

  // 构造“前向 corridor”：只取 next、next-next 及其 nearby cells。
  // 刻意不主动加入 current cell，是为了避免 extra frontier 退化成“当前 cell 小 frontier 清扫器”。
  std::unordered_set<int> corridor_cell_set;
  addCellAndNearbyToSet(next_cell_id, corridor_cell_set);
  addCellAndNearbyToSet(next_next_cell_id, corridor_cell_set);
  last_forward_extra_frontier_stats_.corridor_cell_count = static_cast<int>(corridor_cell_set.size());

  const double max_forward_progress =
      segment_len * forward_extra_max_forward_progress_ratio_ + forward_extra_max_forward_progress_extra_;

  std::vector<ForwardAlignedExtraFrontierCandidate> candidates;
  for (int cid : corridor_cell_set) {
    std::vector<int> cell_frontier_ids;
    std::vector<Position> cell_frontier_vps;
    hierarchical_grid_->getLayerCellFrontiers(0, cid, cell_frontier_ids, cell_frontier_vps);

    for (int fid : cell_frontier_ids) {
      ++last_forward_extra_frontier_stats_.scanned_count;

      if (used_frontier_ids.count(fid) > 0) {
        ++last_forward_extra_frontier_stats_.duplicate_reject_count;
        continue;
      }

      if (fid < 0 || fid >= static_cast<int>(ed_->points_.size()) ||
          fid >= static_cast<int>(ed_->yaws_.size())) {
        ++last_forward_extra_frontier_stats_.invalid_reject_count;
        continue;
      }

      int frontier_cell_id = cid;
      if (fid >= 0 && fid < static_cast<int>(ed_->averages_.size())) {
        frontier_cell_id = hierarchical_grid_->getLayerCellId(0, ed_->averages_[fid]);
      }
      if (frontier_cell_id == current_cell_id) {
        ++last_forward_extra_frontier_stats_.current_cell_reject_count;
        used_frontier_ids.insert(fid);
        continue;
      }

      const Position &vp = ed_->points_[fid];
      Eigen::Vector2d rel(vp.x() - pos.x(), vp.y() - pos.y());
      const double rel_norm = rel.norm();
      if (rel_norm < 1e-3) {
        ++last_forward_extra_frontier_stats_.backward_reject_count;
        used_frontier_ids.insert(fid);
        continue;
      }

      const double forward_progress = rel.dot(forward_dir);
      const Eigen::Vector2d lateral_vec = rel - forward_progress * forward_dir;
      const double lateral_offset = lateral_vec.norm();

      if (forward_progress < forward_extra_min_forward_progress_ ||
          forward_progress > max_forward_progress) {
        ++last_forward_extra_frontier_stats_.backward_reject_count;
        used_frontier_ids.insert(fid);
        continue;
      }

      if (lateral_offset > forward_extra_lateral_offset_thresh_) {
        ++last_forward_extra_frontier_stats_.lateral_reject_count;
        used_frontier_ids.insert(fid);
        continue;
      }

      const double move_yaw = std::atan2(rel.y(), rel.x());
      const double move_yaw_error = std::abs(yawDiffForEOWI(move_yaw, segment_yaw));
      if (move_yaw_error > forward_extra_move_yaw_thresh_) {
        ++last_forward_extra_frontier_stats_.move_yaw_reject_count;
        used_frontier_ids.insert(fid);
        continue;
      }

      const double view_yaw_error_to_current = std::abs(yawDiffForEOWI(ed_->yaws_[fid], yaw[0]));
      const double view_yaw_error_to_segment = std::abs(yawDiffForEOWI(ed_->yaws_[fid], segment_yaw));
      const double view_yaw_error = std::min(view_yaw_error_to_current, view_yaw_error_to_segment);
      if (view_yaw_error > forward_extra_view_yaw_thresh_) {
        ++last_forward_extra_frontier_stats_.view_yaw_reject_count;
        used_frontier_ids.insert(fid);
        continue;
      }

      // 每个候选只在这里跑一次真实 A*：current -> frontier viewpoint。
      vector<Position> path_in;
      const double c_in = PathCostEvaluator::computeCost(
          pos, vp, yaw[0], ed_->yaws_[fid], vel, yaw[1], path_in);
      if (c_in >= forward_extra_unreachable_cost_) {
        ++last_forward_extra_frontier_stats_.unreachable_in_reject_count;
        used_frontier_ids.insert(fid);
        continue;
      }
      if (c_in > forward_extra_first_hop_cost_thresh_) {
        ++last_forward_extra_frontier_stats_.first_hop_reject_count;
        used_frontier_ids.insert(fid);
        continue;
      }

      // frontier -> raw_next_grid_pos 不再跑第二次 A*。
      // 使用 XY 几何距离作为 C_out_est，只作为轻量回接估计和日志，不作为严格可达性证明。
      const double rejoin_est = (raw_next_grid_pos - vp).head<2>().norm();
      const double delta_est = c_in + forward_extra_rejoin_est_weight_ * rejoin_est - direct_to_next_cost;
      if (delta_est > forward_extra_insert_delta_thresh_) {
        ++last_forward_extra_frontier_stats_.insert_abs_reject_count;
        used_frontier_ids.insert(fid);
        continue;
      }

      ForwardAlignedExtraFrontierCandidate candidate;
      candidate.frontier_id = fid;
      candidate.source_cell_id = frontier_cell_id;
      candidate.viewpoint = vp;
      candidate.first_hop_cost = c_in;
      candidate.rejoin_cost = rejoin_est;
      candidate.insert_delta = delta_est;
      candidate.forward_progress = forward_progress;
      candidate.lateral_offset = lateral_offset;
      candidate.move_yaw_error = move_yaw_error;
      candidate.view_yaw_error = view_yaw_error;
      candidate.sop_entry_penalty =
          forward_extra_sop_penalty_
          + forward_extra_lateral_penalty_weight_ * lateral_offset
          + forward_extra_move_yaw_penalty_weight_ * move_yaw_error
          + forward_extra_view_yaw_penalty_weight_ * view_yaw_error
          + forward_extra_delta_penalty_weight_ * std::max(0.0, delta_est);
      candidate.selection_score =
          c_in
          + 0.50 * std::max(0.0, delta_est)
          + forward_extra_lateral_penalty_weight_ * lateral_offset
          + forward_extra_move_yaw_penalty_weight_ * move_yaw_error
          + forward_extra_view_yaw_penalty_weight_ * view_yaw_error;
      candidates.push_back(candidate);
      used_frontier_ids.insert(fid);
    }
  }

  std::sort(candidates.begin(), candidates.end(),
            [](const ForwardAlignedExtraFrontierCandidate &a, const ForwardAlignedExtraFrontierCandidate &b) {
              if (std::abs(a.selection_score - b.selection_score) > 1e-6)
                return a.selection_score < b.selection_score;
              if (std::abs(a.move_yaw_error - b.move_yaw_error) > 1e-6)
                return a.move_yaw_error < b.move_yaw_error;
              return a.first_hop_cost < b.first_hop_cost;
            });

  last_forward_extra_frontier_stats_.accepted_count = static_cast<int>(candidates.size());
  const int keep_num = std::min(static_cast<int>(candidates.size()),
                                max_forward_extra_frontier_num_);
  last_forward_extra_frontier_stats_.kept_count = keep_num;

  std::ostringstream kept_ids, kept_cells, kept_cin, kept_cout, kept_delta;
  std::ostringstream kept_forward, kept_lateral, kept_move_yaw, kept_view_yaw;
  std::ostringstream kept_penalty, kept_score;
  for (int i = 0; i < keep_num; ++i) {
    extra_frontier_ids.push_back(candidates[i].frontier_id);
    extra_frontier_vps.push_back(candidates[i].viewpoint);
    last_forward_extra_frontier_ids_.insert(candidates[i].frontier_id);
    last_forward_extra_frontier_penalties_[candidates[i].frontier_id] =
        candidates[i].sop_entry_penalty;

    if (i > 0) {
      kept_ids << "|";
      kept_cells << "|";
      kept_cin << "|";
      kept_cout << "|";
      kept_delta << "|";
      kept_forward << "|";
      kept_lateral << "|";
      kept_move_yaw << "|";
      kept_view_yaw << "|";
      kept_penalty << "|";
      kept_score << "|";
    }
    kept_ids << candidates[i].frontier_id;
    kept_cells << candidates[i].source_cell_id;
    kept_cin << std::fixed << std::setprecision(3) << candidates[i].first_hop_cost;
    kept_cout << std::fixed << std::setprecision(3) << candidates[i].rejoin_cost;
    kept_delta << std::fixed << std::setprecision(3) << candidates[i].insert_delta;
    kept_forward << std::fixed << std::setprecision(3) << candidates[i].forward_progress;
    kept_lateral << std::fixed << std::setprecision(3) << candidates[i].lateral_offset;
    kept_move_yaw << std::fixed << std::setprecision(3) << candidates[i].move_yaw_error;
    kept_view_yaw << std::fixed << std::setprecision(3) << candidates[i].view_yaw_error;
    kept_penalty << std::fixed << std::setprecision(3) << candidates[i].sop_entry_penalty;
    kept_score << std::fixed << std::setprecision(3) << candidates[i].selection_score;
  }

  last_forward_extra_frontier_stats_.kept_ids = kept_ids.str();
  last_forward_extra_frontier_stats_.kept_cells = kept_cells.str();
  last_forward_extra_frontier_stats_.kept_first_hop_costs = kept_cin.str();
  last_forward_extra_frontier_stats_.kept_rejoin_costs = kept_cout.str();
  last_forward_extra_frontier_stats_.kept_insert_deltas = kept_delta.str();
  last_forward_extra_frontier_stats_.kept_forward_progresses = kept_forward.str();
  last_forward_extra_frontier_stats_.kept_lateral_offsets = kept_lateral.str();
  last_forward_extra_frontier_stats_.kept_move_yaw_errors = kept_move_yaw.str();
  last_forward_extra_frontier_stats_.kept_view_yaw_errors = kept_view_yaw.str();
  last_forward_extra_frontier_stats_.kept_sop_entry_penalties = kept_penalty.str();
  last_forward_extra_frontier_stats_.kept_selection_scores = kept_score.str();

  ROS_INFO("[ForwardExtraFrontier] current=%d next=%d next_next=%d corridor_cells=%d primary=%d C_base=%.3f best_primary_cin=%.3f scanned=%d accepted=%d kept=%d",
           current_cell_id, next_cell_id, next_next_cell_id,
           last_forward_extra_frontier_stats_.corridor_cell_count,
           last_forward_extra_frontier_stats_.primary_count,
           last_forward_extra_frontier_stats_.direct_to_next_cost,
           last_forward_extra_frontier_stats_.best_primary_first_hop_cost,
           last_forward_extra_frontier_stats_.scanned_count,
           last_forward_extra_frontier_stats_.accepted_count,
           last_forward_extra_frontier_stats_.kept_count);
  ROS_INFO("[ForwardExtraFrontier] reject dup=%d invalid=%d current_cell=%d back=%d lateral=%d move_yaw=%d view_yaw=%d unreachable_in=%d first_hop=%d delta=%d kept_ids=[%s] forward=[%s] lateral=[%s] move_yaw=[%s] view_yaw=[%s] penalty=[%s] score=[%s]",
           last_forward_extra_frontier_stats_.duplicate_reject_count,
           last_forward_extra_frontier_stats_.invalid_reject_count,
           last_forward_extra_frontier_stats_.current_cell_reject_count,
           last_forward_extra_frontier_stats_.backward_reject_count,
           last_forward_extra_frontier_stats_.lateral_reject_count,
           last_forward_extra_frontier_stats_.move_yaw_reject_count,
           last_forward_extra_frontier_stats_.view_yaw_reject_count,
           last_forward_extra_frontier_stats_.unreachable_in_reject_count,
           last_forward_extra_frontier_stats_.first_hop_reject_count,
           last_forward_extra_frontier_stats_.insert_abs_reject_count,
           last_forward_extra_frontier_stats_.kept_ids.c_str(),
           last_forward_extra_frontier_stats_.kept_forward_progresses.c_str(),
           last_forward_extra_frontier_stats_.kept_lateral_offsets.c_str(),
           last_forward_extra_frontier_stats_.kept_move_yaw_errors.c_str(),
           last_forward_extra_frontier_stats_.kept_view_yaw_errors.c_str(),
           last_forward_extra_frontier_stats_.kept_sop_entry_penalties.c_str(),
           last_forward_extra_frontier_stats_.kept_selection_scores.c_str());
}

double ExplorationManager::headingYawForRefine(const Vector3d &from, const Vector3d &to,
                                                double fallback_yaw) {
  // 计算 from 指向 to 的平面航向，用于 refineLocalTourHGrid 的末端连接。
  // 如果两点几乎重合，则返回 fallback_yaw，避免 atan2(0,0) 的不稳定。
  const Vector3d diff = to - from;
  if (diff.head<2>().norm() < 1e-3) return fallback_yaw;
  return std::atan2(diff.y(), diff.x());
}

void ExplorationManager::initialize(ros::NodeHandle &nh) {
  planner_manager_.reset(new FastPlannerManager);
  planner_manager_->init(nh);
  map_server_ = planner_manager_->map_server_;
  frontier_finder_.reset(new FrontierFinder(nh, map_server_));

  ed_.reset(new ExplorationData);
  ep_.reset(new ExplorationParam);
  ee_.reset(new ExplorationExpData);

  nh.param("/exploration_manager/auto_start", ep_->auto_start_, false);
  nh.param("/exploration_manager/hybrid_search_radius", ep_->hybrid_search_radius_, 10.0);
  nh.param("/exploration_manager/unknown_penalty_factor", ep_->unknown_penalty_factor_, 1.0);

  // Disable hybrid search for small map
  Position bbox_min, bbox_max;
  map_server_->getBox(bbox_min, bbox_max);
  double box_size = (bbox_max - bbox_min).prod();
  if (box_size < 1000.0)
    ep_->hybrid_search_radius_ = std::numeric_limits<double>::max();

  nh.param("/exploration_manager/refined_num", ep_->refined_num_, -1);
  nh.param("/exploration_manager/refined_radius", ep_->refined_radius_, -1.0);
  nh.param("/exploration_manager/top_view_num", ep_->top_view_num_, -1);
  nh.param("/exploration_manager/max_decay", ep_->max_decay_, -1.0);

  ep_->tsp_dir_ = ros::package::getPath("exploration_utils") + "/resource";

  nh.param("/uav_model/dynamics_parameters/max_linear_velocity", PathCostEvaluator::vm_, -1.0);
  nh.param("/uav_model/dynamics_parameters/max_linear_acceleration", PathCostEvaluator::am_, -1.0);
  nh.param("/uav_model/dynamics_parameters/max_yaw_velocity", PathCostEvaluator::yd_, -1.0);
  nh.param("/uav_model/dynamics_parameters/max_yaw_acceleration", PathCostEvaluator::ydd_, -1.0);

  PathCostEvaluator::astar_.reset(new Astar);
  PathCostEvaluator::astar_->init(nh, map_server_);
  PathCostEvaluator::map_server_ = map_server_;

  double resolution_ = map_server_->getResolution();
  Eigen::Vector3d origin, size;
  map_server_->getRegion(origin, size);
  PathCostEvaluator::caster_.reset(new RayCaster);
  PathCostEvaluator::caster_->setParams(resolution_, origin);

  // ========================== 初始化 EOWI 椭圆机会 waypoint 插入模块 ==========================
  // EOWI 的职责：在原始 FALCON 已经选出 next_pos / next_yaw 后，
  // 在“本次真实会执行的局部 A* path”附近寻找顺路 frontier viewpoint，
  // 并把这些 viewpoint 插入后续 B-spline 轨迹。
  EllipseOpportunityWaypointInserter::Params eowi_params;        // 创建 EOWI 参数，第一版使用保守默认值。
  eowi_params.max_vel = PathCostEvaluator::vm_ > 1e-3 ? PathCostEvaluator::vm_ : 2.0; // 和原始最大线速度对齐；若参数缺失则用保守默认值。
  eowi_params.max_acc = PathCostEvaluator::am_ > 1e-3 ? PathCostEvaluator::am_ : 2.0; // 和原始最大线加速度对齐；若参数缺失则用保守默认值。
  eowi_params.max_yaw_rate = PathCostEvaluator::yd_ > 1e-3 ? PathCostEvaluator::yd_ : 1.57; // 和原始最大 yaw 速度对齐；若参数缺失则用保守默认值。
  eowi_params.time_budget_ratio = 1.25;                          // 第一版只允许最多增加 25% 估计时间，避免明显绕路。
  eowi_params.enable_yaw_only = true;                         // 开启 yaw-only：路径已经贴近 viewpoint 时只插 yaw，不改变 position path。
  eowi_params.yaw_only_distance = 0.55;                       // viewpoint 距 base path 小于 0.55m 时优先 yaw-only。
  eowi_params.max_position_insert_distance = 2.50;            // viewpoint 距 base path 大于 2.5m 时拒绝，避免绕远。
  eowi_inserter_.reset(new EllipseOpportunityWaypointInserter(map_server_, eowi_params)); // 创建 EOWI 对象。
  eowi_inserter_->setAstar(planner_manager_->path_finder_);       // 直接复用原始 FALCON 的 A*，不使用直线或回调 fallback。
  use_eowi_ = true;                                               // 默认启用 EOWI；如果要做消融，可在代码里改为 false。
  eowi_marker_pub_ = nh.advertise<visualization_msgs::MarkerArray>(
      "/planning/eowi_markers", 1, true);                         // 发布 EOWI 椭圆范围和保留区域到 RViz，latched=true 方便后打开 RViz 仍能看到。

  // Initialize hierarchical grid
  hierarchical_grid_.reset(new HierarchicalGrid(nh, map_server_));

  // ========================== 初始化 V15-CFP：TSP 后、SOP 前 Cell-Frontier 候选池 ==========================
  // CFP 不冻结 TSP，也不保留旧 frontier id。它只在 TSP 解算后、SOP 构图前，
  // 将 TSP 前端 cell-center、上一轮未输出 cell-center、UAV 局部 cell 重新映射为当前帧 frontier，
  // 并用 per-cell / total frontier budget 控制 SOP 矩阵规模。
  nh.param("/exploration_manager/enable_cell_frontier_pool", enable_cell_frontier_pool_, true);
  nh.param("/exploration_manager/cfp_enable_local_cells", cfp_enable_local_cells_, true);
  nh.param("/exploration_manager/cfp_enable_csv", cfp_enable_csv_, true);
  nh.param("/exploration_manager/cfp_tsp_head_window", cfp_tsp_head_window_, 4);
  nh.param("/exploration_manager/cfp_local_cell_hop", cfp_local_cell_hop_, 0);
  nh.param("/exploration_manager/cfp_retained_cell_max", cfp_retained_cell_max_, 4);
  nh.param("/exploration_manager/cfp_retained_cell_ttl", cfp_retained_cell_ttl_, 3);
  nh.param("/exploration_manager/cfp_max_frontiers_per_cell", cfp_max_frontiers_per_cell_, 1);
  nh.param("/exploration_manager/cfp_max_primary_frontiers", cfp_max_primary_frontiers_, 4);
  nh.param("/exploration_manager/cfp_max_total_sop_frontiers", cfp_max_total_sop_frontiers_, 5);
  nh.param("/exploration_manager/cfp_sop_frontier_hard_cap", cfp_sop_frontier_hard_cap_, 5);
  nh.param("/exploration_manager/cfp_sop_cp_node_budget", cfp_sop_cp_node_budget_, 12);
  nh.param("/exploration_manager/cfp_cell_rank_weight", cfp_cell_rank_weight_, 1.0);
  nh.param("/exploration_manager/cfp_retained_source_penalty", cfp_retained_source_penalty_, 0.35);
  nh.param("/exploration_manager/cfp_local_source_penalty", cfp_local_source_penalty_, 0.60);
  nh.param("/exploration_manager/cfp_frontier_yaw_weight", cfp_frontier_yaw_weight_, 0.20);
  nh.param("/exploration_manager/cfp_frontier_l1_weight", cfp_frontier_l1_weight_, 0.05);
  nh.param("/exploration_manager/cfp_frontier_order_weight", cfp_frontier_order_weight_, 0.01);

  cfp_tsp_head_window_ = std::max(1, cfp_tsp_head_window_);
  cfp_local_cell_hop_ = std::max(0, cfp_local_cell_hop_);
  cfp_retained_cell_max_ = std::max(0, cfp_retained_cell_max_);
  cfp_retained_cell_ttl_ = std::max(0, cfp_retained_cell_ttl_);
  cfp_max_frontiers_per_cell_ = std::max(1, cfp_max_frontiers_per_cell_);
  cfp_sop_frontier_hard_cap_ = std::max(1, cfp_sop_frontier_hard_cap_);
  cfp_sop_cp_node_budget_ = std::max(3, cfp_sop_cp_node_budget_);
  // V16.2 按 V15 的 SOP 组织方式修正：SOP frontier 总数由 hard_cap 兜底压住。
  // 这样 launch 中如果沿用旧的大预算，也不会把 SOP 矩阵撑到 50/60 维。
  cfp_max_total_sop_frontiers_ = std::max(1, std::min(cfp_max_total_sop_frontiers_,
                                                      cfp_sop_frontier_hard_cap_));
  cfp_max_primary_frontiers_ = std::max(1, std::min(cfp_max_primary_frontiers_,
                                                   cfp_max_total_sop_frontiers_));
  ROS_INFO("[CFP/SOP Budget] per_cell=%d primary<=%d total_frontier<=%d frontier_hard_cap=%d sop_cp_prefix<=%d",
           cfp_max_frontiers_per_cell_, cfp_max_primary_frontiers_,
           cfp_max_total_sop_frontiers_, cfp_sop_frontier_hard_cap_,
           cfp_sop_cp_node_budget_);

  // ========================== 初始化 V16 Rolling TSP 与 Weighted Refine ==========================
  // Rolling TSP：只改变 cost_matrix2 的使用方式，不重复计算路径代价。
  // Weighted Refine：只改原始 refine 的边权比例，不新增第二套路径/yaw/转角公式。
  nh.param("/exploration_manager/enable_rolling_frontier_tsp", enable_rolling_frontier_tsp_, true);
  nh.param("/exploration_manager/rolling_tsp_enable_csv", rolling_tsp_enable_csv_, true);
  nh.param("/exploration_manager/rolling_tsp_frontier_window_num", rolling_tsp_frontier_window_num_, 8);
  nh.param("/exploration_manager/rolling_tsp_remaining_tail_num", rolling_tsp_remaining_tail_num_, 3);
  nh.param("/exploration_manager/rolling_tsp_output_prefix_num", rolling_tsp_output_prefix_num_, 10);
  nh.param("/exploration_manager/rolling_tsp_append_unknown_tail", rolling_tsp_append_unknown_tail_, false);
  nh.param("/exploration_manager/rolling_tsp_unknown_tail_num", rolling_tsp_unknown_tail_num_, 0);
  nh.param("/exploration_manager/rolling_tsp_log_head_num", rolling_tsp_log_head_num_, 24);
  nh.param("/exploration_manager/enable_weighted_refine", enable_weighted_refine_, true);
  nh.param("/exploration_manager/weighted_refine_enable_csv", weighted_refine_enable_csv_, true);
  nh.param("/exploration_manager/refine_first_edge_weight", refine_first_edge_weight_, 1.00);
  nh.param("/exploration_manager/refine_second_edge_weight", refine_second_edge_weight_, 0.45);
  nh.param("/exploration_manager/refine_third_edge_weight", refine_third_edge_weight_, 0.30);
  nh.param("/exploration_manager/refine_later_edge_weight", refine_later_edge_weight_, 0.20);
  nh.param("/exploration_manager/refine_end_edge_weight", refine_end_edge_weight_, 0.15);
  nh.param("/exploration_manager/refine_rank_weight", refine_rank_weight_, 0.03);

  rolling_tsp_frontier_window_num_ = std::max(1, rolling_tsp_frontier_window_num_);
  rolling_tsp_remaining_tail_num_ = std::max(0, rolling_tsp_remaining_tail_num_);
  rolling_tsp_output_prefix_num_ = std::max(1, rolling_tsp_output_prefix_num_);
  rolling_tsp_unknown_tail_num_ = std::max(0, rolling_tsp_unknown_tail_num_);
  rolling_tsp_log_head_num_ = std::max(1, rolling_tsp_log_head_num_);

  rolling_tsp_frontier_window_num_ = std::max(1, rolling_tsp_frontier_window_num_);
  rolling_tsp_log_head_num_ = std::max(1, rolling_tsp_log_head_num_);
  refine_first_edge_weight_ = std::max(0.01, refine_first_edge_weight_);
  refine_second_edge_weight_ = std::max(0.01, refine_second_edge_weight_);
  refine_third_edge_weight_ = std::max(0.01, refine_third_edge_weight_);
  refine_later_edge_weight_ = std::max(0.01, refine_later_edge_weight_);
  refine_end_edge_weight_ = std::max(0.01, refine_end_edge_weight_);
  refine_rank_weight_ = std::max(0.0, refine_rank_weight_);

  // 初始化 v15/v16 CSV 日志。所有日志只用于离线评估，不参与规划决策。
  initV15ForwardExtraCsv();
  initCellFrontierPoolCsv();
  initRollingTspCsv();
  initWeightedRefineCsv();

  // Get cell heights from hierarchical grid and set in frontier finder
  std::vector<double> cell_heights;
  hierarchical_grid_->getLayerCellHeights(0, cell_heights);
  frontier_finder_->setCellHeights(cell_heights);

  // Initialize TSP par file
  ofstream par_file_hgrid_multiple_centers(ep_->tsp_dir_ + "/coverage_path.par");
  par_file_hgrid_multiple_centers << "PROBLEM_FILE = " << ep_->tsp_dir_
                                  << "/coverage_path.tsp\n";
  par_file_hgrid_multiple_centers << "GAIN23 = NO\n";
  par_file_hgrid_multiple_centers << "OUTPUT_TOUR_FILE =" << ep_->tsp_dir_
                                  << "/coverage_path.txt\n";
  par_file_hgrid_multiple_centers << "RUNS = 1\n";
  par_file_hgrid_multiple_centers.close();

  // Rolling window 小 TSP 使用单独的 par/tsp/txt 文件，避免和原始 coverage_path 文件互相覆盖。
  ofstream par_file_rolling_frontier(ep_->tsp_dir_ + "/coverage_path_rolling_frontier.par");
  par_file_rolling_frontier << "PROBLEM_FILE = " << ep_->tsp_dir_
                            << "/coverage_path_rolling_frontier.tsp\n";
  par_file_rolling_frontier << "GAIN23 = NO\n";
  par_file_rolling_frontier << "OUTPUT_TOUR_FILE =" << ep_->tsp_dir_
                            << "/coverage_path_rolling_frontier.txt\n";
  par_file_rolling_frontier << "RUNS = 1\n";
  par_file_rolling_frontier.close();
}

int ExplorationManager::planExploreMotionHGrid(const Vector3d &pos, const Vector3d &vel,
                                                     const Vector3d &acc, const Vector3d &yaw) {
  ros::Time t1 = ros::Time::now();
  const ros::Time plan_start_time = t1;

  // Start planning
  // ROS_INFO("[ExplorationManager] planExploreMotionHGrid start time: %f",
  //          plan_start_time.toSec());
  // ROS_INFO("[ExplorationManager] Start pos: %f, %f, %f, vel: %f, %f, %f, acc: %f, %f, %f",
  //          pos.x(), pos.y(), pos.z(), vel.x(), vel.y(), vel.z(), acc.x(), acc.y(), acc.z());
  // LOG(INFO) << "[ExplorationManager] Start pos: " << pos.transpose()
  //           << ", vel: " << vel.transpose() << ", acc: " << acc.transpose();

  // Clear previous exploration information
  clearExplorationData();

  // Do global and local tour planning and retrieve the next viewpoint
  Vector3d next_pos;
  double next_yaw;
  // Update hierarchical grid mapping information: CCL decomposition and centering
  t1 = ros::Time::now();
  hierarchical_grid_->updateHierarchicalGridFromVoxelMap(ed_->update_bbox_min_,
                                                         ed_->update_bbox_max_);
  double hgird_update_map_time = (ros::Time::now() - t1).toSec();

  // Time analysis for space decomposition and connectivity graph
  if (true) {
    double space_decomp_time, connectivity_graph_time;
    hierarchical_grid_->getLayerSpaceDecompTime(0, space_decomp_time);
    hierarchical_grid_->getLayerConnectivityGraphTime(0, connectivity_graph_time);
    ee_->space_decomp_times_.push_back(space_decomp_time);
    ee_->connectivity_graph_times_.push_back(connectivity_graph_time);
    ROS_INFO("[ExplorationManager] Hgrid update map time (total, space decomp, conn graph): "
             "%.2f, %.2f, %.2f ms",
             hgird_update_map_time * 1000, space_decomp_time * 1000,
             connectivity_graph_time * 1000);
  }

  // Insert frontiers into corresponding cells
  t1 = ros::Time::now();
  hierarchical_grid_->inputFrontiers(ed_->points_, ed_->yaws_);
  double hgird_input_frontiers_time = (ros::Time::now() - t1).toSec();
  ROS_INFO("[ExplorationManager] Hgrid input frontiers time: %.2f ms",
           hgird_input_frontiers_time * 1000);

  // Update hierarchical grid frontier information in each cell
  t1 = ros::Time::now();
  hierarchical_grid_->updateHierarchicalGridFrontierInfo(ed_->update_bbox_min_,
                                                         ed_->update_bbox_max_);
  double hgird_update_frontier_info_time = (ros::Time::now() - t1).toSec();
  ROS_INFO("[ExplorationManager] Hgrid update frontier info time: %.2f ms",
           hgird_update_frontier_info_time * 1000);

  int next_cell_id = -1, next_cell_id_grid_tour2 = -1;
  int next_center_id = -1;
  Position next_grid_pos;

  Position next_next_pos;
  double next_next_yaw;
  bool enable_next_next_pos = false;

  Eigen::MatrixXd cost_matrix2;
  vector<double> grid_tour2_cost;
  std::map<int, pair<int, int>> cost_mat_id_to_cell_center_id;

  t1 = ros::Time::now();
  cost_mat_id_to_cell_center_id.clear();
  // cost mat computation
  PathCostEvaluator::astar_->setProfile(Astar::PROFILE::COARSE);
  hierarchical_grid_->calculateCostMatrix2(pos, vel, yaw[0], ed_->grid_tour2_, cost_matrix2,
                                           cost_mat_id_to_cell_center_id);
  PathCostEvaluator::astar_->setProfile(Astar::PROFILE::DEFAULT);

  double hgrid_cost_matrix2_time = (ros::Time::now() - t1).toSec();
  double hgrid_tsp2_time = 0.0;

  vector<int> tsp_indices;

  if (cost_matrix2.rows() <= 1) {
    ROS_WARN("[ExplorationManager] Cost matrix 2 size: %d", cost_matrix2.rows());
    return NO_GRID;
  } else if (cost_matrix2.rows() == 2) {
    ed_->grid_tour2_.clear();
    ed_->grid_tour2_.push_back(pos);
    ed_->grid_tour2_.push_back(hierarchical_grid_->getLayerCellCenters(
        0, cost_mat_id_to_cell_center_id[1].first, cost_mat_id_to_cell_center_id[1].second));

    // 两节点场景也需要同步 cell/center id。
    // 原始代码只写 next_cell_id，没有写 next_center_id / grid_tour2_cell_centers_id_，
    // 后面 getLayerCellCenterType(next_cell_id,next_center_id) 可能拿到 -1。
    next_cell_id = cost_mat_id_to_cell_center_id[1].first;
    next_cell_id_grid_tour2 = next_cell_id;
    next_center_id = cost_mat_id_to_cell_center_id[1].second;
    ed_->grid_tour2_cell_centers_id_.clear();
    ed_->grid_tour2_cell_centers_id_.push_back(make_pair(-1, -1));
    ed_->grid_tour2_cell_centers_id_.push_back(make_pair(next_cell_id, next_center_id));

    grid_tour2_cost.clear();
    grid_tour2_cost.push_back(cost_matrix2(0, 1));
    tsp_indices.clear();
    tsp_indices.push_back(1);
  } else {
    // multiple centers in one cell --> grid_tour2_

    t1 = ros::Time::now();

    vector<int> indices;
    double cost = 0.0;
    // V16 Rolling Frontier TSP：
    // 不再对所有 active centers 直接求一个全局 TSP 序列；
    // 而是复用 cost_matrix2 作为唯一代价缓存，先精排前 N 个 frontier active centers，
    // 再把剩余 frontier 和 unknown tail 接在后面，避免尾部节点影响当前滚动前缀。
    const bool rolling_tsp_ok = buildRollingFrontierTspSequence(
        cost_matrix2, cost_mat_id_to_cell_center_id, indices, cost);
    if (!rolling_tsp_ok) {
      ROS_WARN("[RollingTSP] failed to build rolling sequence, fallback to raw global TSP");
      TSPConfig hgrid_tsp_config;
      hgrid_tsp_config.dimension_ = cost_matrix2.rows();
      hgrid_tsp_config.problem_name_ = "coverage_path";
      hgrid_tsp_config.skip_first_ = true;
      hgrid_tsp_config.result_id_offset_ = 1; // get mat id not cell id
      solveTSP(cost_matrix2, hgrid_tsp_config, indices, cost);
    }

    hgrid_tsp2_time = (ros::Time::now() - t1).toSec();

    ed_->grid_tour2_.clear();
    ed_->grid_tour2_.push_back(pos);
    ed_->grid_tour2_cell_centers_id_.clear();
    ed_->grid_tour2_cell_centers_id_.push_back(make_pair(-1, -1));

    grid_tour2_cost.clear();
    grid_tour2_cost.resize(indices.size());

    // // print indices
    // string indices_string;
    // for (auto idx : indices) {
    //   indices_string += std::to_string(idx) + ", ";
    // }
    // ROS_INFO("[ExplorationManager] Hgrid tour 2 indices: %s", indices_string.c_str());

    int last_index = 0;
    for (int i = 0; i < indices.size(); ++i) {
      pair<int, int> cell_id_center_id_pair = cost_mat_id_to_cell_center_id[indices[i]];
      // i is mat id
      int cell_id = cell_id_center_id_pair.first;
      int center_id = cell_id_center_id_pair.second;

      if (i == 0) {
        next_cell_id = cell_id;
        next_cell_id_grid_tour2 = cell_id;
        next_center_id = center_id;
        ROS_INFO("[ExplorationManager] Hgrid tour 2 next cell id: %d, center id: %d",
                 next_cell_id, next_center_id);
      }

      // Get center from cell cell_id
      Position center;
      hierarchical_grid_->getLayerCellCenters(0, cell_id, center_id, center);
      ed_->grid_tour2_.push_back(center);
      ed_->grid_tour2_cell_centers_id_.push_back(make_pair(cell_id, center_id));

      // Record cost for each segment
      grid_tour2_cost[i] = cost_matrix2(last_index, indices[i]);
      last_index = indices[i];
    }
    tsp_indices = indices;

    double grid_tour2_cost_sum = 0.0;
    for (auto cost : grid_tour2_cost) {
      grid_tour2_cost_sum += cost;
    }
    CHECK_NEAR(cost, grid_tour2_cost_sum, 1e-4);

    // print grid_tour2_cost
    // string grid_tour2_cost_string;
    // for (auto cost : grid_tour2_cost) {
    //   grid_tour2_cost_string += std::to_string(cost) + ", ";
    // }
    // ROS_INFO("[ExplorationManager] Hgrid tour 2 cost: %s", grid_tour2_cost_string.c_str());

    if (true) {
      // drawText grid_tour2_cost on the midpoint of each segment
      static int last_grid_tour2_cost_size = 0;
      for (int i = 0; i < last_grid_tour2_cost_size; ++i) {
        visualization_->removeText("grid_tour2_cost", i, PlanningVisualization::PUBLISHER::HGRID);
      }

      for (int i = 0; i < ed_->grid_tour2_.size() - 1; ++i) {
        visualization_->drawText(
            ed_->grid_tour2_[i] + 0.5 * (ed_->grid_tour2_[i + 1] - ed_->grid_tour2_[i]) +
                Eigen::Vector3d(0, 0, 0.5),
            to_string(grid_tour2_cost[i]), 0.2, PlanningVisualization::Color::Black(),
            "grid_tour2_cost", i, PlanningVisualization::PUBLISHER::HGRID);
      }
      last_grid_tour2_cost_size = grid_tour2_cost.size();
    }
  }

  // print sizes
  ROS_INFO("[ExplorationManager] Hgrid tour 2 cost matrix size: %d, indices size: %d, grid "
           "tour 2 size: %d",
           cost_matrix2.rows(), tsp_indices.size(), ed_->grid_tour2_.size());

  ROS_INFO("[ExplorationManager] Hgrid cost matrix 2 time: %.2f ms, TSP 2 time: %.2f ms",
           hgrid_cost_matrix2_time * 1000, hgrid_tsp2_time * 1000);
  ee_->cp_times_.push_back(make_pair(hgrid_cost_matrix2_time, hgrid_tsp2_time));

  // Time analysis
  // Get needed grids and frontiers
  vector<int> frontier_ids, frontier_ids_no_tsp;
  vector<Position> frontiers_vps;

  // ========================== V15-CFP：TSP 后、SOP 前组织 primary frontier 候选池 ==========================
  // 原始 V15 只从 TSP 第一个 cell/center 取 primary frontier。
  // 这里改为：TSP 前 K 个 cell-center + 上轮未输出 cell-center + UAV 局部 cell，
  // 每轮重新从当前 HGrid 查询 frontier，最后用 per-cell 和 total budget 控制 SOP 矩阵规模。
  const int current_cell_id = hierarchical_grid_->getLayerCellId(0, pos);
  const Position raw_next_grid_pos = (ed_->grid_tour2_.size() > 1) ? ed_->grid_tour2_[1] : pos;
  next_grid_pos = raw_next_grid_pos;
  const int raw_next_next_cell_id =
      (ed_->grid_tour2_cell_centers_id_.size() > 2) ? ed_->grid_tour2_cell_centers_id_[2].first : -1;

  last_cfp_stats_ = CellFrontierPoolStats();
  last_cfp_stats_.ros_time = ros::Time::now().toSec();
  last_cfp_stats_.current_cell_id = current_cell_id;
  last_cfp_stats_.raw_next_cell_id = next_cell_id;
  last_cfp_stats_.raw_next_center_id = next_center_id;
  last_cfp_stats_.raw_next_next_cell_id = raw_next_next_cell_id;

  if (enable_cell_frontier_pool_) {
    std::vector<CellCandidate> raw_cell_candidates;
    std::vector<CellCandidate> merged_cell_candidates;
    std::vector<CellCandidate> served_cell_candidates;

    const int before_tsp = static_cast<int>(raw_cell_candidates.size());
    collectTspHeadCellCandidates(tsp_indices, cost_mat_id_to_cell_center_id,
                                 raw_cell_candidates);
    last_cfp_stats_.tsp_head_count = static_cast<int>(raw_cell_candidates.size()) - before_tsp;

    const int before_retained = static_cast<int>(raw_cell_candidates.size());
    collectRetainedCellCandidates(raw_cell_candidates);
    last_cfp_stats_.retained_input_count = static_cast<int>(raw_cell_candidates.size()) - before_retained;

    const int before_local = static_cast<int>(raw_cell_candidates.size());
    collectLocalNearbyCellCandidates(pos, raw_cell_candidates);
    last_cfp_stats_.local_count = static_cast<int>(raw_cell_candidates.size()) - before_local;

    mergeCellCandidates(raw_cell_candidates, merged_cell_candidates);
    last_cfp_stats_.merged_cell_count = static_cast<int>(merged_cell_candidates.size());

    expandCellCandidatesToFrontiers(pos, yaw[0], merged_cell_candidates,
                                    frontier_ids_no_tsp, frontiers_vps,
                                    served_cell_candidates);

    updateRetainedCellCandidates(merged_cell_candidates, served_cell_candidates);

    last_cfp_stats_.served_cell_count = static_cast<int>(served_cell_candidates.size());
    last_cfp_stats_.retained_after_count = static_cast<int>(retained_cell_candidates_.size());
    last_cfp_stats_.primary_frontier_count = static_cast<int>(frontier_ids_no_tsp.size());
    last_cfp_stats_.merged_cells = summarizeCellCandidates(merged_cell_candidates);
    last_cfp_stats_.served_cells = summarizeCellCandidates(served_cell_candidates);

    std::vector<CellCandidate> retained_log_candidates;
    collectRetainedCellCandidates(retained_log_candidates);
    last_cfp_stats_.retained_cells = summarizeCellCandidates(retained_log_candidates);
    last_cfp_stats_.primary_frontier_ids = summarizeFrontierIds(frontier_ids_no_tsp);

    ROS_INFO("[CellFrontierPool] tsp_head=%d retained_in=%d local=%d merged=%d served=%d retained_after=%d primary_frontiers=%d merged_cells=[%s] served=[%s] frontiers=[%s]",
             last_cfp_stats_.tsp_head_count,
             last_cfp_stats_.retained_input_count,
             last_cfp_stats_.local_count,
             last_cfp_stats_.merged_cell_count,
             last_cfp_stats_.served_cell_count,
             last_cfp_stats_.retained_after_count,
             last_cfp_stats_.primary_frontier_count,
             last_cfp_stats_.merged_cells.c_str(),
             last_cfp_stats_.served_cells.c_str(),
             last_cfp_stats_.primary_frontier_ids.c_str());
  } else {
    // 原始 V15 fallback：只取 TSP 第一个 cell/center 的 frontier。
    UniformGrid::CENTER_TYPE next_center_type;
    hierarchical_grid_->getLayerCellCenterType(0, next_cell_id, next_center_id, next_center_type);
    if (next_center_id != -1 && next_center_type != UniformGrid::CENTER_TYPE::UNKNOWN) {
      hierarchical_grid_->getLayerCellCenterFrontiers(0, next_cell_id, next_center_id,
                                                      frontier_ids_no_tsp, frontiers_vps);
    } else {
      hierarchical_grid_->getLayerCellFrontiers(0, next_cell_id,
                                                frontier_ids_no_tsp, frontiers_vps);
    }
    last_cfp_stats_.primary_frontier_count = static_cast<int>(frontier_ids_no_tsp.size());
    last_cfp_stats_.primary_frontier_ids = summarizeFrontierIds(frontier_ids_no_tsp);
  }

  if (true) {
    string frontier_ids_no_tsp_string;
    for (auto id : frontier_ids_no_tsp) frontier_ids_no_tsp_string += std::to_string(id) + ", ";
    ROS_INFO("[ExplorationManager] CFP primary frontier ids before extra: %s",
             frontier_ids_no_tsp_string.c_str());
  }

  // ========================== v15 Forward-Aligned Extra Frontier SOP ==========================
  // 你的原始意图不是“清理顺手小 frontier”，而是：
  // 当前 cell 里有 frontier 时，有些前方邻近 cell 的 frontier 几乎不用调整 yaw，
  // 无人机继续向前走就能看见，选择它可以减少减速/转头，从而缩短完整探索时间。
  //
  // 旧版 forward-aligned extra frontier 的问题：
  //   1) corridor 里包含 current/nearby cell，容易把局部小 frontier 当成 extra；
  //   2) extra 只靠插入代价进入 SOP，仍可能抢走 TSP/HGrid 主路线；
  //   3) extra 可能横向偏移较大或 yaw 差较大，导致轨迹硬转，反而留下极小未探索区域。
  //
  // 本版把 extra frontier 收紧为 Forward-Aligned Extra Frontier：
  //   1) primary frontier 仍然来自 next cell / next center，是主候选；
  //   2) extra 候选只从 next、next-next 及其 nearby cells 来，不主动加入 current cell；
  //   3) 每个 extra candidate 只跑一次 current->frontier A*；
  //   4) frontier->raw_next 只用几何回接估计，避免每个候选跑两次 A*；
  //   5) 必须满足前向投影、横向偏移、运动 yaw、观测 yaw 四个约束；
  //   6) 每轮最多加入 1 个 extra，且进入 extra 的 SOP 边会加动态惩罚，防止偏离 TSP 主线。
  if (current_cell_id != next_cell_id) {
    ROS_WARN("[ExplorationManager] Current cell id: %d, next cell id: %d", current_cell_id,
             next_cell_id);
  }

  vector<int> extra_frontier_ids;
  vector<Position> extra_frontier_vps;
  collectForwardAlignedExtraFrontiersForSOP(pos, vel, yaw, current_cell_id, next_cell_id,
                                      raw_next_next_cell_id, raw_next_grid_pos,
                                      frontier_ids_no_tsp, extra_frontier_ids,
                                      extra_frontier_vps);
  // 注意：collectForwardAlignedExtraFrontiersForSOP 只产生候选，不修订 SOP 结果。
  // 真正的融合发生在下一行：把 extra frontier 正式追加进 SOP frontier 节点集合。

  const int extra_budget = std::max(0, cfp_max_total_sop_frontiers_ -
                                           static_cast<int>(frontier_ids_no_tsp.size()));
  if (static_cast<int>(extra_frontier_ids.size()) > extra_budget) {
    extra_frontier_ids.resize(extra_budget);
    extra_frontier_vps.resize(std::min(extra_budget, static_cast<int>(extra_frontier_vps.size())));
  }

  last_forward_extra_frontier_stats_.appended_count = appendUniqueFrontiersForSOP(
      frontier_ids_no_tsp, frontiers_vps, extra_frontier_ids, extra_frontier_vps);

  frontier_ids = frontier_ids_no_tsp;
  // V16.1：SOP 的 frontier 节点数量在进入 cost_matrix_sop 前做硬截断。
  // 这不是改 SOP 时间限制，而是限制 SOP 问题规模；frontier_ids 已经按 CFP 评分排好，截断只保留前缀。
  if (static_cast<int>(frontier_ids.size()) > cfp_max_total_sop_frontiers_) {
    ROS_WARN("[CellFrontierPool] truncate SOP frontiers from %zu to %d",
             frontier_ids.size(), cfp_max_total_sop_frontiers_);
    frontier_ids.resize(cfp_max_total_sop_frontiers_);
    if (static_cast<int>(frontiers_vps.size()) > cfp_max_total_sop_frontiers_) {
      frontiers_vps.resize(cfp_max_total_sop_frontiers_);
    }
  }
  last_cfp_stats_.extra_frontier_count = last_forward_extra_frontier_stats_.appended_count;
  last_cfp_stats_.total_sop_frontier_count = static_cast<int>(frontier_ids.size());

  // ========================== V16.2：按 V15 组织 SOP 的 CP 前缀规模 ==========================
  // ed_->grid_tour2_ 可以保留完整的 HGrid/TSP 或 RollingTSP 序列，用于全局参考和可视化；
  // 但 SOP 不再直接吃完整 ed_->grid_tour2_，而是复制一份 sop_grid_tour2 并截成近端前缀。
  // 这一步和 V15 的关键保护一致：SOP 矩阵规模 = sop_cp_prefix + frontier_budget，而不是完整 active center 数。
  vector<Position> sop_grid_tour2 = ed_->grid_tour2_;
  vector<std::pair<int, int>> sop_grid_tour2_cell_centers_id = ed_->grid_tour2_cell_centers_id_;
  vector<double> sop_grid_tour2_cost = grid_tour2_cost;

  last_cfp_stats_.raw_cp_node_count = static_cast<int>(sop_grid_tour2.size());
  if (static_cast<int>(sop_grid_tour2.size()) > cfp_sop_cp_node_budget_) {
    sop_grid_tour2.resize(cfp_sop_cp_node_budget_);
  }
  if (static_cast<int>(sop_grid_tour2_cell_centers_id.size()) > static_cast<int>(sop_grid_tour2.size())) {
    sop_grid_tour2_cell_centers_id.resize(sop_grid_tour2.size());
  }
  if (static_cast<int>(sop_grid_tour2_cell_centers_id.size()) < static_cast<int>(sop_grid_tour2.size())) {
    // 极端情况下 cell-center 映射比 CP 点少时补无效 id，只用于日志和远距离分支，不影响真实路径计算。
    sop_grid_tour2_cell_centers_id.resize(sop_grid_tour2.size(), std::make_pair(-1, -1));
  }
  const int sop_cost_keep = std::max(0, static_cast<int>(sop_grid_tour2.size()) - 1);
  if (static_cast<int>(sop_grid_tour2_cost.size()) > sop_cost_keep) {
    sop_grid_tour2_cost.resize(sop_cost_keep);
  }
  if (static_cast<int>(sop_grid_tour2_cost.size()) < sop_cost_keep) {
    // 不允许缺失的 CP 段被当成 0 代价，否则 SOP 会偏好跨段跳跃。
    sop_grid_tour2_cost.resize(sop_cost_keep, 1000.0);
  }
  last_cfp_stats_.sop_cp_node_count = static_cast<int>(sop_grid_tour2.size());
  last_cfp_stats_.sop_matrix_node_count = static_cast<int>(sop_grid_tour2.size() + frontier_ids.size());
  ROS_INFO("[SOPBudget] raw_cp=%d sop_cp=%d cp_budget=%d frontier=%zu frontier_cap=%d matrix_before_remove_next=%d",
           last_cfp_stats_.raw_cp_node_count, last_cfp_stats_.sop_cp_node_count,
           cfp_sop_cp_node_budget_, frontier_ids.size(), cfp_max_total_sop_frontiers_,
           last_cfp_stats_.sop_matrix_node_count);

  double cfp_sop_cost_matrix_time = 0.0;
  double cfp_sop_time = 0.0;
  // frontier_ids 是后续 SOP 代价矩阵 tmp1/tmp2/tmp3 的唯一 frontier 节点来源。
  // 因此 forward-aligned extra frontier 在这里完成“进入 SOP”，不是 solveSOP 后处理。

  // Deploy new CP strategy with frontiers
  // TODO: insert frontier viewpoints into CP
  // CP: grid_tour2_, size = n
  // frontier vps: frontier_ids, size = m
  // grid_tour2_cost, size = n - 1, cost of each segment
  // cost matrix: (n + m) * (n + m)
  // cost matrix: n * n part could reuse the previous one
  // if (active_cell_ids.size() > 1 && frontier_ids.size() > 0) {
  if (frontier_ids.size() > 0 && sop_grid_tour2.size() >= 2) {
    auto checkPathUnknown = [&](const vector<Position> &path) {
      for (int i = 0; i < path.size() - 1; ++i) {
        Position start_pos = path[i];
        Position end_pos = path[i + 1];

        // Raycast
        PathCostEvaluator::caster_->input(start_pos, end_pos);
        VoxelIndex idx;
        while (PathCostEvaluator::caster_->nextId(idx)) {
          if (map_server_->getOccupancyGrid()->getVoxel(idx).value ==
              voxel_mapping::OccupancyType::UNKNOWN) {
            return true;
          }
        }
      }

      return false;
    };

    t1 = ros::Time::now();

    Eigen::MatrixXd cost_matrix_tmp1, cost_matrix_tmp2, cost_matrix_tmp3;
    cost_matrix_tmp1.resize(frontier_ids.size(), frontier_ids.size());
    // V16.2：这里用 sop_grid_tour2 的前缀规模，而不是完整 ed_->grid_tour2_。
    // 这样 frontier->CP / CP->frontier 只为近端 CP 节点构造，SOP 维度不会被全局 tail 撑爆。
    cost_matrix_tmp2.resize(frontier_ids.size(), sop_grid_tour2.size()); // From frt to CP
    cost_matrix_tmp3.resize(sop_grid_tour2.size(), frontier_ids.size()); // From CP to frt

    double astar_resolution_ori = PathCostEvaluator::astar_->getResolution();
    double astar_max_search_time_ori = PathCostEvaluator::astar_->getMaxSearchTime();
    PathCostEvaluator::astar_->setProfile(Astar::PROFILE::COARSE2);
    // Get cost matrix for frontiers, cost_matrix_tmp1
    for (int i = 0; i < frontier_ids.size(); ++i) {
      for (int j = i; j < frontier_ids.size(); ++j) {
        if (i == j) {
          cost_matrix_tmp1(i, j) = 0.0;
        } else {
          vector<Position> path;
          double cost = PathCostEvaluator::computeCostUnknown(
              ed_->points_[frontier_ids[i]], ed_->points_[frontier_ids[j]],
              ed_->yaws_[frontier_ids[i]], ed_->yaws_[frontier_ids[j]], Eigen::Vector3d::Zero(),
              0.0, path);
          if (checkPathUnknown(path) && cost < 499.0) {
            cost *= ep_->unknown_penalty_factor_;
          }

          // frontier_i -> frontier_j 的边，目标是 frontier_j；若 j 是 extra，则只在进入 j 时加动态惩罚。
          // frontier_j -> frontier_i 的边，目标是 frontier_i；若 i 是 extra，则只在进入 i 时加动态惩罚。
          // 这样可以抑制 extra 被 SOP 过度插入，同时不惩罚 extra 回到主线/普通 frontier 的离开动作。
          cost_matrix_tmp1(i, j) = cost + forwardExtraSopPenalty(frontier_ids[j]);
          cost_matrix_tmp1(j, i) = cost + forwardExtraSopPenalty(frontier_ids[i]);

          // CHECK_LT(cost, 499.0) << "Cost from frontier " << frontier_ids[i] << " to "
          //                       << frontier_ids[j] << " is high (unreachable)";
        }
      }
    }

    // Get cost matrix for frontiers and grid tour, cost_matrix_tmp2 and cost_matrix_tmp3
    for (int i = 0; i < frontier_ids.size(); ++i) {
      for (int j = 0; j < sop_grid_tour2.size(); ++j) {
        vector<Position> path;

        // cost1: from frt to CP
        // cost2: from CP to frt
        double cost1, cost2;

        // Only compute cost in a certain range
        if ((ed_->points_[frontier_ids[i]] - sop_grid_tour2[j]).norm() >
            ep_->hybrid_search_radius_) {
          cost1 = (ed_->points_[frontier_ids[i]] - sop_grid_tour2[j]).norm() + 1000.0;
          cost2 = (ed_->points_[frontier_ids[i]] - sop_grid_tour2[j]).norm() + 1000.0;

          pair<int, int> cell_center_id_pair = sop_grid_tour2_cell_centers_id[j];

          // ROS_WARN("[ExplorationManager] Frontier %d to CP %d (Cell %d, Center %d) is too "
          //          "far away",
          //          frontier_ids[i], j, cell_center_id_pair.first, cell_center_id_pair.second);
        } else {
          if (j == 0) {
            // j==0 对应 CP_0，也就是当前无人机位置。
            // cost1 属于 cost_matrix_tmp2，语义是 frontier_i -> current_pos，用于 SOP 中 frontier 回到 CP 的边。
            cost1 = PathCostEvaluator::computeCost(ed_->points_[frontier_ids[i]],
                                                   sop_grid_tour2[j], ed_->yaws_[frontier_ids[i]],
                                                   yaw[0], Vector3d::Zero(), 0.0, path);
            path.clear();

            // cost2 属于 cost_matrix_tmp3，语义是 current_pos -> frontier_i。
            // 原代码直接 cost2=cost1，会把 frontier->current 当成 current->frontier，丢掉当前线速度方向影响。
            // 这里复用已有 PathCostEvaluator::computeCost，不新增距离/yaw/速度代价，只按正确方向调用一次。
            cost2 = PathCostEvaluator::computeCost(pos, ed_->points_[frontier_ids[i]], yaw[0],
                                                   ed_->yaws_[frontier_ids[i]], vel, yaw[1], path);
            path.clear();

            // 注意：V15 不再在 SOP 层加入 active goal bonus / goal jump penalty。
            // SOP 只修正 current->frontier 的方向性；不叠加 buffer/迟滞，避免和原始 SOP 代价重复。
          } else {
            // Nodes on CP add estimated yaw cost
            Eigen::Vector3d cp_yaw_dir =
                (j == sop_grid_tour2.size() - 1)
                    ? (sop_grid_tour2[j] - sop_grid_tour2[j - 1])
                    : (sop_grid_tour2[j + 1] - sop_grid_tour2[j]);
            cp_yaw_dir.z() = 0.0;

            double yaw_cp = yaw[0];
            if (cp_yaw_dir.head<2>().norm() > 1e-3) {
              cp_yaw_dir.normalize();
              yaw_cp = atan2(cp_yaw_dir[1], cp_yaw_dir[0]);
            }

            // ed_->yaws_[frontier_ids[i]] to vp_yaw_dir
            Eigen::Vector3d vp_yaw_dir = Eigen::Vector3d(cos(ed_->yaws_[frontier_ids[i]]),
                                                         sin(ed_->yaws_[frontier_ids[i]]), 0.0);

            cost1 = PathCostEvaluator::computeCostUnknown(
                ed_->points_[frontier_ids[i]], sop_grid_tour2[j], ed_->yaws_[frontier_ids[i]],
                yaw_cp, Vector3d::Zero(), 0.0, path);
            if (checkPathUnknown(path) && cost1 < 499.0) {
              // std::cout << "From " << frontier_ids[i] << " to " << j << " is unknown" <<
              // std::endl;
              cost1 *= ep_->unknown_penalty_factor_;
            }
            path.clear();

            // CHECK_LT(cost1, 499.0) << "Cost from frontier " << frontier_ids[i] << " to CP" << j
            //                        << " is high (unreachable)";

            cost2 = cost1;

            CHECK_GT(cost2, 1e-4) << "Cost from CP" << j << " to frontier " << frontier_ids[i]
                                  << " is zero";

            // CHECK_LT(cost2, 499.0) << "Cost from CP" << j << " to frontier " << frontier_ids[i]
            //                        << " is high (unreachable)";
          }
        }
        // target-dependent extra penalty：只有 CP -> extra frontier 的“进入 extra”边加惩罚。
        // frontier -> CP 的 cost1 不加惩罚，因为回到 coverage path 主线不应该被额外变贵。
        // 这样可以解决旧版 extra frontier 过度被 SOP 重视、偏离 TSP 主路线的问题。
        cost_matrix_tmp2(i, j) = cost1;
        cost_matrix_tmp3(j, i) = cost2 + forwardExtraSopPenalty(frontier_ids[i]);
      }
    }
    PathCostEvaluator::astar_->setProfile(Astar::PROFILE::DEFAULT);

    cfp_sop_cost_matrix_time = (ros::Time::now() - t1).toSec();
    ROS_INFO("[ExplorationManager] SOP cost matrix time: %.2f ms",
             cfp_sop_cost_matrix_time * 1000.0);

    // scale_factor 保持原始值 10，不在本版改成 100。
    // 原因：SOP solver 使用 int 矩阵，原代码后续还有 10000 截断和 -1 禁止边语义；
    // 直接放大到 100 可能改变 solver 行为，本版只整理 forward-aligned extra 逻辑，不引入额外变量。
    int scale_factor = 10; // SOP 代价从 double 转 int 的原始缩放因子，本版保持不变以降低风险。
    const int sop_cp_node_num = static_cast<int>(sop_grid_tour2.size());
    const int sop_frontier_node_num = static_cast<int>(frontier_ids.size());
    ROS_INFO("[ExplorationManager] SOP matrix nodes: cp=%d/%d frontier=%d total_after_remove_next=%d",
             sop_cp_node_num, last_cfp_stats_.raw_cp_node_count, sop_frontier_node_num,
             sop_cp_node_num + sop_frontier_node_num - 1);

    Eigen::MatrixXi cost_matrix_sop =
        Eigen::MatrixXi::Zero(sop_grid_tour2.size() + frontier_ids.size(),
                              sop_grid_tour2.size() + frontier_ids.size());
    // cout << "cost_matrix_sop size:  " << cost_matrix_sop.rows() << "  " << cost_matrix_sop.cols()
    //      << endl;

    // Precedence constraint, if grid_tour2_[i] is after grid_tour2_[j], then cost_mat[i,j] = -1
    for (int i = 0; i < sop_grid_tour2.size(); ++i) {
      for (int j = 0; j < sop_grid_tour2.size(); ++j) {
        if (i == j) {
          cost_matrix_sop(i, j) = 0;
        } else if (i > j) {
          cost_matrix_sop(i, j) = -1;
        } else if (j == i + 1) {
          cost_matrix_sop(i, j) = (int)(sop_grid_tour2_cost[i] * scale_factor);
          // if (j == sop_grid_tour2.size() - 1)
          //   cost_matrix_sop(i, j) = 1000000;
        } else {
          // Accumulate cost
          double cost = 0.0;
          for (int k = i; k < j; ++k) {
            cost += sop_grid_tour2_cost[k] * scale_factor;
          }

          // cost_tsp 复用原始 cost_matrix2 的非相邻跳边，不能重新计算；
          // 如果索引因前缀截断/异常长度不完整，则退回累计 CP 段代价 cost。
          double cost_tsp = cost / scale_factor;
          if (j - 1 < static_cast<int>(tsp_indices.size()) &&
              (i == 0 || i - 1 < static_cast<int>(tsp_indices.size()))) {
            if (i == 0) {
              cost_tsp = cost_matrix2(0, tsp_indices[j - 1]);
            } else {
              cost_tsp = cost_matrix2(tsp_indices[i - 1], tsp_indices[j - 1]);
            }
          }
          cost_tsp *= scale_factor;

          // cost_matrix_sop(i, j) = (int)cost;
          cost_matrix_sop(i, j) = std::min((int)cost, (int)cost_tsp);
        }
      }
    }

    // cost_matrix_sop(0, sop_grid_tour2.size() - 1) = 1000000;
    // Add cost_matrix_tmp1 and cost_matrix_tmp2 to cost_matrix_sop
    // MatrixXd to MatrixXi
    cost_matrix_sop.block(sop_grid_tour2.size(), sop_grid_tour2.size(), frontier_ids.size(),
                          frontier_ids.size()) = (cost_matrix_tmp1 * scale_factor).cast<int>();
    cost_matrix_sop.block(sop_grid_tour2.size(), 0, frontier_ids.size(),
                          sop_grid_tour2.size()) = (cost_matrix_tmp2 * scale_factor).cast<int>();
    cost_matrix_sop.block(0, sop_grid_tour2.size(), sop_grid_tour2.size(),
                          frontier_ids.size()) = (cost_matrix_tmp3 * scale_factor).cast<int>();

    // V15 说明：这里不再加入 frontier-frontier 的跨帧反序硬禁止。
    // 原始 CP/grid_tour 的前后顺序约束仍保留；frontier/viewpoint 的跨帧稳定性改由 stable refine 在 viewpoint 层处理。

    // Change element in cost_matrix_sop if > 10000 then change to 10000
    for (int i = 0; i < cost_matrix_sop.rows(); ++i) {
      for (int j = 0; j < cost_matrix_sop.cols(); ++j) {
        cost_matrix_sop(i, j) = std::min(cost_matrix_sop(i, j), 10000);
      }
    }

    // Frontiers precedence constraint, all frontiers must be visited after current position
    for (int i = sop_grid_tour2.size(); i < cost_matrix_sop.rows(); ++i) {
      cost_matrix_sop(i, 0) = -1;
    }

    // print cost matrix sop
    // std::cout << "Cost matrix sop:" << std::endl;
    // std::cout << cost_matrix_sop << std::endl;

    // Remove next position from cost_matrix_sop
    Eigen::MatrixXi cost_matrix_sop_remove_next =
        Eigen::MatrixXi::Zero(sop_grid_tour2.size() + frontier_ids.size() - 1,
                              sop_grid_tour2.size() + frontier_ids.size() - 1);
    cost_matrix_sop_remove_next.block(0, 0, 1, 1) = cost_matrix_sop.block(0, 0, 1, 1);
    cost_matrix_sop_remove_next.block(0, 1, 1, cost_matrix_sop_remove_next.rows() - 1) =
        cost_matrix_sop.block(0, 2, 1, cost_matrix_sop_remove_next.rows() - 1);
    cost_matrix_sop_remove_next.block(1, 0, cost_matrix_sop_remove_next.rows() - 1, 1) =
        cost_matrix_sop.block(2, 0, cost_matrix_sop_remove_next.rows() - 1, 1);
    cost_matrix_sop_remove_next.block(1, 1, cost_matrix_sop_remove_next.rows() - 1,
                                      cost_matrix_sop_remove_next.rows() - 1) =
        cost_matrix_sop.block(2, 2, cost_matrix_sop_remove_next.rows() - 1,
                              cost_matrix_sop_remove_next.rows() - 1);

    // std::cout << "Cost matrix sop no next:" << std::endl;
    // std::cout << cost_matrix_sop_remove_next << std::endl;

    t1 = ros::Time::now();
    vector<int> sop_path;
    solveSOP(cost_matrix_sop_remove_next, sop_path);

    cfp_sop_time = (ros::Time::now() - t1).toSec();
    ROS_INFO("[ExplorationManager] SOP time: %.2f ms", cfp_sop_time * 1000.0);
    CHECK_LE(cfp_sop_time, 1.0) << "SOP solver internal error detected, solver blocked with unknown "
                                   "error. Please restart the planner";
    ee_->sop_times_.push_back(make_pair(cfp_sop_cost_matrix_time, cfp_sop_time));

    // Draw SOP path
    vector<Vector3d> grid_tour_tmp;
    for (int i : sop_path) {
      if (i < sop_grid_tour2.size() - 1) {
        if (i == 0)
          grid_tour_tmp.push_back(sop_grid_tour2[i]);
        else
          grid_tour_tmp.push_back(sop_grid_tour2[i + 1]); // next pos is removed
      } else {
        grid_tour_tmp.push_back(ed_->points_[frontier_ids[i - (sop_grid_tour2.size() - 1)]]);
      }
    }
    for (auto &pt : grid_tour_tmp) {
      pt.z() -= 0.5;
    }
    visualization_->drawLines(grid_tour_tmp, 0.1, PlanningVisualization::Color::Yellow(),
                              "hgrid_tour_mc_frt", 0, PlanningVisualization::PUBLISHER::HGRID);

    // Extract frontier ids from sop_path
    vector<int> frontier_ids_from_sop_path;
    for (int i : sop_path) {
      if (i == 0)
        continue;
      if (i >= sop_grid_tour2.size() - 1)
        frontier_ids_from_sop_path.push_back(frontier_ids[i - (sop_grid_tour2.size() - 1)]);
      else {
        next_cell_id = hierarchical_grid_->getLayerCellId(0, sop_grid_tour2[i + 1]);
        next_grid_pos = sop_grid_tour2[i + 1];
        break;
      }
    }
    frontier_ids = frontier_ids_from_sop_path;

    // Print frontier ids from sop_path
    string frontier_ids_from_sop_path_str;
    for (auto id : frontier_ids_from_sop_path) {
      frontier_ids_from_sop_path_str += std::to_string(id) + ", ";
    }
    ROS_INFO("[ExplorationManager] Frontier ids from sop_path: %s",
             frontier_ids_from_sop_path_str.c_str());
  }

  if (false) {
    // Debug information: visulize the frontier IDs at frontier center
    static std::vector<int> last_frontier_ids;
    // Clear previous frontier ids
    for (auto i : last_frontier_ids)
      visualization_->removeText("frontier_id_active", i,
                                 PlanningVisualization::PUBLISHER::FRONTIER);
    // Publish new frontier ids
    for (auto i : frontier_ids)
      visualization_->drawText(ed_->averages_[i], to_string(i), 1.5,
                               PlanningVisualization::Color::White(), "frontier_id_active", i,
                               PlanningVisualization::PUBLISHER::FRONTIER);
    last_frontier_ids = frontier_ids;
  }

  // Plan with different strategies according to the hgrid planning result
  if (ed_->grid_tour2_.size() <= 1) {
    // Finish exploration
    ROS_INFO("[ExplorationManager] ed_->grid_tour2_.size() <= 1, no grid");
    return NO_GRID;
  } else if (frontier_ids.size() == 0) {
    // The assigned grid cell contains no frontier viewpoints
    ROS_WARN("[ExplorationManager] No frontier viewpoint in next grid cell");

    // Find a viewpoint from frontiers with averages in the grid cell
    // This can help explore the next grid cell first, maintain CP consistency
    vector<int> cell_frontier_ids;
    vector<Position> cell_frontier_viewpoints;
    vector<double> cell_frontier_yaws;
    vector<double> cell_frontier_costs;
    for (int i = 0; i < ed_->averages_.size(); i++) {
      if (hierarchical_grid_->getLayerCellId(0, ed_->averages_[i]) == next_cell_id_grid_tour2) {
        // If the frontier's average is in the next grid cell, evaluate its cost from current
        // position
        vector<Eigen::Vector3d> path;
        double cost = PathCostEvaluator::computeCost(pos, ed_->points_[i], yaw[0], ed_->yaws_[i],
                                                     vel, yaw[1], path);
        if (cost > 499.0) {
          ROS_WARN("[ExplorationManager] Frontier %d average is in the next grid cell but "
                   "cannot be reached",
                   i);
          continue;
        }

        cell_frontier_viewpoints.push_back(ed_->points_[i]);
        cell_frontier_yaws.push_back(ed_->yaws_[i]);
        cell_frontier_costs.push_back(cost);

        ROS_INFO(
            "[ExplorationManager] Frontier %d average is in the next grid cell with cost: "
            "%.2lf, viewpoint: %.2lf, %.2lf, %.2lf",
            i, cell_frontier_costs.back(), ed_->points_[i].x(), ed_->points_[i].y(),
            ed_->points_[i].z());
        // break;
      }
    }

    if (cell_frontier_viewpoints.size() == 0) {
      // No frontier in next grid of grid_tour2, find a nearest viewpoint in sop_path
      for (int i = 0; i < ed_->averages_.size(); i++) {
        if (hierarchical_grid_->getLayerCellId(0, ed_->averages_[i]) == next_cell_id) {
          // If the frontier's average is in the next grid cell, evaluate its cost from current
          // position
          vector<Eigen::Vector3d> path;
          double cost = PathCostEvaluator::computeCost(pos, ed_->points_[i], yaw[0], ed_->yaws_[i],
                                                       vel, yaw[1], path);
          if (cost > 499.0) {
            ROS_WARN("[ExplorationManager] Frontier %d average is in the next grid cell but "
                     "cannot be reached",
                     i);
            continue;
          }

          cell_frontier_viewpoints.push_back(ed_->points_[i]);
          cell_frontier_yaws.push_back(ed_->yaws_[i]);
          cell_frontier_costs.push_back(cost);

          ROS_INFO(
              "[ExplorationManager] Frontier %d average is in the next grid cell with cost: "
              "%.2lf, viewpoint: %.2lf, %.2lf, %.2lf",
              i, cell_frontier_costs.back(), ed_->points_[i].x(), ed_->points_[i].y(),
              ed_->points_[i].z());
          // break;
        }
      }
    }

    if (cell_frontier_viewpoints.size() > 0) {
      // Find the viewpoint with minimum cost, greedy
      std::vector<double>::iterator min_cost_it =
          std::min_element(cell_frontier_costs.begin(), cell_frontier_costs.end());
      int min_cost_id = std::distance(cell_frontier_costs.begin(), min_cost_it);

      next_pos = cell_frontier_viewpoints[min_cost_id];
      next_yaw = cell_frontier_yaws[min_cost_id];
    } else {
      // No frontier in next grid, find a nearest viewpoint
      ROS_WARN("[ExplorationManager] No frontier average in next grid cell either");

      Eigen::Vector3d grid_center = ed_->grid_tour2_[1];
      double min_cost = std::numeric_limits<double>::max();
      int min_cost_id = -1;
      for (int i = 0; i < ed_->points_.size(); ++i) {
        // Find a nearest viewpoint from next cell (to maintain CP consistency)
        // But using nearest viewpoint from next cell has reachability issue
        // Using nearest viewpoint from current position will break CP consistency
        vector<Eigen::Vector3d> path;
        // Add yaw consideration (looking at the next cell is better)
        Eigen::Vector3d dir_heuristic = grid_center - ed_->points_[i];
        dir_heuristic = Eigen::Vector3d(dir_heuristic.x(), dir_heuristic.y(), 0.0);
        dir_heuristic.normalize();
        Eigen::Vector3d cross_vec = Eigen::Vector3d::UnitX().cross(dir_heuristic);
        double yaw_heuristic = acos(dir_heuristic.dot(Eigen::Vector3d::UnitX()));
        if (cross_vec.z() < 0)
          yaw_heuristic = -yaw_heuristic;
        double cost = PathCostEvaluator::computeCostUnknown(grid_center, ed_->points_[i],
                                                            yaw_heuristic, ed_->yaws_[i],
                                                            Eigen::Vector3d::Zero(), 0.0, path);

        if (cost < min_cost) {
          min_cost = cost;
          min_cost_id = i;
        }
      }

      // Check reachability from current position
      vector<Eigen::Vector3d> path;
      double cost = PathCostEvaluator::computeCost(pos, ed_->points_[min_cost_id], yaw[0],
                                                   ed_->yaws_[min_cost_id], vel, yaw[1], path);
      if (cost > 499.0) {
        ROS_WARN("[ExplorationManager] Frontier %d average is near next cell but not "
                 "reachable from current position",
                 min_cost_id);

        min_cost = std::numeric_limits<double>::max();
        min_cost_id = -1;
        for (int i = 0; i < ed_->points_.size(); ++i) {
          // Find a nearest viewpoint from current position
          vector<Eigen::Vector3d> path;
          double cost = PathCostEvaluator::computeCost(pos, ed_->points_[i], yaw[0], ed_->yaws_[i],
                                                       vel, yaw[1], path);

          if (cost < min_cost) {
            min_cost = cost;
            min_cost_id = i;
          }
        }
      }

      next_pos = ed_->points_[min_cost_id];
      next_yaw = ed_->yaws_[min_cost_id];
    }

    // For visualization
    ed_->refined_tour_ = {pos, next_pos};
    ed_->refined_points_ = {next_pos};
    ed_->refined_views_ = {next_pos + 2.0 * Vector3d(cos(next_yaw), sin(next_yaw), 0)};

    for (int i = 0; i < ed_->refined_points_.size(); ++i) {
      vector<Vector3d> v1, v2;
      frontier_finder_->percep_utils_->setPose(ed_->refined_points_[i], next_yaw);
      frontier_finder_->percep_utils_->getFOV(v1, v2);
      ed_->refined_views1_.insert(ed_->refined_views1_.end(), v1.begin(), v1.end());
      ed_->refined_views2_.insert(ed_->refined_views2_.end(), v2.begin(), v2.end());
    }
  } else if (frontier_ids.size() == 1) {
    ROS_WARN("[ExplorationManager] Single frontier in next grid cell");
    // print frontier_ids
    string frontier_ids_str;
    for (auto id : frontier_ids) {
      frontier_ids_str += std::to_string(id) + ", ";
    }
    ROS_INFO("[ExplorationManager] Frontier ids: %s", frontier_ids_str.c_str());

    // Single frontier, find the min cost viewpoint for it
    ed_->refined_ids_ = {frontier_ids[0]};
    ed_->unrefined_points_ = {ed_->points_[frontier_ids[0]]};
    frontier_finder_->getViewpointsInfo(pos, {frontier_ids[0]}, ep_->top_view_num_, ep_->max_decay_,
                                        ed_->n_points_, ed_->n_yaws_);
    ROS_INFO("[ExplorationManager] Frontier id: %d,  #n_points: %d, #n_yaws: %d",
             frontier_ids[0], ed_->n_points_[0].size(), ed_->n_yaws_[0].size());

    // 单 frontier 也统一进入原始 refineLocalTourHGrid：
    // 1) 单层图会在该 frontier 的多个 viewpoint 中选一个；
    // 2) 第一跳使用 current_pos/current_vel/current_yaw；
    // 3) 末端边使用 next_grid_pos 的航向提示，避免短距离内选到 yaw 很差的 viewpoint。
    vector<double> refined_yaws;
    refineLocalTourHGrid(pos, vel, yaw, next_grid_pos, ed_->n_points_, ed_->n_yaws_,
                         ed_->refined_points_, refined_yaws);
    ROS_INFO("[ExplorationManager] Refined points for single frontier: %d",
             ed_->refined_points_.size());

    if (ed_->refined_points_.empty()) {
      // 如果 refine 失败，回退到该 frontier 的原始 top viewpoint，保持原系统可用性。
      next_pos = ed_->points_[frontier_ids[0]];
      next_yaw = ed_->yaws_[frontier_ids[0]];
    } else {
      // refine 输出的第一个 viewpoint 是本轮真正送给轨迹规划的目标点。
      next_pos = ed_->refined_points_[0];
      next_yaw = refined_yaws[0];
    }
    ed_->refined_points_ = {next_pos};
    ed_->refined_views_ = {next_pos + 2.0 * Vector3d(cos(next_yaw), sin(next_yaw), 0)};

    for (int i = 0; i < ed_->refined_points_.size(); ++i) {
      vector<Vector3d> v1, v2;
      frontier_finder_->percep_utils_->setPose(ed_->refined_points_[i], next_yaw);
      frontier_finder_->percep_utils_->getFOV(v1, v2);
      ed_->refined_views1_.insert(ed_->refined_views1_.end(), v1.begin(), v1.end());
      ed_->refined_views2_.insert(ed_->refined_views2_.end(), v2.begin(), v2.end());
    }
  } else {
    // More than two frontiers are assigned
    ROS_WARN("[ExplorationManager] Multiple frontiers in next grid cell");
    // print frontier_ids
    string frontier_ids_str;
    for (auto id : frontier_ids) {
      frontier_ids_str += std::to_string(id) + ", ";
    }
    ROS_INFO("[ExplorationManager] Frontier ids: %s", frontier_ids_str.c_str());

    // Do refinement for the next few viewpoints in the global tour
    t1 = ros::Time::now();

    int knum = min(int(frontier_ids.size()), ep_->refined_num_);
    for (int i = 0; i < knum; ++i) {
      auto tmp = ed_->points_[frontier_ids[i]];
      ed_->unrefined_points_.push_back(tmp);
      ed_->refined_ids_.push_back(frontier_ids[i]);
      if ((tmp - pos).norm() > ep_->refined_radius_ && ed_->refined_ids_.size() >= 2)
        break;
    }

    // cout << "getViewpointsInfo" << endl;
    // Get top N viewpoints for the next K frontiers
    frontier_finder_->getViewpointsInfo(pos, ed_->refined_ids_, ep_->top_view_num_, ep_->max_decay_,
                                        ed_->n_points_, ed_->n_yaws_);
    for (int i = 0; i < ed_->n_points_.size(); ++i) {
      ROS_INFO("[ExplorationManager] Frontier id: %d,  #n_points: %d, #n_yaws: %d",
               ed_->refined_ids_[i], ed_->n_points_[i].size(), ed_->n_yaws_[i].size());
    }

    // cout << "refineLocalTourHGrid" << endl;
    vector<double> refined_yaws;
    refineLocalTourHGrid(pos, vel, yaw, next_grid_pos, ed_->n_points_, ed_->n_yaws_,
                         ed_->refined_points_, refined_yaws);
    if (ed_->refined_points_.empty()) {
      // refine 没有输出可用 viewpoint 时，回退到 SOP 第一 frontier 的原始 viewpoint。
      next_pos = ed_->points_[frontier_ids[0]];
      next_yaw = ed_->yaws_[frontier_ids[0]];
      ed_->refined_points_ = {next_pos};
      refined_yaws = {next_yaw};
      if (ed_->refined_ids_.empty()) ed_->refined_ids_ = {frontier_ids[0]};
    } else {
      // refineLocalTourHGrid 在分层图中同时考虑 current->viewpoint、viewpoint->viewpoint、viewpoint->next_grid_pos。
      // 这里仍然只把 refined 序列的第一个 viewpoint 作为本轮硬目标，保持滚动规划安全性。
      next_pos = ed_->refined_points_[0];
      next_yaw = refined_yaws[0];
    }

    if (ed_->refined_points_.size() > 1 && refined_yaws.size() > 1) {
      next_next_pos = ed_->refined_points_[1];
      next_next_yaw = refined_yaws[1];
      enable_next_next_pos = true;
    }

    // // HACK Code, to bypass the refinement
    // next_pos = ed_->points_[frontier_ids[0]];
    // next_yaw = ed_->yaws_[frontier_ids[0]];

    // Get refined view direction for visualization
    for (int i = 0; i < ed_->refined_points_.size(); ++i) {
      Vector3d view =
          ed_->refined_points_[i] + 2.0 * Vector3d(cos(refined_yaws[i]), sin(refined_yaws[i]), 0);
      ed_->refined_views_.push_back(view);
    }

    // Get refined view FOV for visualization
    for (int i = 0; i < ed_->refined_points_.size(); ++i) {
      vector<Vector3d> v1, v2;
      frontier_finder_->percep_utils_->setPose(ed_->refined_points_[i], refined_yaws[i]);
      frontier_finder_->percep_utils_->getFOV(v1, v2);
      ed_->refined_views1_.insert(ed_->refined_views1_.end(), v1.begin(), v1.end());
      ed_->refined_views2_.insert(ed_->refined_views2_.end(), v2.begin(), v2.end());
    }

    double local_time = (ros::Time::now() - t1).toSec();
    ROS_INFO("[ExplorationManager] Local refine t: %.4lf", local_time);
  }

  CHECK_EQ(ed_->n_points_.size(), ed_->n_yaws_.size());
  for (size_t i = 0; i < ed_->n_points_.size(); ++i) {
    for (size_t j = 0; j < ed_->n_points_[i].size(); ++j) {
      vector<Vector3d> v1, v2;
      frontier_finder_->percep_utils_->setPose(ed_->n_points_[i][j], ed_->n_yaws_[i][j]);
      frontier_finder_->percep_utils_->getFOV(v1, v2);
      ed_->n_views1_.insert(ed_->n_views1_.end(), v1.begin(), v1.end());
      ed_->n_views2_.insert(ed_->n_views2_.end(), v2.begin(), v2.end());
    }
  }

  ed_->next_pos_ = next_pos;
  ed_->next_yaw_ = next_yaw;
  ROS_INFO("[ExplorationManager] Next pos: %.2lf, %.2lf, %.2lf, yaw: %.2lf", next_pos[0],
           next_pos[1], next_pos[2], next_yaw);
  LOG(INFO) << "[ExplorationManager] Next pos: " << next_pos[0] << ", " << next_pos[1] << ", "
            << next_pos[2] << ", yaw: " << next_yaw;

  // Local planner
  // 原始逻辑：直接调用 planTrajToView(pos, vel, acc, yaw, next_pos, next_yaw)，
  // 它会自己 A* 搜 pos->next_pos，并生成单目标 B-spline。
  // 新逻辑：先统一准备 base A* path，再尝试 EOWI 插入机会 waypoint；
  // 如果 EOWI 成功，则使用 current->inserted_wp->local_goal 的 merged A* path 生成 B-spline；
  // 如果 EOWI 失败，则使用原始 base_local_path 生成 B-spline；
  // 极端失败时直接返回 FAIL，不再调用 planTrajToView()，避免重复 A* 和旧逻辑覆盖。
  const EXPL_RESULT traj_result = planTrajWithEOWIOrFallback(pos, vel, acc, yaw, next_pos, next_yaw);
  // 每轮都写一行 CSV：即使轨迹失败，也能知道 forward-aligned extra pool/SOP/refine 给出的目标是什么。
  writeV15ForwardExtraCsvRow(pos, vel, next_pos, next_yaw, ed_->refined_ids_, ed_->refined_points_,
                          traj_result != FAIL);
  writeCellFrontierPoolCsvRow(cfp_sop_cost_matrix_time, cfp_sop_time, traj_result != FAIL);
  if (traj_result == FAIL) {
    return FAIL;
  }

  // Time analysis for total planning
  double plan_total_time = (ros::Time::now() - plan_start_time).toSec();
  // ROS_BLUE_STREAM("[ExplorationManager] Exploration planner total time: "
  //                 << std::setprecision(4) << plan_total_time * 1000.0 << "ms, replan duration: "
  //                 << ep_->replan_duration_ * 1000.0 << "ms");
  // ROS_ERROR_COND(plan_total_time > ep_->replan_duration_,
  //                "[ExplorationManager] Total time too long!");
  ee_->total_times_.push_back(plan_total_time);

  // if (false) {
  //   static std::vector<double> computing_times;
  //   static double computing_times_sum = 0.0;
  //   computing_times.push_back(plan_total_time);
  //   computing_times_sum += computing_times.back();
  //   double computing_time_avg = computing_times_sum / computing_times.size();
  //   // ROS_INFO("[ExplorationManager] Average computation time: %2.3fs",
  //   computing_time_avg); std::ofstream computing_time_file;
  //   computing_time_file.open("/home/eason/workspace/exploration_ws/exp_computing_times",
  //                            std::ios::app);
  //   computing_time_file << computing_times.back() << std::endl;
  //   computing_time_file.close();
  // }

  return SUCCEED;
}


void ExplorationManager::clearEOWIVisualization() {
  // 这个函数只负责清空 RViz 里上一次 EOWI 发布的 marker。
  // 为什么需要单独清空：如果某一轮没有 EOWI 结果，旧椭圆和旧保留区域不应该继续留在 RViz 中误导判断。
  if (!eowi_marker_pub_) return;                                  // publisher 还没初始化时直接返回。
  visualization_msgs::MarkerArray array;                          // MarkerArray 一次发布多个 marker 操作。
  visualization_msgs::Marker marker;                              // 创建一个 DELETEALL marker。
  marker.header.frame_id = "world";                              // FALCON 仿真常用 world 坐标系；若你的 RViz 固定坐标不同，可改成 map。
  marker.header.stamp = ros::Time::now();                         // 使用当前 ROS 时间戳。
  marker.ns = "eowi";                                             // 命名空间统一为 eowi。
  marker.id = 0;                                                   // id 对 DELETEALL 不重要。
  marker.action = visualization_msgs::Marker::DELETEALL;           // 删除本 topic 下所有旧 marker。
  array.markers.push_back(marker);                                 // 放入数组。
  eowi_marker_pub_.publish(array);                                 // 发布删除命令。
}

void ExplorationManager::publishEOWIVisualization(
    const EllipseOpportunityWaypointInserter::Result &result,
    const vector<Vector3d> &base_local_path) {
  // 这个函数把 EOWI 的关键中间结果发布到 RViz。
  // 可视化内容包括：base path、椭圆机会范围、Step2 保留区域、候选 viewpoint、最终 merged path。
  if (!eowi_marker_pub_) return;                                  // publisher 还没初始化时直接返回。

  visualization_msgs::MarkerArray array;                          // 本轮要发布的 marker 数组。
  visualization_msgs::Marker clear_marker;                        // 先清空旧 marker，防止残留。
  clear_marker.header.frame_id = "world";                         // 坐标系与后续 marker 保持一致。
  clear_marker.header.stamp = ros::Time::now();                    // 当前时间。
  clear_marker.ns = "eowi";                                       // 所有 marker 使用同一命名空间。
  clear_marker.id = 0;                                             // 删除 marker 的 id。
  clear_marker.action = visualization_msgs::Marker::DELETEALL;     // 删除旧 marker。
  array.markers.push_back(clear_marker);                           // 加入删除操作。

  auto toPoint = [](const Vector3d &p) {                           // 局部 lambda：Eigen::Vector3d 转 geometry_msgs::Point。
    geometry_msgs::Point q;                                        // 创建 ROS 点。
    q.x = p.x();                                                   // 写入 x。
    q.y = p.y();                                                   // 写入 y。
    q.z = p.z();                                                   // 写入 z。
    return q;                                                      // 返回 ROS 点。
  };                                                               // lambda 结束。

  auto makeBaseMarker = [](int id, int type, const std::string &ns) { // 局部 lambda：创建 marker 的公共字段。
    visualization_msgs::Marker marker;                             // 创建 marker。
    marker.header.frame_id = "world";                             // 坐标系。
    marker.header.stamp = ros::Time::now();                        // 时间戳。
    marker.ns = ns;                                                // marker 命名空间。
    marker.id = id;                                                // marker id。
    marker.type = type;                                            // marker 类型。
    marker.action = visualization_msgs::Marker::ADD;               // 添加或更新 marker。
    marker.pose.orientation.w = 1.0;                               // 单位四元数，避免 RViz 警告。
    return marker;                                                 // 返回 marker。
  };                                                               // lambda 结束。

  int id = 1;                                                       // 从 1 开始编号，0 留给 DELETEALL。

  if (base_local_path.size() >= 2) {                               // base path 至少有两个点才显示线段。
    visualization_msgs::Marker marker = makeBaseMarker(            // 创建 base path 线条。
        id++, visualization_msgs::Marker::LINE_STRIP, "eowi_base_path");
    marker.scale.x = 0.035;                                        // 线宽。
    marker.color.r = 0.6;                                          // 灰色 base path。
    marker.color.g = 0.6;
    marker.color.b = 0.6;
    marker.color.a = 0.9;
    for (const auto &p : base_local_path) marker.points.push_back(toPoint(p)); // 添加 base path 点。
    array.markers.push_back(marker);                               // 加入数组。
  }

  if (result.ellipse_boundary_points.size() >= 3) {                // 椭圆边界至少需要 3 个点。
    visualization_msgs::Marker marker = makeBaseMarker(            // 创建椭圆 LINE_STRIP。
        id++, visualization_msgs::Marker::LINE_STRIP, "eowi_ellipse");
    marker.scale.x = 0.045;                                        // 椭圆线宽。
    marker.color.r = 1.0;                                          // 黄色椭圆。
    marker.color.g = 0.85;
    marker.color.b = 0.0;
    marker.color.a = 0.95;
    for (const auto &p : result.ellipse_boundary_points) marker.points.push_back(toPoint(p)); // 添加椭圆采样点。
    array.markers.push_back(marker);                               // 加入数组。
  }

  if (!result.kept_region_points.empty()) {                        // Step2 保留区域 cell 非空时显示。
    visualization_msgs::Marker marker = makeBaseMarker(            // 创建 POINTS marker。
        id++, visualization_msgs::Marker::POINTS, "eowi_kept_region_cells");
    marker.scale.x = 0.12;                                         // 点宽。
    marker.scale.y = 0.12;                                         // 点高。
    marker.color.r = 0.0;                                          // 绿色表示通过椭圆/走廊/PCA 筛选的保留区域。
    marker.color.g = 1.0;
    marker.color.b = 0.25;
    marker.color.a = 0.75;
    for (const auto &p : result.kept_region_points) marker.points.push_back(toPoint(p)); // 添加抽样 cell。
    array.markers.push_back(marker);                               // 加入数组。
  }

  if (!result.kept_region_centers.empty()) {                       // Step2 保留区域中心非空时显示。
    visualization_msgs::Marker marker = makeBaseMarker(            // 创建 SPHERE_LIST marker。
        id++, visualization_msgs::Marker::SPHERE_LIST, "eowi_kept_region_centers");
    marker.scale.x = 0.28;                                         // 球直径 x。
    marker.scale.y = 0.28;                                         // 球直径 y。
    marker.scale.z = 0.28;                                         // 球直径 z。
    marker.color.r = 0.0;                                          // 青绿色中心点。
    marker.color.g = 0.9;
    marker.color.b = 0.9;
    marker.color.a = 0.9;
    for (const auto &p : result.kept_region_centers) marker.points.push_back(toPoint(p)); // 添加中心点。
    array.markers.push_back(marker);                               // 加入数组。
  }

  if (!result.candidate_viewpoints.empty()) {                      // 完整评估通过的候选 viewpoint 非空时显示。
    visualization_msgs::Marker marker = makeBaseMarker(            // 创建候选 viewpoint 球。
        id++, visualization_msgs::Marker::SPHERE_LIST, "eowi_candidate_viewpoints");
    marker.scale.x = 0.36;                                         // 球直径 x。
    marker.scale.y = 0.36;                                         // 球直径 y。
    marker.scale.z = 0.36;                                         // 球直径 z。
    marker.color.r = 1.0;                                          // 橙色表示候选 viewpoint。
    marker.color.g = 0.45;
    marker.color.b = 0.0;
    marker.color.a = 0.95;
    for (const auto &p : result.candidate_viewpoints) marker.points.push_back(toPoint(p)); // 添加候选 viewpoint。
    array.markers.push_back(marker);                               // 加入数组。
  }

  if (result.merged_astar_path.size() >= 2 && result.success) {     // EOWI 成功时显示最终 path。
    visualization_msgs::Marker marker = makeBaseMarker(            // 创建 merged path 线条。
        id++, visualization_msgs::Marker::LINE_STRIP, "eowi_merged_path");
    marker.scale.x = 0.06;                                         // 线宽略大于 base path。
    marker.color.r = 0.9;                                          // 紫色表示 EOWI 最终路径。
    marker.color.g = 0.1;
    marker.color.b = 1.0;
    marker.color.a = 0.95;
    for (const auto &p : result.merged_astar_path) marker.points.push_back(toPoint(p)); // 添加 path 点。
    array.markers.push_back(marker);                               // 加入数组。
  }

  eowi_marker_pub_.publish(array);                                 // 一次性发布所有 EOWI marker。
}

double ExplorationManager::normalizeYawForEOWI(double yaw) {
  // 把任意 yaw 规整到 [-pi, pi)，避免 yaw 插值绕远路。
  while (yaw >= M_PI) yaw -= 2.0 * M_PI;        // 大于等于 pi 时，减去一个周期。
  while (yaw < -M_PI) yaw += 2.0 * M_PI;        // 小于 -pi 时，加上一个周期。
  return yaw;                                   // 返回规整后的 yaw。
}

double ExplorationManager::yawDiffForEOWI(double yaw1, double yaw2) {
  // 计算两个 yaw 的最小角距离，范围 [0, pi]。
  const double diff = fabs(normalizeYawForEOWI(yaw1 - yaw2)); // 先求差值，再规整，再取绝对值。
  return std::min(diff, 2.0 * M_PI - diff);                   // 防御式写法，确保取最短角距离。
}

double ExplorationManager::unwrapYawNear(double yaw, double reference) {
  // 把 yaw 平移若干个 2pi，使它尽量靠近 reference。
  // 原因：B-spline yaw 优化器更适合连续 yaw 序列；如果直接在 pi/-pi 处跳变，会导致大角速度。
  double y = normalizeYawForEOWI(yaw);             // 先规整到标准范围。
  double r = reference;                            // reference 可以是已经 unwrapped 的 yaw。
  while (y - r > M_PI) y -= 2.0 * M_PI;            // 如果 y 比 reference 大超过 pi，就向下平移一圈。
  while (y - r < -M_PI) y += 2.0 * M_PI;           // 如果 y 比 reference 小超过 pi，就向上平移一圈。
  return y;                                        // 返回和 reference 连续的 yaw。
}

bool ExplorationManager::searchPathWithAstar(const Vector3d &from, const Vector3d &to,
                                             vector<Vector3d> &path, double &path_len) {
  // 统一封装原始 FALCON 的 A* 搜索逻辑。
  // 为什么要单独封装：planTrajToView、EOWI 接入、fallback 都需要 A*；统一封装后可以避免重复代码。
  path.clear();                                    // 清空输出路径，避免失败时保留旧数据。
  path_len = 0.0;                                  // 清空输出长度。

  if (!planner_manager_ || !planner_manager_->path_finder_) { // path_finder_ 是 FastPlannerManager 初始化出来的原始 A*。
    ROS_ERROR("[ExplorationManager] searchPathWithAstar: path_finder is null.");
    return false;                                  // 没有 A* 对象，搜索失败。
  }

  planner_manager_->path_finder_->reset();         // 每次搜索前 reset，清理 open/close/path node 状态。
  planner_manager_->path_finder_->setProfile(Astar::PROFILE::DEFAULT); // 第一轮使用原始 DEFAULT profile。
  int status = planner_manager_->path_finder_->search(from, to);       // 搜索 from -> to。

  if (status != Astar::REACH_END) {                // DEFAULT 没搜到终点时，沿用原始 planTrajToView 的 fallback 思路。
    planner_manager_->path_finder_->reset();       // 切换 profile 前 reset。
    planner_manager_->path_finder_->setProfile(Astar::PROFILE::MEDIUM); // 第二轮使用 MEDIUM profile，提高可达搜索鲁棒性。
    status = planner_manager_->path_finder_->search(from, to);          // 再搜一次。
  }

  planner_manager_->path_finder_->setProfile(Astar::PROFILE::DEFAULT);  // 不管成功失败，都恢复 DEFAULT，避免影响后续模块。

  if (status != Astar::REACH_END) {                // 两轮都没有到达终点。
    path.clear();                                  // 输出空路径。
    path_len = 0.0;                                // 输出长度 0。
    return false;                                  // 返回失败。
  }

  path = planner_manager_->path_finder_->getPath(); // 取出 A* 回溯路径。
  if (path.empty()) {                               // 防御：搜索成功但 path 为空。
    path_len = 0.0;
    return false;
  }

  planner_manager_->path_finder_->shortenPath(path); // 复用原始 shortenPath，去掉冗余折点，让后续 B-spline 更平滑。
  if (path.empty()) {                                // shorten 后仍然为空，认为失败。
    path_len = 0.0;
    return false;
  }

  path_len = Astar::pathLength(path);                // 用原始 Astar::pathLength 计算折线路径长度。
  return true;                                       // 搜索成功。
}

void ExplorationManager::truncatePathByLength(const vector<Vector3d> &path, double max_len,
                                              vector<Vector3d> &truncated_path) {
  // 按路径累计长度截断 A* path。
  // 这保留了原始 planTrajToView 的 7m 局部规划保护：目标很远时，本轮只执行前一段。
  truncated_path.clear();                            // 清空输出。
  if (path.empty()) return;                           // 输入为空时直接返回。

  if (max_len <= 1e-3) {                              // 如果 max_len <= 0，表示关闭截断保护。
    truncated_path = path;                            // 直接使用完整路径。
    return;                                           // 返回。
  }

  double acc_len = 0.0;                                // 累计长度。
  truncated_path.push_back(path.front());              // 起点必须保留。

  for (size_t i = 1; i < path.size(); ++i) {           // 从第二个点开始累加。
    const Vector3d prev = truncated_path.back();       // 当前输出路径的最后一个点。
    const Vector3d cur = path[i];                      // 输入路径的当前点。
    const double seg_len = (cur - prev).norm();        // 当前段长度。

    if (acc_len + seg_len >= max_len) {                // 如果加入整段会超过最大长度。
      const double remain = std::max(0.0, max_len - acc_len); // 还允许前进的长度。
      if (seg_len > 1e-6 && remain > 1e-6) {            // 当前段非退化且还有剩余长度。
        const Vector3d cut = prev + (cur - prev) * (remain / seg_len); // 在线段上插值出精确截断点。
        truncated_path.push_back(cut);                 // 把截断点作为本轮 local goal。
      }
      break;                                           // 达到截断长度后停止。
    }

    truncated_path.push_back(cur);                     // 当前点未超过 max_len，可以保留。
    acc_len += seg_len;                                // 更新累计长度。
  }

  if (truncated_path.size() < 2 && path.size() >= 2) {  // 防御：如果 max_len 太小导致只有起点。
    truncated_path.push_back(path[1]);                  // 至少保留一小段，避免 trajectory 输入无效。
  }
}

EXPL_RESULT ExplorationManager::planTrajFromPathAndYawWaypoints(
    const Vector3d &pos, const Vector3d &vel, const Vector3d &acc, const Vector3d &yaw,
    const vector<Vector3d> &path, const double &goal_yaw_raw,
    const vector<double> &inserted_yaws_raw, const vector<double> &inserted_yaw_progress) {
  // 这个函数是新的公共 B-spline 生成底座。
  // 输入已经准备好的 A* path；它不再自己 A* 搜索，因此可以被 EOWI 成功分支和原始 fallback 分支共用。
  if (path.size() < 2) {                              // 轨迹至少需要起点和终点。
    ROS_ERROR("[ExplorationManager] planTrajFromPathAndYawWaypoints: path has fewer than 2 points.");
    return FAIL;
  }

  if ((path.front() - pos).norm() > 1.0) {             // 防御：path 起点离当前规划起点太远，说明上游传错 path。
    ROS_WARN("[ExplorationManager] planTrajFromPathAndYawWaypoints: path.front is far from current pos.");
  }

  // ---------- 1. 计算 yaw 时间下界 ----------
  // 原始 planTrajToView 只考虑 current_yaw -> goal_yaw；
  // 这里如果 EOWI 插入了中间 yaw，就累加 current -> inserted... -> goal 的 yaw 最小时间。
  vector<double> yaw_sequence;                         // yaw_sequence 保存起点 yaw、中间 yaw、终点 yaw。
  yaw_sequence.push_back(normalizeYawForEOWI(yaw[0]));  // 起点 yaw。
  for (double y : inserted_yaws_raw) {                  // 遍历 EOWI 插入 yaw。
    yaw_sequence.push_back(normalizeYawForEOWI(y));     // 中间 yaw 先规整到 [-pi, pi)。
  }
  yaw_sequence.push_back(normalizeYawForEOWI(goal_yaw_raw)); // 终点 yaw。

  double time_lb = 0.0;                                 // yaw 造成的位置轨迹时间下界。
  for (size_t i = 1; i < yaw_sequence.size(); ++i) {    // 遍历相邻 yaw。
    time_lb += yawDiffForEOWI(yaw_sequence[i], yaw_sequence[i - 1]) /
               std::max(1e-3, PathCostEvaluator::yd_); // 累加每段 yaw 旋转所需最短时间。
  }

  // ---------- 2. 调用原始 position B-spline 生成函数 ----------
  // 这里没有重写轨迹优化器，而是直接复用原始 FALCON 的 planExplorationPositionTraj。
  planner_manager_->planExplorationPositionTraj(path, vel, acc, time_lb, false); // 生成 position/velocity/acceleration B-spline。

  if (planner_manager_->local_data_.position_traj_.getTimeSum() < time_lb) { // 防御：轨迹时间没有满足 yaw 下界。
    ROS_ERROR("[ExplorationManager] Time lower bound not satisfied, time_lb: %.2lf, traj_time: %.2lf",
              time_lb, planner_manager_->local_data_.position_traj_.getTimeSum());
  }

  // ---------- 3. 生成 yaw B-spline waypoint 约束 ----------
  auto t1 = ros::Time::now();                          // 记录 yaw 规划开始时间。
  const int seg_num = 12;                               // 原始 yaw optimizer 使用 12 段，这里保持一致。
  const double dt_yaw = planner_manager_->local_data_.duration_ / seg_num; // 每个 yaw 段对应的实际时间。

  double start_yaw = normalizeYawForEOWI(yaw[0]);       // 起点 yaw。
  double goal_yaw = unwrapYawNear(goal_yaw_raw, start_yaw); // 终点 yaw 平移到靠近 start_yaw 的连续值。

  std::vector<Eigen::Vector3d> yaw_waypts;              // yaw optimizer 的中间约束点。
  std::vector<int> yaw_waypts_idx;                      // 每个 yaw 约束点对应的段索引。

  double prev_unwrapped_yaw = start_yaw;                // 用于中间 yaw 连续展开。
  int last_idx = 0;                                     // 记录上一个 yaw waypoint 的 idx，保证 idx 递增。

  for (size_t i = 0; i < inserted_yaws_raw.size(); ++i) { // 遍历 EOWI 插入 yaw。
    double progress = 0.0;                              // 当前 yaw 在轨迹上的归一化进度。
    if (i < inserted_yaw_progress.size()) {             // 如果 EOWI 提供了真实 path progress。
      progress = std::max(0.0, std::min(1.0, inserted_yaw_progress[i])); // 限制到 [0,1]。
    } else {                                            // 如果没有 progress，就退化成均匀分布。
      progress = static_cast<double>(i + 1) / static_cast<double>(inserted_yaws_raw.size() + 1);
    }

    int idx = static_cast<int>(std::round(progress * seg_num)); // 把 [0,1] progress 映射到 [0,12] idx。
    idx = std::max(1, std::min(seg_num - 1, idx));       // 中间 waypoint 不能放在 0 或 seg_num。
    if (idx <= last_idx) idx = std::min(seg_num - 1, last_idx + 1); // 保证 idx 严格递增，避免 optimizer 约束冲突。
    if (idx <= last_idx) continue;                       // 如果已经没有可用 idx，就跳过该 yaw。

    double y_unwrapped = unwrapYawNear(inserted_yaws_raw[i], prev_unwrapped_yaw); // 让当前 yaw 靠近上一个 yaw。
    yaw_waypts.push_back(Eigen::Vector3d(y_unwrapped, 0.0, 0.0)); // yaw waypoint 用 Vector3d 表示 [yaw, 0, 0]。
    yaw_waypts_idx.push_back(idx);                       // 保存 yaw waypoint 对应 idx。
    prev_unwrapped_yaw = y_unwrapped;                    // 更新连续 yaw 参考。
    last_idx = idx;                                      // 更新 last idx。
  }

  goal_yaw = unwrapYawNear(goal_yaw, prev_unwrapped_yaw); // 终点 yaw 再相对最后一个中间 yaw 连续展开。

  if (yaw_waypts.empty()) {                              // 如果没有 EOWI yaw，中间 yaw 为空。
    // 保留原始 planTrajToView 的简单 yaw 插值逻辑：每隔 2 段放一个 yaw waypoint，避免 yaw 轨迹过于松散。
    double yaw_diff = goal_yaw - start_yaw;              // 连续展开后的 yaw 差。
    int yaw_dir = yaw_diff >= 0.0 ? 1 : -1;              // yaw 旋转方向。
    yaw_diff = std::fabs(yaw_diff);                      // yaw 差绝对值。
    const bool flag_fast_yaw = (yaw_diff > PathCostEvaluator::yd_ * dt_yaw * seg_num); // 是否超过最大 yaw 能力。
    for (int i = 1; i < seg_num; i += 2) {               // 和原始逻辑一致：idx=1,3,5,...。
      double yaw_waypt = 0.0;                            // 当前 yaw waypoint。
      if (flag_fast_yaw) {                               // 如果需要快速转动，则按总差值均匀插值。
        yaw_waypt = start_yaw + yaw_diff * static_cast<double>(i) / seg_num * yaw_dir;
      } else {                                           // 否则按最大 yaw 速度逐段推进。
        yaw_waypt = start_yaw + PathCostEvaluator::yd_ * dt_yaw * i * yaw_dir;
      }
      if ((goal_yaw - yaw_waypt) * yaw_dir < 0.0) yaw_waypt = goal_yaw; // 防止超过目标 yaw。
      yaw_waypts.push_back(Eigen::Vector3d(yaw_waypt, 0.0, 0.0)); // 保存 yaw waypoint。
      yaw_waypts_idx.push_back(i);                      // 保存 yaw idx。
    }
  }

  // ---------- 4. 调用原始 yaw B-spline 生成函数 ----------
  planner_manager_->planExplorationYawWaypointsTraj(start_yaw, yaw[1], goal_yaw, yaw_waypts,
                                                    yaw_waypts_idx); // 生成 yaw/yawdot/yawddot B-spline。
  visualization_->drawYawWaypointsTraj(planner_manager_->local_data_.position_traj_,
                                       planner_manager_->local_data_.yaw_traj_, dt_yaw, yaw_waypts,
                                       yaw_waypts_idx);              // 复用原始 RViz 可视化。

  const double yaw_time = (ros::Time::now() - t1).toSec(); // 统计 yaw 轨迹规划时间。
  ROS_INFO("[ExplorationManager] Path-to-Bspline done, path_pts=%zu, eowi_yaw_pts=%zu, yaw_plan_t=%.4lf",
           path.size(), inserted_yaws_raw.size(), yaw_time); // 打印简洁日志。

  return SUCCEED;                                      // position 和 yaw 轨迹都已写入 planner_manager_->local_data_。
}

EXPL_RESULT ExplorationManager::planTrajWithEOWIOrFallback(
    const Vector3d &pos, const Vector3d &vel, const Vector3d &acc, const Vector3d &yaw,
    const Vector3d &next_pos, const double &next_yaw) {
  // 新的局部轨迹入口。
  // 它先准备 base A* path，并按原始 7m 逻辑得到本轮真实执行的 base_local_path；
  // 然后让 EOWI 在 base_local_path 的局部范围里寻找顺路插入点；
  // EOWI 成功时使用 merged_astar_path 生成轨迹，失败时使用 base_local_path 生成轨迹。
  if ((pos - next_pos).norm() < 1e-2 && fabs(yaw[0] - next_yaw) < 1e-2) { // 目标和当前状态几乎一样。
    ROS_ERROR("[ExplorationManager] planTrajWithEOWIOrFallback: next_pos/yaw same as current.");
    return FAIL;                                          // 没有规划意义，返回失败。
  }

  auto t1 = ros::Time::now();                             // 记录局部轨迹准备开始时间。

  vector<Vector3d> base_full_path;                         // 原始 current_pos -> next_pos 的完整 A* path。
  double base_full_len = 0.0;                              // 完整 A* path 长度。
  if (!searchPathWithAstar(pos, next_pos, base_full_path, base_full_len)) { // 统一 A* 搜索。
    ROS_ERROR("[ExplorationManager] planTrajWithEOWIOrFallback: base A* failed.");
    return FAIL;                                          // base path 不可达，无法规划。
  }

  ed_->path_next_goal_ = base_full_path;                   // 保存完整 path，供原始可视化/调试使用。

  vector<Vector3d> base_local_path;                        // 本轮真实要优化的局部 path。
  truncatePathByLength(base_full_path, local_path_max_len_, base_local_path); // 保留原始 7m 保护。
  if (base_local_path.size() < 2) {                         // 截断后 path 无效。
    ROS_ERROR("[ExplorationManager] planTrajWithEOWIOrFallback: local path invalid.");
    return FAIL;                                          // 返回失败。
  }

  const Vector3d local_goal = base_local_path.back();       // 本轮局部轨迹真实终点；路径远时它不是 next_pos。
  ed_->next_goal_ = local_goal;                             // 保存本轮 local goal。

  ed_->eowi_used_ = false;                                  // 默认本轮不使用 EOWI。
  ed_->eowi_inserted_waypoints_.clear();                    // 清空上一轮 EOWI 插入点。
  ed_->eowi_inserted_yaws_.clear();                         // 清空上一轮 EOWI yaw。
  ed_->eowi_inserted_yaw_progress_.clear();                 // 清空上一轮 yaw progress。
  ed_->eowi_inserted_cluster_ids_.clear();                  // 清空上一轮 position insert 对应 cluster id。
  ed_->eowi_yaw_only_yaws_.clear();                         // 清空上一轮 yaw-only yaw 约束。
  ed_->eowi_yaw_only_progress_.clear();                     // 清空上一轮 yaw-only 进度。
  ed_->eowi_yaw_only_cluster_ids_.clear();                  // 清空上一轮 yaw-only 对应 cluster id。
  ed_->eowi_merged_path_.clear();                           // 清空上一轮最终 position path。
  ed_->eowi_base_time_ = 0.0;                               // 清空上一轮 base time。
  ed_->eowi_inserted_time_ = 0.0;                           // 清空上一轮 inserted time。

  bool try_eowi = use_eowi_ && eowi_inserter_ && !ed_->frontiers_.empty() &&
                  ed_->points_.size() == ed_->frontiers_.size(); // ed_->points_ 与 ed_->frontiers_ 对齐时才启用。

  if (try_eowi) {                                           // 如果 frontier 与 viewpoint 对齐，则尝试 EOWI。
    const double base_local_len = Astar::pathLength(base_local_path); // 计算 local path 长度，传给 EOWI，避免 EOWI 重复搜索 base A*。
    auto eowi_result = eowi_inserter_->planWithPreparedBasePath(
        pos, vel, acc, yaw[0], yaw[1], local_goal, next_yaw, ed_->frontiers_, ed_->points_,
        ed_->yaws_, base_local_path, base_local_len);        // EOWI 只在本轮 local path 范围内工作，不再处理远处 next_pos。

    ROS_INFO("[EOWI] %s", eowi_result.debug_summary.c_str()); // 打印 EOWI 摘要，确认候选、position insert、yaw-only 是否生效。
    ed_->eowi_ellipse_boundary_ = eowi_result.ellipse_boundary_points;   // 保存本轮椭圆范围，用于日志/可视化检查。
    ed_->eowi_kept_region_points_ = eowi_result.kept_region_points;      // 保存 Step2 保留区域 cell 采样点。
    ed_->eowi_kept_region_centers_ = eowi_result.kept_region_centers;    // 保存 Step2 保留区域中心。
    ed_->eowi_candidate_viewpoints_ = eowi_result.candidate_viewpoints;  // 保存完整候选 viewpoint。
    publishEOWIVisualization(eowi_result, base_local_path);              // 发布椭圆、保留区域和候选点到 RViz。

    if (eowi_result.success && !eowi_result.merged_astar_path.empty()) { // EOWI 至少产生 position insert 或 yaw-only 约束。
      vector<double> eowi_yaws_for_traj = eowi_result.inserted_yaws; // 先放入 position insert 的 yaw。
      vector<double> eowi_progress_for_traj = eowi_result.inserted_yaw_progress; // 先放入 position insert 的进度。
      eowi_yaws_for_traj.insert(eowi_yaws_for_traj.end(),          // 再合并 yaw-only yaw。
                                eowi_result.yaw_only_yaws.begin(),
                                eowi_result.yaw_only_yaws.end());
      eowi_progress_for_traj.insert(eowi_progress_for_traj.end(),  // 再合并 yaw-only 进度。
                                    eowi_result.yaw_only_progress.begin(),
                                    eowi_result.yaw_only_progress.end());

      ed_->eowi_used_ = true;                                      // 标记本轮使用 EOWI 结果。
      ed_->eowi_inserted_waypoints_ = eowi_result.inserted_waypoints; // 保存 position insert waypoint。
      ed_->eowi_inserted_yaws_ = eowi_result.inserted_yaws;         // 保存 position insert yaw。
      ed_->eowi_inserted_yaw_progress_ = eowi_result.inserted_yaw_progress; // 保存 position insert yaw 进度。
      ed_->eowi_inserted_cluster_ids_ = eowi_result.inserted_cluster_ids; // 保存 position insert cluster id。
      ed_->eowi_yaw_only_yaws_ = eowi_result.yaw_only_yaws;         // 保存 yaw-only yaw。
      ed_->eowi_yaw_only_progress_ = eowi_result.yaw_only_progress; // 保存 yaw-only 进度。
      ed_->eowi_yaw_only_cluster_ids_ = eowi_result.yaw_only_cluster_ids; // 保存 yaw-only cluster id。
      ed_->eowi_merged_path_ = eowi_result.merged_astar_path;       // 保存最终 position path。
      ed_->eowi_base_time_ = eowi_result.base_time;                 // 保存 base duration 估计。
      ed_->eowi_inserted_time_ = eowi_result.inserted_time;         // 保存 EOWI 后 duration 估计。

      const EXPL_RESULT ret = planTrajFromPathAndYawWaypoints(
          pos, vel, acc, yaw, eowi_result.merged_astar_path, next_yaw,
          eowi_yaws_for_traj, eowi_progress_for_traj);              // 用 EOWI 的 path/yaw 约束生成 B-spline。
      if (ret == SUCCEED) {                                        // EOWI 轨迹生成成功。
        const double t = (ros::Time::now() - t1).toSec();           // 统计局部规划耗时。
        ROS_INFO("[EOWI] used pos_insert=%zu, yaw_only=%zu, local planner t=%.4lf",
                 eowi_result.inserted_waypoints.size(),
                 eowi_result.yaw_only_yaws.size(), t);             // 打印本轮 EOWI 类型和耗时。
        return SUCCEED;                                            // EOWI 成功后直接返回，不再走旧 planTrajToView。
      }

      ROS_WARN("[EOWI] EOWI B-spline generation failed; fallback to prepared base_local_path without extra A*."); // EOWI 结果生成轨迹失败。
      ed_->eowi_used_ = false;                                     // fallback 后不把该轮计为有效使用 EOWI。
    }
  }

  if (!try_eowi) {                                                // 如果本轮没有尝试 EOWI。
    clearEOWIVisualization();                                      // 清掉旧的 EOWI RViz marker，避免旧结果误导。
  }

  // EOWI 没启用、没找到点、或 EOWI path 生成失败时，直接用 base_local_path 生成原始单目标轨迹。
  // 这一步不再调用 planTrajToView，因此不会重复 A* 搜 pos->next_pos。
  const EXPL_RESULT fallback_ret = planTrajFromPathAndYawWaypoints(
      pos, vel, acc, yaw, base_local_path, next_yaw, {}, {}); // 空 inserted_yaws 表示使用原始 yaw 插值逻辑。

  if (fallback_ret == FAIL) {                                // 极端情况下，base_local_path 也无法生成 B-spline。
    ROS_ERROR("[EOWI] base local path generation failed; return FAIL without re-calling planTrajToView to avoid duplicate A*."); // 不再 emergency 调旧函数，避免重复 A* 和递归式兜底。
    return FAIL;                                                   // 直接失败，让上层 FSM 按原流程处理。
  }

  const double t = (ros::Time::now() - t1).toSec();           // 统计 fallback 局部规划时间。
  ROS_INFO("[EOWI] fallback base local path, local planner t=%.4lf", t); // 打印 fallback 信息。
  return SUCCEED;                                            // fallback 轨迹生成成功。
}

EXPL_RESULT ExplorationManager::planTrajToView(const Vector3d &pos, const Vector3d &vel,
                                               const Vector3d &acc, const Vector3d &yaw,
                                               const Vector3d &next_pos,
                                               const double &next_yaw) {
  // 保留原始函数名作为兼容入口和紧急 fallback。
  // 现在它不再重复写一大段 A* + yaw 代码，而是复用 searchPathWithAstar、truncatePathByLength、planTrajFromPathAndYawWaypoints。
  if ((pos - next_pos).norm() < 1e-2 && fabs(yaw[0] - next_yaw) < 1e-2) { // 目标和当前状态几乎一样。
    ROS_ERROR("[ExplorationManager] planTrajToView: next_pos and next_yaw are the same as current pos and yaw");
    return FAIL;                                             // 返回失败。
  }

  vector<Vector3d> full_path;                                 // current_pos -> next_pos 的完整 A* path。
  double full_len = 0.0;                                      // 完整 A* path 长度。
  if (!searchPathWithAstar(pos, next_pos, full_path, full_len)) { // 统一 A* 搜索。
    ROS_ERROR("[ExplorationManager] planTrajToView: A* failed.");
    return FAIL;                                             // A* 失败。
  }

  ed_->path_next_goal_ = full_path;                           // 保存完整 path。

  vector<Vector3d> local_path;                                // 本轮优化的局部 path。
  truncatePathByLength(full_path, local_path_max_len_, local_path); // 复用 7m 截断保护。
  if (local_path.size() < 2) {                                // 局部 path 无效。
    ROS_ERROR("[ExplorationManager] planTrajToView: local path invalid.");
    return FAIL;                                             // 返回失败。
  }

  ed_->next_goal_ = local_path.back();                        // 保存本轮 local goal。
  return planTrajFromPathAndYawWaypoints(pos, vel, acc, yaw, local_path, next_yaw, {}, {}); // 生成原始单目标轨迹。
}

int ExplorationManager::updateFrontierStruct(const Eigen::Vector3d &pos, const double current_yaw) {

  auto t1 = ros::Time::now();
  ed_->views_.clear();
  ed_->views1_.clear();
  ed_->views2_.clear();

  // Search frontiers and group them into clusters
  frontier_finder_->searchFrontiers();

  Position update_bbox_min, update_bbox_max;
  frontier_finder_->getUpdateBBox(update_bbox_min, update_bbox_max);
  ed_->update_bbox_min_ = update_bbox_min;
  ed_->update_bbox_max_ = update_bbox_max;

  double frontier_time = (ros::Time::now() - t1).toSec();
  t1 = ros::Time::now();

  // Find viewpoints (x,y,z,yaw) for all clusters; region-aware sorting is done before representative viewpoint output.
  frontier_finder_->computeFrontiersToVisitRegionAware(pos, current_yaw);

  // Retrieve the updated info
  frontier_finder_->getFrontiers(ed_->frontiers_);
  frontier_finder_->getTinyFrontiers(ed_->tiny_frontiers_);
  frontier_finder_->getDormantFrontiers(ed_->dormant_frontiers_);
  frontier_finder_->getFrontierBoxes(ed_->frontier_boxes_);
  frontier_finder_->getFrontierRegionTypes(ed_->frontier_region_types_); // 保存每个 frontier 的区域类型，后续 HGrid/TSP 可复用。
  frontier_finder_->getFrontierRegionScalars(ed_->frontier_point_nums_, ed_->frontier_bbox_diags_); // 保存每个 frontier 的点数和 bbox 尺度。
  frontier_finder_->getFrontierSmallGroupInfo(ed_->frontier_small_group_ids_,
                                              ed_->frontier_small_group_sizes_); // 保存小区域集中探索 group id 和 group size。

  frontier_finder_->getTopViewpointsInfoRegionAware(pos, current_yaw,
                                                    ed_->points_, ed_->yaws_, ed_->averages_); // 输出区域感知代表 viewpoint，保持原始 ed_->points_/ed_->yaws_ 接口。
  for (int i = 0; i < ed_->points_.size(); ++i) {
    ed_->views_.push_back(ed_->points_[i] +
                          2.0 * Vector3d(cos(ed_->yaws_[i]), sin(ed_->yaws_[i]), 0));

    vector<Vector3d> v1, v2;
    frontier_finder_->percep_utils_->setPose(ed_->points_[i], ed_->yaws_[i]);
    frontier_finder_->percep_utils_->getFOV(v1, v2);
    ed_->views1_.insert(ed_->views1_.end(), v1.begin(), v1.end());
    ed_->views2_.insert(ed_->views2_.end(), v2.begin(), v2.end());
  }
  if (ed_->frontiers_.empty()) {
    ROS_WARN("[ExplorationManager] No frontier");
    return 0;
  }

  double view_time = (ros::Time::now() - t1).toSec();
  // t1 = ros::Time::now();

  // double mat_time = (ros::Time::now() - t1).toSec();

  int large_region_num = 0;
  int small_region_num = 0;
  int grouped_small_region_num = 0;
  for (int region_type : ed_->frontier_region_types_) {
    if (region_type == 0) ++large_region_num;
    else if (region_type == 1) ++small_region_num;
    else if (region_type == 2) ++grouped_small_region_num;
  }

  ROS_INFO("[ExplorationManager] Frontier number: %d, dormant frontier number: %d, large=%d, small=%d, small_group=%d",
           ed_->frontiers_.size(), ed_->dormant_frontiers_.size(),
           large_region_num, small_region_num, grouped_small_region_num);

  double total_time = frontier_time + view_time;
  ROS_INFO("[ExplorationManager] Frontier search t: %.2f ms, viewpoint t:  %.2f ms, "
           "frontier update total t: %.2f ms",
           frontier_time * 1000, view_time * 1000, total_time * 1000);
  LOG(INFO) << "[ExplorationManager] Frontier search t: " << frontier_time
            << ", viewpoint t: " << view_time << ", frontier update total t: " << total_time;

  latest_frontier_time_ = total_time;

  ee_->frontier_times_.push_back(total_time);

  return ed_->frontiers_.size();
}

vector<int> ExplorationManager::dijkstra(vector<vector<double>> &graph, int start, int end) {
  int N = graph.size();
  double INF = 1000.0;
  vector<double> dist(N, INF);
  vector<int> prev(N, -1);
  priority_queue<pair<double, int>, vector<pair<double, int>>, greater<pair<double, int>>> pq;
  dist[start] = 0;
  pq.push(make_pair(0, start));
  while (!pq.empty()) {
    int u = pq.top().second;
    pq.pop();
    if (u == end) {
      break;
    }
    for (int v = 0; v < N; v++) {
      if (graph[u][v] < INF && dist[u] + graph[u][v] < dist[v]) {
        dist[v] = dist[u] + graph[u][v];
        prev[v] = u;
        pq.push(make_pair(dist[v], v));
      }
    }
  }
  vector<int> path;
  for (int u = end; u != -1; u = prev[u]) {
    path.push_back(u);
  }
  reverse(path.begin(), path.end());
  return path;
}

void ExplorationManager::refineLocalTourHGrid(
    const Vector3d &cur_pos, const Vector3d &cur_vel, const Vector3d &cur_yaw,
    const Vector3d &next_pos, const vector<vector<Vector3d>> &n_points,
    const vector<vector<double>> &n_yaws, vector<Vector3d> &refined_pts,
    vector<double> &refined_yaws) {
  int dim = 0;
  for (int i = 0; i < n_points.size(); ++i) {
    dim += n_points[i].size();
  }

  dim += 2; // Add current and next position

  vector<vector<double>> cost_matrix(dim, vector<double>(dim, 1000.0));

  vector<Vector3d> n_points_flatten;
  vector<double> n_yaws_flatten;
  vector<int> n_sizes;

  for (int i = 0; i < n_points.size(); ++i) {
    n_points_flatten.insert(n_points_flatten.end(), n_points[i].begin(), n_points[i].end());
    n_yaws_flatten.insert(n_yaws_flatten.end(), n_yaws[i].begin(), n_yaws[i].end());
    n_sizes.push_back(n_points[i].size());
  }

  int cummulative_size = 0;
  for (int i = 0; i < n_points.size(); ++i) {
    if (i == 0) {
      // Current position to first frontier's n_points
      // isAllInf is a failsafe for the case where all costs are inf, which will cause the
      // dijkstra to fail (no path found between two layers)
      bool isAllInf = true;
      for (unsigned int j = 0; j < n_points[i].size(); ++j) {
        vector<Position> tmp_path;
        const double base_cost = PathCostEvaluator::computeCost(
            cur_pos, n_points[i][j], cur_yaw[0], n_yaws[i][j], cur_vel, 0.0, tmp_path);
        // V16 Weighted Refine：路径/yaw/可达性仍只由原始 computeCost 计算一次；
        // 这里仅对原始边权做 layer weight 和候选 rank 轻微偏置，避免出现两套路径公式。
        cost_matrix[0][j + 1] = applyWeightedRefineCost(base_cost, 0, static_cast<int>(j), false);
        if (base_cost < 1000.0)
          isAllInf = false;
        // DISBALED: Cannot go back to current position
        // cost_matrix[j + 1][0] = cost_matrix[0][j + 1];
      }
      if (isAllInf) {
        for (unsigned int j = 0; j < n_points[i].size(); ++j) {
          cost_matrix[0][j + 1] -= 1000.0;
        }
      }
    }

    if (i == n_points.size() - 1) {
      // to next pos, last column of cost mat
      bool isAllInf = true;
      for (unsigned int j = 0; j < n_points[i].size(); ++j) {
        vector<Position> tmp_path;
        const double next_yaw_hint = headingYawForRefine(n_points[i][j], next_pos, n_yaws[i][j]);
        // 原始代码这里把终点 yaw 固定为 0.0，容易让短距离小区域选到 yaw 很不顺的 viewpoint。
        // 这里改成“从当前候选 viewpoint 指向 next_grid_pos 的航向”，让 viewpoint 选择同时考虑下一段连接方向。
        const double base_cost = PathCostEvaluator::computeCostUnknown(
            n_points[i][j], next_pos, n_yaws[i][j], next_yaw_hint,
            Vector3d::Zero(), 0.0, tmp_path);
        cost_matrix[dim - n_points[i].size() - 1 + j][dim - 1] =
            applyWeightedRefineCost(base_cost, static_cast<int>(i), static_cast<int>(j), true);
        if (base_cost < 1000.0)
          isAllInf = false;
      }
      if (isAllInf) {
        for (unsigned int j = 0; j < n_points[i].size(); ++j) {
          cost_matrix[dim - n_points[i].size() - 1 + j][dim - 1] -= 1000.0;
        }
      }

      break;
    }

    int current_points_size = n_points[i].size();
    int next_points_size = n_points[i + 1].size();

    // Current points to next points
    for (int j = 0; j < current_points_size; ++j) {
      bool isAllInf = true;
      for (int k = 0; k < next_points_size; ++k) {
        vector<Position> tmp_path;
        const double base_cost = PathCostEvaluator::computeCostUnknown(
            n_points[i][j], n_points[i + 1][k], n_yaws[i][j], n_yaws[i + 1][k],
            Vector3d::Zero(), 0.0, tmp_path);
        cost_matrix[cummulative_size + j + 1][cummulative_size + current_points_size + k + 1] =
            applyWeightedRefineCost(base_cost, static_cast<int>(i + 1), k, false);
        if (base_cost < 1000.0)
          isAllInf = false;
      }
      if (isAllInf) {
        for (int k = 0; k < next_points_size; ++k) {
          cost_matrix[cummulative_size + j + 1][cummulative_size + current_points_size + k + 1] -=
              1000.0;
        }
      }
    }

    cummulative_size += current_points_size;
  }

  vector<int> path_idx = dijkstra(cost_matrix, 0, dim - 1);

  refined_pts.clear();
  refined_yaws.clear();

  for (int idx : path_idx) {
    if (idx == 0) {
      continue;
      // refined_pts.push_back(cur_pos);
      // refined_yaws.push_back(cur_yaw[0]);
    } else if (idx == dim - 1) {
      continue;
      // refined_pts.push_back(next_pos);
      // refined_yaws.push_back(0.0);
    } else {
      refined_pts.push_back(n_points_flatten[idx - 1]);
      refined_yaws.push_back(n_yaws_flatten[idx - 1]);
    }
  }

  // Extract optimal local tour (for visualization)
  ed_->refined_tour_.push_back(cur_pos);
  // PathCostEvaluator::astar_->lambda_heu_ = 1.0;
  // PathCostEvaluator::astar_->setResolution(0.2);
  for (auto pt : refined_pts) {
    vector<Vector3d> path;
    // if (PathCostEvaluator::searchPath(ed_->refined_tour_.back(), pt, path))
    //   ed_->refined_tour_.insert(ed_->refined_tour_.end(), path.begin(), path.end());
    // else
    ed_->refined_tour_.push_back(pt);
  }

  // 记录 refine 结果。注意：这里只记录最终 dijkstra 路径与候选层尺寸；
  // 代价本身仍由原始 computeCost/computeCostUnknown 计算，Weighted Refine 没有额外跑第二套路径公式。
  writeWeightedRefineCsvRow(static_cast<int>(n_points.size()), dim - 2, n_sizes,
                            path_idx, refined_pts, refined_yaws);
}

void ExplorationManager::solveTSP(const Eigen::MatrixXd &cost_matrix, const TSPConfig &config,
                                        vector<int> &result_indices, double &total_cost) {
  CHECK_EQ(cost_matrix.rows(), cost_matrix.cols()) << "TSP cost matrix must be square";

  ros::Time t1 = ros::Time::now();
  // Write params and cost matrix to problem file
  ofstream prob_file(ep_->tsp_dir_ + "/" + config.problem_name_ + ".tsp");

  // Problem specification part, follow the format of TSPLIB
  string prob_spec = "NAME : " + config.problem_name_ +
                     "\nTYPE : ATSP\nDIMENSION : " + to_string(config.dimension_) +
                     "\nEDGE_WEIGHT_TYPE : "
                     "EXPLICIT\nEDGE_WEIGHT_FORMAT : FULL_MATRIX\nEDGE_WEIGHT_SECTION\n";
  prob_file << prob_spec;

  // Use Asymmetric TSP
  const int scale = 100;
  for (int i = 0; i < config.dimension_; ++i) {
    for (int j = 0; j < config.dimension_; ++j) {
      int int_cost = cost_matrix(i, j) * scale;
      prob_file << int_cost << " ";
    }
    prob_file << "\n";
  }

  prob_file << "EOF";
  prob_file.close();

  // ROS_INFO("[ExplorationManager] TSP problem file time: %.2f ms",
  //          (ros::Time::now() - t1).toSec() * 1000);
  t1 = ros::Time::now();

  // Call LKH TSP solver
  solveTSPLKH((ep_->tsp_dir_ + "/" + config.problem_name_ + ".par").c_str());

  // ROS_INFO("[ExplorationManager] TSP solver time: %.2f ms",
  //          (ros::Time::now() - t1).toSec() * 1000);

  // Read result indices from the tour section of result file
  ifstream fin(ep_->tsp_dir_ + "/" + config.problem_name_ + ".txt");
  string res;
  // Go to tour section
  while (getline(fin, res)) {
    // Read total cost
    if (res.find("COMMENT : Length") != std::string::npos) {
      int cost_res = stoi(res.substr(19));
      total_cost = (double)cost_res / 100.0;
      // ROS_INFO("[ExplorationManager] TSP problem name: %s, total cost: %.2f",
      //          config.problem_name_.c_str(), cost);
      LOG(INFO) << "[ExplorationManager] TSP problem name: " << config.problem_name_
                << ", total cost: " << total_cost;
    }
    if (res.compare("TOUR_SECTION") == 0)
      break;
  }
  // Read indices
  while (getline(fin, res)) {
    int id = stoi(res);

    // Ignore the first state (current state)
    if (id == 1 && config.skip_first_) {
      continue;
    }

    // Ignore the last state (next grid or virtual depot)
    if (id == config.dimension_ && config.skip_last_) {
      break;
    }

    // EOF
    if (id == -1)
      break;

    result_indices.push_back(id - config.result_id_offset_);
  }
  fin.close();
}

void ExplorationManager::initializeHierarchicalGrid(const Vector3d &pos,
                                                          const Vector3d &vel) {
  // New hierarchical grid update
  hierarchical_grid_->updateHierarchicalGridFromVoxelMap(ed_->update_bbox_min_,
                                                         ed_->update_bbox_max_);
  hierarchical_grid_->inputFrontiers(ed_->points_, ed_->yaws_);
  hierarchical_grid_->updateHierarchicalGridFrontierInfo(ed_->update_bbox_min_,
                                                         ed_->update_bbox_max_);

  // Get current position cell id
  int current_cell_id;
  current_cell_id = hierarchical_grid_->getLayerCellId(0, pos);
  // ROS_WARN("[ExplorationManager] Current cell id: %d", current_cell_id);

  // New cost mat computation
  Eigen::MatrixXd cost_matrix2;
  std::map<int, pair<int, int>> cost_mat_id_to_cell_center_id;
  // PathCostEvaluator::astar_->setResolution(1.0);
  planner_manager_->path_finder_->setProfile(Astar::PROFILE::COARSE);
  hierarchical_grid_->calculateCostMatrix2(pos, vel, 0.0, ed_->grid_tour2_, cost_matrix2,
                                           cost_mat_id_to_cell_center_id);
  planner_manager_->path_finder_->setProfile(Astar::PROFILE::DEFAULT);

  // PathCostEvaluator::astar_->setResolution(0.5);

  if (cost_matrix2.rows() < 2) {
    ROS_WARN("[ExplorationManager] Cost matrix size less than 2.");
    return;
  }

  vector<int> indices;
  double cost = 0.0;
  // WAIT_TRIGGER 阶段也使用同一套 Rolling Frontier TSP 组织逻辑，避免等待阶段显示的 grid_tour2_
  // 和真正 PLAN_TRAJ 阶段的 grid_tour2_ 不是同一种排序标准。
  const bool rolling_tsp_ok = buildRollingFrontierTspSequence(
      cost_matrix2, cost_mat_id_to_cell_center_id, indices, cost);
  if (!rolling_tsp_ok) {
    TSPConfig hgrid_tsp_config;
    hgrid_tsp_config.dimension_ = cost_matrix2.rows();
    hgrid_tsp_config.problem_name_ = "coverage_path";
    hgrid_tsp_config.skip_first_ = true;
    hgrid_tsp_config.result_id_offset_ = 1; // get mat id not cell id
    solveTSP(cost_matrix2, hgrid_tsp_config, indices, cost);
  }

  ed_->grid_tour2_.clear();
  ed_->grid_tour2_.push_back(pos);
  ed_->grid_tour2_cell_centers_id_.clear();
  ed_->grid_tour2_cell_centers_id_.push_back(make_pair(-1, -1));

  for (int i = 0; i < indices.size(); ++i) {
    // i is mat id
    pair<int, int> cell_id_center_id_pair = cost_mat_id_to_cell_center_id[indices[i]];
    int cell_id = cell_id_center_id_pair.first;
    int center_id = cell_id_center_id_pair.second;

    // Get center center_id from cell cell_id
    Position center;
    hierarchical_grid_->getLayerCellCenters(0, cell_id, center_id, center);
    ed_->grid_tour2_.push_back(center);
    ed_->grid_tour2_cell_centers_id_.push_back(make_pair(cell_id, center_id));
  }
}

void ExplorationManager::clearExplorationData() {
  ed_->frontier_tour_.clear();
  ed_->n_points_.clear();
  ed_->n_yaws_.clear();
  ed_->refined_ids_.clear();
  ed_->unrefined_points_.clear();
  ed_->refined_points_.clear();
  ed_->refined_views_.clear();

  ed_->refined_views1_.clear();
  ed_->refined_views2_.clear();
  ed_->n_views1_.clear();
  ed_->n_views2_.clear();
  ed_->refined_tour_.clear();
}

template <typename T>
void ExplorationManager::saveCostMatrix(
    const Eigen::Matrix<T, Eigen::Dynamic, Eigen::Dynamic> &mat, const string &filename) {
  ofstream file(filename);
  if (file.is_open()) {
    for (int i = 0; i < mat.rows(); ++i) {
      for (int j = 0; j < mat.cols(); ++j) {
        file << mat(i, j) << ", ";
      }
      file << endl;
    }
    file.close();
  } else {
    ROS_ERROR("[ExplorationManager] Unable to open file: %s", filename.c_str());
  }
}
} // namespace fast_planner 