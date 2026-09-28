#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <iterator>
#include <limits>
#include <sstream>
#include <unordered_set>
#include <utility>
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

using namespace Eigen;

namespace fast_planner {

namespace {
// ================= FU-OR v1.5.2 加权对象路由直接参数区 =================
constexpr double kFUORUnreachableCost = 500.0;    // FU-OR v1.5.2: 无效排序边统一写成 500，与现有 499 可达边界对齐。
constexpr double kFUORCostScaleLimit = 1000000.0; // FU-OR v1.5.2: 写入 LKH 前的有限上界，避免 inf 转整数溢出。
constexpr bool kFUOREnableReachabilityAdmission = false; // FU-OR v1.5.2: false 让所有对象进入全局排序；true 恢复 V1.5.1 可达准入。
constexpr bool kFUOREnableTerminalReturnCost = false;     // FU-OR v1.5.2: true 加入末对象回程项；false 恢复零回程开放 ATSP。
constexpr double kFUORUncertaintyLambda = 0.15;          // FU-OR v1.5.2: 多 Frontier 对象离开边的 UNKNOWN 不确定性增长率。
constexpr double kFUORUncertaintyWeightMax = 1.50;       // FU-OR v1.5.2: 限制 W 上界，防止 UNKNOWN 数量主导全局几何代价。
constexpr double kFUORReturnWeightMu = 0.10;             // FU-OR v1.5.2: UNKNOWN 数量对末端回程系数 H 的衰减速度。
constexpr double kFUORReturnWeightMin = 0.60;            // FU-OR v1.5.2: 限制 H 下界，防止大对象获得接近零的回程代价。
} // namespace

ExplorationManager::ExplorationManager() {}

ExplorationManager::~ExplorationManager() {
  PathCostEvaluator::astar_.reset();
  PathCostEvaluator::caster_.reset();
  PathCostEvaluator::map_server_.reset();
}



bool ExplorationManager::isValidFURHCellId(int cell_id) const {
  // FU-RH: 只检查 level-0 HGrid cell 下标是否有效；该函数不判断 FREE/UNKNOWN/ACTIVE 等额外状态。
  return hierarchical_grid_ && cell_id >= 0 && cell_id < hierarchical_grid_->getLayerNumCells(0);
}

std::string ExplorationManager::summarizeCellIds(const std::vector<int> &cell_ids) const {
  // FU-RH: 使用“|”连接 HGrid cell id，保证该摘要可以安全写入不带引号的 runtime_state.csv 单列。
  std::ostringstream ss;
  for (int i = 0; i < static_cast<int>(cell_ids.size()); ++i) {
    if (i > 0) ss << "|";
    ss << cell_ids[i];
  }
  return ss.str();
}

std::string ExplorationManager::summarizeFURHCandidates(
    const std::vector<FURHFrontierState> &states) const {
  // FU-OR v1.5 单条格式：
  // fid:owner_cell:reachable:motion_cost:support_cells:refresh_age:region_type:
  // viewpoint_index:visible_cells:object_index:mapping_status:filtered_components:
  // filtered_samples:filtered_fallback:subgrid_fallback。
  std::ostringstream ss;
  ss << std::fixed << std::setprecision(3);
  for (int i = 0; i < static_cast<int>(states.size()); ++i) {
    if (i > 0) ss << "|";
    const auto &s = states[i];
    ss << s.frontier_id << ":" << s.owner_cell_id << ":" << (s.reachable ? 1 : 0) << ":";
    if (std::isfinite(s.motion_cost)) ss << s.motion_cost; else ss << -1.0;
    ss << ":" << s.unknown_support_cells.size()
       << ":" << s.refresh_age << ":" << s.region_type << ":" << s.viewpoint_index
       << ":" << s.visible_frontier_cells << ":" << s.territory_index
       << ":" << static_cast<int>(s.mapping_status)
       << ":" << s.filtered_component_count
       << ":" << s.filtered_sample_count
       << ":" << (s.filtered_residual ? 1 : 0)
       << ":" << (s.subgrid_residual ? 1 : 0);
  }
  return ss.str();
}

std::string ExplorationManager::summarizeFURHSupport(
    const std::vector<FURHFrontierState> &states) const {
  // FU-RH: 每条记录格式为 fid:cell&cell&...；用于直接检查 Frontier 与 Unknown HGrid Cell 的空间耦合结果。
  std::ostringstream ss;
  for (int i = 0; i < static_cast<int>(states.size()); ++i) {
    if (i > 0) ss << "|";
    ss << states[i].frontier_id << ":";
    for (int j = 0; j < static_cast<int>(states[i].unknown_support_cells.size()); ++j) {
      if (j > 0) ss << "&";
      ss << states[i].unknown_support_cells[j];
    }
  }
  return ss.str();
}

void ExplorationManager::buildFURHUnknownSupport(
    const std::vector<std::vector<Vector3d>> &support_points,
    std::vector<std::vector<int>> &support_cells) const {
  // FU-RH: 将 FrontierFinder 输出的真实 UNKNOWN voxel 世界坐标转换为稳定的 level-0 HGrid cell USS。
  support_cells.clear();
  support_cells.resize(support_points.size());

  for (int fid = 0; fid < static_cast<int>(support_points.size()); ++fid) {
    std::unordered_set<int> unique_cells;
    for (const auto &point : support_points[fid]) {
      const int cell_id = hierarchical_grid_->getLayerCellId(0, point);
      if (!isValidFURHCellId(cell_id)) continue;
      unique_cells.insert(cell_id);
    }

    support_cells[fid].assign(unique_cells.begin(), unique_cells.end());
    std::sort(support_cells[fid].begin(), support_cells[fid].end());
  }
}

bool ExplorationManager::resolveFURHFrontierState(
    const Vector3d &pos, const Vector3d &vel, const Vector3d &yaw,
    FURHFrontierState &state) const {
  // FU-RH v1.2-light: FrontierFinder 已经完成代表 viewpoint 选择。
  // 此处只计算这一个点的 cost，不调用备用 viewpoint 接口，也不做候选遍历。
  std::vector<Vector3d> path;
  state.motion_cost = PathCostEvaluator::computeCost(
      pos, state.target_pos, yaw[0], state.target_yaw, vel, yaw[1], path);
  state.reachable = std::isfinite(state.motion_cost) && state.motion_cost < 499.0;
  return state.reachable;
}

void ExplorationManager::confirmFURHTargetPublished() {
  // FU-RH: 只有真实 publish 后才把 pending USS 替换为新的 RUC，确保“规划成功”与“实际执行”严格分离。
  if (!furh_pending_.valid) return;

  const std::string old_cells = summarizeCellIds(furh_commitment_.support_cells);
  furh_commitment_.support_cells = furh_pending_.support_cells;
  std::sort(furh_commitment_.support_cells.begin(), furh_commitment_.support_cells.end());
  furh_commitment_.support_cells.erase(
      std::unique(furh_commitment_.support_cells.begin(), furh_commitment_.support_cells.end()),
      furh_commitment_.support_cells.end());
  furh_commitment_.active = !furh_commitment_.support_cells.empty();
  ++furh_commitment_.generation;

  planning_runtime_stats_.pending_valid = 0;
  planning_runtime_stats_.commit_confirmed = 1;
  planning_runtime_stats_.commit_generation = furh_commitment_.generation;
  planning_runtime_stats_.commit_active_after = furh_commitment_.active ? 1 : 0;
  planning_runtime_stats_.commit_cells_after = summarizeCellIds(furh_commitment_.support_cells);
  planning_runtime_stats_.commit_transition =
      old_cells + "->" + planning_runtime_stats_.commit_cells_after;

  furh_pending_ = FURHPendingTarget();
}

void ExplorationManager::discardPendingFURHTarget() {
  // FU-RH: 丢弃未 publish 的目标时保留上一已确认 RUC；这样安全 fallback 不会伪造局部探索连续性。
  if (!furh_pending_.valid) return;
  planning_runtime_stats_.pending_valid = 0;
  planning_runtime_stats_.commit_confirmed = 0;
  planning_runtime_stats_.commit_active_after = furh_commitment_.active ? 1 : 0;
  planning_runtime_stats_.commit_cells_after = summarizeCellIds(furh_commitment_.support_cells);
  planning_runtime_stats_.commit_transition += "|pending_discarded";
  furh_pending_ = FURHPendingTarget();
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

  // FU-OR v1.5.2: The object layer reuses FALCON's installed LKH executable and
  // resource directory.  No HGrid or SOP cost matrix is reused.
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
      "/planning/eowi_markers", 1, true);

  // Refresh RViz: frontier refresh remaining cycles text.
  frontier_refresh_marker_pub_ = nh.advertise<visualization_msgs::MarkerArray>(
      "/planning/frontier_refresh_age", 1, true); // Refresh: 发布每个当前 frontier 的 refresh_age 文本；latched=true 便于后打开 RViz 仍能看到最近一帧。

  // Initialize hierarchical grid
  hierarchical_grid_.reset(new HierarchicalGrid(nh, map_server_));

  // FU-RH: FrontierFinder 继续复用 HGrid cell 高度信息，以保持现有 Region-aware viewpoint 有效性逻辑。
  std::vector<double> cell_heights; // FU-RH: level-0 各 cell 高度数组，只传给 FrontierFinder 现有 viewpoint 模块。
  hierarchical_grid_->getLayerCellHeights(0, cell_heights); // FU-RH: 读取现有 HGrid 高度信息，不修改 HGrid 状态。
  frontier_finder_->setCellHeights(cell_heights); // FU-RH: 保持现有区域感知 viewpoint 行为。

  // FU-OR v1.5.2: Dedicated files prevent object routing from overwriting the
  // original coverage_path TSP/SOP files.
  std::ofstream object_par_file(ep_->tsp_dir_ + "/frontier_object_route.par");
  object_par_file << "PROBLEM_FILE = " << ep_->tsp_dir_
                  << "/frontier_object_route.tsp\n";
  object_par_file << "GAIN23 = NO\n";
  object_par_file << "OUTPUT_TOUR_FILE = " << ep_->tsp_dir_
                  << "/frontier_object_route.txt\n";
  object_par_file << "RUNS = 1\n";
  object_par_file << "SEED = 1\n"; // 同一代价矩阵保持确定性，减少重规划时无意义的目标抖动。
  object_par_file.close();

  ROS_WARN("[FU-OR CONFIG][HARDCODED] version=v1.5.2 reachability_admission=%d terminal_return=%d uncertainty_lambda=%.2f uncertainty_max=%.2f return_mu=%.2f return_min=%.2f transitive_unknown_components=1 singleton_fallback=1 weighted_departure_edges=1 local_global_modes=0 residual_categories=0 virtual_point_default=1 backup_viewpoint=0 retry_delay=0.50",
           kFUOREnableReachabilityAdmission ? 1 : 0, // FU-OR v1.5.2: 启动时明确打印可达性是否参与对象准入。
           kFUOREnableTerminalReturnCost ? 1 : 0,   // FU-OR v1.5.2: 启动时明确打印是否启用末对象回程项。
           kFUORUncertaintyLambda,                  // FU-OR v1.5.2: 打印 W 的增长率，保证实验参数可追溯。
           kFUORUncertaintyWeightMax,               // FU-OR v1.5.2: 打印 W 的上界，保证实验参数可追溯。
           kFUORReturnWeightMu,                     // FU-OR v1.5.2: 打印 H 的衰减率，保证实验参数可追溯。
           kFUORReturnWeightMin);                   // FU-OR v1.5.2: 打印 H 的下界，保证实验参数可追溯。

}


void ExplorationManager::solveTSP(const Eigen::MatrixXd &cost_matrix,
                                  const TSPConfig &config,
                                  vector<int> &result_indices,
                                  double &total_cost) {
  // FU-OR v1.5.2: Keep all file I/O local to the existing FALCON resource
  // directory and use a dedicated problem name.  The first matrix node is the
  // current UAV state; object nodes start at matrix index 1.
  result_indices.clear();
  total_cost = 0.0;
  if (config.dimension_ <= 0 || cost_matrix.rows() != config.dimension_ ||
      cost_matrix.cols() != config.dimension_) {
    ROS_ERROR("[FU-OR] invalid TSP matrix: rows=%d cols=%d dim=%d",
              static_cast<int>(cost_matrix.rows()),
              static_cast<int>(cost_matrix.cols()), config.dimension_);
    return;
  }

  std::ofstream problem_file(ep_->tsp_dir_ + "/" + config.problem_name_ + ".tsp");
  if (!problem_file.is_open()) {
    ROS_ERROR("[FU-OR] cannot create object TSP problem file");
    return;
  }
  problem_file << "NAME : " << config.problem_name_
               << "\nTYPE : ATSP\nDIMENSION : " << config.dimension_
               << "\nEDGE_WEIGHT_TYPE : EXPLICIT\nEDGE_WEIGHT_FORMAT : FULL_MATRIX"
               << "\nEDGE_WEIGHT_SECTION\n";
  constexpr double kScale = 100.0;
  for (int row = 0; row < config.dimension_; ++row) {
    for (int col = 0; col < config.dimension_; ++col) {
      double value = cost_matrix(row, col);
      if (!std::isfinite(value)) value = kFUORCostScaleLimit;
      value = std::max(0.0, std::min(value, kFUORCostScaleLimit));
      problem_file << static_cast<long long>(std::llround(value * kScale)) << " ";
    }
    problem_file << "\n";
  }
  problem_file << "EOF\n";
  problem_file.close();

  solveTSPLKH((ep_->tsp_dir_ + "/" + config.problem_name_ + ".par").c_str());

  std::ifstream tour_file(ep_->tsp_dir_ + "/" + config.problem_name_ + ".txt");
  if (!tour_file.is_open()) {
    ROS_ERROR("[FU-OR] LKH did not produce an object route");
    return;
  }
  std::string line;
  bool in_tour = false;
  std::vector<int> raw_tour;
  while (std::getline(tour_file, line)) {
    if (line.find("COMMENT : Length") != std::string::npos) {
      const std::size_t equal = line.find('=');
      if (equal != std::string::npos) {
        try {
          total_cost = std::stod(line.substr(equal + 1)) / kScale;
        } catch (...) {
          total_cost = 0.0;
        }
      }
    }
    if (line == "TOUR_SECTION") {
      in_tour = true;
      continue;
    }
    if (!in_tour) continue;
    int id = -1;
    try {
      id = std::stoi(line);
    } catch (...) {
      continue;
    }
    if (id == -1) break;
    raw_tour.push_back(id);
  }

  // LKH may print the same cycle starting from any node.  Rotate it around
  // node 1 (the UAV depot) before dropping the depot; otherwise the first
  // object could depend on an arbitrary output-file start position.
  if (raw_tour.empty()) return;
  auto depot = std::find(raw_tour.begin(), raw_tour.end(), 1);
  const int depot_pos = depot == raw_tour.end()
                            ? 0
                            : static_cast<int>(std::distance(raw_tour.begin(), depot));
  for (int step = 0; step < static_cast<int>(raw_tour.size()); ++step) {
    const int id = raw_tour[(depot_pos + step) % raw_tour.size()];
    if (id == 1 && config.skip_first_) continue;
    if (id == config.dimension_ && config.skip_last_) continue;
    const int index = id - config.result_id_offset_;
    if (index >= 0) result_indices.push_back(index);
  }
}

int ExplorationManager::planExploreMotionHGrid(
    const Vector3d &pos, const Vector3d &vel,
    const Vector3d &acc, const Vector3d &yaw) {
  const ros::Time plan_start_time = ros::Time::now(); // FU-RH: 统一统计完整单目标滚动规划耗时。

  clearExplorationData(); // FU-RH: 清理上一轮多目标序列相关的可视化缓存；当前方法每轮只保留一个最终 Frontier target。
  furh_pending_ = FURHPendingTarget(); // FU-RH: 每次新规划先清掉未发布的旧 pending；已确认 RUC 保持不变。
  planning_runtime_stats_ = PlanningRuntimeStats(); // FU-RH: 本轮所有诊断重新计算，防止早退分支携带上一轮数据。
  planning_runtime_stats_.reachability_admission_enabled =
      kFUOREnableReachabilityAdmission ? 1 : 0; // FU-OR v1.5.2: 每个规划快照记录准入开关，避免仅凭启动终端判断实验配置。
  planning_runtime_stats_.terminal_return_enabled =
      kFUOREnableTerminalReturnCost ? 1 : 0; // FU-OR v1.5.2: 每个规划快照记录回程开关，支持同一 CSV 内核验配置。
  planning_runtime_stats_.plan_ros_time = plan_start_time.toSec(); // FU-RH: 保存本轮规划快照时间。
  planning_runtime_stats_.commit_active_before = furh_commitment_.active ? 1 : 0; // FU-RH: 记录规划开始前真实 RUC 状态。
  planning_runtime_stats_.commit_generation = furh_commitment_.generation; // FU-RH: 记录已经真实 publish 的 RUC 代数。
  planning_runtime_stats_.commit_size = static_cast<int>(furh_commitment_.support_cells.size()); // FU-RH: 记录 RUC cell 数量。
  planning_runtime_stats_.commit_cells = summarizeCellIds(furh_commitment_.support_cells); // FU-RH: 记录 RUC cell 摘要。
  planning_runtime_stats_.commit_active_after = planning_runtime_stats_.commit_active_before; // FU-RH: publish 前默认 RUC 不变。
  planning_runtime_stats_.commit_cells_after = planning_runtime_stats_.commit_cells; // FU-RH: publish 前默认 RUC 不变。
  planning_runtime_stats_.commit_transition = planning_runtime_stats_.commit_cells; // FU-RH: 先记录旧 RUC，成功规划后再补 pending。

  if (ed_->frontiers_.empty()) { // FU-RH: FrontierFinder 已确认当前没有有效 frontier，才允许向 FSM 返回探索结束语义。
    planning_runtime_stats_.total_plan_time_ms = (ros::Time::now() - plan_start_time).toSec() * 1000.0; // FU-RH: 早退也记录完整耗时。
    ROS_WARN("[FU-RH] no active frontier remains."); // FU-RH: 明确说明结束原因来自 FrontierFinder，而不是序列规划失败。
    return NO_GRID; // FU-RH: 与 FSM 现有“NO_GRID 时 frontier 必须为空”的一致性检查保持一致。
  }

  if (ed_->points_.empty() || ed_->yaws_.empty() || ed_->averages_.empty()) { // FU-RH: 有 frontier 但代表 viewpoint 数据为空属于接口/可达性异常。
    planning_runtime_stats_.total_plan_time_ms = (ros::Time::now() - plan_start_time).toSec() * 1000.0; // FU-RH: 异常早退也记录耗时。
    ROS_ERROR("[FU-RH] active frontiers exist but representative viewpoint data are empty: frontiers=%zu points=%zu yaws=%zu averages=%zu",
              ed_->frontiers_.size(), ed_->points_.size(), ed_->yaws_.size(), ed_->averages_.size()); // FU-RH: 输出四组尺寸便于定位前端数据错位。
    return FAIL; // FU-RH: 不能把数据异常伪装成探索完成。
  }

  // ========================== Step 1: HGrid 只更新空间分块和 Frontier 映射 ==========================
  ros::Time stage_start = ros::Time::now(); // FU-RH: HGrid 更新计时起点，仅保留原实验统计。
  hierarchical_grid_->updateHierarchicalGridFromVoxelMap(ed_->update_bbox_min_, ed_->update_bbox_max_); // FU-RH: 更新 CCL/HGrid 空间结构，不计算 cost matrix。
  const double hgrid_update_map_time = (ros::Time::now() - stage_start).toSec(); // FU-RH: 记录 HGrid 总更新时间。

  double space_decomp_time = 0.0; // FU-RH: 保留原空间分解实验统计。
  double connectivity_graph_time = 0.0; // FU-RH: 保留 HGrid connectivity graph 的底层更新时间统计，便于分析空间索引开销。
  hierarchical_grid_->getLayerSpaceDecompTime(0, space_decomp_time); // FU-RH: 读取 HGrid 已有统计。
  hierarchical_grid_->getLayerConnectivityGraphTime(0, connectivity_graph_time); // FU-RH: 读取 HGrid 已有统计。
  ee_->space_decomp_times_.push_back(space_decomp_time); // FU-RH: 保持既有实验数据接口。
  ee_->connectivity_graph_times_.push_back(connectivity_graph_time); // FU-RH: 保持既有实验数据接口。
  ROS_INFO("[FU-RH] HGrid update map: total=%.2f ms space=%.2f ms graph=%.2f ms",
           hgrid_update_map_time * 1000.0, space_decomp_time * 1000.0,
           connectivity_graph_time * 1000.0); // FU-RH: 日志只描述 HGrid 空间索引更新时间。

  stage_start = ros::Time::now(); // FU-RH: HGrid frontier 映射计时起点。
  hierarchical_grid_->inputFrontiers(ed_->points_, ed_->yaws_); // FU-RH: 复用现有代表 viewpoint 到 HGrid 的关联，用于底层 cell 信息和调试。
  hierarchical_grid_->updateHierarchicalGridFrontierInfo(ed_->update_bbox_min_, ed_->update_bbox_max_); // FU-RH: 更新 whole-cell frontier 信息，不生成访问序列。
  const double hgrid_frontier_time = (ros::Time::now() - stage_start).toSec(); // FU-RH: 记录 frontier->HGrid 更新耗时。
  ROS_INFO("[FU-RH] HGrid frontier mapping: %.2f ms", hgrid_frontier_time * 1000.0); // FU-RH: 明确该阶段只做映射。

  planning_runtime_stats_.current_cell_id = hierarchical_grid_->getLayerCellId(0, pos); // FU-RH: 记录规划起点 HGrid cell，仅用于分析。

  // ========================== Step 2: Frontier Boundary -> UNKNOWN voxel -> USS ==========================
  stage_start = ros::Time::now(); // FU-RH: USS 构建计时起点。
  std::vector<std::vector<Vector3d>> support_points; // FU-RH: 每个 frontier 边界直接邻接的唯一 UNKNOWN voxel 世界坐标。
  std::vector<int> support_voxel_counts; // FU-RH: 每个 frontier 的唯一 UNKNOWN voxel 数，仅用于 CSV。
  frontier_finder_->getFrontierUnknownSupportPoints(support_points, support_voxel_counts); // FU-RH: 严格使用 FrontierFinder 自身六邻域定义。

  std::vector<std::vector<int>> support_cells; // FU-RH: 每个 frontier 的 Unknown Support Set，以 level-0 HGrid cell 表示。
  buildFURHUnknownSupport(support_points, support_cells); // FU-RH: 将真实 UNKNOWN voxel 映射到稳定 HGrid cell 并去重。
  planning_runtime_stats_.support_time_ms = (ros::Time::now() - stage_start).toSec() * 1000.0; // FU-RH: 记录 USS 构建耗时。

  std::vector<int> refresh_ages; // FU-RH: 当前 frontier refresh_age，只做 tie-break/CSV。
  std::vector<int> region_types; // FU-RH: 当前 Region-aware 类型，只做 CSV/消融。
  std::vector<int> selected_viewpoint_indices; // FU-RH: 当前代表 viewpoint 原始下标，只做诊断。
  std::vector<int> selected_visible_frontier_cells; // FU-RH: 当前代表 viewpoint 已有 visib_num_，只做诊断。
  frontier_finder_->getFrontierRefreshAges(refresh_ages); // FU-RH: 与当前 frontiers_ 顺序对齐。
  frontier_finder_->getFrontierRegionTypes(region_types); // FU-RH: 与当前 frontiers_ 顺序对齐。
  frontier_finder_->getFrontierSelectedViewpointInfo(selected_viewpoint_indices, selected_visible_frontier_cells); // FU-RH: 不重新计算 FOV/raycast。

  const std::size_t frontier_count = ed_->points_.size(); // FU-RH: ed_->points_ 是当前实际可执行 Frontier 代表 viewpoint 数。
  const bool aligned = ed_->yaws_.size() == frontier_count && // FU-RH: yaw 必须与代表 viewpoint 一一对应。
                       ed_->averages_.size() == frontier_count && // FU-RH: frontier average 必须一一对应。
                       support_cells.size() == frontier_count && // FU-RH: USS 必须一一对应。
                       support_voxel_counts.size() == frontier_count && // FU-RH: UNKNOWN voxel 计数必须一一对应。
                       refresh_ages.size() == frontier_count && // FU-RH: Refresh 必须一一对应。
                       region_types.size() == frontier_count && // FU-RH: Region type 必须一一对应。
                       selected_viewpoint_indices.size() == frontier_count && // FU-RH: 代表 viewpoint 下标必须一一对应。
                       selected_visible_frontier_cells.size() == frontier_count; // FU-RH: viewpoint 可见 frontier cells 诊断必须一一对应。
  if (!aligned) { // FU-RH: 任一数组错位都会让 frontier->USS/目标索引产生语义错误，因此禁止继续。
    planning_runtime_stats_.total_plan_time_ms = (ros::Time::now() - plan_start_time).toSec() * 1000.0; // FU-RH: 异常早退也记录耗时。
    ROS_ERROR("[FU-RH] frontier data alignment mismatch: points=%zu yaws=%zu avg=%zu support=%zu vox=%zu refresh=%zu region=%zu vp=%zu vis=%zu",
              ed_->points_.size(), ed_->yaws_.size(), ed_->averages_.size(), support_cells.size(),
              support_voxel_counts.size(), refresh_ages.size(), region_types.size(),
              selected_viewpoint_indices.size(), selected_visible_frontier_cells.size()); // FU-RH: 打印全部长度便于直接定位接口错位。
    return FAIL; // FU-RH: 数据错位属于代码/接口异常，不应伪装成探索结束。
  }

  planning_runtime_stats_.refresh_update_cycle = frontier_finder_->getRefreshUpdateCycle(); // FU-RH: 保存当前真实 refresh cycle。
  planning_runtime_stats_.refresh_keep_cycles = frontier_finder_->getRefreshKeepCycles(); // FU-RH: 保存当前 refresh 生命周期 N。
  planning_runtime_stats_.total_frontier_count = static_cast<int>(frontier_count); // FU-RH: 当前有效 frontier 总数。
  for (const int age : refresh_ages) { // FU-RH: 汇总 Refresh 状态，只用于分析。
    if (age > 0) ++planning_runtime_stats_.refresh_active_frontier_count; // FU-RH: 统计 refresh-active frontier。
    planning_runtime_stats_.max_refresh_age = std::max(planning_runtime_stats_.max_refresh_age, age); // FU-RH: 记录最大 age。
  }

  // ========================== Step 2.5: 每个真实 Frontier refresh 只构建一次 UNKNOWN topology ==========================
  const bool topology_cache_valid =
      furh_topology_cache_cycle_ == planning_runtime_stats_.refresh_update_cycle &&
      furh_topology_cache_.frontier_to_territory.size() == frontier_count;
  if (topology_cache_valid) {
    planning_runtime_stats_.topology_cache_hit = 1;
  } else {
    const ros::Time topology_start = ros::Time::now();
    hierarchical_grid_->buildFrontierUnknownTopology(0, support_points, furh_topology_cache_);
    planning_runtime_stats_.topology_time_ms =
        (ros::Time::now() - topology_start).toSec() * 1000.0;
    furh_topology_cache_cycle_ = planning_runtime_stats_.refresh_update_cycle;
  }
  const FrontierUnknownTopology &unknown_topology = furh_topology_cache_;
  planning_runtime_stats_.territory_count =
      static_cast<int>(unknown_topology.territories.size());

  // ========================== Step 3: 构建每个 Frontier 的当前状态和真实 motion cost ==========================
  stage_start = ros::Time::now(); // FU-RH: current->frontier motion cost 计算计时起点。
  std::vector<FURHFrontierState> states; // FU-RH: 当前周期全部 Frontier 的单目标规划状态。
  states.resize(frontier_count); // FU-RH: 下标与当前 frontier id 严格一致。

  for (int fid = 0; fid < static_cast<int>(frontier_count); ++fid) { // FU-RH: 当前周期逐个构造 Frontier 状态。
    auto &state = states[fid]; // FU-RH: 直接写入与 fid 对齐的状态项。
    state.frontier_id = fid; // FU-RH: 当前周期索引，仅用于本轮数组访问和 deterministic tie-break。
    state.owner_cell_id = hierarchical_grid_->getLayerCellId(0, ed_->averages_[fid]); // FU-RH: 用 frontier 本体 average 而不是 viewpoint 判断空间归属。
    state.target_pos = ed_->points_[fid]; // FU-RH: 初始执行点使用现有 Region-aware/Virtual-attraction 代表 viewpoint。
    state.target_yaw = ed_->yaws_[fid]; // FU-RH: 初始执行 yaw 与代表 viewpoint 对齐。
    state.viewpoint_index = selected_viewpoint_indices[fid]; // FU-RH: 保存代表 viewpoint 在原候选数组中的位置。
    state.visible_frontier_cells = selected_visible_frontier_cells[fid]; // FU-RH: 复用已有可见 frontier cells 数，仅诊断。
    state.unknown_support_cells = support_cells[fid]; // FU-RH: 保存该 frontier 当前 USS。
    state.support_voxel_count = support_voxel_counts[fid]; // FU-RH: 保存 UNKNOWN voxel 数，仅诊断。
    state.refresh_age = refresh_ages[fid]; // FU-RH: 保存 Refresh age，仅 tie-break/CSV。
    state.region_type = region_types[fid]; // FU-RH: 保存已有 Region-aware 类型，仅分析。
    resolveFURHFrontierState(pos, vel, yaw, state); // FU-RH v1.2: 每个 Frontier 只计算一次代表 viewpoint cost。

    if (fid < static_cast<int>(unknown_topology.frontier_to_territory.size())) {
      state.territory_index = unknown_topology.frontier_to_territory[fid];
    }
    if (fid < static_cast<int>(unknown_topology.frontier_mapping_status.size())) {
      state.mapping_status = unknown_topology.frontier_mapping_status[fid];
    }
    if (fid < static_cast<int>(unknown_topology.frontier_filtered_component_counts.size())) {
      state.filtered_component_count =
          unknown_topology.frontier_filtered_component_counts[fid];
    }
    if (fid < static_cast<int>(unknown_topology.frontier_filtered_sample_counts.size())) {
      state.filtered_sample_count =
          unknown_topology.frontier_filtered_sample_counts[fid];
    }
    if (fid < static_cast<int>(unknown_topology.frontier_filtered_touches_cell_boundary.size())) {
      state.filtered_touches_cell_boundary =
          unknown_topology.frontier_filtered_touches_cell_boundary[fid];
    }
    if (fid < static_cast<int>(unknown_topology.frontier_filtered_residual.size())) {
      state.filtered_residual = unknown_topology.frontier_filtered_residual[fid];
    }
    if (fid < static_cast<int>(unknown_topology.frontier_subgrid_residual.size())) {
      state.subgrid_residual = unknown_topology.frontier_subgrid_residual[fid];
    }
    // FU-OR v1.5.2: P/A、active-region overlap 和 residual category 不参与决策；
    // N 只在后续对象层从 UNKNOWN component 读取并计算 W/H，territory_index
    // 仅表示当前快照的 UNKNOWN 连通对象，不建立跨周期对象身份。

    if (state.reachable) ++planning_runtime_stats_.reachable_count; // FU-RH: 统计至少有一个可达 viewpoint 的 frontier。
    if (!state.unknown_support_cells.empty()) ++planning_runtime_stats_.supportful_count; // FU-RH: 统计 USS 非空 frontier。
    else ++planning_runtime_stats_.supportless_count; // FU-RH: 统计 USS 为空 frontier，便于发现地图边界/映射异常。
    if (state.mapping_status == FURHUnknownMappingStatus::EXACT_NODE)
      ++planning_runtime_stats_.mapping_exact_count;
    else if (state.mapping_status == FURHUnknownMappingStatus::NEARBY_NODE)
      ++planning_runtime_stats_.mapping_nearby_count;
    else if (state.mapping_status == FURHUnknownMappingStatus::FILTERED_COMPONENT)
      ++planning_runtime_stats_.mapping_filtered_count;
    if (state.filtered_residual)
      ++planning_runtime_stats_.filtered_residual_count;
    if (state.territory_index < 0)
      ++planning_runtime_stats_.subgrid_residual_count;
  }

  // FU-OR v1.5.2: Residual ledger、active region 和 P/A 类别不进入对象路由；
  // 每个 Frontier 只按 UNKNOWN 连通分量聚合或回退为 singleton，N 仅生成连续权重，
  // 不形成类别、准入门槛或硬优先级。
  if (planning_runtime_stats_.reachable_count == 0) {
    if (furh_last_unreachable_refresh_cycle_ != planning_runtime_stats_.refresh_update_cycle) {
      ++furh_unreachable_refresh_streak_;
      furh_last_unreachable_refresh_cycle_ = planning_runtime_stats_.refresh_update_cycle;
    }
  } else {
    furh_unreachable_refresh_streak_ = 0;
    furh_last_unreachable_refresh_cycle_ = -1;
  }
  planning_runtime_stats_.all_unreachable_refresh_streak = furh_unreachable_refresh_streak_;
  planning_runtime_stats_.cost_time_ms = (ros::Time::now() - stage_start).toSec() * 1000.0; // FU-RH: 记录 O(F) 单目标 motion cost 阶段耗时。

  // ========================== FU-OR v1.5.2: weighted unified object routing ==========================
  stage_start = ros::Time::now();

  // Build one object for every transitive UNKNOWN component that owns at
  // least one frontier.  buildFrontierUnknownTopology() has already grouped
  // F1-U2-U3-...-Up-F2 into one territory/object.
  std::vector<FURHFrontierObject> objects;
  std::vector<int> frontier_to_object(frontier_count, -1);
  for (int component = 0;
       component < static_cast<int>(unknown_topology.territories.size());
       ++component) {
    const auto &members = unknown_topology.territories[component].member_frontiers;
    if (members.empty()) continue;
    FURHFrontierObject object;
    object.object_id = static_cast<int>(objects.size());
    object.unknown_component_id = component;
    object.unknown_node_count = unknown_topology.territories[component].unknown_node_count;
    object.singleton = false;
    for (const int fid : members) {
      if (fid < 0 || fid >= static_cast<int>(frontier_count) ||
          frontier_to_object[fid] >= 0)
        continue;
      object.frontier_ids.push_back(fid);
      frontier_to_object[fid] = object.object_id;
    }
    if (!object.frontier_ids.empty()) objects.push_back(object);
  }

  // Mapping failure must never remove a frontier.  Filtered CCL fragments,
  // sub-cell corner residuals and temporary mapping inconsistencies each form
  // an independent one-frontier object for the current snapshot.
  for (int fid = 0; fid < static_cast<int>(frontier_count); ++fid) {
    if (frontier_to_object[fid] >= 0) continue;
    FURHFrontierObject object;
    object.object_id = static_cast<int>(objects.size());
    object.unknown_component_id = -1;
    object.singleton = true;
    object.frontier_ids.push_back(fid);
    frontier_to_object[fid] = object.object_id;
    objects.push_back(object);
  }

  // FU-OR v1.5.2: 每个对象仍以 current->Frontier 的原始 motion_cost 选择代表；
  // 可达性只由独立开关决定是否参与“对象准入”，W/H 不进入对象内部代表选择。
  std::vector<int> routing_objects; // FU-OR v1.5.2: 保存实际进入本轮全局矩阵的对象；准入关闭时等于全部对象。
  for (auto &object : objects) {
    planning_runtime_stats_.max_object_frontier_count = std::max(
        planning_runtime_stats_.max_object_frontier_count,
        static_cast<int>(object.frontier_ids.size()));
    if (object.singleton)
      ++planning_runtime_stats_.singleton_object_count;
    else
      ++planning_runtime_stats_.connected_object_count;

    for (const int fid : object.frontier_ids) { // FU-OR v1.5.2: 遍历对象内全部真实 Frontier，不查询备用 viewpoint。
      if (kFUOREnableReachabilityAdmission && !states[fid].reachable)
        continue; // FU-OR v1.5.2: 准入开启时严格恢复 V1.5.1，仅可达成员可以成为对象代表。
      const double sortable_cost =
          (std::isfinite(states[fid].motion_cost) && states[fid].motion_cost < 499.0)
              ? states[fid].motion_cost
              : kFUORUnreachableCost; // FU-OR v1.5.2: 准入关闭时保留不可达对象，但仅向排序矩阵写入有限高代价。
      if (object.representative_frontier_id < 0 ||
          sortable_cost + 1e-6 < object.representative_cost ||
          (std::fabs(sortable_cost - object.representative_cost) <= 1e-6 &&
           fid < object.representative_frontier_id)) {
        object.representative_frontier_id = fid;       // FU-OR v1.5.2: 当前快照内代价最小的真实 Frontier 成为对象代表。
        object.representative_cost = sortable_cost;    // FU-OR v1.5.2: 仅保存用于 current->object 矩阵边的有限代价。
        object.representative_reachable = states[fid].reachable; // FU-OR v1.5.2: 保留原始可达性用于 CSV 与执行阶段。
      }
    }

    const int frontier_count_in_object =
        static_cast<int>(object.frontier_ids.size()); // FU-OR v1.5.2: F 只描述当前对象成员数，不形成对象类别或硬优先级。
    if (frontier_count_in_object <= 1) {
      object.uncertainty_weight = 1.0; // FU-OR v1.5.2: 单 Frontier 对象的离开边始终保持实际基础代价。
    } else {
      object.uncertainty_weight = std::min(
          kFUORUncertaintyWeightMax,
          1.0 + kFUORUncertaintyLambda *
                    std::log2(1.0 + static_cast<double>(object.unknown_node_count)));
      // FU-OR v1.5.2: 仅多 Frontier 对象按 UNKNOWN 节点数放大离开边，且通过对数和上界抑制跳变。
    }
    object.return_weight = std::max(
        kFUORReturnWeightMin,
        1.0 /
            (1.0 + kFUORReturnWeightMu *
                       std::log2(1.0 + static_cast<double>(object.unknown_node_count))));
    // FU-OR v1.5.2: H 在 N=0 时等于 1，UNKNOWN 节点越多越小，但不会低于固定下界。

    if (object.representative_frontier_id >= 0) {
      routing_objects.push_back(object.object_id); // FU-OR v1.5.2: 准入关闭时每个非空对象都在这里进入全局排序。
      if (!object.representative_reachable)
        ++planning_runtime_stats_.unreachable_representative_object_count; // FU-OR v1.5.2: 统计进入矩阵的高 current 边对象。
    } else {
      ++planning_runtime_stats_.admission_excluded_object_count; // FU-OR v1.5.2: 仅准入开启且对象无可达成员时会到达这里。
    }
  }
  planning_runtime_stats_.object_count = static_cast<int>(objects.size());
  planning_runtime_stats_.territory_count = planning_runtime_stats_.object_count;
  planning_runtime_stats_.routing_object_count =
      static_cast<int>(routing_objects.size()); // FU-OR v1.5.2: 记录矩阵实际维度，便于分析关闭准入后的计算增量。

  const auto refresh_object_summary = [&]() { // FU-OR v1.5.2: 在回程边计算前后复用同一摘要格式，避免 CSV 字段语义漂移。
    std::ostringstream object_summary;         // FU-OR v1.5.2: 每个对象使用冒号分字段，对象之间使用竖线，不向 CSV 引入额外逗号。
    object_summary << std::fixed << std::setprecision(3); // FU-OR v1.5.2: 浮点字段固定三位，兼顾可读性与日志体积。
    for (int oi = 0; oi < static_cast<int>(objects.size()); ++oi) { // FU-OR v1.5.2: 包含进入和被准入排除的全部对象。
      if (oi > 0) object_summary << "|";       // FU-OR v1.5.2: 竖线仅分隔对象，不改变 CSV 列数。
      const auto &object = objects[oi];         // FU-OR v1.5.2: 只读当前快照对象，不保存跨周期 ID。
      object_summary << object.object_id << ":" << object.unknown_component_id
                     << ":" << object.unknown_node_count
                     << ":" << object.frontier_ids.size()
                     << ":" << (object.singleton ? 1 : 0)
                     << ":" << object.representative_frontier_id << ":";
      if (std::isfinite(object.representative_cost))
        object_summary << object.representative_cost; // FU-OR v1.5.2: 记录 current->representative 的矩阵输入值。
      else
        object_summary << -1.0;                // FU-OR v1.5.2: -1 仅表示准入开启后该对象没有代表，不冒充可达代价。
      object_summary << ":" << (object.representative_reachable ? 1 : 0)
                     << ":" << object.uncertainty_weight
                     << ":" << object.return_weight
                     << ":" << object.raw_return_cost
                     << ":" << object.weighted_return_cost << ":";
      for (int mi = 0; mi < static_cast<int>(object.frontier_ids.size()); ++mi) { // FU-OR v1.5.2: 末字段列出对象成员。
        if (mi > 0) object_summary << "&";      // FU-OR v1.5.2: & 分隔同一对象内 Frontier，不产生 CSV 新列。
        object_summary << object.frontier_ids[mi]; // FU-OR v1.5.2: Frontier ID 只用于当前快照离线复盘。
      }
    }
    planning_runtime_stats_.object_summary = object_summary.str(); // FU-OR v1.5.2: 覆盖为当前最新的对象/权重/回程摘要。
  };
  refresh_object_summary(); // FU-OR v1.5.2: 在任何早退分支之前先保留对象、代表、W 和 H；回程尚未计算时为 -1。
  planning_runtime_stats_.candidate_summary = summarizeFURHCandidates(states);
  planning_runtime_stats_.support_summary = summarizeFURHSupport(states);
  planning_runtime_stats_.decision_time_ms =
      (ros::Time::now() - stage_start).toSec() * 1000.0;

  int selected_fid = -1;
  int selected_object_id = -1;
  int selected_rank = -1;
  // FU-OR: 保存最终一次有效求解的完整对象顺序，供 RViz 绘制
  // current -> object representative -> ...；它只做可视化，不反向影响决策。
  std::vector<int> final_ordered_object_ids;

  // FU-OR v1.5.2: 仅当可达准入开关开启且全部对象被排除时，保留原轻量恢复：
  // 等待第二次真实 Frontier refresh 后，只尝试一个已有代表 viewpoint；
  // 准入关闭时所有非空对象均进入矩阵，因此正常运行不会进入这个分支。
  if (routing_objects.empty()) { // FU-OR v1.5.2: 准入关闭时所有非空对象都会进入；该分支主要保留准入开启时的原恢复行为。
    if (furh_unreachable_refresh_streak_ < 2) {
      planning_runtime_stats_.mode = "OBJECT_ROUTE_WAIT_REFRESH";
      planning_runtime_stats_.total_plan_time_ms =
          (ros::Time::now() - plan_start_time).toSec() * 1000.0;
      ROS_WARN("[FU-OR] no quick-reachable representative; wait for a real Frontier refresh");
      return FAIL;
    }

    int recovery_fid = -1;
    double recovery_distance = std::numeric_limits<double>::infinity();
    for (const auto &state : states) {
      const double distance = (state.target_pos - pos).norm();
      if (distance < recovery_distance) {
        recovery_distance = distance;
        recovery_fid = state.frontier_id;
      }
    }
    if (recovery_fid >= 0) {
      planning_runtime_stats_.representative_recovery_attempted = 1;
      ++planning_runtime_stats_.trajectory_attempts;
      const ros::Time traj_start = ros::Time::now();
      const EXPL_RESULT result = planTrajWithEOWIOrFallback(
          pos, vel, acc, yaw, states[recovery_fid].target_pos,
          states[recovery_fid].target_yaw);
      planning_runtime_stats_.trajectory_time_ms +=
          (ros::Time::now() - traj_start).toSec() * 1000.0;
      if (result == SUCCEED) {
        selected_fid = recovery_fid;
        selected_object_id = frontier_to_object[recovery_fid];
        selected_rank = 1;
        final_ordered_object_ids = {selected_object_id};
        planning_runtime_stats_.object_order = std::to_string(selected_object_id);
        planning_runtime_stats_.representative_recovery_selected = 1;
      } else {
        ++planning_runtime_stats_.trajectory_failures;
      }
    }
  } else {
    // FU-OR v1.5.2: 完整矩阵只服务于当前快照的对象级全局顺序；
    // current->object 使用实际代表代价，object->object 使用“出发对象 W × 基础代价”，
    // object->current 根据回程开关写入 0 或 W×H×基础回程代价。
    const ros::Time matrix_start = ros::Time::now();
    const int route_object_count = static_cast<int>(routing_objects.size()); // FU-OR v1.5.2: 矩阵包含准入规则允许的全部对象。
    Eigen::MatrixXd full_matrix = Eigen::MatrixXd::Constant(
        route_object_count + 1, route_object_count + 1,
        kFUORUnreachableCost); // FU-OR v1.5.2: 未显式赋值的边先设为有限高代价，保证 LKH 输入合法。
    Eigen::MatrixXd raw_matrix = Eigen::MatrixXd::Constant(
        route_object_count + 1, route_object_count + 1,
        kFUORUnreachableCost); // FU-OR v1.5.2: 同步保存未加权基础边；只增加矩阵存储，不增加任何路径搜索。
    full_matrix(0, 0) = 0.0; // FU-OR v1.5.2: 当前无人机节点到自身的对角线代价固定为 0。
    raw_matrix(0, 0) = 0.0;  // FU-OR v1.5.2: 原始矩阵的当前节点对角线同样固定为 0。
    for (int oi = 0; oi < route_object_count; ++oi) {
      const auto &object = objects[routing_objects[oi]]; // FU-OR v1.5.2: 将矩阵下标映射回当前快照对象。
      full_matrix(0, oi + 1) = object.representative_cost; // FU-OR v1.5.2: 进入首对象的边不乘 W，保持 current->representative 实际代价。
      raw_matrix(0, oi + 1) = object.representative_cost; // FU-OR v1.5.2: 起始边本来就不加权，因此 raw 与 full 完全一致。
      full_matrix(oi + 1, 0) = 0.0; // FU-OR v1.5.2: 先按开放路径初始化；启用回程时在 COARSE2 阶段覆盖。
      raw_matrix(oi + 1, 0) = 0.0;  // FU-OR v1.5.2: 回程关闭时 raw 回程也定义为 0，便于直接比较消融实验。
      full_matrix(oi + 1, oi + 1) = 0.0; // FU-OR v1.5.2: 每个对象到自身的对角线代价固定为 0。
      raw_matrix(oi + 1, oi + 1) = 0.0;  // FU-OR v1.5.2: 原始矩阵的对象对角线同样固定为 0。
    }
    // 与 mid 版构造 Frontier 间排序矩阵的做法一致：这里只需要全局顺序
    // 的粗粒度代价，使用 COARSE2 降低 O(K^2) 搜索压力；真实执行轨迹仍走
    // planTrajWithEOWIOrFallback() 的 DEFAULT/MEDIUM 安全规划流程。
    PathCostEvaluator::astar_->setProfile(Astar::PROFILE::COARSE2);
    for (int oi = 0; oi < route_object_count; ++oi) { // FU-OR v1.5.2: 每个对象最多新增一次回程估计，额外复杂度为 O(K)。
      auto &object = objects[routing_objects[oi]]; // FU-OR v1.5.2: 回程结果写回对象，仅供全局矩阵和 CSV 使用。
      object.raw_return_cost = -1.0;              // FU-OR v1.5.2: -1 表示当前配置没有计算基础回程边。
      object.weighted_return_cost = 0.0;          // FU-OR v1.5.2: 回程关闭时矩阵保持零回程开放路径。
      if (!kFUOREnableTerminalReturnCost) {
        full_matrix(oi + 1, 0) = 0.0;             // FU-OR v1.5.2: 开关关闭时严格恢复 V1.5.1 的 object->current 零边。
        raw_matrix(oi + 1, 0) = 0.0;              // FU-OR v1.5.2: 关闭回程后日志中的 raw return 也为 0，不产生隐藏末端项。
        continue;                                 // FU-OR v1.5.2: 不额外运行回程 A*，保证关闭开关时没有隐藏计算开销。
      }

      const int representative_fid = object.representative_frontier_id; // FU-OR v1.5.2: 回程起点与全局对象节点使用同一代表 Frontier。
      std::vector<Vector3d> return_path;           // FU-OR v1.5.2: 仅接收 COARSE2 回程搜索结果，不传入真实轨迹生成器。
      double raw_return_cost = PathCostEvaluator::computeCostUnknown(
          states[representative_fid].target_pos, pos,
          states[representative_fid].target_yaw, yaw[0],
          Vector3d::Zero(), 0.0, return_path);     // FU-OR v1.5.2: 估计 representative->本轮规划起点的排序代价。
      if (!std::isfinite(raw_return_cost) || raw_return_cost >= 499.0) {
        object.raw_return_cost = kFUORUnreachableCost; // FU-OR v1.5.2: 无效回程保持 500，不能被 H<1 错误降低。
        object.weighted_return_cost = kFUORUnreachableCost; // FU-OR v1.5.2: 不可达哨兵不乘 W/H，避免伪装成有效边。
      } else {
        object.raw_return_cost = raw_return_cost; // FU-OR v1.5.2: 保存未加权回程，便于 CSV 区分路径变化和系数变化。
        object.weighted_return_cost = std::min(
            kFUORUnreachableCost - 1e-3,
            object.uncertainty_weight * object.return_weight * raw_return_cost);
        // FU-OR v1.5.2: 仅全局末端边使用 W×H；上限保持在不可达哨兵以下，不改变真实回程或执行轨迹。
      }
      full_matrix(oi + 1, 0) = object.weighted_return_cost; // FU-OR v1.5.2: LKH 周游回到节点 0 时支付末对象回程项。
      raw_matrix(oi + 1, 0) = object.raw_return_cost; // FU-OR v1.5.2: 并行保存未加权回程，供 CSV 解释 H/W 对末对象选择的影响。
    }

    for (int oi = 0; oi < route_object_count; ++oi) {
      const int object_i = routing_objects[oi]; // FU-OR v1.5.2: object_i 是当前矩阵行的出发对象。
      const int fid_i = objects[object_i].representative_frontier_id; // FU-OR v1.5.2: 基础边从出发对象的代表 Frontier 计算。
      for (int oj = oi + 1; oj < route_object_count; ++oj) {
        const int object_j = routing_objects[oj]; // FU-OR v1.5.2: object_j 是同一基础边另一端的对象。
        const int fid_j = objects[object_j].representative_frontier_id; // FU-OR v1.5.2: 两个方向复用同一 COARSE2 基础搜索。
        std::vector<Vector3d> pair_path;          // FU-OR v1.5.2: 路径只用于 computeCostUnknown 输出，不进入真实控制轨迹。
        double pair_cost = PathCostEvaluator::computeCostUnknown(
            states[fid_i].target_pos, states[fid_j].target_pos,
            states[fid_i].target_yaw, states[fid_j].target_yaw,
            Vector3d::Zero(), 0.0, pair_path);    // FU-OR v1.5.2: 保持 V1.5.1 的对象代表基础代价计算方式。
        if (!std::isfinite(pair_cost) || pair_cost >= 499.0) {
          full_matrix(oi + 1, oj + 1) = kFUORUnreachableCost; // FU-OR v1.5.2: i->j 基础边无效时保持 500，不乘 W_i。
          full_matrix(oj + 1, oi + 1) = kFUORUnreachableCost; // FU-OR v1.5.2: j->i 复用相同无效判定，保持原搜索开销。
          raw_matrix(oi + 1, oj + 1) = kFUORUnreachableCost; // FU-OR v1.5.2: 原始矩阵同步保留不可达哨兵，不能记录为普通有效代价。
          raw_matrix(oj + 1, oi + 1) = kFUORUnreachableCost; // FU-OR v1.5.2: 反向原始边沿用 V1.5.1 的同一次基础搜索结果。
        } else {
          raw_matrix(oi + 1, oj + 1) = pair_cost; // FU-OR v1.5.2: 保存 i->j 未加权基础边，不再次调用 PathCostEvaluator。
          raw_matrix(oj + 1, oi + 1) = pair_cost; // FU-OR v1.5.2: 保存 j->i 未加权基础边，与 V1.5.1 对称边定义一致。
          full_matrix(oi + 1, oj + 1) = std::min(
              kFUORUnreachableCost - 1e-3,
              objects[object_i].uncertainty_weight * pair_cost);
          // FU-OR v1.5.2: 只按出发对象 i 的 W_i 放大 i->j；进入对象 j 不使用 j 的系数。
          full_matrix(oj + 1, oi + 1) = std::min(
              kFUORUnreachableCost - 1e-3,
              objects[object_j].uncertainty_weight * pair_cost);
          // FU-OR v1.5.2: 反向边只使用出发对象 j 的 W_j，因此加权矩阵可以非对称。
        }
      }
    }
    PathCostEvaluator::astar_->setProfile(Astar::PROFILE::DEFAULT);
    refresh_object_summary(); // FU-OR v1.5.2: 回程计算完成后刷新摘要，使 CSV 包含每个对象的 raw_return 与 weighted_return。
    planning_runtime_stats_.object_matrix_time_ms =
        (ros::Time::now() - matrix_start).toSec() * 1000.0;

    std::vector<int> active_matrix_objects(route_object_count);
    for (int i = 0; i < route_object_count; ++i) active_matrix_objects[i] = i;
    int route_rank = 0;

    // Re-solve only after every entrance of the first object fails.  Pairwise
    // costs are reused from full_matrix, so failure recovery does not rerun
    // the O(K^2) cost stage.
    while (!active_matrix_objects.empty() && selected_fid < 0) {
      std::vector<int> ordered_matrix_objects;
      if (active_matrix_objects.size() == 1) {
        ordered_matrix_objects.push_back(active_matrix_objects.front());
      } else {
        Eigen::MatrixXd sub_matrix = Eigen::MatrixXd::Zero(
            active_matrix_objects.size() + 1,
            active_matrix_objects.size() + 1);
        for (int row = 0; row < static_cast<int>(active_matrix_objects.size()); ++row) {
          const int full_row = active_matrix_objects[row] + 1;
          sub_matrix(0, row + 1) = full_matrix(0, full_row);
          sub_matrix(row + 1, 0) = full_matrix(full_row, 0); // FU-OR v1.5.2: 失败重排时保留该对象真实的开关化回程边，不能恢复成 0。
          for (int col = 0; col < static_cast<int>(active_matrix_objects.size()); ++col) {
            sub_matrix(row + 1, col + 1) =
                full_matrix(full_row, active_matrix_objects[col] + 1);
          }
        }

        TSPConfig tsp_config;
        tsp_config.dimension_ = static_cast<int>(active_matrix_objects.size()) + 1;
        tsp_config.problem_name_ = "frontier_object_route";
        tsp_config.skip_first_ = true;
        tsp_config.result_id_offset_ = 2;
        std::vector<int> local_order;
        double route_cost = 0.0;
        const ros::Time tsp_start = ros::Time::now();
        solveTSP(sub_matrix, tsp_config, local_order, route_cost);
        planning_runtime_stats_.object_tsp_time_ms +=
            (ros::Time::now() - tsp_start).toSec() * 1000.0;
        for (const int local_index : local_order) {
          if (local_index >= 0 &&
              local_index < static_cast<int>(active_matrix_objects.size()))
            ordered_matrix_objects.push_back(active_matrix_objects[local_index]);
        }
      }

      // Deterministic nearest-current fallback if LKH output is unavailable.
      if (ordered_matrix_objects.empty()) {
        ordered_matrix_objects = active_matrix_objects;
        std::sort(ordered_matrix_objects.begin(), ordered_matrix_objects.end(),
                  [&](int a, int b) {
                    const double ca = full_matrix(0, a + 1);
                    const double cb = full_matrix(0, b + 1);
                    if (std::fabs(ca - cb) > 1e-6) return ca < cb;
                    return a < b;
                  });
      }

      std::ostringstream order_stream;
      final_ordered_object_ids.clear();
      for (int index = 0; index < static_cast<int>(ordered_matrix_objects.size()); ++index) {
        if (index > 0) order_stream << "|";
        const int ordered_object_id =
            objects[routing_objects[ordered_matrix_objects[index]]].object_id; // FU-OR v1.5.2: 把矩阵顺序还原为当前快照对象编号。
        order_stream << ordered_object_id;
        final_ordered_object_ids.push_back(ordered_object_id);
      }
      planning_runtime_stats_.object_order = order_stream.str();

      if (!ordered_matrix_objects.empty()) { // FU-OR v1.5.2: 直接按最终矩阵边复算顺序代价，避免依赖 LKH 文本中的缩放整数。
        const int first_matrix_object = ordered_matrix_objects.front(); // FU-OR v1.5.2: 第一对象承担 current->first 的未加权实际矩阵边。
        const int last_matrix_object = ordered_matrix_objects.back();   // FU-OR v1.5.2: 最后一对象承担开关化的 W×H×return 边。
        planning_runtime_stats_.route_start_cost =
            full_matrix(0, first_matrix_object + 1); // FU-OR v1.5.2: 单独记录起始边，但不对它增加额外权重。
        planning_runtime_stats_.route_raw_transition_cost = 0.0; // FU-OR v1.5.2: 从零累加同一顺序的未加权对象间基础边。
        planning_runtime_stats_.route_transition_cost = 0.0; // FU-OR v1.5.2: 从零累加所有对象间加权离开边。
        std::ostringstream edge_summary; // FU-OR v1.5.2: 逐边日志只复用已有矩阵，不触发新的代价计算。
        edge_summary << std::fixed << std::setprecision(3); // FU-OR v1.5.2: 固定精度控制 runtime_state.csv 的单行长度。
        const int first_object_id =
            objects[routing_objects[first_matrix_object]].object_id; // FU-OR v1.5.2: 将第一矩阵节点还原成当前快照对象编号。
        edge_summary << "S>o" << first_object_id
                     << ":raw=" << raw_matrix(0, first_matrix_object + 1)
                     << ":weighted=" << full_matrix(0, first_matrix_object + 1); // FU-OR v1.5.2: 起始边不加 W，两个值应完全相同。
        for (int index = 0;
             index + 1 < static_cast<int>(ordered_matrix_objects.size());
             ++index) {
          const int source_matrix_object = ordered_matrix_objects[index]; // FU-OR v1.5.2: 当前过渡边的出发矩阵节点。
          const int destination_matrix_object = ordered_matrix_objects[index + 1]; // FU-OR v1.5.2: 当前过渡边的进入矩阵节点。
          const int source_object_id =
              objects[routing_objects[source_matrix_object]].object_id; // FU-OR v1.5.2: 当前过渡边的出发对象编号。
          const int destination_object_id =
              objects[routing_objects[destination_matrix_object]].object_id; // FU-OR v1.5.2: 当前过渡边的进入对象编号。
          const double raw_edge =
              raw_matrix(source_matrix_object + 1,
                         destination_matrix_object + 1); // FU-OR v1.5.2: 读取未加权对象间基础边。
          const double weighted_edge =
              full_matrix(source_matrix_object + 1,
                          destination_matrix_object + 1); // FU-OR v1.5.2: 读取只乘出发对象 W 的排序边。
          planning_runtime_stats_.route_raw_transition_cost += raw_edge; // FU-OR v1.5.2: 累加基础边，供离线量化加权增量。
          planning_runtime_stats_.route_transition_cost +=
              weighted_edge; // FU-OR v1.5.2: 累加实际送入 ATSP 的对象间边。
          // FU-OR v1.5.2: 这里读取的已是 W_source×base_cost；不会修改任何 Frontier 的真实 motion_cost。
          edge_summary << "|o" << source_object_id << ">o" << destination_object_id
                       << ":raw=" << raw_edge
                       << ":W=" << objects[routing_objects[source_matrix_object]].uncertainty_weight
                       << ":weighted=" << weighted_edge; // FU-OR v1.5.2: 每条边只显示出发对象 W，明确进入对象不加权。
        }
        planning_runtime_stats_.route_raw_return_cost =
            raw_matrix(last_matrix_object + 1, 0); // FU-OR v1.5.2: 保存末对象的未加权回程，回程关闭时为 0。
        planning_runtime_stats_.route_return_cost =
            full_matrix(last_matrix_object + 1, 0); // FU-OR v1.5.2: 回程关闭时自然为 0，开启时为 W×H×raw_return。
        planning_runtime_stats_.route_total_cost =
            planning_runtime_stats_.route_start_cost +
            planning_runtime_stats_.route_transition_cost +
            planning_runtime_stats_.route_return_cost; // FU-OR v1.5.2: 对应论文公式 J(pi) 的三个可核验分项之和。
        planning_runtime_stats_.terminal_object_id =
            objects[routing_objects[last_matrix_object]].object_id; // FU-OR v1.5.2: 记录末对象，便于分析遗留区域是否仍被放在顺序尾部。
        const auto &terminal_object =
            objects[routing_objects[last_matrix_object]]; // FU-OR v1.5.2: 末对象系数只用于补全回程边日志，不依赖 object_id 与容器下标相等。
        edge_summary << "|o" << terminal_object.object_id << ">R"
                     << ":raw=" << planning_runtime_stats_.route_raw_return_cost
                     << ":W=" << terminal_object.uncertainty_weight
                     << ":H=" << terminal_object.return_weight
                     << ":weighted=" << planning_runtime_stats_.route_return_cost; // FU-OR v1.5.2: 明确回程边同时使用 W 与 H。
        planning_runtime_stats_.route_edge_summary = edge_summary.str(); // FU-OR v1.5.2: 保存本轮最终顺序的逐边可审计摘要。
      }

      const int first_matrix_object = ordered_matrix_objects.front();
      const int object_id = routing_objects[first_matrix_object]; // FU-OR v1.5.2: 只执行全局顺序当前第一对象；后续对象仅用于联合评价第一目标。
      auto &object = objects[object_id];
      std::vector<int> member_order;
      for (const int fid : object.frontier_ids) {
        if (kFUOREnableReachabilityAdmission && !states[fid].reachable)
          continue; // FU-OR v1.5.2: 准入开启时保持只尝试快速可达成员。
        member_order.push_back(fid); // FU-OR v1.5.2: 准入关闭时也真实尝试高代价成员，用轨迹规划识别 quick-cost 假阴性。
      }
      std::sort(member_order.begin(), member_order.end(), [&](int a, int b) {
        const double cost_a =
            (std::isfinite(states[a].motion_cost) && states[a].motion_cost < 499.0)
                ? states[a].motion_cost
                : kFUORUnreachableCost; // FU-OR v1.5.2: 只为执行尝试排序生成有限比较值，不覆盖 a 的真实 motion_cost。
        const double cost_b =
            (std::isfinite(states[b].motion_cost) && states[b].motion_cost < 499.0)
                ? states[b].motion_cost
                : kFUORUnreachableCost; // FU-OR v1.5.2: 可达成员自然排在 500 高代价成员之前。
        if (std::fabs(cost_a - cost_b) > 1e-6)
          return cost_a < cost_b; // FU-OR v1.5.2: 对象内部真实轨迹尝试仍按 current->Frontier 基础代价升序。
        return a < b;             // FU-OR v1.5.2: 完全同代价时用当前快照 fid 保持确定性，不跨周期保存该 ID。
      });

      for (const int fid : member_order) {
        ++planning_runtime_stats_.trajectory_attempts;
        const ros::Time traj_start = ros::Time::now();
        const EXPL_RESULT result = planTrajWithEOWIOrFallback(
            pos, vel, acc, yaw, states[fid].target_pos, states[fid].target_yaw);
        planning_runtime_stats_.trajectory_time_ms +=
            (ros::Time::now() - traj_start).toSec() * 1000.0;
        if (result == SUCCEED) {
          selected_fid = fid;
          selected_object_id = object_id;
          selected_rank = ++route_rank;
          break;
        }
        ++planning_runtime_stats_.trajectory_failures;
      }

      if (selected_fid < 0) {
        active_matrix_objects.erase(
            std::remove(active_matrix_objects.begin(), active_matrix_objects.end(),
                        first_matrix_object),
            active_matrix_objects.end());
        ++route_rank;
      }
    }
  }

  if (selected_fid < 0 || selected_object_id < 0) {
    planning_runtime_stats_.mode = "NONE";
    planning_runtime_stats_.total_plan_time_ms =
        (ros::Time::now() - plan_start_time).toSec() * 1000.0;
    ROS_WARN("[FU-OR] no object representative produced a valid trajectory: objects=%d singleton=%d attempts=%d",
             planning_runtime_stats_.object_count,
             planning_runtime_stats_.singleton_object_count,
             planning_runtime_stats_.trajectory_attempts);
    return FAIL;
  }

  // Publish exactly one Frontier viewpoint.  Object ids and component ids are
  // current-snapshot metadata only; no target lock or cross-cycle region mode
  // is introduced.
  const FURHFrontierState &selected = states[selected_fid];
  const FURHFrontierObject &selected_object = objects[selected_object_id];
  planning_runtime_stats_.mode = "OBJECT_ROUTING";
  planning_runtime_stats_.target_frontier_id = selected.frontier_id;
  planning_runtime_stats_.target_object_id = selected_object_id;
  planning_runtime_stats_.target_object_frontier_count =
      static_cast<int>(selected_object.frontier_ids.size());
  planning_runtime_stats_.target_object_singleton = selected_object.singleton ? 1 : 0;
  planning_runtime_stats_.target_owner_cell_id = selected.owner_cell_id;
  planning_runtime_stats_.target_rank = selected_rank;
  planning_runtime_stats_.target_motion_cost = selected.motion_cost;
  planning_runtime_stats_.target_score = selected.motion_cost;
  planning_runtime_stats_.target_support_cell_count =
      static_cast<int>(selected.unknown_support_cells.size());
  planning_runtime_stats_.target_support_voxel_count = selected.support_voxel_count;
  planning_runtime_stats_.target_support_cells = summarizeCellIds(selected.unknown_support_cells);
  planning_runtime_stats_.target_refresh_age = selected.refresh_age;
  planning_runtime_stats_.target_region_type = selected.region_type;
  planning_runtime_stats_.target_viewpoint_index = selected.viewpoint_index;
  planning_runtime_stats_.target_visible_frontier_cells = selected.visible_frontier_cells;
  planning_runtime_stats_.target_territory_index = selected_object.unknown_component_id;
  planning_runtime_stats_.target_unknown_node_count = selected_object.unknown_node_count;
  planning_runtime_stats_.target_mapping_status = static_cast<int>(selected.mapping_status);
  planning_runtime_stats_.target_filtered_component_count = selected.filtered_component_count;
  planning_runtime_stats_.target_filtered_sample_count = selected.filtered_sample_count;
  planning_runtime_stats_.target_filtered_residual = selected.filtered_residual ? 1 : 0;
  planning_runtime_stats_.target_x = selected.target_pos.x();
  planning_runtime_stats_.target_y = selected.target_pos.y();
  planning_runtime_stats_.target_z = selected.target_pos.z();
  planning_runtime_stats_.target_yaw = selected.target_yaw;
  planning_runtime_stats_.target_object_uncertainty_weight =
      selected_object.uncertainty_weight; // FU-OR v1.5.2: 记录目标对象作为“出发对象”时使用的 W，不改变 selected.motion_cost。
  planning_runtime_stats_.target_object_return_weight =
      selected_object.return_weight; // FU-OR v1.5.2: 记录目标对象成为全局末端时才使用的 H，不改变真实轨迹。
  planning_runtime_stats_.target_object_raw_return_cost =
      selected_object.raw_return_cost; // FU-OR v1.5.2: 保存目标对象代表的基础回程估计；回程关闭或恢复分支时为 -1。
  planning_runtime_stats_.target_object_weighted_return_cost =
      selected_object.weighted_return_cost; // FU-OR v1.5.2: 保存目标对象的 W×H×return 矩阵项，仅用于离线分析。

  ed_->next_pos_ = selected.target_pos;
  ed_->next_yaw_ = selected.target_yaw;
  // FU-OR 顺序图：第 0 点为当前 UAV；第 1 点强制使用本轮真实成功的
  // Frontier（同对象代表失败时可能是对象内备用入口）；后续点使用各对象代表。
  ed_->frontier_tour_.clear();
  ed_->frontier_tour_.push_back(pos);
  for (const int object_id : final_ordered_object_ids) {
    if (object_id < 0 || object_id >= static_cast<int>(objects.size())) continue;
    if (object_id == selected_object_id) {
      ed_->frontier_tour_.push_back(selected.target_pos);
      continue;
    }
    const int representative_fid = objects[object_id].representative_frontier_id;
    if (representative_fid < 0 || representative_fid >= static_cast<int>(states.size())) continue;
    ed_->frontier_tour_.push_back(states[representative_fid].target_pos);
  }
  // 理论上选中对象一定出现在 final_ordered_object_ids；恢复分支或异常输出时
  // 仍保证 RViz 至少显示 current -> selected target。
  if (ed_->frontier_tour_.size() == 1)
    ed_->frontier_tour_.push_back(selected.target_pos);
  ed_->refined_tour_ = {pos, selected.target_pos};
  ed_->refined_points_ = {selected.target_pos};
  ed_->refined_views_ = {
      selected.target_pos + 2.0 * Vector3d(std::cos(selected.target_yaw),
                                           std::sin(selected.target_yaw), 0.0)};
  ed_->refined_views1_.clear();
  ed_->refined_views2_.clear();
  frontier_finder_->percep_utils_->setPose(selected.target_pos, selected.target_yaw);
  frontier_finder_->percep_utils_->getFOV(ed_->refined_views1_, ed_->refined_views2_);

  furh_pending_.valid = true;
  furh_pending_.support_cells = selected.unknown_support_cells;
  planning_runtime_stats_.pending_valid = 1;
  planning_runtime_stats_.commit_confirmed = 0;
  planning_runtime_stats_.commit_transition =
      planning_runtime_stats_.commit_cells + "->pending:" +
      summarizeCellIds(furh_pending_.support_cells);
  planning_runtime_stats_.total_plan_time_ms =
      (ros::Time::now() - plan_start_time).toSec() * 1000.0;
  ee_->total_times_.push_back(planning_runtime_stats_.total_plan_time_ms / 1000.0);

  ROS_INFO("[FU-OR] target=f%d object=o%d component=%d singleton=%d members=%zu actual_cost=%.3f W=%.3f H=%.3f objects=%d routing=%d terminal=o%d route=%.3f order=%s attempts=%d total=%.2fms",
           selected.frontier_id, selected_object_id,
           selected_object.unknown_component_id,
           selected_object.singleton ? 1 : 0,
           selected_object.frontier_ids.size(), selected.motion_cost, // FU-OR v1.5.2: actual_cost 始终是未加权 Frontier motion_cost。
           selected_object.uncertainty_weight,                       // FU-OR v1.5.2: W 只影响对象离开边的全局排序矩阵。
           selected_object.return_weight,                            // FU-OR v1.5.2: H 只影响启用回程时的末端矩阵边。
           planning_runtime_stats_.object_count,
           planning_runtime_stats_.routing_object_count,
           planning_runtime_stats_.terminal_object_id,
           planning_runtime_stats_.route_total_cost,
           planning_runtime_stats_.object_order.c_str(),
           planning_runtime_stats_.trajectory_attempts,
           planning_runtime_stats_.total_plan_time_ms);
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


// Refresh: RViz 实时显示每个当前 frontier 的剩余 refresh 周期；数字来自 refresh_age_，不是 bool 状态。
// Refresh marker：使用黑色、不透明、较大字号；仅显示 refresh 生命周期，不参与 FU-RH 主评分。
void ExplorationManager::publishFrontierRefreshVisualization()
{
  if (!frontier_refresh_marker_pub_) return; // Refresh: publisher 未初始化时安全返回。

  vector<vector<Vector3d>> clusters;
  vector<int> ages;
  frontier_finder_->getFrontiers(clusters);
  frontier_finder_->getFrontierRefreshAges(ages);

  visualization_msgs::MarkerArray array;
  visualization_msgs::Marker clear;
  clear.header.frame_id = "world";
  clear.action = visualization_msgs::Marker::DELETEALL;
  array.markers.push_back(clear);

  for (int i = 0; i < clusters.size() && i < ages.size(); ++i)
  {
    if (clusters[i].empty()) continue;

    Eigen::Vector3d center(0,0,0);
    for (auto &p : clusters[i]) center += p;
    center /= clusters[i].size();

    visualization_msgs::Marker text;
    text.header.frame_id = "world";
    text.header.stamp = ros::Time::now();
    text.ns = "frontier_refresh_age";
    text.id = i;
    text.type = visualization_msgs::Marker::TEXT_VIEW_FACING;
    text.action = visualization_msgs::Marker::ADD;
    text.pose.position.x = center.x();
    text.pose.position.y = center.y();
    text.pose.position.z = center.z() + 0.5;
    text.pose.orientation.w = 1.0;
    text.scale.z = 1.0; // Refresh: 使用较大字号，保证在 frontier 可视化上方清晰可读。
    text.text = std::to_string(ages[i]); // Refresh: 直接显示剩余 refresh 周期，因此 N=3/5 时应出现 3/5 而非只有 0/1。
    text.color.r = 0.0; // Refresh: 黑色文字。
    text.color.g = 0.0; // Refresh: 黑色文字。
    text.color.b = 0.0; // Refresh: 黑色文字。
    text.color.a = 1.0; // Refresh: 完全不透明，避免 RViz “Marker is fully transparent” 警告。
    array.markers.push_back(text);
  }

  frontier_refresh_marker_pub_.publish(array);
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
    publishEOWIVisualization(eowi_result, base_local_path);              // Refresh: refresh RViz 已在 updateFrontierStruct() 发布，此处只保留 EOWI 自己的可视化。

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
  frontier_finder_->getFrontierRegionTypes(ed_->frontier_region_types_); // 保存每个 frontier 的区域类型，供 FU-RH CSV 与区域消融分析。
  frontier_finder_->getFrontierRegionScalars(ed_->frontier_point_nums_, ed_->frontier_bbox_diags_); // 保存每个 frontier 的点数和 bbox 尺度。
  frontier_finder_->getFrontierSmallGroupInfo(ed_->frontier_small_group_ids_,
                                              ed_->frontier_small_group_sizes_); // 保存小区域集中探索 group id 和 group size。

  frontier_finder_->getTopViewpointsInfoRegionAware(pos, current_yaw,
                                                    ed_->points_, ed_->yaws_, ed_->averages_); // 输出区域感知代表 viewpoint，保持原始 ed_->points_/ed_->yaws_ 接口。
  publishFrontierRefreshVisualization(); // Refresh: 每次 frontier update 后立即刷新 RViz 数字，与 EOWI 是否触发无关。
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



void ExplorationManager::initializeHierarchicalGrid(
    const Vector3d &pos, const Vector3d &vel) {
  // FU-RH: WAIT_TRIGGER 只初始化 HGrid 空间索引与 frontier 映射；本方法不构造未来多目标访问序列。
  (void)vel; // FU-RH: 保留原 public 接口避免 FSM 改签名；空间索引初始化不需要当前速度。
  hierarchical_grid_->updateHierarchicalGridFromVoxelMap(
      ed_->update_bbox_min_, ed_->update_bbox_max_); // FU-RH: 更新 HGrid/CCL 空间结构。
  hierarchical_grid_->inputFrontiers(ed_->points_, ed_->yaws_); // FU-RH: 输入当前代表 viewpoint 以更新 cell-frontier 关系。
  hierarchical_grid_->updateHierarchicalGridFrontierInfo(
      ed_->update_bbox_min_, ed_->update_bbox_max_); // FU-RH: 更新 whole-cell frontier 信息。

  ed_->grid_tour2_.clear(); // FU-RH: 清空遗留的全局序列容器，当前方法不向其中写入规划结果。
  ed_->grid_tour2_cell_centers_id_.clear(); // FU-RH: 清空遗留的 center 序列映射，避免旧数据显示到当前周期。
  ROS_INFO("[FU-RH] HGrid initialized for spatial support only, current_cell=%d",
           hierarchical_grid_->getLayerCellId(0, pos)); // FU-RH: 仅打印当前 cell，确认 HGrid 映射正常。
}



void ExplorationManager::clearExplorationData() {
  // FU-RH: 清理所有上一轮“序列规划/多 viewpoint refine”可视化缓存；当前方法每轮只保留一个最终 Frontier target。
  ed_->frontier_tour_.clear(); // FU-OR: 新规划开始前清除上一快照的对象代表顺序图。
  ed_->grid_tour2_.clear(); // FU-RH: 当前方法不生成 HGrid 多目标序列。
  ed_->grid_tour2_cell_centers_id_.clear(); // FU-RH: 当前方法不维护 center 访问顺序。
  ed_->n_points_.clear(); // FU-RH: 清理遗留的多层 viewpoint 候选容器。
  ed_->n_yaws_.clear(); // FU-RH: 与 n_points_ 同步清空。
  ed_->refined_ids_.clear(); // FU-RH: 不再存在多层 refine frontier id 序列。
  ed_->unrefined_points_.clear(); // FU-RH: 清理遗留的多目标 viewpoint 对比容器。
  ed_->refined_points_.clear(); // FU-RH: 成功选中单目标后只写入一个 target viewpoint。
  ed_->refined_views_.clear(); // FU-RH: 成功选中单目标后只写入一条 target view direction。
  ed_->refined_views1_.clear(); // FU-RH: 清理上一轮 target FOV 第一组线段。
  ed_->refined_views2_.clear(); // FU-RH: 清理上一轮 target FOV 第二组线段。
  ed_->refined_tour_.clear(); // FU-RH: 成功选中单目标后只显示 current->target 两点线。
  ed_->path_next_goal_.clear(); // FU-RH: 局部轨迹函数会写入本轮真实 current->target A* path。
}

} // namespace fast_planner 
