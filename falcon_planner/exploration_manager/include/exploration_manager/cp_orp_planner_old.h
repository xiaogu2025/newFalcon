// #ifndef _CP_ORP_PLANNER_H_
// #define _CP_ORP_PLANNER_H_

// #include <ros/ros.h>
// #include <Eigen/Eigen>
// #include <vector>
// #include <unordered_set>
// #include <algorithm>
// #include <cmath>
// #include <limits>

// namespace fast_planner {

// using Eigen::Vector3d;
// using std::vector;

// struct ORPCandidate {
//   int frontier_id = -1;

//   Vector3d pos = Vector3d::Zero();
//   double yaw = 0.0;

//   bool is_main = false;
//   bool is_residual = false;

//   double base_gain = 0.0;
//   double d_now = 0.0;
//   double d_future = 0.0;
//   double insert_cost = 0.0;
//   double residual_risk = 0.0;
//   double momentum_score = 0.0;
//   double total_score = 0.0;

//   bool reachable = false;
// };

// class CPORPPlanner {
// public:
//   CPORPPlanner() = default;

//   void init(ros::NodeHandle& nh);

//   /**
//    * 核心接口：
//    * 输入 FALCON 原始 SOP 输出的 frontier_ids，
//    * 加入 residual-aware + insert-cost + momentum score 后，
//    * 重新排序 frontier_ids。
//    *
//    * 注意：这里不直接生成轨迹，不绕过 FALCON 原始 refineLocalTourHGrid。
//    */
//   void reorderFrontiersByORP(
//       const Vector3d& cur_pos,
//       double cur_yaw,
//       const Vector3d& cur_vel,
//       double cur_yaw_rate,
//       const vector<Vector3d>& cp_tour,
//       const vector<Vector3d>& frontier_points,
//       const vector<double>& frontier_yaws,
//       const vector<Vector3d>& frontier_averages,
//       const vector<vector<Vector3d>>& frontier_cells,
//       vector<int>& frontier_ids);

//   void updateMomentum(const Vector3d& cur_pos, const Vector3d& selected_goal);

// private:
//   vector<ORPCandidate> buildMainCandidates(
//       const Vector3d& cur_pos,
//       double cur_yaw,
//       const Vector3d& cur_vel,
//       double cur_yaw_rate,
//       const vector<Vector3d>& cp_tour,
//       const vector<Vector3d>& frontier_points,
//       const vector<double>& frontier_yaws,
//       const vector<Vector3d>& frontier_averages,
//       const vector<vector<Vector3d>>& frontier_cells,
//       const vector<int>& frontier_ids) const;

//   vector<ORPCandidate> detectResidualCandidates(
//       const Vector3d& cur_pos,
//       double cur_yaw,
//       const Vector3d& cur_vel,
//       double cur_yaw_rate,
//       const vector<Vector3d>& cp_tour,
//       const vector<Vector3d>& frontier_points,
//       const vector<double>& frontier_yaws,
//       const vector<Vector3d>& frontier_averages,
//       const vector<vector<Vector3d>>& frontier_cells,
//       const std::unordered_set<int>& main_id_set) const;

//   ORPCandidate evaluateCandidate(
//       const Vector3d& cur_pos,
//       double cur_yaw,
//       const Vector3d& cur_vel,
//       double cur_yaw_rate,
//       const vector<Vector3d>& cp_tour,
//       const vector<Vector3d>& frontier_points,
//       const vector<double>& frontier_yaws,
//       const vector<Vector3d>& frontier_averages,
//       const vector<vector<Vector3d>>& frontier_cells,
//       int frontier_id,
//       bool is_main,
//       bool is_residual) const;

//   double computePathCost(
//       const Vector3d& from,
//       const Vector3d& to,
//       double from_yaw,
//       double to_yaw,
//       const Vector3d& cur_vel,
//       double cur_yaw_rate) const;

//   double computeInsertCost(
//       const Vector3d& residual_pos,
//       double residual_yaw,
//       const Vector3d& cur_vel,
//       double cur_yaw_rate,
//       const vector<Vector3d>& cp_tour) const;

//   double computeFutureDistance(
//       const Vector3d& residual_pos,
//       double residual_yaw,
//       const Vector3d& cur_vel,
//       double cur_yaw_rate,
//       const vector<Vector3d>& cp_tour) const;

//   double computeResidualRisk(
//       int frontier_id,
//       double d_future,
//       const vector<vector<Vector3d>>& frontier_cells) const;

//   double computeMomentumScore(
//       const Vector3d& cur_pos,
//       const Vector3d& candidate_pos,
//       const vector<Vector3d>& cp_tour) const;

//   double computeBaseGain(
//       int frontier_id,
//       const vector<vector<Vector3d>>& frontier_cells) const;

//   double estimateYawAlongCP(const vector<Vector3d>& cp_tour, int idx) const;

//   double safeNorm(const Vector3d& v) const {
//     return std::max(1e-6, v.norm());
//   }

// private:
//   bool enable_ = false;
//   bool use_momentum_ = true;
//   bool log_debug_ = true;

//   int top_k_ = 5;
//   int cp_lookahead_num_ = 4;
//   int cp_future_start_ = 3;

//   double d_cp_th_ = 5.0;
//   double d_now_th_ = 20.0;
//   double insert_th_ = 8.0;
//   double size_th_ = 80.0;

//   double w_gain_ = 0.2;
//   double w_residual_ = 1.0;
//   double w_insert_ = 1.0;
//   double w_now_ = 0.2;
//   double w_momentum_ = 0.5;
//   double w_main_bonus_ = 0.2;

//   double momentum_alpha_ = 0.8;
//   bool momentum_initialized_ = false;
//   Vector3d momentum_dir_ = Vector3d::Zero();

//   const double kInfCost_ = 1e6;
// };

// }  // namespace fast_planner

// #endif

#ifndef _CP_ORP_PLANNER_H_
#define _CP_ORP_PLANNER_H_

#include <ros/ros.h>
#include <Eigen/Eigen>

#include <vector>
#include <unordered_set>
#include <unordered_map>
#include <algorithm>
#include <cmath>
#include <limits>
#include <string>

namespace fast_planner {

using Eigen::Vector3d;
using std::vector;

struct ORPCandidate {
  int frontier_id = -1;

  Vector3d pos = Vector3d::Zero();
  double yaw = 0.0;

  bool is_residual = false;
  bool reachable = false;

  double d_now = 0.0;
  double d_future = 0.0;
  double insert_cost = 0.0;
  double residual_risk = 0.0;
  double momentum_score = 0.0;
  double yaw_cost = 0.0;
  double base_gain = 0.0;
  double total_score = 0.0;

  int insert_step = -1;          // residual 最适合插入 CP 的第几段
  bool is_local_residual = false; // 是否是当前局部近距离 residual
};

struct InsertResult {
  double cost = 1e6;
  int best_step = -1;
};

class CPORPPlanner {
public:
  CPORPPlanner() = default;

  void init(ros::NodeHandle& nh);

  /**
   * 新版核心接口：
   * 在 FALCON 构造 SOP cost matrix 之前，把符合条件的 residual frontier
   * 加入 frontier_ids_no_tsp / frontiers_vps。
   *
   * 注意：
   * 1. 不直接改变 next_pos / next_yaw；
   * 2. 不改变 planTrajToView；
   * 3. 不修改飞行速度；
   * 4. residual 进入原始 SOP，由 FALCON 原始逻辑统一排序。
   */
  void augmentFrontiersBeforeSOP(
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
      vector<Vector3d>& frontiers_vps);

  /**
   * 每轮最终 next_pos 确定后调用。
   * 用于更新探索动量，减少下一轮方向突变。
   */
  void updateMomentum(const Vector3d& cur_pos, const Vector3d& selected_goal);

  /**
   * 可选：记录上一轮最终目标，用于 switch commitment。
   */
  void updateSelectedTarget(int frontier_id, const Vector3d& selected_goal);

  /**
   * 每次局部规划开始时调用。
   * 用于统计 freeze 剩余步数，控制下一段时间内是否允许 residual augmentation。
   */
  void onPlanningRoundStart();

  /**
   * 当前是否处于 CP-ORP residual augmentation 冻结期。
   */
  bool isFrozen() const;

  /**
   * 当前 selected_pos 附近的小 residual 修正。
   *
   * 统一处理两种情况：
   * 1. 位置不变，只修 yaw；
   * 2. 在 selected_pos 附近小范围修正 next_pos + next_yaw。
   *
   * 注意：
   * - 不加入 SOP；
   * - 不改变全局 CP；
   * - 不扩大整体探索范围；
   * - 只服务当前 FALCON 已经选出的 selected_pos 附近。
   */
  bool repairYawForNearbyResiduals(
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
      int& repaired_frontier_id);


    
  /**
   * 当前局部小 residual 立即探索。
   *
   * 这个函数不把 residual 加入 frontier_ids_no_tsp，
   * 不参与后续整体 SOP 排序，
   * 而是直接返回一个当前最应该立即处理的小区域 viewpoint。
   */
  bool selectImmediateLocalResidual(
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
      double& selected_yaw);

private:
  ORPCandidate evaluateCandidate(
      const Vector3d& cur_pos,
      double cur_yaw,
      const Vector3d& cur_vel,
      double cur_yaw_rate,
      const vector<Vector3d>& cp_tour,
      const vector<Vector3d>& frontier_points,
      const vector<double>& frontier_yaws,
      const vector<Vector3d>& frontier_averages,
      const vector<vector<Vector3d>>& frontier_cells,
      int frontier_id) const;

  double computePathCost(
      const Vector3d& from,
      const Vector3d& to,
      double from_yaw,
      double to_yaw,
      const Vector3d& cur_vel,
      double cur_yaw_rate) const;

  InsertResult computeInsertCostWithStep(
      const Vector3d& residual_pos,
      double residual_yaw,
      const Vector3d& cur_vel,
      double cur_yaw_rate,
      const vector<Vector3d>& cp_tour) const;

  double yawRepairScore(
      const Vector3d& selected_pos,
      double selected_yaw,
      double candidate_yaw,
      int frontier_id,
      const vector<Vector3d>& frontier_averages,
      const vector<vector<Vector3d>>& frontier_cells) const;

  double clampYawDelta(double base_yaw, double target_yaw, double max_delta) const;

  double computeFutureDistance(
      const Vector3d& residual_pos,
      double residual_yaw,
      const vector<Vector3d>& cp_tour) const;

  double computeResidualRisk(
      int frontier_id,
      double d_future,
      const vector<vector<Vector3d>>& frontier_cells) const;

  double computeClusterSpread(const vector<Vector3d>& cells) const;

  double computeMomentumScore(
      const Vector3d& cur_pos,
      const Vector3d& candidate_pos,
      const vector<Vector3d>& cp_tour) const;

  double computeBaseGain(
      int frontier_id,
      const vector<vector<Vector3d>>& frontier_cells) const;

  double computeYawCost(
      double cur_yaw,
      double candidate_yaw,
      const vector<Vector3d>& cp_tour) const;

  double estimateYawAlongCP(
      const vector<Vector3d>& cp_tour,
      int idx) const;

  double angleDiff(double a, double b) const;

  bool coarseNearCP(
      const Vector3d& p,
      const vector<Vector3d>& cp_tour) const;

  bool isRecentlySelected(int frontier_id) const;

  /**
   * 检查当前 UAV 到候选小区域的直线是否被障碍/未知区域挡住。
   * true  表示直线中间有 OCCUPIED 或 UNKNOWN，候选应舍弃；
   * false 表示直线通透，可以作为局部 residual 候选。
   */
  bool hasLineObstacle(
      const Vector3d& from,
      const Vector3d& to) const;

  /**
   * 判断候选是否属于当前局部就近 residual。
   * 近距离 residual 只允许局部插入，不允许触发大范围重排。
   */
  bool isLocalResidual(
      const Vector3d& cur_pos,
      const Vector3d& candidate_pos) const;


private:
  bool enable_ = false;
  bool use_momentum_ = true;
  bool log_debug_ = true;

  // 是否启用 SOP 前增强。新版应为 true。
  bool use_pre_sop_augment_ = true;

  int cp_lookahead_num_ = 5;
  int cp_future_start_ = 3;
  int max_residual_add_num_ = 2;

  // 粗筛参数
  double d_cp_th_ = 6.0;
  double d_now_th_ = 25.0;
  double insert_th_ = 8.0;
  double size_th_ = 80.0;

  // 硬门控，防止临时反向、突然大 yaw
  double residual_risk_th_ = 0.12;
  double min_momentum_score_ = -0.15;
  double max_yaw_jump_ = 1.57;  // 90 deg

  // 评分权重
  double w_gain_ = 0.05;
  double w_residual_ = 1.2;
  double w_insert_ = 1.0;
  double w_now_ = 0.15;
  double w_momentum_ = 0.25;
  double w_yaw_ = 0.25;
  double w_switch_ = 1.0;

  // 动量
  double momentum_alpha_ = 0.8;
  bool momentum_initialized_ = false;
  Vector3d momentum_dir_ = Vector3d::Zero();

  // commitment / hysteresis
  int last_selected_frontier_id_ = -1;
  Vector3d last_selected_goal_ = Vector3d::Zero();
  ros::Time last_switch_time_;
  double min_switch_interval_ = 1.5;

  const double kInfCost_ = 1e6;
  
  // 当前 FALCON selected_pos 附近的小区域处理半径。
  // 注意：它不是全局搜索半径，也不是 UAV 周围任意触发半径。
  double local_residual_radius_ = 4.0;


  // 是否把 UNKNOWN 也当作遮挡。
  // 对探索任务，建议 true：如果中间是未知，说明直线安全性不确定，也不要把它当作“就近顺路”
  bool los_block_unknown_ = true;

  // 是否启用直线遮挡剔除
  bool use_los_filter_ = true;

  // 当前局部 CP 前几段不允许 residual 重排。
  // 只有 insert_step >= min_global_reorder_step_ 的 residual 才能加入 SOP。
  int min_global_reorder_step_ = 2;

  // 局部规划冻结期间：不做 residual augmentation，只允许 yaw repair。
  int local_no_reorder_steps_ = 2;
  int local_no_reorder_countdown_ = 0;

  // yaw repair 参数
  bool enable_yaw_repair_ = true;
  double yaw_repair_radius_ = 4.0;
  double yaw_repair_max_delta_ = 0.65;     // 约 37 deg
  double yaw_repair_gain_ = 0.7;           // 不一次转满，做平滑微调
  double yaw_repair_min_score_ = 0.15;
  double yaw_repair_size_th_ = 120.0;


  // 当前局部小 residual 是否直接探索
  bool enable_immediate_local_explore_ = true;

  // immediate local residual 的半径。
  // 和 local_residual_radius_ 可以一样，但单独设置更灵活。
  double immediate_local_radius_ = 4.0;

  // immediate local residual 的最大 frontier size。
  // 超过这个大小说明不是“小残留”，不直接插队。
  double immediate_size_th_ = 120.0;

  // 当前 UAV 到 immediate residual viewpoint 的最大可通路径代价。
  double immediate_d_now_th_ = 10.0;

  // immediate residual 的最低分数。
  double immediate_min_score_ = 0.10;

  // immediate residual 允许的最大 yaw 跳变。
  double immediate_max_yaw_jump_ = 1.57;

  // 排序稳定性
  double score_margin_ = 0.15;


};

}  // namespace fast_planner

#endif