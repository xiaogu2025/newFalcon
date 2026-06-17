// #ifndef _CP_ORP_PLANNER_H_
// #define _CP_ORP_PLANNER_H_

// #include <ros/ros.h>
// #include <Eigen/Eigen>

// #include <algorithm>
// #include <cmath>
// #include <limits>
// #include <string>
// #include <unordered_map>
// #include <unordered_set>
// #include <vector>

// namespace fast_planner {

// using Eigen::Vector3d;
// using std::vector;

// /**
//  * 全局后段 residual 的候选结构。
//  * 这部分 residual 可以在 SOP 前加入 frontier_ids_no_tsp。
//  */
// struct ORPCandidate {
//   int frontier_id = -1;

//   Vector3d pos = Vector3d::Zero();
//   double yaw = 0.0;

//   bool is_residual = false;
//   bool reachable = false;

//   double d_now = 0.0;
//   double d_future = 0.0;
//   double insert_cost = 0.0;
//   double residual_risk = 0.0;
//   double momentum_score = 0.0;
//   double yaw_cost = 0.0;
//   double base_gain = 0.0;
//   double total_score = 0.0;

//   // residual 最适合插入 CP 的第几段；-1 表示没有合法插入段。
//   int insert_step = -1;

//   // 是否是当前局部 residual。局部 residual 不进入 SOP，而是交给 LOCAL_PATCH。
//   bool is_local_residual = false;
// };

// /**
//  * CP 插入代价和插入段编号。
//  */
// struct InsertResult {
//   double cost = 1e6;
//   int best_step = -1;
// };

// /**
//  * LOCAL_PATCH 局部补丁目标。
//  * 它是主路径之外的临时小目标，执行完成后必须回到 locked_resume_pos_。
//  */
// struct LocalPatchTarget {
//   int frontier_id = -1;
//   Vector3d pos = Vector3d::Zero();
//   double yaw = 0.0;
//   double score = 0.0;
// };

// class CPORPPlanner {
// public:
//   CPORPPlanner() = default;

//   void init(ros::NodeHandle& nh);

//   /**
//    * 每轮 planExploreMotionHGrid() 开始时调用。
//    * 负责：
//    * 1. 递减 local_no_reorder_countdown_；
//    * 2. 递减 local_patch_cooldown_countdown_；
//    * 3. 清理过期 blacklist。
//    */
//   void onPlanningRoundStart();

//   /**
//    * 当前是否处于 LOCAL_PATCH 或 RESUME_GLOBAL。
//    * exploration_manager.cpp 中如果返回 true，应跳过 augmentFrontiersBeforeSOP()，
//    * 避免局部补丁期间全局 residual 再插入 SOP。
//    */
//   bool isLocalPatchActive() const;

//   /**
//    * 旧创新点 1-3 的保留：
//    * residual risk + CP insert cost + exploration momentum。
//    *
//    * 只处理“全局后段 residual”：
//    * - local residual 直接跳过；
//    * - insert_step >= min_global_reorder_step_ 才能进入 SOP；
//    * - 最多加入 max_residual_add_num_ 个。
//    */
//   void augmentFrontiersBeforeSOP(
//       const Vector3d& cur_pos,
//       double cur_yaw,
//       const Vector3d& cur_vel,
//       double cur_yaw_rate,
//       const vector<Vector3d>& cp_tour,
//       const vector<Vector3d>& frontier_points,
//       const vector<double>& frontier_yaws,
//       const vector<Vector3d>& frontier_averages,
//       const vector<vector<Vector3d>>& frontier_cells,
//       vector<int>& frontier_ids_no_tsp,
//       vector<Vector3d>& frontiers_vps);

//   /**
//    * 新核心逻辑：覆盖路径锁定的局部补丁状态机。
//    *
//    * 输入 global_next_pos/global_next_yaw 是 FALCON 本轮已经算好的主路径目标。
//    * 如果遇到局部小 residual：
//    * 1. 锁定 global_next_pos/global_next_yaw 为 locked_resume target；
//    * 2. 生成 local_patch_queue_；
//    * 3. LOCAL_PATCH 期间输出 patch target；
//    * 4. patch 完成/超时/达到最大步数后，RESUME_GLOBAL 输出 locked_resume target；
//    * 5. 回到 GLOBAL_FOLLOW。
//    *
//    * 返回 true 表示本轮目标被 LOCAL_PATCH/RESUME_GLOBAL 接管；
//    * 返回 false 表示继续使用 FALCON 原始 global_next_pos/global_next_yaw。
//    */
//   bool updateLocalPatchAndGetTarget(
//       const Vector3d& cur_pos,
//       double cur_yaw,
//       const Vector3d& cur_vel,
//       double cur_yaw_rate,
//       const Vector3d& global_next_pos,
//       double global_next_yaw,
//       const vector<Vector3d>& frontier_points,
//       const vector<double>& frontier_yaws,
//       const vector<Vector3d>& frontier_averages,
//       const vector<vector<Vector3d>>& frontier_cells,
//       const vector<int>& current_frontier_ids,
//       Vector3d& patch_pos,
//       double& patch_yaw,
//       int& patch_frontier_id);

//   /**
//    * 局部补丁执行时的 yaw 微调。
//    * 只修 yaw，不改 pos。
//    * 用于边界/角落小 residual 因 yaw 没扫到的情况。
//    */
//   bool repairYawForNearbyResiduals(
//       const Vector3d& cur_pos,
//       double cur_yaw,
//       const Vector3d& selected_pos,
//       double selected_yaw,
//       const vector<Vector3d>& frontier_points,
//       const vector<Vector3d>& frontier_averages,
//       const vector<vector<Vector3d>>& frontier_cells,
//       const vector<int>& current_frontier_ids,
//       double& repaired_yaw,
//       int& repaired_frontier_id);

//   /**
//    * 连续两个最终目标点 yaw 约束。
//    * 默认限制差值不超过 120 deg。
//    */
//   double constrainTargetYawContinuity(double candidate_yaw) const;

//   /** 更新探索动量。 */
//   void updateMomentum(const Vector3d& cur_pos, const Vector3d& selected_goal);

//   /** 记录最终目标，用于主路径恢复、切换判断和 yaw continuity。 */
//   void updateSelectedTarget(
//       int frontier_id,
//       const Vector3d& selected_goal,
//       double selected_yaw);



//   /**
//    * 全局主目标前向视角约束。
//    *
//    * 只用于 FALCON 原始 global next_pos；
//    * 不用于 LOCAL_PATCH / RESUME_GLOBAL 输出的局部补丁目标。
//    *
//    * 返回 true ：目标在当前 yaw 的前向视角范围内，可以作为全局主目标；
//    * 返回 false：目标超过前向视角或位于 yaw 后方，应舍弃。
//    */
//   bool isGlobalTargetAllowedByForwardView(
//       const Vector3d& cur_pos,
//       double cur_yaw,
//       const Vector3d& target_pos) const;

// private:
//   enum class ORPMode {
//     GLOBAL_FOLLOW = 0,
//     LOCAL_PATCH = 1,
//     RESUME_GLOBAL = 2
//   };

// private:
//   // ---------- 全局后段 residual 评估 ----------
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
//       int frontier_id) const;

//   double computePathCost(
//       const Vector3d& from,
//       const Vector3d& to,
//       double from_yaw,
//       double to_yaw,
//       const Vector3d& cur_vel,
//       double cur_yaw_rate) const;

//   InsertResult computeInsertCostWithStep(
//       const Vector3d& residual_pos,
//       double residual_yaw,
//       const Vector3d& cur_vel,
//       double cur_yaw_rate,
//       const vector<Vector3d>& cp_tour) const;

//   double computeFutureDistance(
//       const Vector3d& residual_pos,
//       double residual_yaw,
//       const vector<Vector3d>& cp_tour) const;

//   double computeResidualRisk(
//       int frontier_id,
//       double d_future,
//       const vector<vector<Vector3d>>& frontier_cells) const;

//   double computeClusterSpread(const vector<Vector3d>& cells) const;

//   double computeMomentumScore(
//       const Vector3d& cur_pos,
//       const Vector3d& candidate_pos,
//       const vector<Vector3d>& cp_tour) const;

//   double computeBaseGain(
//       int frontier_id,
//       const vector<vector<Vector3d>>& frontier_cells) const;

//   double computeYawCost(
//       double cur_yaw,
//       double candidate_yaw,
//       const vector<Vector3d>& cp_tour) const;

//   double estimateYawAlongCP(
//       const vector<Vector3d>& cp_tour,
//       int idx) const;

//   // ---------- LOCAL_PATCH ----------
//   bool buildLocalPatchQueue(
//       const Vector3d& cur_pos,
//       double cur_yaw,
//       const Vector3d& cur_vel,
//       double cur_yaw_rate,
//       const Vector3d& global_next_pos,
//       double global_next_yaw,
//       const vector<Vector3d>& frontier_points,
//       const vector<double>& frontier_yaws,
//       const vector<Vector3d>& frontier_averages,
//       const vector<vector<Vector3d>>& frontier_cells,
//       const vector<int>& current_frontier_ids);

//   bool isPatchTargetReached(
//       const Vector3d& cur_pos,
//       const LocalPatchTarget& target) const;

//   void finishLocalPatch(
//       const std::string& reason);

//   bool isPatchBlacklisted(
//       int frontier_id,
//       const Vector3d& pos) const;

//   void addPatchBlacklist(
//       int frontier_id,
//       const Vector3d& pos);

//   void cleanupPatchBlacklist();

//   double pointToSegmentDistanceXY(
//       const Vector3d& p,
//       const Vector3d& a,
//       const Vector3d& b) const;

//   // ---------- 通用 ----------
//   double angleDiff(double a, double b) const;

//   double clampYawDelta(
//       double base_yaw,
//       double target_yaw,
//       double max_delta) const;

//   bool coarseNearCP(
//       const Vector3d& p,
//       const vector<Vector3d>& cp_tour) const;

//   bool isRecentlySelected(int frontier_id) const;

//   bool hasLineObstacle(
//       const Vector3d& from,
//       const Vector3d& to) const;

//   bool isLocalResidual(
//       const Vector3d& cur_pos,
//       const Vector3d& candidate_pos) const;

// private:
//   bool enable_ = false;
//   bool use_momentum_ = true;
//   bool log_debug_ = true;

//   // SOP 前增强开关。只处理全局后段 residual。
//   bool use_pre_sop_augment_ = true;

//   // ---------- 旧创新点 1-3：全局后段 residual ----------
//   int cp_lookahead_num_ = 4;
//   int cp_future_start_ = 3;
//   int max_residual_add_num_ = 2;

//   double d_cp_th_ = 7.0;
//   double d_now_th_ = 22.0;
//   double insert_th_ = 7.0;
//   double size_th_ = 100.0;
//   double residual_risk_th_ = 0.10;

//   int min_global_reorder_step_ = 2;

//   double min_momentum_score_ = 0.0;
//   double max_yaw_jump_ = 1.3;

//   double w_gain_ = 0.05;
//   double w_residual_ = 1.4;
//   double w_insert_ = 1.2;
//   double w_now_ = 0.18;
//   double w_momentum_ = 0.35;
//   double w_yaw_ = 0.30;
//   double w_switch_ = 1.2;

//   double momentum_alpha_ = 0.88;
//   bool momentum_initialized_ = false;
//   Vector3d momentum_dir_ = Vector3d::Zero();

//   // ---------- 切换与锁定 ----------
//   int last_selected_frontier_id_ = -1;
//   Vector3d last_selected_goal_ = Vector3d::Zero();
//   ros::Time last_switch_time_;
//   double min_switch_interval_ = 2.0;

//   int local_no_reorder_steps_ = 2;
//   int local_no_reorder_countdown_ = 0;

//   // ---------- LOCAL_PATCH 核心 ----------
//   bool enable_local_patch_ = true;
//   double local_patch_radius_ = 3.0;
//   double local_patch_path_radius_ = 2.5;
//   double local_patch_size_th_ = 120.0;
//   double local_patch_d_now_th_ = 10.0;
//   double local_patch_reach_radius_ = 1.0;
//   int local_patch_max_targets_ = 3;
//   int local_patch_max_steps_ = 5;
//   double local_patch_max_duration_ = 8.0;
//   int local_patch_cooldown_steps_ = 2;
//   int local_patch_cooldown_countdown_ = 0;

//   // 处理过的局部目标冷却，避免同一小区域反复触发 LOCAL_PATCH。
//   double local_patch_blacklist_duration_ = 5.0;
//   double local_patch_blacklist_radius_ = 1.0;
//   std::unordered_map<int, ros::Time> patch_blacklist_id_;
//   vector<std::pair<Vector3d, ros::Time>> patch_blacklist_pos_;

//   ORPMode mode_ = ORPMode::GLOBAL_FOLLOW;
//   vector<LocalPatchTarget> local_patch_queue_;
//   int local_patch_index_ = 0;
//   int local_patch_step_count_ = 0;
//   ros::Time local_patch_start_time_;

//   Vector3d locked_resume_pos_ = Vector3d::Zero();
//   double locked_resume_yaw_ = 0.0;
//   int locked_resume_frontier_id_ = -1;
//   bool locked_resume_valid_ = false;

//   // ---------- yaw repair / yaw continuity ----------
//   bool enable_yaw_repair_ = true;
//   double yaw_repair_radius_ = 3.0;
//   double yaw_repair_max_delta_ = 0.65;
//   double yaw_repair_gain_ = 0.7;
//   double yaw_repair_min_score_ = 0.15;
//   double yaw_repair_size_th_ = 120.0;

//   bool enable_target_yaw_continuity_ = true;
//   double max_consecutive_target_yaw_diff_ = 2.0943951023931953;  // 120 deg
//   bool last_target_yaw_initialized_ = false;
//   double last_target_yaw_ = 0.0;

//   // ---------- 直线遮挡 ----------
//   bool los_block_unknown_ = true;
//   bool use_los_filter_ = true;

//   // ---------- 排序稳定性 ----------
//   double score_margin_ = 0.15;

//   const double kInfCost_ = 1e6;


//   // ---------- 全局主目标前向视角约束 ----------
//   // 只约束 FALCON global next_pos，不约束 LOCAL_PATCH。
//   bool enable_global_target_forward_constraint_ = true;

//   // 前向视角总宽度，默认 120 deg。
//   // 注意：这里按“总 FOV 120°”处理，即 yaw 左右各 60°。
//   double global_target_forward_fov_ = 2.0943951023931953;

//   // 是否舍弃 yaw 后方目标。
//   // dot(front_dir, target_dir) <= 0 认为在后方。
//   bool reject_global_target_behind_yaw_ = true;


//   // ---------- LOCAL_PATCH adaptive yaw flexibility ----------
//   // 局部 patch 不使用全局前向硬约束，
//   // 但使用弹性 yaw/转角机制，避免普通小残留导致大转角。
//   bool enable_local_patch_adaptive_yaw_ = true;

//   // 优先候选角度：目标方向/视角变化小于该值，直接进入 preferred pool。
//   // 90 deg
//   double local_patch_prefer_angle_ = 1.5707963267948966;

//   // 放宽候选角度：超过 prefer_angle 但小于 relaxed_angle，
//   // 只有 residual 价值高时才进入 relaxed pool。
//   // 150 deg
//   double local_patch_relaxed_angle_ = 2.6179938779914944;

//   // 绝对硬上限：超过该角度基本认为是正后方目标，直接舍弃。
//   // 175 deg
//   double local_patch_hard_angle_ = 3.0543261909900767;

//   // 进入 relaxed pool 所需的最低 residual need。
//   double local_patch_high_need_score_ = 0.30;

//   // yaw/转角惩罚权重。
//   double local_patch_yaw_penalty_ = 0.25;

// };

// }  // namespace fast_planner

// #endif


#ifndef _CP_ORP_PLANNER_H_
#define _CP_ORP_PLANNER_H_

#include <ros/ros.h>
#include <Eigen/Eigen>

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace fast_planner {

using Eigen::Vector3d;
using std::vector;

/**
 * 全局后段 residual 的候选结构。
 * 这部分 residual 可以在 SOP 前加入 frontier_ids_no_tsp。
 */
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

  // residual 最适合插入 CP 的第几段；-1 表示没有合法插入段。
  int insert_step = -1;

  // 是否是当前局部 residual。局部 residual 不进入 SOP，而是交给 LOCAL_PATCH。
  bool is_local_residual = false;
};

/**
 * CP 插入代价和插入段编号。
 */
struct InsertResult {
  double cost = 1e6;
  int best_step = -1;
};

/**
 * LOCAL_PATCH 局部补丁目标。
 * 它是主路径之外的临时小目标，执行完成后必须回到 locked_resume_pos_。
 */
struct LocalPatchTarget {
  int frontier_id = -1;
  Vector3d pos = Vector3d::Zero();
  double yaw = 0.0;
  double score = 0.0;
};

class CPORPPlanner {
public:
  CPORPPlanner() = default;

  void init(ros::NodeHandle& nh);

  /**
   * 每轮 planExploreMotionHGrid() 开始时调用。
   * 负责：
   * 1. 递减 local_no_reorder_countdown_；
   * 2. 清理过期 blacklist。
   */
  void onPlanningRoundStart();

  /**
   * 当前是否处于 LOCAL_PATCH 或 RESUME_GLOBAL。
   * exploration_manager.cpp 中如果返回 true，应跳过 augmentFrontiersBeforeSOP()，
   * 避免局部补丁期间全局 residual 再插入 SOP。
   */
  bool isLocalPatchActive() const;

  /**
   * 旧创新点 1-3 的保留：
   * residual risk + CP insert cost + exploration momentum。
   *
   * 只处理“全局后段 residual”：
   * - local residual 直接跳过；
   * - insert_step >= min_global_reorder_step_ 才能进入 SOP；
   * - 最多加入 max_residual_add_num_ 个。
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
   * 新核心逻辑：覆盖路径锁定的局部补丁状态机。
   *
   * 输入 global_next_pos/global_next_yaw 是 FALCON 本轮已经算好的主路径目标。
   * 如果遇到局部小 residual：
   * 1. 锁定 global_next_pos/global_next_yaw 为 locked_resume target；
   * 2. 生成 local_patch_queue_；
   * 3. LOCAL_PATCH 期间输出 patch target；
   * 4. patch 完成/超时/达到最大步数后，RESUME_GLOBAL 输出 locked_resume target；
   * 5. 回到 GLOBAL_FOLLOW。
   *
   * 返回 true 表示本轮目标被 LOCAL_PATCH/RESUME_GLOBAL 接管；
   * 返回 false 表示继续使用 FALCON 原始 global_next_pos/global_next_yaw。
   */
  bool updateLocalPatchAndGetTarget(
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
      int& patch_frontier_id);

  /**
   * 局部补丁执行时的 yaw 微调。
   * 只修 yaw，不改 pos。
   * 用于边界/角落小 residual 因 yaw 没扫到的情况。
   */
  bool repairYawForNearbyResiduals(
      const Vector3d& cur_pos,
      double cur_yaw,
      const Vector3d& selected_pos,
      double selected_yaw,
      const vector<Vector3d>& frontier_points,
      const vector<Vector3d>& frontier_averages,
      const vector<vector<Vector3d>>& frontier_cells,
      const vector<int>& current_frontier_ids,
      double& repaired_yaw,
      int& repaired_frontier_id);

  /**
   * 连续两个最终目标点 yaw 约束。
   * 默认限制差值不超过 120 deg。
   */
  double constrainTargetYawContinuity(double candidate_yaw) const;

  /** 更新探索动量。 */
  void updateMomentum(const Vector3d& cur_pos, const Vector3d& selected_goal);

  /** 记录最终目标，用于主路径恢复、切换判断和 yaw continuity。 */
  void updateSelectedTarget(
      int frontier_id,
      const Vector3d& selected_goal,
      double selected_yaw);



  /**
   * 全局主目标前向视角约束。
   *
   * 只用于 FALCON 原始 global next_pos；
   * 不用于 LOCAL_PATCH / RESUME_GLOBAL 输出的局部补丁目标。
   *
   * 返回 true ：目标在当前 yaw 的前向视角范围内，可以作为全局主目标；
   * 返回 false：目标超过前向视角或位于 yaw 后方，应舍弃。
   */
  bool isGlobalTargetAllowedByForwardView(
      const Vector3d& cur_pos,
      double cur_yaw,
      const Vector3d& target_pos) const;

private:
  enum class ORPMode {
    GLOBAL_FOLLOW = 0,
    LOCAL_PATCH = 1,
    RESUME_GLOBAL = 2
  };

private:
  // ---------- 全局后段 residual 评估 ----------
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

  // ---------- LOCAL_PATCH ----------
  bool buildLocalPatchQueue(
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
      const vector<int>& current_frontier_ids);

  bool isPatchTargetReached(
      const Vector3d& cur_pos,
      const LocalPatchTarget& target) const;

  void finishLocalPatch(
      const std::string& reason);

  bool isPatchBlacklisted(
      int frontier_id,
      const Vector3d& pos) const;

  void addPatchBlacklist(
      int frontier_id,
      const Vector3d& pos);

  void cleanupPatchBlacklist();

  double pointToSegmentDistanceXY(
      const Vector3d& p,
      const Vector3d& a,
      const Vector3d& b) const;

  // ---------- 通用 ----------
  double angleDiff(double a, double b) const;

  double clampYawDelta(
      double base_yaw,
      double target_yaw,
      double max_delta) const;

  bool coarseNearCP(
      const Vector3d& p,
      const vector<Vector3d>& cp_tour) const;

  bool isRecentlySelected(int frontier_id) const;

  bool hasLineObstacle(
      const Vector3d& from,
      const Vector3d& to) const;

  bool isLocalResidual(
      const Vector3d& cur_pos,
      const Vector3d& candidate_pos) const;

private:
  bool enable_ = false;
  bool use_momentum_ = true;
  bool log_debug_ = true;

  // SOP 前增强开关。只处理全局后段 residual。
  bool use_pre_sop_augment_ = true;

  // ---------- 旧创新点 1-3：全局后段 residual ----------
  int cp_lookahead_num_ = 4;
  int cp_future_start_ = 3;
  int max_residual_add_num_ = 2;

  double d_cp_th_ = 7.0;
  double d_now_th_ = 22.0;
  double insert_th_ = 7.0;
  double size_th_ = 100.0;
  double residual_risk_th_ = 0.10;

  int min_global_reorder_step_ = 2;

  double min_momentum_score_ = 0.0;
  double max_yaw_jump_ = 1.3;

  double w_gain_ = 0.05;
  double w_residual_ = 1.4;
  double w_insert_ = 1.2;
  double w_now_ = 0.18;
  double w_momentum_ = 0.35;
  double w_yaw_ = 0.30;
  double w_switch_ = 1.2;

  double momentum_alpha_ = 0.88;
  bool momentum_initialized_ = false;
  Vector3d momentum_dir_ = Vector3d::Zero();

  // ---------- 切换与锁定 ----------
  int last_selected_frontier_id_ = -1;
  Vector3d last_selected_goal_ = Vector3d::Zero();
  ros::Time last_switch_time_;
  double min_switch_interval_ = 2.0;

  int local_no_reorder_steps_ = 2;
  int local_no_reorder_countdown_ = 0;

  // ---------- LOCAL_PATCH 核心 ----------
  bool enable_local_patch_ = true;
  double local_patch_radius_ = 3.0;
  double local_patch_path_radius_ = 2.5;
  double local_patch_size_th_ = 120.0;
  double local_patch_d_now_th_ = 10.0;
  double local_patch_reach_radius_ = 1.0;
  int local_patch_max_targets_ = 3;
  int local_patch_max_steps_ = 5;
  double local_patch_max_duration_ = 8.0;

  // LOCAL_PATCH 内部连续目标 yaw 差阈值。
  // 如果 patch_i.yaw -> patch_{i+1}.yaw 超过该值，舍弃后一个候选；
  // 同时也要求最后一个 patch yaw 能顺接 locked/global resume yaw。
  // 默认 90 deg。
  double local_patch_max_consecutive_yaw_diff_ = 1.5707963267948966;

  // LOCAL_PATCH 补丁点接回全局主目标的最大代价。
  // 默认 <= 1.5 * local_patch_d_now_th_，小于等于 0 时使用该默认规则。
  double local_patch_resume_cost_th_ = -1.0;

  // 处理过的局部目标冷却，避免同一小区域反复触发 LOCAL_PATCH。
  double local_patch_blacklist_duration_ = 5.0;
  double local_patch_blacklist_radius_ = 1.0;
  std::unordered_map<int, ros::Time> patch_blacklist_id_;
  vector<std::pair<Vector3d, ros::Time>> patch_blacklist_pos_;

  ORPMode mode_ = ORPMode::GLOBAL_FOLLOW;
  vector<LocalPatchTarget> local_patch_queue_;
  int local_patch_index_ = 0;
  int local_patch_step_count_ = 0;
  ros::Time local_patch_start_time_;

  Vector3d locked_resume_pos_ = Vector3d::Zero();
  double locked_resume_yaw_ = 0.0;
  int locked_resume_frontier_id_ = -1;
  bool locked_resume_valid_ = false;

  // ---------- yaw repair / yaw continuity ----------
  bool enable_yaw_repair_ = true;
  double yaw_repair_radius_ = 3.0;
  double yaw_repair_max_delta_ = 0.65;
  double yaw_repair_gain_ = 0.7;
  double yaw_repair_min_score_ = 0.15;
  double yaw_repair_size_th_ = 120.0;

  bool enable_target_yaw_continuity_ = true;
  double max_consecutive_target_yaw_diff_ = 2.0943951023931953;  // 120 deg
  bool last_target_yaw_initialized_ = false;
  double last_target_yaw_ = 0.0;

  // ---------- 直线遮挡 ----------
  bool los_block_unknown_ = true;
  bool use_los_filter_ = true;

  // ---------- 排序稳定性 ----------
  double score_margin_ = 0.15;

  const double kInfCost_ = 1e6;


  // ---------- 全局主目标前向视角约束 ----------
  // 只约束 FALCON global next_pos，不约束 LOCAL_PATCH。
  bool enable_global_target_forward_constraint_ = true;

  // 前向视角总宽度，默认 120 deg。
  // 注意：这里按“总 FOV 120°”处理，即 yaw 左右各 60°。
  double global_target_forward_fov_ = 2.0943951023931953;

  // 是否舍弃 yaw 后方目标。
  // dot(front_dir, target_dir) <= 0 认为在后方。
  bool reject_global_target_behind_yaw_ = true;


  // ---------- LOCAL_PATCH adaptive yaw flexibility ----------
  // 局部 patch 不使用全局前向硬约束，
  // 但使用弹性 yaw/转角机制，避免普通小残留导致大转角。
  bool enable_local_patch_adaptive_yaw_ = true;

  // 优先候选角度：目标方向/视角变化小于该值，直接进入 preferred pool。
  // 90 deg
  double local_patch_prefer_angle_ = 1.5707963267948966;

  // 放宽候选角度：超过 prefer_angle 但小于 relaxed_angle，
  // 只有 residual 价值高时才进入 relaxed pool。
  // 150 deg
  double local_patch_relaxed_angle_ = 2.6179938779914944;

  // 绝对硬上限：超过该角度基本认为是正后方目标，直接舍弃。
  // 175 deg
  double local_patch_hard_angle_ = 3.0543261909900767;

  // 进入 relaxed pool 所需的最低 residual need。
  double local_patch_high_need_score_ = 0.30;

  // yaw/转角惩罚权重。
  double local_patch_yaw_penalty_ = 0.25;

};

}  // namespace fast_planner

#endif