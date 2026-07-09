#ifndef _EXPLORATION_MANAGER_H_
#define _EXPLORATION_MANAGER_H_

#include <limits>
#include <memory>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <vector>

#include <Eigen/Eigen>
#include <glog/logging.h>
#include <ros/ros.h>

#include "exploration_manager/ellipse_opportunity_waypoint_inserter.h"
#include "exploration_preprocessing/frontier_finder.h"
#include "exploration_preprocessing/hierarchical_grid.h"
#include "traj_utils/planning_visualization.h"
#include "voxel_mapping/map_server.h"

using Eigen::Vector3d;
using std::shared_ptr;
using std::string;
using std::unique_ptr;
using std::vector;

namespace fast_planner {
class EDTEnvironment;
class FastPlannerManager;
class FrontierFinder;
class HGrid;

struct ExplorationParam;
struct ExplorationData;
struct ExplorationExpData;

enum EXPL_RESULT { FAIL, SUCCEED, NO_GRID };

class ExplorationManager {
public:
  typedef shared_ptr<ExplorationManager> Ptr;

  ExplorationManager();
  ~ExplorationManager();

  void initialize(ros::NodeHandle &nh);

  int updateFrontierStruct(const Eigen::Vector3d &pos);

  int planExploreMotionHGrid(const Vector3d &pos, const Vector3d &vel, const Vector3d &acc,
                             const Vector3d &yaw);
  EXPL_RESULT planTrajToView(const Vector3d &pos, const Vector3d &vel, const Vector3d &acc,
                             const Vector3d &yaw, const Vector3d &next_pos, const double &next_yaw);

  void initializeHierarchicalGrid(const Vector3d &pos, const Vector3d &vel);

  shared_ptr<ExplorationData> ed_;
  shared_ptr<ExplorationParam> ep_;
  shared_ptr<ExplorationExpData> ee_;

  shared_ptr<FastPlannerManager> planner_manager_;
  shared_ptr<FrontierFinder> frontier_finder_;
  shared_ptr<HierarchicalGrid> hierarchical_grid_;
  shared_ptr<PlanningVisualization> visualization_;

private:
  struct TSPConfig {
    int dimension_;
    string problem_name_;

    bool skip_first_ = false;
    bool skip_last_ = false;
    int result_id_offset_ = 1;
  };

  shared_ptr<EDTEnvironment> edt_environment_;
  voxel_mapping::MapServer::Ptr map_server_;

  // ========================== EOWI 椭圆机会 waypoint 插入模块 ==========================
  // use_eowi_：是否启用 EOWI。默认 true，关闭时仍走公共 base_local_path 轨迹生成底座。
  bool use_eowi_ = true;

  // local_path_max_len_：保留原始 FALCON 的局部轨迹长度保护，默认 7m。
  // 作用：目标很远时，本轮只优化前 7m；如果设为 <=0，则关闭截断并使用完整 A* path。
  double local_path_max_len_ = 0.0;

  // eowi_inserter_：EOWI 前端模块，只负责找机会 waypoint，不直接生成 B-spline。
  std::shared_ptr<EllipseOpportunityWaypointInserter> eowi_inserter_;

  // searchPathWithAstar：统一封装原始 A*，避免 planTrajToView 和 EOWI 重复写 A* 搜索逻辑。
  bool searchPathWithAstar(const Vector3d &from, const Vector3d &to, vector<Vector3d> &path,
                           double &path_len);

  // truncatePathByLength：复用原始 planTrajToView 的“最多执行前 7m”局部路径保护。
  void truncatePathByLength(const vector<Vector3d> &path, double max_len,
                            vector<Vector3d> &truncated_path);

  // planTrajFromPathAndYawWaypoints：给定已经准备好的 A* path 和可选中间 yaw，直接调用原始 B-spline 生成函数。
  EXPL_RESULT planTrajFromPathAndYawWaypoints(const Vector3d &pos, const Vector3d &vel,
                                              const Vector3d &acc, const Vector3d &yaw,
                                              const vector<Vector3d> &path,
                                              const double &goal_yaw,
                                              const vector<double> &inserted_yaws,
                                              const vector<double> &inserted_yaw_progress);

  // planTrajWithEOWIOrFallback：新的局部轨迹入口；EOWI 可产生 position insert 或 yaw-only，失败则复用 base_local_path。
  EXPL_RESULT planTrajWithEOWIOrFallback(const Vector3d &pos, const Vector3d &vel,
                                         const Vector3d &acc, const Vector3d &yaw,
                                         const Vector3d &next_pos, const double &next_yaw);

  // yaw 工具函数：将 yaw 规整到 [-pi, pi)，并计算两个 yaw 的最小差值。
  static double normalizeYawForEOWI(double yaw);
  static double yawDiffForEOWI(double yaw1, double yaw2);
  static double unwrapYawNear(double yaw, double reference);

  // eowi_marker_pub_：EOWI RViz 可视化发布器，只发布调试 marker，不参与规划决策。
  ros::Publisher eowi_marker_pub_;

  // clearEOWIVisualization：清空上一轮 EOWI marker，避免本轮未触发 EOWI 时 RViz 残留旧椭圆。
  void clearEOWIVisualization();

  // publishEOWIVisualization：发布 EOWI 椭圆范围、保留 frontier 区域、候选 viewpoint 和最终 merged path。
  void publishEOWIVisualization(const EllipseOpportunityWaypointInserter::Result &result,
                                const vector<Vector3d> &base_local_path);

  // ========================== v14：Path-Near Frontier Augmented SOP ==========================
  // 设计目标：把“当前位置附近、真实路径插入代价很低”的跨 cell 小 frontier，
  // 在 SOP 代价矩阵构建前纳入 frontier 候选集合，让 SOP 与原始 next-cell frontier 一起排序。
  // 这不是 SOP 结果后处理，也不是强行改 next_pos；它改变的是 SOP 输入节点集合。
  //
  // 原始项目主链路：
  //   TSP/HGrid 给出 next_cell / next_center
  //     -> 取 next_cell/next_center frontier
  //     -> 若 current_cell != next_cell，则 current cell frontier 全部追加
  //     -> 构造 frontier↔frontier、frontier↔CP、CP↔frontier 三类 SOP 代价矩阵
  //     -> solveSOP 排序
  //
  // 本版修改：
  //   1) 保留 next_cell/next_center frontier 作为 primary frontier，仍以 TSP/HGrid 主路线为第一优先级；
  //   2) extra frontier 不再表示“顺手清小 frontier”，而只表示“沿 TSP 前进方向几乎不需要转向/转 yaw 的前向机会 frontier”；
  //   3) 候选 cell 只从 next、next-next 及它们 nearby cells 构造，不主动从 current cell 扫小残留，避免局部 frontier 抢主线；
  //   4) 每个 extra candidate 只做一次 current->frontier 的 PathCostEvaluator::computeCost，回接 raw_next_grid_pos 只用几何估计；
  //   5) 通过 forward progress、lateral offset、move yaw error、view yaw error 四个门限强制保证“继续往前走”；
  //   6) 只保留 top1 extra frontier，滚动重规划下一轮还能继续选，避免一次规划里 extra frontier 淹没 SOP；
  //   7) extra frontier 进入 SOP 后使用 target-dependent penalty：只有“进入 extra frontier”才加惩罚，离开 extra 回到 CP 不加惩罚。

  struct PathNearFrontierCandidate {
    int frontier_id = -1;                  // frontier 在 ed_->points_ / ed_->yaws_ 中的全局编号。
    int source_cell_id = -1;               // 该 frontier 所属的 HGrid cell；本版主要允许 next/next-next 前向 corridor。
    Vector3d viewpoint = Vector3d::Zero(); // 该 frontier 的代表 viewpoint，即 ed_->points_[frontier_id]。
    double first_hop_cost = 0.0;           // C_in：current_pos -> frontier viewpoint 的唯一真实 A* 运动代价。
    double rejoin_cost = 0.0;              // C_out_est：frontier viewpoint -> raw next guide 的几何估计，不再额外跑 A*。
    double insert_delta = 0.0;             // Δ_est = C_in + w_rejoin*C_out_est - C_base，用作轻量顺路估计。
    double forward_progress = 0.0;         // frontier 在 TSP 前进方向上的投影距离；必须为正，防止回头。
    double lateral_offset = 0.0;           // frontier 到 TSP 前进射线的横向偏移；太大说明需要横摆/硬转。
    double move_yaw_error = 0.0;           // current->frontier 运动方向与 TSP 前进方向的 yaw 差。
    double view_yaw_error = 0.0;           // frontier 观测 yaw 与当前/前进 yaw 的最小 yaw 差；太大说明需要额外转头。
    double sop_entry_penalty = 0.0;        // extra frontier 作为 SOP 目标被“进入”时额外支付的动态惩罚。
    double selection_score = 0.0;          // topK 排序分数：越小越像“继续往前走顺便看”。
  };

  struct PathNearFrontierPoolStats {
    double ros_time = 0.0;                 // 本轮统计时间戳。
    int current_cell_id = -1;              // 当前 UAV 所在 HGrid cell。
    int next_cell_id = -1;                 // TSP/HGrid 给出的 next cell。
    int next_next_cell_id = -1;            // TSP/HGrid 给出的 next-next cell；没有则为 -1。
    int corridor_cell_count = 0;           // next/next-next 及 nearby cells 去重后的候选 cell 数量；不主动加入 current cell。
    int primary_count = 0;                 // next cell/next center 已提供的 primary frontier 数量。
    int scanned_count = 0;                 // 在候选 corridor cells 中扫描到的 frontier 总数。
    int accepted_count = 0;                // 通过路径插入代价筛选的 extra frontier 数量。
    int kept_count = 0;                    // topK 后保留的 extra frontier 数量。
    int appended_count = 0;                // 去重后真正追加进 SOP frontier_ids 的数量。
    int duplicate_reject_count = 0;        // 因已经在 primary 或已扫描集合中而拒绝。
    int invalid_reject_count = 0;          // frontier id 越界等数据异常。
    int unreachable_in_reject_count = 0;   // current -> frontier 不可达。
    int unreachable_out_reject_count = 0;  // 兼容旧日志字段；本版不再跑 frontier->raw next 第二次 A*，通常为 0。
    int first_hop_reject_count = 0;        // C_in 绝对值过大，说明它不是低代价前向机会点。
    int insert_abs_reject_count = 0;       // Δ_est 绝对值过大，说明即使用几何回接估计也会明显拖慢主线。
    int insert_relative_reject_count = 0;  // 保留兼容字段：本版不再用 primary Δ_insert 做主要筛选，通常为 0。
    int current_cell_reject_count = 0;     // 候选来自 current cell 时拒绝，避免 extra 退化成清当前小残留。
    int backward_reject_count = 0;         // forward_progress 不足或越过 raw_next 太多时拒绝。
    int lateral_reject_count = 0;          // 横向偏移太大时拒绝，避免硬转弯。
    int move_yaw_reject_count = 0;         // 运动方向偏离 TSP 主方向太大时拒绝。
    int view_yaw_reject_count = 0;         // 观测 yaw 需要明显转头时拒绝。
    double direct_to_next_cost = 0.0;      // C_base：current -> raw next grid guide。
    double best_primary_first_hop_cost = 0.0;   // primary frontier 中最小 C_in。
    double best_primary_insert_delta = 0.0;     // 保留兼容字段：本版写入 best_primary_first_hop_cost 对应的轻量分数。
    std::string kept_ids;                  // topK extra frontier ids，用 '|' 分隔。
    std::string kept_cells;                // topK extra frontier 来源 cell ids。
    std::string kept_first_hop_costs;      // topK extra C_in。
    std::string kept_rejoin_costs;         // topK extra C_out_est 几何回接估计。
    std::string kept_insert_deltas;        // topK extra Δ_est。
    std::string kept_forward_progresses;   // topK extra 沿 TSP 方向的前向投影。
    std::string kept_lateral_offsets;      // topK extra 横向偏移。
    std::string kept_move_yaw_errors;      // topK extra 运动方向 yaw 偏差。
    std::string kept_view_yaw_errors;      // topK extra 观测 yaw 偏差。
    std::string kept_sop_entry_penalties;  // topK extra 动态 SOP 进入惩罚。
    std::string kept_selection_scores;     // topK extra 排序分数。
  };

  // 本轮 path-near extra frontier pool 的统计信息；collectPathNearExtraFrontiersForSOP 每轮刷新。
  PathNearFrontierPoolStats last_path_near_frontier_stats_;

  // last_path_near_extra_frontier_ids_：记录本轮真正追加进 SOP 的 extra frontier。
  // 构造 SOP 矩阵时用它判断某条 frontier 是否来自 path-near extra source，并加轻微 source penalty。
  std::unordered_set<int> last_path_near_extra_frontier_ids_;

  // last_path_near_extra_frontier_penalties_：记录每个 extra frontier 的动态进入惩罚。
  // SOP 中只有“某条边进入该 extra frontier”时才加惩罚，frontier->CP 不再加惩罚，避免错误增加回主线代价。
  std::unordered_map<int, double> last_path_near_extra_frontier_penalties_;

  // max_path_near_extra_frontier_num_：每轮最多额外加入 SOP 的 path-near frontier 数。
  // 这里从 3 收紧到 1：extra frontier 的目标是维持速度连续的前向机会，不是一次性清理多个小 frontier。
  const int max_path_near_extra_frontier_num_ = 2;

  // path_near_first_hop_cost_thresh_：C_in 的绝对阈值。
  // 从 6.0 收紧到 4.5，只允许真正靠近当前前进路线的候选进入。
  const double path_near_first_hop_cost_thresh_ = 4.0;

  // path_near_insert_delta_thresh_：Δ_est 的绝对阈值。
  // 从 3.0 收紧到 0.8，extra 必须几乎不增加主线代价，否则宁愿保持 TSP 主规划。
  const double path_near_insert_delta_thresh_ = 0.7;

  // path_near_insert_delta_margin_：兼容旧日志字段。
  // 本版不再用“两次 A* 的 primary Δ_insert”做主要判断，所以该值只保留，不作为核心筛选条件。
  const double path_near_insert_delta_margin_ = 0.0;

  // path_near_rejoin_est_weight_C_out_est 的权重。
  // 因为本版每个候选只跑一次 current->frontier A*，frontier->raw_next 只用几何回接估计。
  const double path_near_rejoin_est_weight_ = 0.85;

  // path_near_min_forward_progress_：候选必须在当前点前方至少 0.6m，防止选择身后/侧后的 frontier。
  const double path_near_min_forward_progress_ = 0.6;

  // path_near_max_forward_progress_ratio_：候选沿 TSP 方向不能远超过 raw_next guide。
  // 允许略微超过是为了 next-next cell 的前向 frontier，但不能越过太多导致跳主线。
  const double path_near_max_forward_progress_ratio_ = 1.15;

  // path_near_max_forward_progress_extra_：前向上界的额外容忍米数。
  // 和 ratio 联合使用：max_progress = C_base几何长度*ratio + extra。
  const double path_near_max_forward_progress_extra_ = 1.0;

  // path_near_lateral_offset_thresh_：候选到 TSP 前进射线的最大横向偏移。
  // 该值越小，越不容易出现为了 extra frontier 硬拐弯。
  const double path_near_lateral_offset_thresh_ = 1.2;

  // path_near_move_yaw_thresh_：current->frontier 运动方向相对 TSP 前进方向的最大 yaw 偏差。
  // 0.35rad 约 20deg，用于保证“继续往前走”。
  const double path_near_move_yaw_thresh_ = 0.35;

  // path_near_view_yaw_thresh_：frontier 观测 yaw 相对当前 yaw/TSP yaw 的最大偏差。
  // 0.45rad 约 26deg，用于满足“不需要明显调整 yaw”。
  const double path_near_view_yaw_thresh_ = 0.45;

  // path_near_extra_sop_penalty_：extra frontier 进入 SOP 后的基础来源惩罚。
  // 从 0.35 增大到 1.2，配合动态 yaw/lateral 惩罚，防止 extra 过度抢 TSP 主线。
  const double path_near_extra_sop_penalty_ = 1.2;

  // path_near_lateral_penalty_weight_：横向偏移对应的动态 SOP 惩罚权重。
  const double path_near_lateral_penalty_weight_ = 0.8;

  // path_near_move_yaw_penalty_weight_：运动方向 yaw 偏差对应的动态 SOP 惩罚权重。
  const double path_near_move_yaw_penalty_weight_ = 2.0;

  // path_near_view_yaw_penalty_weight_：观测 yaw 偏差对应的动态 SOP 惩罚权重。
  const double path_near_view_yaw_penalty_weight_ = 1.5;

  // path_near_delta_penalty_weight_：Δ_est 正值对应的动态 SOP 惩罚权重。
  const double path_near_delta_penalty_weight_ = 1.0;

  // path_near_unreachable_cost_：沿用项目中 499/500 附近的不可达语义。
  const double path_near_unreachable_cost_ = 499.0;

  // v14_path_near_csv_path_：v14 专用 CSV 日志路径。
  // 独立于 runtime_state.csv，专门记录 path-near pool/SOP 候选扩展/最终目标选择。
  std::string v14_path_near_csv_path_;

  // v14_path_near_csv_initialized_：防止重复写 CSV header。
  bool v14_path_near_csv_initialized_ = false;

  // initV14PathNearCsv：初始化 v14 CSV 日志文件，并写入表头。
  void initV14PathNearCsv();

  // writeV14PathNearCsvRow：每轮规划写一行 v14 统计，用于离线分析 extra frontier 是否进入 SOP、是否影响最终目标。
  void writeV14PathNearCsvRow(const Vector3d &pos, const Vector3d &vel,
                              const Vector3d &next_pos, double next_yaw,
                              const vector<int> &refined_ids,
                              const vector<Vector3d> &refined_points,
                              bool traj_success) const;

  // appendUniqueFrontiersForSOP：把 src frontier 去重追加到 dst frontier 集合。
  // 返回真正追加数量，用于写入 last_path_near_frontier_stats_.appended_count。
  int appendUniqueFrontiersForSOP(vector<int> &dst_ids, vector<Position> &dst_vps,
                                  const vector<int> &src_ids,
                                  const vector<Position> &src_vps) const;

  // collectPathNearExtraFrontiersForSOP：从 HGrid 拓扑走廊中收集“路径插入代价小”的跨 cell extra frontier。
  // 该函数不修改 SOP 结果；它只决定哪些 extra frontier 能在 SOP 矩阵构建前加入 frontier_ids。
  void collectPathNearExtraFrontiersForSOP(const Vector3d &pos, const Vector3d &vel,
                                           const Vector3d &yaw, int current_cell_id,
                                           int next_cell_id, int next_next_cell_id,
                                           const Position &raw_next_grid_pos,
                                           const vector<int> &primary_frontier_ids,
                                           vector<int> &extra_frontier_ids,
                                           vector<Position> &extra_frontier_vps);

  // addCellAndNearbyToSet：把一个 HGrid cell 及其 nearby cell 加入 corridor cell 集合。
  // 只读 HGrid 拓扑邻接，不修改 connectivity graph。
  void addCellAndNearbyToSet(int cell_id, std::unordered_set<int> &cell_set) const;

  // isPathNearExtraFrontier：判断某 frontier 是否是本轮 path-near extra source。
  bool isPathNearExtraFrontier(int frontier_id) const;

  // pathNearExtraSopPenalty：返回某个 extra frontier 的动态 SOP 进入惩罚。
  // 非 extra frontier 返回 0；extra frontier 根据 lateral/yaw/delta 计算得到动态惩罚。
  double pathNearExtraSopPenalty(int frontier_id) const;

  // headingYawForRefine：给 refineLocalTourHGrid 的“最后 viewpoint -> next_grid_pos”边提供合理终端 yaw。
  // 原始代码固定使用 0.0，会让某些 viewpoint 因 yaw 接近 0 被错误偏好；这里改成朝向 next_grid_pos 的航向。
  static double headingYawForRefine(const Vector3d &from, const Vector3d &to,
                                    double fallback_yaw);

  vector<int> dijkstra(vector<vector<double>> &graph, int start, int end);

  // Refine local tour for next few frontiers, using more diverse viewpoints
  void refineLocalTourHGrid(const Vector3d &cur_pos, const Vector3d &cur_vel,
                            const Vector3d &cur_yaw, const Vector3d &next_pos,
                            const vector<vector<Vector3d>> &n_points,
                            const vector<vector<double>> &n_yaws, vector<Vector3d> &refined_pts,
                            vector<double> &refined_yaws);

  void solveTSP(const Eigen::MatrixXd &cost_matrix, const TSPConfig &config,
                vector<int> &result_indices, double &total_cost);

  void clearExplorationData();

  template <typename T>
  void saveCostMatrix(const Eigen::Matrix<T, Eigen::Dynamic, Eigen::Dynamic> &mat,
                      const string &filename);

  double latest_frontier_time_;
};

} // namespace fast_planner

#endif // EXPLORATION_MANAGER_H