#ifndef _EXPLORATION_MANAGER_H_
#define _EXPLORATION_MANAGER_H_

#include <limits>
#include <map>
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

  int updateFrontierStruct(const Eigen::Vector3d &pos, const double current_yaw = 0.0); // current_yaw：当前无人机 yaw，用于小区域 viewpoint 少转头评分；默认 0 保持旧调用兼容。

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

  // ========================== v15：Forward-Aligned Extra Frontier SOP ==========================
  // 设计目标：在保持 TSP/HGrid 主路线的前提下，只补充少量“沿主前进方向、低转向、低转头、低插入代价”的 extra frontier。
  //
  // 本模块的边界很明确：
  //   1) 不清扫 current cell 小残留；
  //   2) 不做目标稳定性/历史缓存；
  //   3) 不改 frontier/viewpoint 的底层生成；
  //   4) 不在 solveSOP 之后强行改 next_pos。
  //
  // 实际流程：
  //   HGrid/TSP 给出 next_cell / next_next_cell / raw_next_grid_pos；
  //   primary frontier 仍来自 next cell / next center；
  //   extra frontier 只从 next、next-next 及其 nearby cells 中扫描；
  //   候选必须通过 forward progress、lateral offset、move yaw、view yaw、first-hop cost、insert delta 过滤；
  //   通过后最多保留 2 个，去重追加到 SOP frontier 节点；
  //   SOP 中只有“进入 extra frontier”的边加动态惩罚，避免 extra 抢占主路线。

  struct ForwardAlignedExtraFrontierCandidate {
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

  struct ForwardAlignedExtraFrontierStats {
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

  // 本轮 forward-aligned extra frontier pool 的统计信息；collectForwardAlignedExtraFrontiersForSOP 每轮刷新。
  ForwardAlignedExtraFrontierStats last_forward_extra_frontier_stats_;

  // last_forward_extra_frontier_ids_：记录本轮真正追加进 SOP 的 extra frontier。
  // 构造 SOP 矩阵时用它判断某条 frontier 是否来自 forward-aligned extra source，并加轻微 source penalty。
  std::unordered_set<int> last_forward_extra_frontier_ids_;

  // last_forward_extra_frontier_penalties_：记录每个 extra frontier 的动态进入惩罚。
  // SOP 中只有“某条边进入该 extra frontier”时才加惩罚，frontier->CP 不再加惩罚，避免错误增加回主线代价。
  std::unordered_map<int, double> last_forward_extra_frontier_penalties_;

  // max_forward_extra_frontier_num_：每轮最多额外加入 SOP 的 forward-aligned frontier 数。
  // v15 保留 2 个候选名额：既能表达前方 corridor 中可能同时存在的两个顺路机会点，
  // 又避免像局部清扫池那样一次加入过多 frontier 干扰 TSP/HGrid 主路线。
  const int max_forward_extra_frontier_num_ = 2;

  // forward_extra_first_hop_cost_thresh_：C_in 的绝对阈值。
  // 保持 4.0：只允许真正靠近当前前进路线、且 current->frontier 代价低的候选进入。
  const double forward_extra_first_hop_cost_thresh_ = 4.0;

  // forward_extra_insert_delta_thresh_：Δ_est 的绝对阈值。
  // 保持 0.7：extra 必须几乎不增加主线代价，否则宁愿保持 TSP 主规划。
  const double forward_extra_insert_delta_thresh_ = 1.5;

  // forward_extra_insert_delta_margin_：兼容旧日志字段。
  // 本版不再用“两次 A* 的 primary Δ_insert”做主要判断，所以该值只保留，不作为核心筛选条件。
  const double forward_extra_insert_delta_margin_ = 0.0;

  // forward_extra_rejoin_est_weight_：C_out_est 几何回接估计的权重。
  // 因为本版每个候选只跑一次 current->frontier A*，frontier->raw_next 只用几何回接估计。
  const double forward_extra_rejoin_est_weight_ = 0.85;

  // forward_extra_min_forward_progress_：候选必须在当前点前方至少 0.6m，防止选择身后/侧后的 frontier。
  const double forward_extra_min_forward_progress_ = 0.6;

  // forward_extra_max_forward_progress_ratio_：候选沿 TSP 方向不能远超过 raw_next guide。
  // 允许略微超过是为了 next-next cell 的前向 frontier，但不能越过太多导致跳主线。
  const double forward_extra_max_forward_progress_ratio_ = 1.15;

  // forward_extra_max_forward_progress_extra_：前向上界的额外容忍米数。
  // 和 ratio 联合使用：max_progress = C_base几何长度*ratio + extra。
  const double forward_extra_max_forward_progress_extra_ = 1.0;

  // forward_extra_lateral_offset_thresh_：候选到 TSP 前进射线的最大横向偏移。
  // 该值越小，越不容易出现为了 extra frontier 硬拐弯。
  const double forward_extra_lateral_offset_thresh_ = 1.2;

  // forward_extra_move_yaw_thresh_：current->frontier 运动方向相对 TSP 前进方向的最大 yaw 偏差。
  // 0.35rad 约 20deg，用于保证“继续往前走”。
  const double forward_extra_move_yaw_thresh_ = 0.35;

  // forward_extra_view_yaw_thresh_：frontier 观测 yaw 相对当前 yaw/TSP yaw 的最大偏差。
  // 0.45rad 约 26deg，用于满足“不需要明显调整 yaw”。
  const double forward_extra_view_yaw_thresh_ = 0.45;

  // forward_extra_sop_penalty_：extra frontier 进入 SOP 后的基础来源惩罚。
  // 从 0.35 增大到 1.2，配合动态 yaw/lateral 惩罚，防止 extra 过度抢 TSP 主线。
  const double forward_extra_sop_penalty_ = 1.2;

  // forward_extra_lateral_penalty_weight_：横向偏移对应的动态 SOP 惩罚权重。
  const double forward_extra_lateral_penalty_weight_ = 0.8;

  // forward_extra_move_yaw_penalty_weight_：运动方向 yaw 偏差对应的动态 SOP 惩罚权重。
  const double forward_extra_move_yaw_penalty_weight_ = 2.0;

  // forward_extra_view_yaw_penalty_weight_：观测 yaw 偏差对应的动态 SOP 惩罚权重。
  const double forward_extra_view_yaw_penalty_weight_ = 1.5;

  // forward_extra_delta_penalty_weight_：Δ_est 正值对应的动态 SOP 惩罚权重。
  const double forward_extra_delta_penalty_weight_ = 1.0;

  // forward_extra_unreachable_cost_：沿用项目中 499/500 附近的不可达语义。
  const double forward_extra_unreachable_cost_ = 499.0;

  // v15_forward_extra_csv_path_：v15 专用 CSV 日志路径。
  // 独立于 runtime_state.csv，专门记录 forward-aligned extra pool/SOP 候选扩展/最终目标选择。
  std::string v15_forward_extra_csv_path_;

  // v15_forward_extra_csv_initialized_：防止重复写 CSV header。
  bool v15_forward_extra_csv_initialized_ = false;

  // initV15ForwardExtraCsv：初始化 v15 CSV 日志文件，并写入表头。
  void initV15ForwardExtraCsv();

  // writeV15ForwardExtraCsvRow：每轮规划写一行 v15 统计，用于离线分析 extra frontier 是否进入 SOP、是否影响最终目标。
  void writeV15ForwardExtraCsvRow(const Vector3d &pos, const Vector3d &vel,
                              const Vector3d &next_pos, double next_yaw,
                              const vector<int> &refined_ids,
                              const vector<Vector3d> &refined_points,
                              bool traj_success) const;

  // appendUniqueFrontiersForSOP：把 src frontier 去重追加到 dst frontier 集合。
  // 返回真正追加数量，用于写入 last_forward_extra_frontier_stats_.appended_count。
  int appendUniqueFrontiersForSOP(vector<int> &dst_ids, vector<Position> &dst_vps,
                                  const vector<int> &src_ids,
                                  const vector<Position> &src_vps) const;

  // collectForwardAlignedExtraFrontiersForSOP：从 HGrid 拓扑走廊中收集“路径插入代价小”的跨 cell extra frontier。
  // 该函数不修改 SOP 结果；它只决定哪些 extra frontier 能在 SOP 矩阵构建前加入 frontier_ids。
  void collectForwardAlignedExtraFrontiersForSOP(const Vector3d &pos, const Vector3d &vel,
                                           const Vector3d &yaw, int current_cell_id,
                                           int next_cell_id, int next_next_cell_id,
                                           const Position &raw_next_grid_pos,
                                           const vector<int> &primary_frontier_ids,
                                           vector<int> &extra_frontier_ids,
                                           vector<Position> &extra_frontier_vps);

  // addCellAndNearbyToSet：把一个 HGrid cell 及其 nearby cell 加入 corridor cell 集合。
  // 只读 HGrid 拓扑邻接，不修改 connectivity graph。
  void addCellAndNearbyToSet(int cell_id, std::unordered_set<int> &cell_set) const;

  // isForwardExtraFrontier：判断某 frontier 是否是本轮 forward-aligned extra source。
  bool isForwardExtraFrontier(int frontier_id) const;

  // forwardExtraSopPenalty：返回某个 extra frontier 的动态 SOP 进入惩罚。
  // 非 extra frontier 返回 0；extra frontier 根据 lateral/yaw/delta 计算得到动态惩罚。
  double forwardExtraSopPenalty(int frontier_id) const;

  // headingYawForRefine：给 refineLocalTourHGrid 的“最后 viewpoint -> next_grid_pos”边提供合理终端 yaw。
  // 原始代码固定使用 0.0，会让某些 viewpoint 因 yaw 接近 0 被错误偏好；这里改成朝向 next_grid_pos 的航向。
  static double headingYawForRefine(const Vector3d &from, const Vector3d &to,
                                    double fallback_yaw);


  // ========================== V15-CFP：TSP 后、SOP 前的 Cell-Frontier 候选池 ==========================
  // 目的：不冻结 TSP、不锁定区域，而是在每轮 TSP 全局实时更新后，
  // 将 TSP 前端 cell-center、上一轮未输出 cell-center、UAV 当前局部 cell 转换成受预算控制的 frontier 候选池。
  // 关键原则：
  //   1) 不保留旧 frontier id，因为 FrontierFinder / HGrid 中 frontier id 会随每轮更新变化；
  //   2) 只保留 cell_id + center_id 作为较稳定的区域入口 key；
  //   3) 每轮都用当前 HGrid 重新查询该 cell-center 下的 frontier；
  //   4) 在 SOP 前严格限制每个 cell 贡献 frontier 数和总 frontier 数，避免 SOP 矩阵膨胀。
  struct CellCenterKey {
    int cell_id = -1;
    int center_id = -1;  // -1 表示 whole-cell 候选；>=0 表示 HGrid cell 内某个 center/free subspace。
  };

  struct CellCandidate {
    CellCenterKey key;
    int tsp_rank = 100000;      // 来源于 TSP 前端时的 rank；非 TSP 候选保持大数。
    int retained_age = 0;       // retained 候选连续未被输出的年龄，用于容量管理。
    bool from_tsp = false;      // 来自本轮 TSP 前 K 个 cell-center。
    bool from_retained = false; // 来自上一轮未输出 cell-center。
    bool from_local = false;    // 来自 UAV 当前局部 cell / nearby cell。
    int frontier_count = 0;     // 本轮实时展开后，该 cell-center 下有效 frontier 数。
  };

  struct RetainedCellCandidate {
    CellCenterKey key;
    int age = 0;
    int last_tsp_rank = 100000;
  };

  struct CellFrontierPoolStats {
    double ros_time = 0.0;
    int current_cell_id = -1;
    int raw_next_cell_id = -1;
    int raw_next_center_id = -1;
    int raw_next_next_cell_id = -1;
    int tsp_head_count = 0;
    int retained_input_count = 0;
    int local_count = 0;
    int merged_cell_count = 0;
    int served_cell_count = 0;
    int retained_after_count = 0;
    int primary_frontier_count = 0;
    int extra_frontier_count = 0;
    int total_sop_frontier_count = 0;
    int raw_cp_node_count = 0;               // 完整 ed_->grid_tour2_ 的 CP 节点数，仅用于日志，不能直接代表 SOP 规模。
    int sop_cp_node_count = 0;               // 真正送入 SOP 矩阵的 CP 前缀节点数。
    int sop_matrix_node_count = 0;           // 删除 next 节点前的 SOP 总节点数：sop_cp_node_count + frontier_count。
    int first_served_cell_id = -1;
    int first_served_center_id = -1;
    std::string merged_cells;
    std::string served_cells;
    std::string retained_cells;
    std::string primary_frontier_ids;
  };

  bool enable_cell_frontier_pool_ = true;
  bool cfp_enable_local_cells_ = true;
  bool cfp_enable_csv_ = true;
  int cfp_tsp_head_window_ = 3;              // SOP 前最多展开几个 TSP head cell-center，默认 3，避免一次塞太多 cell。
  int cfp_local_cell_hop_ = 0;
  int cfp_retained_cell_max_ = 4;
  int cfp_retained_cell_ttl_ = 3;
  int cfp_max_frontiers_per_cell_ = 1;       // V15 SOP 规模组织：每个 cell 默认最多贡献 1 个 frontier，先控制 frontier 来源宽度。
  int cfp_max_primary_frontiers_ = 4;        // V15 默认：SOP 主 frontier 数量上限，避免 primary frontier 一次性过多。
  int cfp_max_total_sop_frontiers_ = 5;      // V15 默认：primary+extra 的总 frontier 上限，直接限制 SOP frontier 节点数。
  int cfp_sop_frontier_hard_cap_ = 5;        // V15 默认：进入 SOP 矩阵的 frontier 硬上限；即使 launch 给大，也在初始化时压住。
  int cfp_sop_cp_node_budget_ = 12;          // V15 默认：SOP 只使用 grid_tour2_ 的近端 CP 前缀，完整 tour 不直接进 SOP。
  double cfp_cell_rank_weight_ = 1.0;
  double cfp_retained_source_penalty_ = 0.35;
  double cfp_local_source_penalty_ = 0.60;
  double cfp_frontier_yaw_weight_ = 0.20;
  double cfp_frontier_l1_weight_ = 0.05;
  double cfp_frontier_order_weight_ = 0.01;

  std::vector<RetainedCellCandidate> retained_cell_candidates_;
  CellFrontierPoolStats last_cfp_stats_;
  std::string cfp_csv_path_;
  bool cfp_csv_initialized_ = false;

  static long long makeCellCenterKey(const int &cell_id, const int &center_id);
  static double l1OffsetForCFP(const Position &a, const Position &b);
  bool isValidLayerCellId(const int &cell_id) const;
  bool isValidFrontierId(const int &frontier_id) const;

  void initCellFrontierPoolCsv();
  void writeCellFrontierPoolCsvRow(double sop_cost_matrix_time, double sop_time,
                                   bool traj_success) const;

  void collectTspHeadCellCandidates(
      const std::vector<int> &indices,
      const std::map<int, std::pair<int, int>> &cost_mat_id_to_cell_center_id,
      std::vector<CellCandidate> &cell_candidates) const;
  void collectRetainedCellCandidates(std::vector<CellCandidate> &cell_candidates) const;
  void collectLocalNearbyCellCandidates(const Position &cur_pos,
                                        std::vector<CellCandidate> &cell_candidates) const;
  void mergeCellCandidates(const std::vector<CellCandidate> &raw_candidates,
                           std::vector<CellCandidate> &merged_candidates) const;
  bool getFrontiersForCellCandidate(const CellCandidate &candidate,
                                    std::vector<int> &frontier_ids,
                                    std::vector<Position> &frontier_vps) const;
  double cellCandidatePriority(const CellCandidate &candidate) const;
  double frontierCandidatePriority(const Position &cur_pos, const double &cur_yaw,
                                   const CellCandidate &candidate, const int &frontier_id,
                                   const Position &frontier_vp,
                                   const int &original_order) const;
  void expandCellCandidatesToFrontiers(const Position &cur_pos, const double &cur_yaw,
                                       std::vector<CellCandidate> &cell_candidates,
                                       std::vector<int> &frontier_ids,
                                       std::vector<Position> &frontier_vps,
                                       std::vector<CellCandidate> &served_cell_candidates);
  void updateRetainedCellCandidates(const std::vector<CellCandidate> &merged_candidates,
                                    const std::vector<CellCandidate> &served_cell_candidates);
  std::string summarizeCellCandidates(const std::vector<CellCandidate> &candidates) const;
  std::string summarizeFrontierIds(const std::vector<int> &frontier_ids) const;



  // ========================== V16：Rolling Frontier TSP + Weighted Refine ==========================
  // 设计边界：
  //   1) 不重新判断 frontier 的 large/small/small_group，区域类型已经在 FrontierFinder 的代表 viewpoint 排序中体现；
  //   2) 不重复计算路径代价，Rolling TSP 只复用 calculateCostMatrix2 已经得到的唯一 cost_matrix；
  //   3) 不让剩余远端节点插回当前前缀，保证滚动规划的当前前 N 个 frontier active centers 稳定；
  //   4) Refine 不另起一套路径/yaw/转角公式，只在原始 computeCost 边权上乘 layer weight，并加极小 rank bias。

  struct RollingTspNode {
    int mat_id = -1;                         // cost_matrix2 中的矩阵编号；0 固定表示 current，实际 center 从 1 开始。
    int cell_id = -1;                        // HGrid cell id，用于后续 grid_tour2_cell_centers_id_ 和日志。
    int center_id = -1;                      // HGrid center id；同一个 cell 可能有多个 free/unknown center。
    bool has_frontier = false;               // true 表示该 center 下本帧有 frontier，可进入 rolling frontier window。
    bool is_unknown = false;                 // true 表示该 center 是 unknown active center，第一版只放 tail 后部。
    int frontier_count = 0;                  // 该 center 下有效 frontier 数量；只用于日志和 tie-break，不做区域类型判断。
    double current_cost = 0.0;               // cost_matrix2(0, mat_id)，current 到该 center 的唯一缓存代价。
    double anchor_cost = 0.0;                // tail 排序时 anchor -> node 的缓存代价；没有 anchor 时回退 current_cost。
  };

  struct RollingTspStats {
    double ros_time = 0.0;                   // 本轮 TSP 组织的 ROS 时间。
    int raw_node_count = 0;                  // cost_matrix2 中除 current 外的 active center 总数。
    int frontier_node_count = 0;             // 有 frontier 的 free active center 数。
    int unknown_node_count = 0;              // unknown active center 数。
    int window_count = 0;                    // rolling window 实际选入的 frontier center 数。
    int remaining_frontier_count = 0;        // 没进入 window、接在 window 后面的 frontier center 数。
    int unknown_tail_count = 0;              // 当前帧存在的 unknown center 数；不一定全部输出到 grid_tour2_。
    int output_unknown_count = 0;            // 本轮真正写入 grid_tour2_ 的 unknown center 数；默认 0，避免 RViz 尾部乱线。
    int output_remaining_frontier_count = 0; // 本轮真正写入 grid_tour2_ 的 remaining frontier center 数。
    int truncated_count = 0;                 // 因 rolling_tsp_output_prefix_num_ 被截断的 tail 节点数。
    int final_count = 0;                     // final_indices 总长度，不含 current。
    int anchor_mat_id = -1;                  // window_seq 的最后一个 mat id，用于 tail 粗排。
    int final_first_cell = -1;               // final 序列第一个 center 的 cell id。
    int final_first_center = -1;             // final 序列第一个 center id。
    double build_time_ms = 0.0;              // 从节点分类到 final sequence 拼接的耗时。
    double tsp_time_ms = 0.0;                // rolling window 内小 TSP 的耗时；window<=1 时为 0。
    double final_cost = 0.0;                 // final_sequence 按 cost_matrix2 累加的前向代价。
    int fallback_raw_tsp = 0;                // true/1 表示无 frontier 节点时回退原始全局 TSP。
    std::string frontier_candidates;         // frontier 候选节点摘要，格式 mat:cell:center:cost:fnum。
    std::string window_input;                // 按 current_cost 选入 window 前的节点集合。
    std::string window_sequence;             // 小 TSP 输出的 window 顺序。
    std::string remaining_frontier_sequence; // anchor 粗排后的剩余 frontier 顺序。
    std::string unknown_sequence;            // unknown tail 粗排序列。
    std::string final_sequence_head;         // final sequence 前若干节点摘要。
  };

  bool enable_rolling_frontier_tsp_ = true;          // true：启用 V16 Rolling Frontier TSP；false：完全退回原始全局 TSP。
  bool rolling_tsp_enable_csv_ = true;               // true：输出 Rolling TSP CSV 日志。
  int rolling_tsp_frontier_window_num_ = 8;          // 当前滚动窗口中精排的 frontier active centers 数量。
  int rolling_tsp_remaining_tail_num_ = 3;           // window 后最多接几个剩余 frontier center；只做粗引导，不能撑大 SOP。
  int rolling_tsp_output_prefix_num_ = 10;           // 最多写入 grid_tour2_ 的 center 数；控制 RViz 和 SOP 的 CP 节点规模。
  bool rolling_tsp_append_unknown_tail_ = false;     // false：unknown center 只写日志，不进入 grid_tour2_，避免尾部跨图乱线。
  int rolling_tsp_unknown_tail_num_ = 0;             // append_unknown_tail=true 时最多接几个 unknown center。
  int rolling_tsp_log_head_num_ = 24;                // CSV 中 final sequence 最多记录多少个节点，防止字符串过长。
  std::string rolling_tsp_csv_path_;                 // Rolling TSP CSV 路径。
  bool rolling_tsp_csv_initialized_ = false;         // Rolling TSP CSV 是否初始化成功。
  RollingTspStats last_rolling_tsp_stats_;           // 本轮 Rolling TSP 统计。

  bool enable_weighted_refine_ = true;               // true：在原始 refine 边权上启用第一跳强优先加权。
  bool weighted_refine_enable_csv_ = true;           // true：输出 refine 边权融合日志。
  double refine_first_edge_weight_ = 1.00;           // current -> 第一个 frontier viewpoint 的边权，保持原始强度。
  double refine_second_edge_weight_ = 0.45;          // 第 1 个 frontier -> 第 2 个 frontier 的边权。
  double refine_third_edge_weight_ = 0.30;           // 第 2 个 frontier -> 第 3 个 frontier 的边权。
  double refine_later_edge_weight_ = 0.20;           // 更后续 frontier 之间的边权。
  double refine_end_edge_weight_ = 0.15;             // 最后一个 frontier -> next_grid_pos 的弱回接边权。
  double refine_rank_weight_ = 0.03;                 // 候选 viewpoint 排名轻微惩罚，保留 FrontierFinder 区域感知排序结果。
  std::string weighted_refine_csv_path_;             // Weighted Refine CSV 路径。
  bool weighted_refine_csv_initialized_ = false;     // Weighted Refine CSV 是否初始化成功。

  void initRollingTspCsv();                          // 初始化 Rolling TSP 日志。
  void writeRollingTspCsvRow() const;                // 写入一行 Rolling TSP 日志。
  void initWeightedRefineCsv();                      // 初始化 Weighted Refine 日志。
  void writeWeightedRefineCsvRow(const int &layer_count, const int &candidate_count,
                                 const std::vector<int> &layer_sizes,
                                 const std::vector<int> &path_idx,
                                 const vector<Vector3d> &refined_pts,
                                 const vector<double> &refined_yaws) const;

  std::string summarizeRollingTspNodes(const std::vector<RollingTspNode> &nodes,
                                       int max_num) const;
  std::string summarizeRollingTspMatIds(
      const std::vector<int> &mat_ids,
      const std::map<int, std::pair<int, int>> &cost_mat_id_to_cell_center_id,
      const Eigen::MatrixXd *cost_matrix,
      int max_num) const;
  std::string summarizeIntVector(const std::vector<int> &values) const;
  std::string summarizePointYawSequence(const vector<Vector3d> &pts,
                                        const vector<double> &yaws) const;

  bool classifyRollingTspNode(
      const int &mat_id,
      const std::map<int, std::pair<int, int>> &cost_mat_id_to_cell_center_id,
      const Eigen::MatrixXd &cost_matrix,
      RollingTspNode &node) const;
  bool buildRollingFrontierTspSequence(
      const Eigen::MatrixXd &cost_matrix,
      const std::map<int, std::pair<int, int>> &cost_mat_id_to_cell_center_id,
      std::vector<int> &final_indices,
      double &final_cost);
  double computeSequenceCostFromMatrix(const Eigen::MatrixXd &cost_matrix,
                                       const std::vector<int> &indices) const;
  double refineLayerWeight(const int &layer_index, const bool &to_end) const;
  double applyWeightedRefineCost(const double &base_cost, const int &layer_index,
                                 const int &candidate_rank, const bool &to_end) const;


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