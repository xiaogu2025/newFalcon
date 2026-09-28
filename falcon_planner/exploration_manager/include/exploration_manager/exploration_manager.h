#ifndef _EXPLORATION_MANAGER_H_
#define _EXPLORATION_MANAGER_H_

#include <cstdint>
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

  // FU-RH: 最近一次单目标滚动规划的完整诊断快照；FSM 只读该结构并写入 runtime_state.csv。
  // FU-RH: 所有字段只描述当前规划与最近一次轨迹发布结果，不参与 FrontierFinder 或 HGrid 的底层地图更新。
  struct PlanningRuntimeStats {
    double plan_ros_time = 0.0;                  // FU-RH: 最近一次 planExploreMotionHGrid() 开始时的 ROS 时间。
    int refresh_update_cycle = 0;                // FU-RH: FrontierFinder 当前 refresh 更新轮次，仅用于时序对齐。
    int refresh_keep_cycles = 0;                 // FU-RH: FrontierFinder 当前 refresh 生命周期 N，仅用于日志核验。
    int total_frontier_count = 0;                // FU-RH: 当前全部有效 frontier 数量。
    int refresh_active_frontier_count = 0;       // FU-RH: 当前 refresh_age>0 的 frontier 数量。
    int max_refresh_age = 0;                     // FU-RH: 当前最大 refresh_age，仅用于诊断。
    int current_cell_id = -1;                    // FU-RH: 本轮规划起点所在的 level-0 HGrid cell。

    std::string mode = "NONE";                  // FU-OR v1.5: OBJECT_ROUTING / OBJECT_ROUTE_WAIT_REFRESH / NONE。
    int reachable_count = 0;                     // FU-RH: 至少存在一个 current->viewpoint 可达解的 frontier 数。
    int supportful_count = 0;                    // FU-RH: USS 非空的 frontier 数，不要求可达。
    int supportless_count = 0;                   // FU-RH: USS 为空的 frontier 数；只用于暴露边界或映射异常。
    int local_candidate_count = 0;               // 兼容旧 CSV，FU-OR v1.5 固定为 0。
    int global_candidate_count = 0;              // 兼容旧 CSV，FU-OR v1.5 固定为 0。
    int local_to_global_fallback = 0;             // 兼容旧 CSV，FU-OR v1.5 固定为 0。
    int local_retry_count = 0;                    // 兼容旧 CSV，FU-OR v1.5 固定为 0。
    int failed_local_count = 0;                   // 兼容旧 CSV，FU-OR v1.5 固定为 0。
    int topology_cache_hit = 0;                   // FU-RH v1.2: 本轮是否复用了同一 refresh 的拓扑缓存。
    int territory_count = 0;                      // FU-RH v1.2: 当前 UNKNOWN territory 数。
    int object_count = 0;                         // FU-RH v1.5: 当前 Frontier 对象总数，包含 UNKNOWN 聚合对象和 singleton。
    int connected_object_count = 0;               // FU-RH v1.5: 由 UNKNOWN 传递连通分量产生的对象数。
    int singleton_object_count = 0;               // FU-RH v1.5: 无有效 UNKNOWN owner、单独保留的 Frontier 对象数。
    int max_object_frontier_count = 0;             // FU-RH v1.5: 当前单个对象包含的最大 Frontier 数。
    int reachability_admission_enabled = 0;        // FU-OR v1.5.2: 1 表示仅允许含可达代表的对象进入排序，0 表示所有对象进入排序。
    int terminal_return_enabled = 0;               // FU-OR v1.5.2: 1 表示全局顺序包含末对象回程项，0 表示保持开放 ATSP 的零回程边。
    int routing_object_count = 0;                  // FU-OR v1.5.2: 本轮实际写入对象级 ATSP 矩阵的对象数量。
    int admission_excluded_object_count = 0;       // FU-OR v1.5.2: 准入开关开启时因无可达成员而未进入矩阵的对象数量。
    int unreachable_representative_object_count = 0; // FU-OR v1.5.2: 已进入矩阵但 current->representative 为高代价的对象数量。
    int mapping_exact_count = 0;                  // FU-RH v1.3: 至少有一个精确 UNKNOWN seed 的 Frontier 数。
    int mapping_nearby_count = 0;                 // FU-RH v1.4: 通过固定 9/27 地址探针得到图 seed 的 Frontier 数。
    int mapping_filtered_count = 0;               // FU-RH v1.4: 命中 CCL 被过滤 UNKNOWN 旁路分量的 Frontier 数。
    int filtered_residual_count = 0;              // FU-RH v1.4: 被过滤且不接触 cell 边界的小残余 Frontier 数。
    int subgrid_residual_count = 0;               // 兼容列；FU-OR 中表示无唯一 UNKNOWN owner、转 singleton 的 Frontier 数。
    int residual_candidate_count = 0;             // 兼容旧 CSV，FU-OR v1.5 固定为 0。
    int residual_ledger_size = 0;                 // 兼容旧 CSV，FU-OR v1.5 固定为 0。
    int residual_blocked_count = 0;               // 兼容旧 CSV，FU-OR v1.5 固定为 0。
    int collector_state = 0;                      // 兼容旧 CSV，FU-OR v1.5 固定为 0。
    int collector_exit_trigger = 0;               // 兼容旧 CSV，FU-OR v1.5 固定为 0。
    int collector_candidate_count = 0;            // 兼容旧 CSV，FU-OR v1.5 固定为 0。
    int collector_waiting_refresh = 0;            // 兼容旧 CSV，FU-OR v1.5 固定为 0。
    int baseline_frontier_id = -1;                // 兼容旧 CSV，FU-OR v1.5 固定为 -1。
    double baseline_motion_cost = -1.0;           // 兼容旧 CSV，FU-OR v1.5 固定为 -1。
    int all_unreachable_refresh_streak = 0;        // FU-RH v1.2: 连续真实 refresh 全部代表 viewpoint 不可达次数。
    int representative_recovery_attempted = 0;    // FU-RH v1.2: 第二次全不可达时是否真实规划一个代表 viewpoint。
    int representative_recovery_selected = 0;     // FU-RH v1.2: 该单点真实规划是否成功。

    int commit_active_before = 0;                 // FU-RH: 本轮规划开始前是否存在已确认 RUC，1/0。
    uint64_t commit_generation = 0;               // FU-RH: 已确认 RUC 的实际 publish 提交次数。
    int commit_size = 0;                          // FU-RH: 本轮规划开始前 RUC 中 HGrid cell 数。
    std::string commit_cells;                     // FU-RH: 本轮规划开始前 RUC cell 摘要，使用“|”分隔。
    int commit_expanded_size = 0;                 // FU-RH: RUC + 固定 1-hop 邻接后的 cell 数。
    std::string commit_expanded_cells;            // FU-RH: Expanded RUC cell 摘要。

    int target_frontier_id = -1;                  // FU-RH: 当前周期最终成功生成轨迹的 frontier id，仅当前周期有效。
    int target_object_id = -1;                    // FU-RH v1.5: 最终目标所属的当前快照对象编号。
    int target_object_frontier_count = 0;          // FU-RH v1.5: 最终对象包含的 Frontier 入口数量。
    int target_object_singleton = 0;               // FU-RH v1.5: 最终对象是否为映射失败的 singleton。
    int target_owner_cell_id = -1;                // FU-RH: 目标 frontier average 所属 HGrid cell，仅用于空间归属分析。
    int target_rank = -1;                         // FU-OR: 目标对象在本轮对象路由中的 1-based rank。
    double target_motion_cost = -1.0;             // FU-RH: current->最终 target viewpoint 的 PathCostEvaluator 代价。
    int target_support_cell_count = 0;             // FU-RH: 目标 Frontier USS 的 HGrid cell 数。
    int target_support_voxel_count = 0;            // FU-RH: 目标 Frontier 边界直接邻接的唯一 UNKNOWN voxel 数，仅用于诊断。
    std::string target_support_cells;              // FU-RH: 最终目标 USS 的 HGrid cell 摘要，使用“|”分隔。
    int target_local_overlap = 0;                  // FU-RH: 目标 USS 与 Expanded RUC 的交集 cell 数；GLOBAL 时可以为 0。
    double target_score = -1.0;                    // 兼容旧 CSV；FU-OR 中等于代表 Frontier motion_cost。
    int target_refresh_age = 0;                    // FU-RH: 目标 frontier refresh_age，仅 tie-break/诊断。
    int target_region_type = -1;                   // FU-RH: 目标 frontier 的现有 Region-aware 类型枚举。
    int target_viewpoint_index = -1;               // FU-RH v1.2: FrontierFinder 选出的唯一代表 viewpoint 下标。
    int target_visible_frontier_cells = -1;        // FU-RH v1.2: 代表 viewpoint 的 visib_num_，仅用于诊断。
    int target_territory_index = -1;               // FU-RH v1.2: 目标所属 UNKNOWN territory。
    int target_unknown_node_count = 0;             // FU-RH v1.2: N，目标后方 UNKNOWN 图节点数。
    int target_portal_group_count = 0;              // 兼容旧 CSV，FU-OR v1.5 固定为 0。
    int target_adjacent_territory_count = 0;        // 兼容旧 CSV，FU-OR v1.5 固定为 0。
    int target_same_active_region = 0;              // 兼容旧 CSV，FU-OR v1.5 固定为 0。
    int target_mapping_status = 3;                  // FU-RH v1.4: FURHUnknownMappingStatus 数值。
    int target_residual_type = 0;                   // 兼容旧 CSV，FU-OR v1.5 固定为 0。
    int target_filtered_component_count = 0;        // FU-RH v1.4: 目标邻接的唯一过滤 UNKNOWN 分量数。
    int target_filtered_sample_count = 0;           // FU-RH v1.4: 这些过滤分量的去重 CCL 采样点总数。
    int target_filtered_residual = 0;               // FU-RH v1.4: 过滤分量是否满足“不接触 cell 边界”。
    int target_topology_tail = 0;                   // 兼容旧 CSV，FU-OR v1.5 固定为 0。
    int target_in_spatial_neighborhood = 0;         // FU-RH v1.3: USS 是否与 UAV 当前 cell 的二维 8 邻域相交。
    int target_residual_ledger_match = 0;           // 兼容旧 CSV，FU-OR v1.5 固定为 0。
    int target_touches_map_boundary = 0;            // FU-RH v1.3: 只做诊断，不再绝对否决。
    int target_residual_no_progress = 0;            // 兼容旧 CSV，FU-OR v1.5 固定为 0。
    std::string target_residual_signature_cells;    // 兼容旧 CSV，FU-OR v1.5 固定为空。
    double target_x = 0.0;                         // FU-RH: 最终 target viewpoint x。
    double target_y = 0.0;                         // FU-RH: 最终 target viewpoint y。
    double target_z = 0.0;                         // FU-RH: 最终 target viewpoint z。
    double target_yaw = 0.0;                       // FU-RH: 最终 target viewpoint yaw。
    double target_object_uncertainty_weight = 1.0; // FU-OR v1.5.2: 目标对象离开边在全局排序中使用的 W；不修改真实轨迹代价。
    double target_object_return_weight = 1.0;      // FU-OR v1.5.2: 目标对象作为末对象时使用的 H；不修改真实轨迹代价。
    double target_object_raw_return_cost = -1.0;   // FU-OR v1.5.2: 目标对象代表到本轮规划起点的未加权回程估计。
    double target_object_weighted_return_cost = -1.0; // FU-OR v1.5.2: W*H*raw_return，仅供全局顺序与日志使用。

    int pending_valid = 0;                         // FU-RH: 规划成功后、真正 publish 前是否存在待提交目标，1/0。
    int commit_confirmed = 0;                      // FU-RH: 最近一次 PUB_TRAJ 是否已把 pending USS 提交为新 RUC，1/0。
    int commit_active_after = 0;                   // FU-RH: 最近一次确认/丢弃 pending 后 RUC 是否有效，1/0。
    std::string commit_cells_after;                // FU-RH: 最近一次确认/丢弃 pending 后 RUC cell 摘要。

    int trajectory_attempts = 0;                   // FU-RH: 本轮按候选排序实际尝试生成轨迹的 frontier 数。
    int trajectory_failures = 0;                   // FU-RH: 本轮候选轨迹生成失败次数。
    double support_time_ms = 0.0;                  // FU-RH: Frontier boundary UNKNOWN 提取 + HGrid USS 映射耗时。
    double cost_time_ms = 0.0;                     // FU-RH: 所有 frontier viewpoint 可达性/motion cost 计算耗时。
    double decision_time_ms = 0.0;                 // FU-OR: Frontier 对象构造、代表选择和摘要耗时。
    double object_matrix_time_ms = 0.0;             // FU-OR v1.5.2: 对象代表加权 ATSP 矩阵构建耗时，包含启用后的回程边估计。
    double object_tsp_time_ms = 0.0;                // FU-OR v1.5.2: 对象级加权 ATSP 求解耗时。
    int terminal_object_id = -1;                    // FU-OR v1.5.2: 最终一次有效对象顺序中的末对象编号。
    double route_start_cost = -1.0;                 // FU-OR v1.5.2: 全局顺序 current->first 的矩阵代价。
    double route_raw_transition_cost = -1.0;        // FU-OR v1.5.2: 全局顺序所有未加权 object->object 基础边之和。
    double route_transition_cost = -1.0;            // FU-OR v1.5.2: 全局顺序所有 W_source*object->object 加权边之和。
    double route_raw_return_cost = -1.0;            // FU-OR v1.5.2: 末对象代表到本轮规划起点的未加权回程边；开关关闭时为 0。
    double route_return_cost = -1.0;                // FU-OR v1.5.2: 全局顺序末对象的 W*H*return；开关关闭时为 0。
    double route_total_cost = -1.0;                 // FU-OR v1.5.2: start+transition+return，用于复核 LKH 输出顺序。
    double topology_time_ms = 0.0;                 // FU-RH v1.2: 本轮拓扑构建耗时；缓存命中时为 0。
    double trajectory_time_ms = 0.0;               // FU-RH: 对候选实际调用局部轨迹生成器的累计耗时。
    double total_plan_time_ms = 0.0;               // FU-RH: 整个 planExploreMotionHGrid() 成功/失败前的总耗时。

    std::string candidate_summary;                 // FU-OR v1.5: 每个 Frontier 的可达性、已有代价、对象映射和 fallback 摘要。
    std::string object_summary;                    // FU-OR v1.5.2: oid:component:N:F:singleton:rep:cost:reachable:W:H:raw_return:weighted_return:members。
    std::string object_order;                      // FU-RH v1.5: 当前对象级 TSP 顺序，使用“|”分隔。
    std::string route_edge_summary;                // FU-OR v1.5.2: 最终顺序每条边的 raw/W/H/weighted 摘要，不含逗号以保持 CSV 列稳定。
    std::string support_summary;                   // FU-RH: fid:cell&cell&...|...，直接检查每个 Frontier 的 USS。
    std::string commit_transition;                 // FU-RH: old_RUC->pending_RUC 或 old_RUC->confirmed_RUC 的无逗号摘要。
  };

  // FU-RH: FSM 只读最近一次规划快照，并把这些诊断字段写入唯一 runtime_state.csv。
  const PlanningRuntimeStats &getPlanningRuntimeStats() const { return planning_runtime_stats_; } // FU-RH: 只读当前诊断快照。


  ExplorationManager();
  ~ExplorationManager();

  void initialize(ros::NodeHandle &nh);

  int updateFrontierStruct(const Eigen::Vector3d &pos, const double current_yaw = 0.0); // current_yaw：当前无人机 yaw，用于小区域 viewpoint 少转头评分；默认 0 保持旧调用兼容。

  int planExploreMotionHGrid(const Vector3d &pos, const Vector3d &vel, const Vector3d &acc,
                             const Vector3d &yaw);
  EXPL_RESULT planTrajToView(const Vector3d &pos, const Vector3d &vel, const Vector3d &acc,
                             const Vector3d &yaw, const Vector3d &next_pos, const double &next_yaw);

  void initializeHierarchicalGrid(const Vector3d &pos, const Vector3d &vel);

  // FU-RH: 只有 FSM 真正 publish 本轮 FU-RH 轨迹后才调用；把 pending target 的 USS 提交为新的 RUC。
  void confirmFURHTargetPublished();

  // FU-RH: 如果 PUB_TRAJ 被安全初始轨迹替换或本轮重新规划，则丢弃 pending target；已确认的旧 RUC 不受影响。
  void discardPendingFURHTarget();

  shared_ptr<ExplorationData> ed_;
  shared_ptr<ExplorationParam> ep_;
  shared_ptr<ExplorationExpData> ee_;

  shared_ptr<FastPlannerManager> planner_manager_;
  shared_ptr<FrontierFinder> frontier_finder_;
  shared_ptr<HierarchicalGrid> hierarchical_grid_;
  shared_ptr<PlanningVisualization> visualization_;

private:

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
  // Refresh: RViz 文本 marker 发布器；只显示每个当前 frontier 的 refresh_age_，不参与规划。
  ros::Publisher frontier_refresh_marker_pub_;

  // clearEOWIVisualization：清空上一轮 EOWI marker，避免本轮未触发 EOWI 时 RViz 残留旧椭圆。
  void clearEOWIVisualization();

  // Refresh: 每次 frontier 结构更新后发布 refresh_age_，与 EOWI 是否触发完全解耦。
  void publishFrontierRefreshVisualization();
  // publishEOWIVisualization：发布 EOWI 椭圆范围、保留 frontier 区域、候选 viewpoint 和最终 merged path。
  void publishEOWIVisualization(const EllipseOpportunityWaypointInserter::Result &result,
                                const vector<Vector3d> &base_local_path);

  // FU-OR v1.5.2: One current-snapshot decision object. A graph-backed object
  // contains every frontier whose UNKNOWN seeds belong to the same transitive
  // UNKNOWN component; an unmapped frontier becomes a one-member singleton.
  struct FURHFrontierObject {
    int object_id = -1;
    int unknown_component_id = -1;
    int unknown_node_count = 0;                    // FU-OR v1.5.2: 当前 UNKNOWN 连通分量节点数；用于 W/H，不作为对象准入类别。
    bool singleton = false;
    std::vector<int> frontier_ids;
    int representative_frontier_id = -1;
    double representative_cost = std::numeric_limits<double>::infinity(); // FU-OR v1.5.2: current->代表的排序输入；真实 Frontier motion_cost 不被覆盖。
    bool representative_reachable = false;         // FU-OR v1.5.2: 仅记录当前代表的快速可达性，供准入开关和 CSV 分析。
    double uncertainty_weight = 1.0;               // FU-OR v1.5.2: 多 Frontier 对象离开边系数 W；进入对象的边不使用该系数。
    double return_weight = 1.0;                    // FU-OR v1.5.2: UNKNOWN 节点越多越小的末端回程系数 H。
    double raw_return_cost = -1.0;                 // FU-OR v1.5.2: 代表 Frontier 到本轮规划起点的 COARSE2 回程估计。
    double weighted_return_cost = -1.0;            // FU-OR v1.5.2: W*H*raw_return；只写入全局排序矩阵，不参与真实轨迹。
  };

  // FU-OR v1.5.2: Configuration passed to the existing LKH ATSP interface.
  struct TSPConfig {
    int dimension_ = 0;
    string problem_name_;
    bool skip_first_ = false;
    bool skip_last_ = false;
    int result_id_offset_ = 1;
  };

  struct FURHFrontierState {
    int frontier_id = -1;                          // FU-RH: 当前 refresh/update 周期内的 frontier 索引；禁止跨周期匹配。
    int owner_cell_id = -1;                        // FU-RH: frontier average 所属 level-0 HGrid cell，仅做空间归属。
    Vector3d target_pos = Vector3d::Zero();         // FU-RH: 当前为该 frontier 选定的实际可执行 viewpoint。
    double target_yaw = 0.0;                       // FU-RH: 与 target_pos 对应的观测 yaw。
    int viewpoint_index = -1;                      // FU-RH v1.2: FrontierFinder 选出的唯一代表 viewpoint 下标。
    int visible_frontier_cells = -1;               // FU-RH: 原代表 viewpoint 的 visib_num_，语义是可见 frontier cells 数，仅用于诊断。
    double motion_cost = std::numeric_limits<double>::infinity(); // FU-RH: current->target viewpoint 的真实 PathCostEvaluator 代价。
    bool reachable = false;                        // FU-RH v1.2: 仅代表 viewpoint 是否满足 cost<499；不查询备用 viewpoint。
    std::vector<int> unknown_support_cells;        // FU-RH: USS，来自 frontier boundary 六邻域 UNKNOWN voxel 的 HGrid cell 去重结果。
    int support_voxel_count = 0;                   // FU-RH: frontier boundary 直接邻接的唯一 UNKNOWN voxel 数，仅诊断。
    int refresh_age = 0;                           // 只用于日志，不作为对象或目标的分类门槛。
    int region_type = -1;                          // 保留现有 Region-aware viewpoint 类型用于诊断。
    int territory_index = -1;                      // 当前 refresh 内 UNKNOWN 连通对象下标；-1 时转 singleton。
    FURHUnknownMappingStatus mapping_status =
        FURHUnknownMappingStatus::NO_UNKNOWN_SUPPORT; // FU-RH v1.4: UNKNOWN 图/过滤分量映射质量。
    int filtered_component_count = 0;              // FU-RH v1.4: 命中的唯一过滤 UNKNOWN 分量数。
    int filtered_sample_count = 0;                 // FU-RH v1.4: 过滤分量 CCL 采样点总数。
    bool filtered_touches_cell_boundary = false;   // FU-RH v1.4: 过滤分量可能跨 cell 延伸，不能直接判定为闭合。
    bool filtered_residual = false;                // 仅兼容旧日志；不再形成类别或改变排序。
    bool subgrid_residual = false;                 // 仅兼容旧日志；实际决策统一转 singleton。
  };

  struct FURHCommitment {
    bool active = false;                           // 仅表示是否已有真实发布目标，绝不参与对象选择。
    std::vector<int> support_cells;                // 最近一次真实发布 Frontier 的 USS，仅用于兼容日志。
    uint64_t generation = 0;                       // 每次真实 publish 成功确认 pending 时自增。
  };

  struct FURHPendingTarget {
    bool valid = false;                            // FU-RH: plan 成功但尚未由 FSM 真正 publish 时为 true。
    std::vector<int> support_cells;                // FU-RH: publish 后将替换到 RUC 的 USS。
  };

  FURHCommitment furh_commitment_;                 // 只做 publish 审计；FU-OR 不读取它进行目标决策。
  FURHPendingTarget furh_pending_;                 // FU-RH: 规划成功后等待 PUB_TRAJ 真正 publish 的两阶段提交缓存。
  PlanningRuntimeStats planning_runtime_stats_;    // FU-RH: 最近一次规划/提交诊断快照，只用于 CSV。
  int furh_topology_cache_cycle_ = -1;              // FU-RH v1.2: 缓存对应的真实 Frontier refresh 周期。
  FrontierUnknownTopology furh_topology_cache_;     // FU-RH v1.2: 同一 refresh 内复用，禁止重复拓扑计算。
  int furh_last_unreachable_refresh_cycle_ = -1;     // FU-RH v1.2: 防止同一 refresh 重复累计失败。
  int furh_unreachable_refresh_streak_ = 0;          // FU-RH v1.2: 只按真实 refresh 递增。

  bool isValidFURHCellId(int cell_id) const;       // FU-RH: level-0 HGrid cell 合法性边界检查，不附加其它探索规则。
  std::string summarizeCellIds(const std::vector<int> &cell_ids) const; // FU-RH: HGrid cell 列表无逗号摘要。
  std::string summarizeFURHCandidates(const std::vector<FURHFrontierState> &states) const; // FU-RH: 完整候选状态摘要。
  std::string summarizeFURHSupport(const std::vector<FURHFrontierState> &states) const; // FU-RH: Frontier->USS 关系摘要。

  void buildFURHUnknownSupport(
      const std::vector<std::vector<Vector3d>> &support_points,
      std::vector<std::vector<int>> &support_cells) const; // FU-RH: UNKNOWN voxel 世界坐标映射为 level-0 HGrid USS。

  bool resolveFURHFrontierState(
      const Vector3d &pos, const Vector3d &vel, const Vector3d &yaw,
      FURHFrontierState &state) const; // FU-RH v1.2: 只评估代表 viewpoint，绝不查询或遍历备用 viewpoint。

  // FU-RH v1.5: Reuse FALCON's existing LKH solver for the object-level open
  // route.  Decision nodes are object representative frontiers, not HGrid CPs.
  void solveTSP(const Eigen::MatrixXd &cost_matrix, const TSPConfig &config,
                vector<int> &result_indices, double &total_cost);

  void clearExplorationData();


  double latest_frontier_time_;
};

} // namespace fast_planner

#endif // EXPLORATION_MANAGER_H
